"""
Loop-delay measurement (Phase 1). Each mode builds on the previous one:

  serial  ping the ESP ("?" -> "PONG"): serial round-trip time, no camera
  fps     frame rate and frame-interval jitter of the locked camera, no ESP
  led     switch the onboard LED, time until the camera sees it change
          -> serial one-way + camera latency
  servo   step a servo (marker on its arm), time until the camera sees it move
          -> full loop: serial + servo onset + camera

For led/servo you drag a box around the LED / servo marker at the start. Each trial
waits a random 0.7-1.3 s (so commands land at random points of the frame period),
builds a baseline image of the box from the last frames, sends the command and
takes the first frame whose mean absolute difference from the baseline exceeds the
noise threshold. Latency = t_grab(that frame) - t_send.

Results go to logs/<timestamp>_latency-<mode>/ (trials.csv, trace.csv, summary.json,
hist.png). --save also writes the median into config.json under "latency_ms".

Usage (from the repo root):
  uv run bb-latency serial
  uv run bb-latency fps
  uv run bb-latency led   --n 40
  uv run bb-latency servo --n 40 --save
"""

import argparse
import json
import random
import signal
import time

import cv2
import numpy as np

from . import runlog
from .camera import CaptureThread, open_camera
from .config import CONFIG_PATH, load_config, save_config
from .link import Link

BASELINE_FRAMES = 10  # frames averaged into the "before" image
TOP_FRACTION = 0.01  # metric = mean change of the most-changed 1 % of box pixels ...
TOP_MIN_PIXELS = 9  # ... but at least this many, so the box size barely matters
K_SIGMA = 6.0  # detection threshold = noise mean + K_SIGMA * noise std ...
MIN_DELTA = 10.0  # ... but at least this many grey levels
CONFIRM_FRAMES = 2  # change must persist this many frames in a row (rejects noise blips)
TIMEOUT_S = 0.6  # give up on a trial after this long without a detected change
TRACE_AFTER_S = {"led": 0.1, "servo": 0.4}  # keep recording after detection (servo tau fit)


def stats(values_ms):
    v = np.asarray(values_ms, dtype=float)
    if v.size == 0:
        return {"n": 0}
    return {
        "n": int(v.size),
        "median_ms": float(np.median(v)),
        "p95_ms": float(np.percentile(v, 95)),
        "mean_ms": float(v.mean()),
        "std_ms": float(v.std()),
        "min_ms": float(v.min()),
        "max_ms": float(v.max()),
    }


def roi_gray(frame, roi):
    x, y, w, h = roi
    return cv2.cvtColor(frame[y : y + h, x : x + w], cv2.COLOR_BGR2GRAY).astype(np.float32)


class ChangeDetector:
    """Baseline from a few static frames. Change metric = mean |frame - baseline| over the
    most-changed pixels only: a small LED or marker in a big box still gives a strong signal."""

    def __init__(self, baseline_rois):
        stack = np.stack(baseline_rois)
        self.base = stack.mean(axis=0)
        noise = np.array([self.metric(r) for r in stack])
        self.noise_mean = float(noise.mean())
        self.thresh = max(self.noise_mean + K_SIGMA * float(noise.std()), MIN_DELTA)

    def metric(self, roi):
        d = np.abs(roi - self.base).ravel()
        k = min(d.size, max(TOP_MIN_PIXELS, int(d.size * TOP_FRACTION)))
        return float(np.partition(d, d.size - k)[-k:].mean())


def show(frame, roi, text):
    view = frame.copy()
    x, y, w, h = roi
    cv2.rectangle(view, (x, y), (x + w, y + h), (0, 255, 255), 1)
    cv2.putText(view, text, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
    cv2.imshow("latency", view)
    if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
        raise KeyboardInterrupt


def select_roi(cam, what):
    item = cam.read(timeout=2.0)
    if item is None:
        raise SystemExit("No frames from the camera.")
    print(f"Drag a box tightly around the {what}, then press Enter (c = cancel).")
    roi = cv2.selectROI(f"select {what}", item[2], showCrosshair=True)
    cv2.destroyWindow(f"select {what}")
    if roi[2] == 0 or roi[3] == 0:
        raise SystemExit("No region selected.")
    roi = tuple(int(v) for v in roi)
    print(f"ROI = {','.join(map(str, roi))}  (reuse with --roi)")
    return roi


class CameraError(RuntimeError):
    pass


# The run_* functions append to the `rows` / `traces` lists they are given, so whatever
# was measured before an abort or error is still there to be saved.


def run_serial(link, n, rows):
    for i in range(n):
        link.drain()
        t_send = link.send("?")
        got = link.expect("PONG", 0.5)
        rows.append({"ping": i + 1, "rtt_ms": round((got[0] - t_send) * 1000, 3) if got else None})


def run_fps(cam, seconds, rows):
    t_end = time.perf_counter() + seconds
    seq, prev_t = 0, None
    while time.perf_counter() < t_end:
        item = cam.read(seq, timeout=1.0)
        if item is None:
            raise CameraError("Camera stopped delivering frames.")
        new_seq, t, _ = item
        if prev_t is not None:
            rows.append({
                "frame": new_seq,
                "interval_ms": round((t - prev_t) * 1000 / (new_seq - seq), 3),
                "skipped": new_seq - seq - 1,  # frames the reader never saw
            })
        seq, prev_t = new_seq, t


def measure_trial(cam, link, cmd, roi, mode, label):
    """Wait, build baseline, send cmd, return (trial dict, trace rows)."""
    settle = random.uniform(0.7, 1.3)
    rois, seq = [], 0
    t_end = time.perf_counter() + settle
    while time.perf_counter() < t_end:
        item = cam.read(seq, timeout=1.0)
        if item is None:
            raise CameraError("Camera stopped delivering frames.")
        seq, _, frame = item
        rois.append(roi_gray(frame, roi))
        show(frame, roi, f"{label}  waiting")
    det = ChangeDetector(rois[-BASELINE_FRAMES:])

    link.drain()  # stale replies would otherwise be taken as this command's OK
    t_send = link.send(cmd)
    latency, candidate, hits, peak, skipped, trace = None, None, 0, 0.0, 0, []
    while (time.perf_counter() - t_send) < TIMEOUT_S:
        item = cam.read(seq, timeout=TIMEOUT_S)
        if item is None:
            break
        new_seq, t_grab, frame = item
        skipped += new_seq - seq - 1
        seq = new_seq
        if t_grab <= t_send:  # grabbed before the command went out
            continue
        dt = t_grab - t_send
        m = det.metric(roi_gray(frame, roi))
        peak = max(peak, m)
        trace.append({"t_ms": round(dt * 1000, 2), "metric": round(m, 3)})
        if latency is None:
            if m > det.thresh:
                candidate = dt * 1000 if hits == 0 else candidate
                hits += 1
                if hits >= CONFIRM_FRAMES:
                    latency = candidate  # time of the first frame of the persistent change
            else:
                hits = 0
        show(frame, roi, f"{label}  {'%.0f ms' % latency if latency else '...'}")
        if latency is not None and dt * 1000 > latency + TRACE_AFTER_S[mode] * 1000:
            break

    ok = link.expect("OK", 0.3)
    return {
        "cmd": cmd,
        "settle_s": round(settle, 3),
        "latency_ms": round(latency, 2) if latency is not None else None,
        "ack_ms": round((ok[0] - t_send) * 1000, 2) if ok else None,
        "noise_mean": round(det.noise_mean, 3),
        "thresh": round(det.thresh, 3),
        "peak_metric": round(peak, 3),
        "skipped_frames": skipped,
    }, trace


def run_visual(cam, link, mode, n, roi, cfg, rows, traces):
    if mode == "led":
        cmds = ["LED 1", "LED 0"]
    else:
        a, b = cfg["latency_servo_angles"]
        cmds = [f"A {b} 90", f"A {a} 90"]
    link.send(cmds[1])  # start state
    time.sleep(1.0)
    for i in range(n):
        trial, trace = measure_trial(cam, link, cmds[i % 2], roi, mode, f"trial {i + 1}/{n}")
        rows.append({"trial": i + 1, **trial})
        traces += [{"trial": i + 1, **row} for row in trace]
        lat = trial["latency_ms"]
        print(f"  {i + 1:3d}/{n}  {trial['cmd']:<10} " + (f"{lat:6.1f} ms" if lat else "  missed"))


def save_hist(path, values, title):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(6, 3.5))
    ax.hist(values, bins=20)
    ax.axvline(np.median(values), color="k", linestyle="--", label="median")
    ax.set_xlabel("ms")
    ax.set_ylabel("count")
    ax.set_title(title)
    ax.legend()
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description="Measure the loop delay (see module docstring).")
    ap.add_argument("mode", choices=["serial", "fps", "led", "servo"])
    ap.add_argument("--n", type=int, help="trials (default: serial 1000, led/servo 40)")
    ap.add_argument("--seconds", type=float, default=10.0, help="fps mode duration")
    ap.add_argument("--port", help="serial port (default: serial_port in config), 'fake' = no hardware")
    ap.add_argument("--roi", help="x,y,w,h of the LED / marker box (skip the selection)")
    ap.add_argument("--buffersize", type=int, help="override camera_buffersize (compare 1 vs 4)")
    ap.add_argument("--note", default="", help="free text saved in meta.json")
    ap.add_argument("--save", action="store_true", help="write the median into config.json")
    ap.add_argument("--config", default=CONFIG_PATH, help="path to config.json")
    args = ap.parse_args()

    cfg = load_config(args.config)
    if args.buffersize is not None:
        cfg["camera_buffersize"] = args.buffersize
    n = args.n or (1000 if args.mode == "serial" else 40)

    link = cam = None
    rows, traces, extra = [], [], {}
    aborted = None  # reason, if the run ended early
    try:
        try:
            if args.mode != "fps":
                port = args.port or cfg["serial_port"]
                link = Link(port, cfg["baud"])
                print(f"Connected to {port} (firmware {link.version or 'unknown'})")
            if args.mode != "serial":
                cam = CaptureThread(open_camera(cfg))
        except (OSError, ConnectionError) as e:  # serial.SerialException is an OSError
            raise SystemExit(f"Setup failed: {e}")

        try:
            if args.mode == "serial":
                run_serial(link, n, rows)
            elif args.mode == "fps":
                run_fps(cam, args.seconds, rows)
            else:
                roi = tuple(map(int, args.roi.split(","))) if args.roi else select_roi(
                    cam, "LED" if args.mode == "led" else "servo marker"
                )
                extra["roi"] = list(roi)
                run_visual(cam, link, args.mode, n, roi, cfg, rows, traces)
        except KeyboardInterrupt:  # q / Esc / Ctrl+C
            aborted = "user"
        except (CameraError, OSError) as e:  # camera died / ESP unplugged mid-run
            aborted = str(e)
    finally:
        if cam:
            cam.stop()
        if link:
            link.close()
        cv2.destroyAllWindows()

    # Ctrl+C can arrive twice (terminal + `uv run` forwarding it); a second one must not
    # kill the process halfway through writing the results.
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    if aborted:
        print(f"Run ended early ({aborted}) after {len(rows)} rows; saving those.")
    if not rows:
        raise SystemExit("Nothing measured, nothing saved.")

    if args.mode == "serial":
        values = [r["rtt_ms"] for r in rows if r["rtt_ms"] is not None]
        extra["missed"] = len(rows) - len(values)
    elif args.mode == "fps":
        values = [r["interval_ms"] for r in rows]
        extra["fps"] = 1000 / float(np.mean(values))
        extra["frames_over_40ms"] = float(np.mean(np.asarray(values) > 40))
        extra["skipped_by_reader"] = sum(r["skipped"] for r in rows)
    else:
        values = [r["latency_ms"] for r in rows if r["latency_ms"] is not None]
        extra["missed"] = len(rows) - len(values)
    if aborted:
        extra["aborted"] = aborted

    summary = {"mode": args.mode, **stats(values), **extra}
    known = cfg.get("latency_ms", {})
    if args.mode == "led" and "serial_rtt" in known and values:
        summary["camera_latency_ms"] = summary["median_ms"] - known["serial_rtt"] / 2
    if args.mode == "servo" and "led" in known and values:
        if known["led"] < summary["median_ms"]:
            summary["servo_onset_ms"] = summary["median_ms"] - known["led"]
        else:
            print(f"Saved LED latency ({known['led']} ms) >= servo latency: re-run the LED test.")
    if extra.get("missed", 0) > 0.1 * len(rows):
        print(
            f"WARNING: {extra['missed']}/{len(rows)} trials missed, result unreliable. "
            "Tighter box, nothing moving in view, steady light."
        )

    meta = {
        "mode": args.mode,
        "note": args.note,
        "firmware": link.version if link else None,
        "requested": n if args.mode != "fps" else args.seconds,
        "aborted": aborted,
    }
    run_dir = runlog.new_run(f"latency-{args.mode}", cfg, meta)
    runlog.write_csv(run_dir / "trials.csv", rows)
    runlog.write_csv(run_dir / "trace.csv", traces)
    (run_dir / "summary.json").write_text(json.dumps(summary, indent=2))
    if values:
        save_hist(run_dir / "hist.png", values, f"bb-latency {args.mode}")

    print()
    for k, v in summary.items():
        print(f"  {k:<20} {v:.2f}" if isinstance(v, float) else f"  {k:<20} {v}")
    print(f"Saved to {run_dir}")

    if args.save and aborted:
        print("Not writing to config.json: the run ended early (re-run to --save).")
    elif args.save and values:
        key = {"serial": "serial_rtt", "fps": "frame_interval"}.get(args.mode, args.mode)
        cfg.setdefault("latency_ms", {})[key] = round(summary["median_ms"], 1)
        save_config(cfg, args.config)


if __name__ == "__main__":
    main()
