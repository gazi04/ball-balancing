"""
bb-beam: the laptop side of the 1D beam. Pushes the `beam` config to the ESP, records
its D telemetry and shows it live (plan §10, Phase 4 step 1).

On connect it sends S, then N K F G T from config (link.beam_commands) and checks every
OK. It never enables the controller by itself: type E in the terminal to start
balancing, S to stop. Any line typed in the terminal is sent to the ESP as is (T 20,
G ..., A 95, ...); q quits. On exit it always sends S (servo to neutral).

Results go to logs/<timestamp>_beam/:
  telemetry.csv  one row per D line: t_s (laptop arrival, s since start) + ESP fields
  events.csv     every command sent (tx) and every non-D line received (rx)
  summary.json   loop rate + sensor quality (analysis.metrics)
  plot.png       the whole run

Usage (from the repo root):
  uv run bb-beam                       # port from config, live plot until closed
  uv run bb-beam --seconds 30 --note "ball still at 100 mm"
  uv run bb-beam --port fake           # no hardware: FakeESP with a demo sensor
"""

import argparse
import collections
import csv
import json
import queue
import signal
import sys
import threading
import time

import numpy as np

from . import runlog
from .analysis.metrics import loop_stats, sensor_stats
from .config import CONFIG_PATH, load_config
from .controllers import F_ENABLED, F_INVALID
from .link import D_FIELDS, FakeESP, Link, beam_commands, parse_d

PLOT_WINDOW_S = 10.0


def push_config(link, beam, timeout=1.0):
    """Stop the ESP, then send the beam config. Returns [(command, reply)].

    Raises RuntimeError on an ERR reply or no reply, naming the command."""
    done = []
    for cmd in ["S", *beam_commands(beam)]:
        link.send(cmd)
        reply = None
        deadline = time.perf_counter() + timeout
        while (left := deadline - time.perf_counter()) > 0:
            try:
                t, text = link.lines.get(timeout=left)
            except queue.Empty:
                break
            if text.startswith("D "):
                link.other.append((t, text))
                continue
            reply = text
            break
        if reply is None or not reply.startswith("OK"):
            raise RuntimeError(f"ESP rejected '{cmd}': {reply or 'no reply'}")
        done.append((cmd, reply))
    return done


def demo_sensor(d_center_mm, seed=0):
    """Fake HC-SR04 for --port fake: ball swinging ±40 mm around the pivot (6 s period),
    2 mm noise, 2 % +80 mm outliers, 1 % missing echoes."""
    rng = np.random.default_rng(seed)

    def read(t_s):
        r = rng.random()
        if r < 0.01:
            return -1.0
        d = d_center_mm + 40.0 * np.sin(2 * np.pi * t_s / 6.0) + rng.normal(0.0, 2.0)
        return d + 80.0 if r < 0.03 else d

    return read


class Recorder:
    """Moves lines from the link into the run files; keeps the run in memory for the
    plot and the summary. poll() is called from one thread; send() from any."""

    def __init__(self, link, run_dir, period_ms, window_s=PLOT_WINDOW_S):
        self.link, self.run_dir, self.period_ms = link, run_dir, period_ms
        self.t0 = time.perf_counter()
        self.rows = []
        self.recent = collections.deque()
        self.window_s = window_s
        self.last_rx = ""
        self._send_lock = threading.Lock()
        self._event_lock = threading.Lock()
        self._tel_f = open(run_dir / "telemetry.csv", "w", newline="")
        self._tel = csv.DictWriter(self._tel_f, fieldnames=["t_s", *D_FIELDS])
        self._tel.writeheader()
        self._ev_f = open(run_dir / "events.csv", "w", newline="")
        self._ev = csv.writer(self._ev_f)
        self._ev.writerow(["t_s", "dir", "text"])
        self.bad_lines = 0

    def _t(self, t_perf):
        return round(t_perf - self.t0, 4)

    def event(self, t_perf, direction, text):
        with self._event_lock:
            self._ev.writerow([self._t(t_perf), direction, text])
            self._ev_f.flush()

    def send(self, line):
        with self._send_lock:
            t = self.link.send(line)
        self.event(t, "tx", line)

    def poll(self):
        """Drain everything received so far. Returns the number of D rows added."""
        added = 0
        while True:
            try:
                t, text = self.link.lines.get_nowait()
            except queue.Empty:
                break
            if text.startswith("D "):
                d = parse_d(text)
                if d is None:
                    self.bad_lines += 1
                    continue
                row = {"t_s": self._t(t), **d}
                self._tel.writerow(row)
                self.rows.append(row)
                self.recent.append(row)
                added += 1
            else:
                self.last_rx = text
                self.event(t, "rx", text)
        if added:
            self._tel_f.flush()
            while self.recent and self.recent[-1]["t_s"] - self.recent[0]["t_s"] > self.window_s:
                self.recent.popleft()
        return added

    def summary(self):
        t = [r["t_ms"] for r in self.rows]
        out = {"loop": loop_stats(t, self.period_ms),
               "sensor": sensor_stats([r["dist_mm"] for r in self.rows],
                                      [r["flags"] for r in self.rows])}
        if self.bad_lines:
            out["bad_lines"] = self.bad_lines
        return out

    def close(self):
        self._tel_f.close()
        self._ev_f.close()


def _arrays(rows):
    a = {k: np.array([r[k] for r in rows], float) for k in ("t_s", "dist_mm", "x_mm", "v_mm_s", "u_deg")}
    a["flags"] = np.array([r["flags"] for r in rows], int)
    return a


def _draw(axes, rows, beam):
    """Draw x / v / u for `rows` on three axes (used live and for plot.png)."""
    for ax in axes:
        ax.cla()
        ax.grid(True, alpha=0.3)
    if not rows:
        return
    a = _arrays(rows)
    t = a["t_s"]
    ok = (a["flags"] & F_INVALID) == 0
    ax_x, ax_v, ax_u = axes
    ax_x.plot(t[ok], a["dist_mm"][ok] - beam["d_center_mm"], ".", ms=2, color="0.6", label="raw")
    ax_x.plot(t, a["x_mm"], lw=1.2, label="x")
    ax_x.axhline(beam["target_mm"], color="k", ls="--", lw=0.8)
    for lim in beam["travel_mm"]:
        ax_x.axhline(lim, color="r", lw=0.8, alpha=0.5)
    ax_x.set_ylabel("x [mm]")
    ax_x.legend(loc="upper left", fontsize=7)
    ax_v.plot(t, a["v_mm_s"], lw=1)
    ax_v.set_ylabel("v [mm/s]")
    tilt = beam["pid"]["tilt_max_deg"]
    ax_u.plot(t, a["u_deg"], lw=1)
    for lim in (-tilt, tilt):
        ax_u.axhline(lim, color="r", lw=0.8, alpha=0.5)
    ax_u.set_ylabel("u [deg]")
    ax_u.set_xlabel("t [s]")


def _status(rec):
    rows = list(rec.recent)
    if not rows:
        return "waiting for telemetry"
    f = np.array([r["flags"] for r in rows])
    lp = loop_stats([r["t_ms"] for r in rows], rec.period_ms)
    state = "ENABLED" if f[-1] & F_ENABLED else "stopped"
    return (f"{state}   {lp.get('rate_hz', 0):.1f} Hz   invalid {np.mean(f & F_INVALID > 0):.0%}"
            f"   last: {rec.last_rx}")


def save_plot(path, rows, beam, title):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(9, 6))
    _draw(axes, rows, beam)
    fig.suptitle(title, fontsize=9)
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)


def run_live(rec, beam, stop, deadline):
    import matplotlib

    matplotlib.use("TkAgg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(9, 6))
    fig.canvas.mpl_connect("close_event", lambda _e: stop.set())

    def update(_frame):
        rec.poll()
        if stop.is_set() or (deadline and time.perf_counter() > deadline):
            stop.set()
            plt.close(fig)
            return
        _draw(axes, list(rec.recent), beam)
        fig.suptitle(_status(rec), fontsize=9)

    anim = FuncAnimation(fig, update, interval=100, cache_frame_data=False)  # noqa: F841 (keep ref)
    plt.show()


def run_headless(rec, stop, deadline):
    last = 0.0
    while not stop.is_set() and not (deadline and time.perf_counter() > deadline):
        rec.poll()
        if time.perf_counter() - last > 2.0:
            last = time.perf_counter()
            print("  " + _status(rec))
        time.sleep(0.05)
    rec.poll()


def _stdin_loop(rec, stop):
    for line in sys.stdin:
        line = line.strip()
        if not line:
            continue
        if line.lower() in ("q", "quit", "exit"):
            stop.set()
            return
        try:
            rec.send(line)
        except OSError:
            stop.set()
            return


def main():
    ap = argparse.ArgumentParser(description="1D beam: push config, record telemetry, live plot.")
    ap.add_argument("--port", help="serial port (default: serial_port in config), 'fake' = no hardware")
    ap.add_argument("--seconds", type=float, default=0, help="stop after this long (0 = until closed / q)")
    ap.add_argument("--no-plot", action="store_true", help="no live window, status lines only")
    ap.add_argument("--no-push", action="store_true", help="don't send the beam config on connect")
    ap.add_argument("--note", default="", help="free text saved in meta.json")
    ap.add_argument("--config", default=CONFIG_PATH, help="path to config.json")
    args = ap.parse_args()

    cfg = load_config(args.config)
    beam = cfg["beam"]
    port = args.port or cfg["serial_port"]
    try:
        fake = FakeESP(sensor=demo_sensor(beam["d_center_mm"])) if port == "fake" else None
        link = Link(port, cfg["baud"], fake=fake)
    except (OSError, ConnectionError) as e:  # serial.SerialException is an OSError
        raise SystemExit(f"Setup failed: {e}")
    print(f"Connected to {port} (firmware {link.version or 'unknown'})")

    pushed = []
    if not args.no_push:
        try:
            pushed = push_config(link, beam)
        except (RuntimeError, OSError) as e:
            link.close()
            raise SystemExit(f"Config push failed: {e}")
        print("Config pushed: " + "  ".join(r for _, r in pushed))

    meta = {"port": port, "firmware": link.version, "note": args.note, "pushed": not args.no_push}
    run_dir = runlog.new_run("beam", cfg, meta)
    rec = Recorder(link, run_dir, beam["filter"]["period_ms"])
    for cmd, reply in pushed:
        rec.event(rec.t0, "tx", cmd)
        rec.event(rec.t0, "rx", reply)
    print(f"Recording to {run_dir}")
    print("Type a command for the ESP (E = enable, S = stop, T <mm>, ...), q to quit.")

    stop = threading.Event()
    threading.Thread(target=_stdin_loop, args=(rec, stop), daemon=True).start()
    deadline = time.perf_counter() + args.seconds if args.seconds > 0 else None
    aborted = None
    try:
        if args.no_plot:
            run_headless(rec, stop, deadline)
        else:
            run_live(rec, beam, stop, deadline)
    except KeyboardInterrupt:
        aborted = "user"
    except OSError as e:  # ESP unplugged mid-run
        aborted = str(e)
    finally:
        # Ctrl+C can arrive twice (terminal + `uv run`); finish the shutdown regardless.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        try:
            rec.send("S")  # always leave the beam level and the controller off
            time.sleep(0.1)
        except OSError:
            pass
        rec.poll()
        link.close()
        rec.close()

    summary = rec.summary()
    if aborted:
        summary["aborted"] = aborted
    (run_dir / "summary.json").write_text(json.dumps(summary, indent=2))
    if rec.rows:
        save_plot(run_dir / "plot.png", rec.rows, beam, f"bb-beam {run_dir.name}  {args.note}")

    lp, sn = summary["loop"], summary["sensor"]
    print(f"\n  samples {lp['n']}   rate {lp.get('rate_hz', 0):.1f} Hz   late {lp.get('late_frac', 0):.1%}"
          f"   missing {lp.get('missing', 0)}")
    if sn.get("n"):
        print(f"  invalid {sn['invalid_frac']:.1%}   outlier {sn['outlier_frac']:.1%}"
              + (f"   dist {sn['dist_mean_mm']:.1f} ± {sn['dist_std_mm']:.2f} mm" if sn["valid_n"] else ""))
    print(f"Saved to {run_dir}")


if __name__ == "__main__":
    main()
