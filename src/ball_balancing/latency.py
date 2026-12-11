"""
Serial round-trip time to the ESP: ping ("?" -> "PONG") n times.

The camera-based loop-delay tests (fps / LED / servo) were removed with the camera
pipeline when the project became 1D with an ultrasonic sensor on the ESP. Their
results stay in config.json under "latency_ms" (led, servo) and in logs/, for the
report's camera-vs-ultrasonic comparison.

Results go to logs/<timestamp>_latency-serial/ (trials.csv, summary.json, hist.png).
--save also writes the median into config.json under "latency_ms.serial_rtt".

Usage (from the repo root):
  uv run bb-latency            # 1000 pings
  uv run bb-latency --n 200 --save
"""

import argparse
import json
import signal

import numpy as np

from . import runlog
from .config import CONFIG_PATH, load_config, save_config
from .link import Link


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


def run_serial(link, n, rows):
    """Appends to `rows`, so pings measured before an abort are still saved."""
    for i in range(n):
        link.drain()
        t_send = link.send("?")
        got = link.expect("PONG", 0.5)
        rows.append({"ping": i + 1, "rtt_ms": round((got[0] - t_send) * 1000, 3) if got else None})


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
    ap = argparse.ArgumentParser(description="Measure the serial round-trip time to the ESP.")
    ap.add_argument("--n", type=int, default=1000, help="number of pings")
    ap.add_argument("--port", help="serial port (default: serial_port in config), 'fake' = no hardware")
    ap.add_argument("--note", default="", help="free text saved in meta.json")
    ap.add_argument("--save", action="store_true", help="write the median into config.json")
    ap.add_argument("--config", default=CONFIG_PATH, help="path to config.json")
    args = ap.parse_args()

    cfg = load_config(args.config)
    port = args.port or cfg["serial_port"]
    try:
        link = Link(port, cfg["baud"])
    except (OSError, ConnectionError) as e:  # serial.SerialException is an OSError
        raise SystemExit(f"Setup failed: {e}")
    print(f"Connected to {port} (firmware {link.version or 'unknown'})")

    rows, aborted = [], None
    try:
        run_serial(link, args.n, rows)
    except KeyboardInterrupt:
        aborted = "user"
    except OSError as e:  # ESP unplugged mid-run
        aborted = str(e)
    finally:
        link.close()

    # Ctrl+C can arrive twice (terminal + `uv run` forwarding it); a second one must not
    # kill the process halfway through writing the results.
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    if aborted:
        print(f"Run ended early ({aborted}) after {len(rows)} pings; saving those.")
    if not rows:
        raise SystemExit("Nothing measured, nothing saved.")

    values = [r["rtt_ms"] for r in rows if r["rtt_ms"] is not None]
    summary = {"mode": "serial", **stats(values), "missed": len(rows) - len(values)}
    if aborted:
        summary["aborted"] = aborted

    meta = {"mode": "serial", "note": args.note, "firmware": link.version,
            "requested": args.n, "aborted": aborted}
    run_dir = runlog.new_run("latency-serial", cfg, meta)
    runlog.write_csv(run_dir / "trials.csv", rows)
    (run_dir / "summary.json").write_text(json.dumps(summary, indent=2))
    if values:
        save_hist(run_dir / "hist.png", values, "bb-latency serial")

    print()
    for k, v in summary.items():
        print(f"  {k:<20} {v:.2f}" if isinstance(v, float) else f"  {k:<20} {v}")
    print(f"Saved to {run_dir}")

    if args.save and aborted:
        print("Not writing to config.json: the run ended early (re-run to --save).")
    elif args.save and values:
        cfg.setdefault("latency_ms", {})["serial_rtt"] = round(summary["median_ms"], 1)
        save_config(cfg, args.config)


if __name__ == "__main__":
    main()
