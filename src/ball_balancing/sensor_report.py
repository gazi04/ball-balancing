"""
bb-sensor-report: evaluate the sensor-only test (docs/sensor-test.md) from its bb-beam runs.

Finds the runs by their --note (latest run of each kind wins):
  "empty beam"                     -> rail-echo check
  "still P3 130mm" / "still 130mm"  -> ball held still; position = ball centre from the
                                      sensor front in mm (P1..P6 alone = the doc's marks)
  "slow roll"                      -> coverage / gaps / jumps along the travel
  "remove/replace"                 -> ball lifted off and put back (informational)
Notes containing "smoke" and anything else are ignored.

Everything is computed from the RAW distance (dist_mm, -1 = no echo), not from the
firmware's range gate, so the test judges the sensor and not the current config.

Writes logs/<timestamp>_sensor-report/ (report.md, summary.json, plot.png) and prints the
report. --save writes the suggested values into config.json (only these keys:
beam.d_center_mm, beam.filter.min_mm/max_mm, beam.sim.noise_mm/outlier_rate/dropout_rate),
and only if the overall result is not "fail".

Usage (from the repo root):
  uv run bb-sensor-report                       # all beam runs in logs/
  uv run bb-sensor-report --since 20261220-1500 # only runs started at/after this
  uv run bb-sensor-report --save
"""

import argparse
import csv
import json
import re
from pathlib import Path

import numpy as np

from . import runlog
from .analysis.metrics import loop_stats
from .config import CONFIG_PATH, load_config, update_config_keys

# Marks of docs/sensor-test.md §3: ball centre from the sensor front, mm.
# V-channel, 28 cm clear from the sensor front to the far barrier; P6 = 28 mm ball touching it.
MARKS_MM = {"P1": 60.0, "P2": 90.0, "P3": 130.0, "P4": 170.0, "P5": 215.0, "P6": 266.0}
PIVOT_MM = 130.0           # P3; d_center = reading there
HCSR04_MIN_MM = 20.0       # sensor's own minimum range
OUTLIER_MM = 20.0          # still run: reading this far from the median = outlier
GATE_MARGIN_MM = 10.0      # suggested range gate = extreme still readings -/+ this

# Pass / usable limits (docs/sensor-test.md §5). Beyond "usable" = fail.
LIMITS = {
    "noise_std_mm": (3.0, 8.0),
    "bad_frac": (0.05, 0.20),        # dropout + outlier, per still run
    "offset_spread_mm": (10.0, 20.0),
    "empty_short_frac": (0.01, 0.05),
    "roll_gap_ms": (100.0, 300.0),
    "roll_jumps": (2, 10),
    "late_frac": (0.05, 0.05),
}
RANK = {"pass": 0, "usable": 1, "fail": 2, "missing": 3}
REQUIRED = ("loop_rate", "empty_beam", "noise", "linearity", "roll")


def grade(value, key):
    good, ok = LIMITS[key]
    return "pass" if value <= good else "usable" if value <= ok else "fail"


def worst(*statuses):
    return max(statuses, key=RANK.__getitem__) if statuses else "missing"


# ---------------------------------------------------------------- loading
def classify(note):
    """(kind, position_mm or None) from a bb-beam --note; None = not part of the test."""
    n = (note or "").lower()
    if not n or "smoke" in n:
        return None
    if "still" in n:
        m = re.search(r"(\d+(?:\.\d+)?)\s*mm", n)
        if m:
            return ("still", float(m.group(1)))
        p = re.search(r"\bp([1-6])\b", n)
        return ("still", MARKS_MM[f"P{p.group(1)}"]) if p else None
    if "empty" in n:
        return ("empty", None)
    if "roll" in n:
        return ("roll", None)
    if "remove" in n or "replace" in n:
        return ("remove", None)
    return None


def load_run(run_dir):
    run_dir = Path(run_dir)
    meta = json.loads((run_dir / "meta.json").read_text())
    with open(run_dir / "telemetry.csv", newline="") as f:
        rows = list(csv.DictReader(f))
    period_ms = 30.0
    cfg_path = run_dir / "config.json"
    if cfg_path.exists():
        period_ms = float(json.loads(cfg_path.read_text()).get("beam", {}).get("filter", {})
                          .get("period_ms", period_ms))
    return {
        "dir": run_dir,
        "name": run_dir.name,
        "note": meta.get("note", ""),
        "t_ms": np.array([float(r["t_ms"]) for r in rows]),
        "dist": np.array([float(r["dist_mm"]) for r in rows]),
        "flags": np.array([int(r["flags"]) for r in rows]),
        "period_ms": period_ms,
    }


def find_runs(logs_dir=runlog.LOGS_DIR, since=None):
    """Latest run per (kind, position), as {key: run}; key = ("still", 130.0), ("empty", None)..."""
    found = {}
    for d in sorted(Path(logs_dir).glob("*_beam")):  # names sort by start time
        if since and d.name < since:
            continue
        if not (d / "meta.json").exists() or not (d / "telemetry.csv").exists():
            continue
        key = classify(json.loads((d / "meta.json").read_text()).get("note", ""))
        if key:
            found[key] = d  # later runs overwrite earlier ones
    return {k: load_run(d) for k, d in found.items()}


# ---------------------------------------------------------------- per-run analysis
def still_stats(dist):
    """Raw-reading stats of a still run: dropout = no echo, outlier = > OUTLIER_MM off the median."""
    d = np.asarray(dist, float)
    n = d.size
    echo = d[d > 0]
    out = {"n": int(n), "dropout_frac": float(1 - echo.size / n) if n else 1.0}
    if echo.size == 0:
        return out | {"outlier_frac": 0.0, "bad_frac": out["dropout_frac"]}
    med = float(np.median(echo))
    inl = echo[np.abs(echo - med) <= OUTLIER_MM]
    out |= {
        "median_mm": med,
        "mean_mm": float(inl.mean()),
        "std_mm": float(inl.std(ddof=1)) if inl.size > 1 else 0.0,
        "outlier_frac": float((echo.size - inl.size) / n),
    }
    out["bad_frac"] = out["dropout_frac"] + out["outlier_frac"]
    return out


def longest_run_ms(mask, t_ms, period_ms):
    """Longest stretch of consecutive True samples, in ms (count x period)."""
    best = cur = 0
    for m in mask:
        cur = cur + 1 if m else 0
        best = max(best, cur)
    return best * period_ms


def roll_stats(dist, t_ms, period_ms, band, jump_mm):
    """Coverage, longest gap and jumps of a roll run. band = (lo, hi) readings that are the ball."""
    d = np.asarray(dist, float)
    lo, hi = band
    on = (d > 0) & (d >= lo) & (d <= hi)
    vals = d[on]
    out = {
        "n": int(d.size),
        "lost_frac": float(1 - on.mean()) if d.size else 1.0,
        "longest_gap_ms": longest_run_ms(~on, t_ms, period_ms),
        "jumps": int(np.sum(np.abs(np.diff(vals)) > jump_mm)) if vals.size > 1 else 0,
    }
    if vals.size:
        out |= {"min_mm": float(np.percentile(vals, 2)), "max_mm": float(np.percentile(vals, 98))}
    return out


def transitions(dist, band):
    """Ball-present <-> absent switches (remove/replace run), ignoring 1-sample blips."""
    d = np.asarray(dist, float)
    on = (d > 0) & (d >= band[0]) & (d <= band[1])
    if on.size < 3:
        return 0
    clean = on.copy()
    clean[1:-1] = np.where(on[:-2] == on[2:], on[:-2], on[1:-1])  # drop single-sample blips
    return int(np.sum(clean[1:] != clean[:-1]))


# ---------------------------------------------------------------- report
def analyse(runs, cfg):
    """All checks + suggestions from the runs of find_runs(); returns a JSON-able dict."""
    filt = cfg["beam"]["filter"]
    checks, notes = {}, []

    # loop rate, every run
    loops = {r["name"]: loop_stats(r["t_ms"], r["period_ms"]) for r in runs.values()}
    if loops:
        st = []
        for name, lp in loops.items():
            period = next(r["period_ms"] for r in runs.values() if r["name"] == name)
            ok = lp.get("n", 0) > 1 and abs(lp["period_median_ms"] - period) <= 2
            st.append("pass" if ok and lp["late_frac"] <= LIMITS["late_frac"][0] else "fail")
        checks["loop_rate"] = {"status": worst(*st),
                               "worst_late_frac": max(lp.get("late_frac", 1.0) for lp in loops.values()),
                               "rates_hz": [round(lp.get("rate_hz", 0), 2) for lp in loops.values()]}

    # still runs
    stills = {k[1]: still_stats(r["dist"]) | {"run": r["name"]}
              for k, r in sorted(runs.items(), key=lambda kv: kv[0][1] or 0) if k[0] == "still"}
    pos = sorted(stills)
    measured = [p for p in pos if "mean_mm" in stills[p]]
    if measured:
        stds = [stills[p]["std_mm"] for p in measured]
        checks["noise"] = {"status": grade(max(stds), "noise_std_mm"),
                           "worst_std_mm": max(stds), "typical_std_mm": float(np.median(stds))}
        bads = [stills[p]["bad_frac"] for p in pos]
        checks["dropouts_outliers"] = {"status": grade(max(bads), "bad_frac"), "worst_frac": max(bads)}
        near = stills[measured[0]]
        checks["near_end"] = {
            "position_mm": measured[0], "reading_mm": near["mean_mm"], "gate_min_mm": filt["min_mm"],
            "status": "pass" if near["mean_mm"] >= filt["min_mm"]
            else "usable" if near["mean_mm"] >= HCSR04_MIN_MM else "fail"}
        if near["mean_mm"] < filt["min_mm"]:
            notes.append(f"Ball at {measured[0]:.0f} mm reads {near['mean_mm']:.1f} mm, below the "
                         f"range gate min_mm {filt['min_mm']:.0f}: lower min_mm (suggestion below).")
    if len(measured) >= 3:
        p = np.array(measured)
        m = np.array([stills[q]["mean_mm"] for q in measured])
        offsets = p - m
        slope, icpt = np.polyfit(p, m, 1)
        spread = float(offsets.max() - offsets.min())
        checks["linearity"] = {"status": grade(spread, "offset_spread_mm"), "offset_spread_mm": spread,
                               "offset_mean_mm": float(offsets.mean()), "slope": float(slope),
                               "intercept_mm": float(icpt),
                               "fit_resid_max_mm": float(np.abs(m - (slope * p + icpt)).max())}
        if abs(slope - 1) > 0.05:
            notes.append(f"Slope {slope:.3f} (expected ~1.00): check the marks, or the sensor sees "
                         "something other than the ball at some of them.")
    elif pos:
        notes.append("Linearity needs >= 3 still positions.")

    # band of readings that are "the ball"
    if measured:
        lo = stills[measured[0]]["mean_mm"] - 20
        hi = stills[measured[-1]]["mean_mm"] + 14  # barrier reads one ball diameter (~28 mm) further
        far = stills[measured[-1]]["mean_mm"] - 20
    else:
        lo, hi, far = HCSR04_MIN_MM, filt["max_mm"], 250.0
    band = (max(lo, 0.0), hi)

    # empty beam
    if ("empty", None) in runs:
        d = runs[("empty", None)]["dist"]
        short = (d > 0) & (d < far)
        e = d[d > 0]
        checks["empty_beam"] = {
            "status": grade(float(short.mean()), "empty_short_frac"),
            "short_frac": float(short.mean()), "short_below_mm": far,
            "no_echo_frac": float(np.mean(d <= 0)),
            "median_echo_mm": float(np.median(e)) if e.size else None,
            "shortest_mm": float(d[short].min()) if short.any() else None}
        if short.any():
            notes.append(f"Empty beam: {short.mean():.1%} of readings shorter than {far:.0f} mm "
                         f"(shortest {d[short].min():.0f} mm) -> rail/stopper echo; see sensor-test §5.")

    # roll
    if ("roll", None) in runs:
        r = runs[("roll", None)]
        rs = roll_stats(r["dist"], r["t_ms"], r["period_ms"], band, filt["jump_mm"])
        st = worst(grade(rs["longest_gap_ms"], "roll_gap_ms"), grade(rs["jumps"], "roll_jumps"))
        if measured and "min_mm" in rs:  # did the roll reach both ends?
            short_of = max(rs["min_mm"] - stills[measured[0]]["mean_mm"],
                           stills[measured[-1]]["mean_mm"] - rs["max_mm"])
            rs["coverage_short_mm"] = float(short_of)
            if short_of > 15:
                st = worst(st, "usable" if short_of <= 40 else "fail")
                notes.append(f"Roll did not reach the ends seen in the still runs "
                             f"({rs['min_mm']:.0f}-{rs['max_mm']:.0f} mm): roll the full travel, "
                             "or the sensor loses the ball there.")
        checks["roll"] = rs | {"status": st, "band_mm": list(band)}

    # remove / replace (informational)
    if ("remove", None) in runs:
        n = transitions(runs[("remove", None)]["dist"], band)
        checks["remove_replace"] = {"status": "pass" if n >= 2 else "usable", "transitions": n}

    overall = worst(*(checks[k]["status"] if k in checks else "missing" for k in REQUIRED))
    missing = [k for k in REQUIRED if k not in checks]
    if missing:
        notes.append("Missing runs for: " + ", ".join(missing) + " (see sensor-test §4 notes).")

    # suggestions (sensor-test §7)
    sug = {}
    if measured:
        piv = min(measured, key=lambda q: abs(q - PIVOT_MM))
        if abs(piv - PIVOT_MM) <= 15:
            sug["beam.d_center_mm"] = round(stills[piv]["mean_mm"], 1)
        gmin = max(HCSR04_MIN_MM, stills[measured[0]]["mean_mm"] - GATE_MARGIN_MM)
        gmax = stills[measured[-1]]["mean_mm"] + GATE_MARGIN_MM
        e = checks.get("empty_beam", {})
        if e.get("shortest_mm") is not None and e["shortest_mm"] < gmax:
            notes.append(f"Empty-beam echo at {e['shortest_mm']:.0f} mm is inside the suggested gate "
                         f"(max {gmax:.0f} mm): fix the echo first.")
        sug["beam.filter.min_mm"] = float(np.floor(gmin))
        sug["beam.filter.max_mm"] = float(np.ceil(gmax))
        sug["beam.sim.noise_mm"] = round(checks["noise"]["typical_std_mm"], 2)
        sug["beam.sim.outlier_rate"] = round(float(np.mean([stills[q]["outlier_frac"] for q in pos])), 4)
        sug["beam.sim.dropout_rate"] = round(float(np.mean([stills[q]["dropout_frac"] for q in pos])), 4)

    return {"overall": overall, "checks": checks, "stills": {str(p): stills[p] for p in pos},
            "suggested": sug, "notes": notes, "loops": loops,
            "runs": {f"{k[0]} {k[1] or ''}".strip(): r["name"] for k, r in runs.items()}}


def render(rep):
    """Markdown report (also printed)."""
    L = [f"# Sensor test report — overall: **{rep['overall'].upper()}**", ""]
    L += ["## Checks", "", "| Check | Status | Details |", "|---|---|---|"]
    for k, c in rep["checks"].items():
        det = ", ".join(f"{a}={_fmt(b)}" for a, b in c.items() if a != "status")
        L.append(f"| {k} | {c['status']} | {det} |")
    for k in REQUIRED:
        if k not in rep["checks"]:
            L.append(f"| {k} | missing | no run |")
    if rep["stills"]:
        L += ["", "## Still runs (results sheet)", "",
              "| Position (mm) | Mean (mm) | Std (mm) | No echo % | Outlier % | Offset = pos − mean (mm) |",
              "|---|---|---|---|---|---|"]
        for p, s in rep["stills"].items():
            mean = s.get("mean_mm")
            off = f"{float(p) - mean:.1f}" if mean is not None else "—"
            L.append(f"| {float(p):.0f} | {_fmt(mean)} | {_fmt(s.get('std_mm'))} | "
                     f"{100 * s['dropout_frac']:.1f} | {100 * s['outlier_frac']:.1f} | {off} |")
    if rep["suggested"]:
        L += ["", "## Suggested config (`--save` writes these)", ""]
        L += [f"- `{k}` = {v}" for k, v in rep["suggested"].items()]
    if rep["notes"]:
        L += ["", "## Notes", ""] + [f"- {n}" for n in rep["notes"]]
    L += ["", "## Runs used", ""] + [f"- {k}: `{v}`" for k, v in rep["runs"].items()]
    return "\n".join(L) + "\n"


def _fmt(v):
    if v is None:
        return "—"
    if isinstance(v, float):
        return f"{v:.3f}" if abs(v) < 1 else f"{v:.1f}"
    if isinstance(v, list):
        return "[" + ", ".join(_fmt(x) for x in v) + "]"
    return str(v)


def save_plot(path, rep, runs):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, (a1, a2) = plt.subplots(1, 2, figsize=(11, 4.2))
    st = {float(p): s for p, s in rep["stills"].items() if "mean_mm" in s}
    if st:
        p = np.array(sorted(st))
        m = np.array([st[q]["mean_mm"] for q in p])
        e = np.array([st[q]["std_mm"] for q in p])
        a1.errorbar(p, m, yerr=e, fmt="o", capsize=3, label="mean ± std")
        lin = rep["checks"].get("linearity")
        if lin:
            a1.plot(p, lin["slope"] * p + lin["intercept_mm"], "--", lw=1,
                    label=f"fit: slope {lin['slope']:.3f}")
    a1.set_xlabel("ball centre from sensor front (mm)")
    a1.set_ylabel("reading (mm)")
    a1.set_title("Still runs")
    a1.grid(alpha=0.3)
    a1.legend(fontsize=8)
    for key, label in ((("roll", None), "roll"), (("empty", None), "empty")):
        if key in runs:
            r = runs[key]
            t = (r["t_ms"] - r["t_ms"][0]) / 1000
            d = np.where(r["dist"] > 0, r["dist"], np.nan)
            a2.plot(t, d, ".", ms=2, label=label)
    a2.set_xlabel("t (s)")
    a2.set_ylabel("raw reading (mm)")
    a2.set_title("Roll / empty beam (no echo = gap)")
    a2.grid(alpha=0.3)
    a2.legend(fontsize=8)
    fig.suptitle(f"Sensor test — overall {rep['overall']}", fontsize=10)
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)


def main(argv=None):
    ap = argparse.ArgumentParser(description="Evaluate the sensor-only test (docs/sensor-test.md).")
    ap.add_argument("--since", help="only runs whose folder name is >= this, e.g. 20261220-1500")
    ap.add_argument("--logs", default=str(runlog.LOGS_DIR), help="logs folder")
    ap.add_argument("--config", default=str(CONFIG_PATH), help="path to config.json")
    ap.add_argument("--save", action="store_true", help="write the suggested values to config.json")
    args = ap.parse_args(argv)

    cfg = load_config(args.config)
    runs = find_runs(args.logs, args.since)
    if not runs:
        print("No sensor-test runs found (notes: 'empty beam', 'still P3 130mm', 'slow roll', "
              "'remove/replace'; see docs/sensor-test.md §4).")
        return 1
    rep = analyse(runs, cfg)
    text = render(rep)
    out = runlog.new_run("sensor-report", cfg, {"runs": rep["runs"]}, root=args.logs)
    (out / "report.md").write_text(text)
    (out / "summary.json").write_text(json.dumps(rep, indent=2))
    save_plot(out / "plot.png", rep, runs)
    print(text)
    print(f"Saved to {out}")
    if args.save:
        if rep["overall"] in ("fail", "missing"):
            print(f"Not saving: overall result is {rep['overall']}.")
            return 1
        update_config_keys(rep["suggested"], args.config)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
