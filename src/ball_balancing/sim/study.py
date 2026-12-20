"""
Phase 2 study: find robust PID gains for the measured loop delay.

  1. gain map     settling time for a 80 mm -> 0 step over a Kp x Kd grid
  2. robustness   keep gains that still settle with +30 ms delay and with the linkage
                  ratio off by -30 % / +30 % (calibration error); pick the fastest
                  worst case
  3. Ki           plate not perfectly level (0.5 deg): smallest Ki that removes the offset
  4. delay margin settling time vs delay for the chosen gains, and the best any gains
                  can do at each delay
  5. noise        tilt jitter at rest vs camera noise
  6. push         recovery from a 200 mm/s finger push

Figures -> docs/figures/sim_*.png, numbers -> logs/<timestamp>_sim/summary.json.
--save writes the chosen gains into config.json ("pid").

--beam runs the same study for the 1D ultrasonic beam (Phase 3): the firmware twin
controllers.BeamLoop (BeamFilter -> PID) in sim.model.simulate_beam, parameters from
config "beam" / "beam.sim" (estimates until Phase 4), plus
  7. noise x outlier sensitivity, median 1 vs the configured median
  8. delay margin compared with the camera loop
Figures -> docs/figures/beam_*.png, numbers -> logs/<timestamp>_sim-beam/summary.json,
--save writes the gains into config.json ("beam.pid").

Usage (from anywhere in the repo):
  uv run bb-sim
  uv run bb-sim --save
  uv run bb-sim --beam [--save]
"""

import argparse
import json
from dataclasses import asdict, replace

import numpy as np

from .. import runlog
from ..analysis.metrics import step_metrics
from ..config import CONFIG_PATH, REPO_ROOT, load_config, save_config
from ..controllers import PID, BeamLoop
from ..filters import BeamFilter
from .model import SimParams, simulate, simulate_beam

FIG_DIR = REPO_ROOT / "docs" / "figures"
STEP_MM = 80.0
MAX_OVERSHOOT_MM = 15.0
DELAY_MARGIN_S = 0.030  # plan Phase 2 gate: stable with measured delay + 30 ms
GAIN_ERRORS = (0.7, 1.3)  # linkage ratio calibration error
LEVEL_OFFSET_DEG = 0.5
PUSH_MM_S = 200.0


def pid_from(cfg_pid, kp, ki, kd):
    return PID(kp, ki, kd, cfg_pid["tilt_max_deg"], cfg_pid["d_cutoff_hz"], cfg_pid["i_max_deg"],
               cfg_pid["i_zone_mm"])


# A runner simulates gains (scalars or arrays) on params p: run(kp, ki, kd, p, x0, duration, **kw).
def camera_runner(cfg_pid):
    def run(kp, ki, kd, p, x0=STEP_MM, duration=8.0, **kw):
        return simulate(pid_from(cfg_pid, kp, ki, kd), p, x0, duration=duration, **kw)
    return run


def beam_runner(beam, median_n=None):
    """Firmware twin with the config's filter and PID settings; median_n overrides the filter."""
    f, cfg_pid = beam["filter"], beam["pid"]

    def run(kp, ki, kd, p, x0=STEP_MM, duration=8.0, **kw):
        filt = BeamFilter(median_n or f["median_n"], f["jump_mm"], f["min_mm"], f["max_mm"])
        loop = BeamLoop(pid_from(cfg_pid, kp, ki, kd), filt, p.d_center_mm, 0.0)
        return simulate_beam(loop, p, x0, duration=duration, **kw)
    return run


def settle_of(run, p, kp, ki, kd, x0=STEP_MM, duration=8.0, **sim_kw):
    r = run(kp, ki, kd, p, x0, duration, **sim_kw)
    return r, step_metrics(r["t"], r["x"])


def gain_map(run, p, n=30):
    kps = np.geomspace(0.005, 0.15, n)
    kds = np.geomspace(0.005, 0.15, n)
    KP, KD = np.meshgrid(kps, kds)
    _, m = settle_of(run, p, KP.ravel(), 0.0, KD.ravel())
    ok = m["overshoot_mm"] <= MAX_OVERSHOOT_MM
    settle = np.where(ok, m["settle_s"], np.inf)
    return kps, kds, KP.ravel(), KD.ravel(), settle


def robust_choice(run, p, KP, KD, settle):
    """Worst-case settling time over the nominal model and the perturbed ones."""
    cand = np.isfinite(settle)
    kp, kd = KP[cand], KD[cand]
    worst = settle[cand].copy()
    scenarios = [replace(p, delay_s=p.delay_s + DELAY_MARGIN_S)]
    scenarios += [replace(p, gain_error=g) for g in GAIN_ERRORS]
    for q in scenarios:
        _, m = settle_of(run, q, kp, 0.0, kd)
        s = np.where(m["overshoot_mm"] <= 2 * MAX_OVERSHOOT_MM, m["settle_s"], np.inf)
        worst = np.maximum(worst, s)
    if not np.isfinite(worst).any():
        return None
    i = int(np.argmin(worst))
    return {"kp": float(kp[i]), "kd": float(kd[i]), "worst_settle_s": float(worst[i]),
            "nominal_settle_s": float(settle[cand][i]), "n_robust": int(np.isfinite(worst).sum())}


def choose_ki(run, p, kp, kd):
    kis = np.array([0.0, 0.001, 0.002, 0.005, 0.01, 0.02, 0.04])
    q = replace(p, level_offset_deg=LEVEL_OFFSET_DEG)
    _, m = settle_of(run, q, kp, kis, kd, duration=15.0)
    _, m_nom = settle_of(run, p, kp, kis, kd)
    rows = [{"ki": float(k), "sse_offset_mm": float(m["sse_mm"][i]),
             "overshoot_mm": float(m_nom["overshoot_mm"][i]), "settle_s": float(m_nom["settle_s"][i])}
            for i, k in enumerate(kis)]
    base = rows[0]["settle_s"]
    good = [r for r in rows if r["sse_offset_mm"] < 2.0 and r["overshoot_mm"] <= MAX_OVERSHOOT_MM
            and r["settle_s"] <= 1.3 * base]
    return (good[0]["ki"] if good else 0.0), rows


def delay_study(run, p, kp, ki, kd):
    delays = np.arange(0.0, 0.301, 0.01)
    _, m = settle_of(run, replace(p, delay_s=delays), kp, ki, kd)
    chosen = m["settle_s"]
    stable = np.isfinite(chosen)
    max_delay = float(delays[np.argmin(stable)] - 0.01) if not stable.all() else float(delays[-1])
    # best achievable per delay (coarse grid, all delays in one batch)
    coarse = np.geomspace(0.003, 0.15, 16)
    KP, KD = (a.ravel() for a in np.meshgrid(coarse, coarse))
    D = np.repeat(delays[::2], KP.size)
    _, mb = settle_of(run, replace(p, delay_s=D), np.tile(KP, len(delays[::2])), 0.0,
                      np.tile(KD, len(delays[::2])))
    s = np.where(mb["overshoot_mm"] <= MAX_OVERSHOOT_MM, mb["settle_s"], np.inf)
    best = s.reshape(len(delays[::2]), KP.size).min(axis=1)
    return delays, chosen, max_delay, delays[::2], best


def noise_study(run, p, kp, ki, kd):
    sigmas = np.array([0.0, 0.5, 1.0, 2.0, 4.0])
    out = []
    for s in sigmas:
        r = run(kp, ki, kd, replace(p, noise_mm=s), 0.0, 6.0, seed=1)
        out.append({"noise_mm": float(s), "tilt_rms_deg": float(np.std(r["u"][30:])),
                    "ball_rms_mm": float(np.sqrt(np.mean(r["x"][30:] ** 2)))})
    return out


def push_study(run, p, kp, ki, kd):
    r = run(kp, ki, kd, p, 0.0, 6.0, push=(1.0, PUSH_MM_S))
    t, x = r["t"], r["x"][:, 0]
    after = t >= 1.0
    m = step_metrics(t[after] - 1.0, x[after])
    # step_metrics' "settle" on this window = time to get back inside the band
    return {"push_mm_s": PUSH_MM_S, "max_deviation_mm": float(np.abs(x[after]).max()),
            "recovery_s": float(m["settle_s"][0]), "fell": bool(r["fell"][0])}


CAMERA_LABELS = {"prefix": "sim", "axis": "plate", "origin": "centre", "ylim": (-130, 130),
                 "delay_label": "measured"}


def plots(run, p, kps, kds, settle, choice, start, delays, chosen, max_delay, d_best, best, ki,
          labels=CAMERA_LABELS, compare=None):
    """Figures 1-3. labels: file prefix and wording (camera defaults = the Phase 2 figures).
    compare: optional other loop's best-by-delay curve for figure 3 (beam vs camera)."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    FIG_DIR.mkdir(parents=True, exist_ok=True)
    files = []
    pre = labels["prefix"]

    # 1. gain map
    fig, ax = plt.subplots(figsize=(6.4, 5))
    grid = settle.reshape(len(kds), len(kps))
    im = ax.pcolormesh(kps, kds, np.where(np.isfinite(grid), grid, np.nan), shading="auto",
                       cmap="viridis_r", vmin=0, vmax=8)
    fig.colorbar(im, label="settling time [s] (blank = unstable / falls off / overshoot)")
    ax.set_xscale("log"); ax.set_yscale("log")
    ax.plot(start["kp"], start["kd"], "wo", mec="k", label="first estimate")
    ax.plot(choice["kp"], choice["kd"], "r*", ms=14, mec="k", label="robust choice")
    ax.set_xlabel("Kp [deg/mm]"); ax.set_ylabel("Kd [deg/(mm/s)]")
    ax.set_title(f"80 mm step, delay {p.delay_s * 1000:.0f} ms")
    ax.legend(loc="lower right")
    fig.tight_layout(); files.append(FIG_DIR / f"{pre}_gain_map.png"); fig.savefig(files[-1], dpi=130); plt.close(fig)

    # 2. step responses
    cases = [
        ("P only (no brake)", start["kp"], 0.0, 0.0, p),
        ("first estimate", start["kp"], 0.0, start["kd"], p),
        ("robust choice", choice["kp"], ki, choice["kd"], p),
        (f"robust choice, +{DELAY_MARGIN_S * 1000:.0f} ms delay", choice["kp"], ki, choice["kd"],
         replace(p, delay_s=p.delay_s + DELAY_MARGIN_S)),
    ]
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(7, 6), sharex=True)
    for label, kp, kii, kd, q in cases:
        r = run(kp, kii, kd, q, STEP_MM, 6.0)
        x = r["x"][:, 0]
        if r["fell"][0]:
            label += " - falls off"
        a1.plot(r["t"], x, label=label)
        a2.plot(r["t"], r["tilt"][:, 0])
    a1.axhspan(-10, 10, color="0.9", zorder=0)
    a1.set_ylim(*labels["ylim"]); a1.set_ylabel("ball position [mm]"); a1.legend(fontsize=8)
    a2.set_ylabel(f"{labels['axis']} tilt [deg]"); a2.set_xlabel("time [s]")
    a1.set_title(f"Ball released 80 mm from the {labels['origin']}")
    fig.tight_layout(); files.append(FIG_DIR / f"{pre}_step_response.png"); fig.savefig(files[-1], dpi=130); plt.close(fig)

    # 3. delay margin
    fig, ax = plt.subplots(figsize=(6.4, 4))
    ax.plot(delays * 1000, np.where(np.isfinite(chosen), chosen, np.nan), "o-", label="robust choice")
    ax.plot(d_best * 1000, np.where(np.isfinite(best), best, np.nan), "s--", label="best any gains can do")
    ax.axvline(p.delay_s * 1000, color="r", label=f"{labels['delay_label']} {p.delay_s * 1000:.0f} ms")
    ax.axvline(max_delay * 1000, color="k", linestyle=":", label=f"chosen gains fail > {max_delay * 1000:.0f} ms")
    if compare:
        ax.plot(compare["d"] * 1000, np.where(np.isfinite(compare["best"]), compare["best"], np.nan),
                "^:", color="0.5", label=compare["label"])
        ax.axvline(compare["delay_ms"], color="0.5", ls="-.", label=f"camera loop: measured {compare['delay_ms']:.0f} ms")
    ax.set_xlabel("loop delay [ms]"); ax.set_ylabel("settling time [s]")
    ax.set_title("How much delay can the controller take?")
    ax.legend(fontsize=8)
    fig.tight_layout(); files.append(FIG_DIR / f"{pre}_delay_margin.png"); fig.savefig(files[-1], dpi=130); plt.close(fig)
    return files


NOISE_MM = (0.0, 1.0, 2.0, 4.0, 8.0)
OUTLIER_RATES = (0.0, 0.02, 0.05, 0.10, 0.20)


NOISE_REPS = 8  # random realisations per case (outliers are rare events: one run is not enough)


def noise_outlier_study(beam, p, kp, ki, kd, medians):
    """Median settling time of the chosen gains over NOISE_REPS runs, for each noise sigma x
    outlier rate, per median length (inf = more than half of the runs never settle)."""
    S, R = (np.repeat(a.ravel(), NOISE_REPS) for a in np.meshgrid(NOISE_MM, OUTLIER_RATES))
    q = replace(p, noise_mm=S, outlier_rate=R)
    out = {}
    for med in medians:
        _, m = settle_of(beam_runner(beam, median_n=med), q, kp, ki, kd, x0=np.full(S.size, STEP_MM), seed=2)
        per_case = m["settle_s"].reshape(len(OUTLIER_RATES), len(NOISE_MM), NOISE_REPS)
        out[med] = np.median(per_case, axis=2)
    return out


def noise_plot(grids, assumed):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, len(grids), figsize=(5.6 * len(grids), 4.4), squeeze=False,
                             constrained_layout=True)
    for ax, (med, g) in zip(axes[0], grids.items()):
        im = ax.imshow(np.where(np.isfinite(g), g, np.nan), origin="lower", cmap="viridis_r", vmin=0, vmax=8,
                       aspect="auto")
        for (i, j), val in np.ndenumerate(g):
            ax.text(j, i, "fails" if not np.isfinite(val) else f"{val:.1f}", ha="center", va="center",
                    fontsize=7, color="w" if np.isfinite(val) and val < 4 else "k")
        ax.set_xticks(range(len(NOISE_MM)), [f"{s:g}" for s in NOISE_MM])
        ax.set_yticks(range(len(OUTLIER_RATES)), [f"{r:.0%}" for r in OUTLIER_RATES])
        ax.set_xlabel("sensor noise σ [mm]"); ax.set_ylabel("outlier rate")
        ax.set_title(f"median of {med}")
        ax.plot(NOISE_MM.index(min(NOISE_MM, key=lambda s: abs(s - assumed[0]))),
                OUTLIER_RATES.index(min(OUTLIER_RATES, key=lambda r: abs(r - assumed[1]))),
                "rs", ms=22, mfc="none", mew=1.5)
    fig.colorbar(im, ax=axes[0].tolist(), label=f"median settling time [s], 80 mm step, {NOISE_REPS} runs")
    fig.suptitle("Beam: sensitivity to ultrasonic noise and outliers (red = assumed)", fontsize=10)
    path = FIG_DIR / "beam_noise.png"
    fig.savefig(path, dpi=130); plt.close(fig)
    return path


def run_study(run, p, start):
    """Steps 1-6, shared by the camera and the beam study. Returns the results dict."""
    kps, kds, KP, KD, settle = gain_map(run, p)
    print(f"1. gain map: {np.isfinite(settle).sum()}/{settle.size} gain pairs balance the ball")
    choice = robust_choice(run, p, KP, KD, settle)
    if choice is None:
        raise SystemExit("No gains are robust at this delay: reduce the delay before going on.")
    print(f"2. robust choice: Kp={choice['kp']:.4f} Kd={choice['kd']:.4f} "
          f"(settles {choice['nominal_settle_s']:.2f} s, worst case {choice['worst_settle_s']:.2f} s)")
    ki, ki_rows = choose_ki(run, p, choice["kp"], choice["kd"])
    print(f"3. Ki = {ki} (offset without Ki: {ki_rows[0]['sse_offset_mm']:.1f} mm)")
    delays, chosen, max_delay, d_best, best = delay_study(run, p, choice["kp"], ki, choice["kd"])
    print(f"4. chosen gains stay stable up to {max_delay * 1000:.0f} ms delay")
    noise = noise_study(run, p, choice["kp"], ki, choice["kd"])
    push = push_study(run, p, choice["kp"], ki, choice["kd"])
    print(f"5. push {PUSH_MM_S:.0f} mm/s: max {push['max_deviation_mm']:.0f} mm, back in {push['recovery_s']:.2f} s")

    _, m_start = settle_of(run, p, start["kp"], 0.0, start["kd"])
    _, m_final = settle_of(run, p, choice["kp"], ki, choice["kd"])
    summary = {
        "model": asdict(p),
        "first_estimate": {**start, "settle_s": float(m_start["settle_s"][0]),
                           "overshoot_mm": float(m_start["overshoot_mm"][0])},
        "chosen": {**choice, "ki": ki, "settle_s": float(m_final["settle_s"][0]),
                   "overshoot_mm": float(m_final["overshoot_mm"][0])},
        "ki_study": ki_rows,
        "max_stable_delay_ms": max_delay * 1000,
        "delay_margin_ms": (max_delay - p.delay_s) * 1000,
        "best_by_delay": [{"delay_ms": float(d * 1000), "best_settle_s": float(b)} for d, b in zip(d_best, best)],
        "noise": noise,
        "push": push,
    }
    grids = (kps, kds, settle, choice, start, delays, chosen, max_delay, d_best, best, ki)
    return summary, grids


def main():
    ap = argparse.ArgumentParser(description="Phase 2/3 simulation study (see module docstring).")
    ap.add_argument("--beam", action="store_true", help="1D ultrasonic beam (Phase 3) instead of the camera loop")
    ap.add_argument("--save", action="store_true", help="write the chosen gains into config.json")
    ap.add_argument("--config", default=CONFIG_PATH)
    args = ap.parse_args()
    cfg = load_config(args.config)
    if args.beam:
        return beam_main(cfg, args)

    cfg_pid = cfg["pid"]
    p = SimParams.from_config(cfg)
    run = camera_runner(cfg_pid)
    start = {"kp": cfg_pid["kp"], "kd": cfg_pid["kd"]}
    print(f"Model: {p.ball} ball, delay {p.delay_s * 1000:.0f} ms, noise {p.noise_mm} mm, "
          f"{p.frame_rate:.0f} Hz, linkage {p.linkage_ratio}")
    summary, grids = run_study(run, p, start)
    kps, kds, settle, choice, start, delays, chosen, max_delay, d_best, best, ki = grids
    files = plots(run, p, kps, kds, settle, choice, start, delays, chosen, max_delay, d_best, best, ki)
    summary["figures"] = [str(f.relative_to(REPO_ROOT)) for f in files]
    run_dir = runlog.new_run("sim", cfg, {"mode": "sim"})
    (run_dir / "summary.json").write_text(json.dumps(summary, indent=2, default=float))
    print(f"Figures: {', '.join(summary['figures'])}\nSaved to {run_dir}")

    if args.save:
        cfg["pid"].update({"kp": round(choice["kp"], 4), "ki": ki, "kd": round(choice["kd"], 4)})
        save_config(cfg, args.config)


def beam_main(cfg, args):
    beam = cfg["beam"]
    p = SimParams.from_beam_config(cfg)
    run = beam_runner(beam)
    start = {"kp": beam["pid"]["kp"], "kd": beam["pid"]["kd"]}
    print(f"Beam model: {p.ball} ball, delay {p.delay_s * 1000:.0f} ms + {p.servo_frame_s * 1000:.0f} ms "
          f"PWM frame, {p.frame_rate:.1f} Hz, noise {p.noise_mm} mm, outliers {p.outlier_rate:.0%}, "
          f"dropouts {p.dropout_rate:.0%}, linkage {p.linkage_ratio}, travel {p.travel_mm} mm "
          f"(estimates, see config beam.sim)")
    summary, grids = run_study(run, p, start)
    kps, kds, settle, choice, start, delays, chosen, max_delay, d_best, best, ki = grids

    medians = sorted({1, beam["filter"]["median_n"]})
    noise_grids = noise_outlier_study(beam, p, choice["kp"], ki, choice["kd"], medians)
    print("6. noise x outliers: " + ", ".join(
        f"median {m}: {np.isfinite(g).sum()}/{g.size} cases settle" for m, g in noise_grids.items()))

    # camera loop for comparison (Phase 2 parameters, measured 114.5 ms)
    p_cam = SimParams.from_config(cfg)
    cam = delay_study(camera_runner(cfg["pid"]), p_cam, cfg["pid"]["kp"], cfg["pid"]["ki"], cfg["pid"]["kd"])
    compare = {"label": "camera loop, best gains", "d": cam[3], "best": cam[4], "delay_ms": p_cam.delay_s * 1000}

    labels = {"prefix": "beam", "axis": "beam", "origin": "pivot",
              "ylim": (p.travel_mm[0] - 20, p.travel_mm[1] + 20), "delay_label": "estimate"}
    files = plots(run, p, kps, kds, settle, choice, start, delays, chosen, max_delay, d_best, best, ki,
                  labels=labels, compare=compare)
    files.append(noise_plot(noise_grids, (p.noise_mm, p.outlier_rate)))

    gate = {"robust_gains_found": True,
            "delay_margin_ok": summary["delay_margin_ms"] >= DELAY_MARGIN_S * 1000 - 1e-6,
            "settles_at_assumed_noise": bool(np.isfinite(summary["chosen"]["settle_s"]))}
    summary["gate"] = gate
    summary["gate_pass"] = all(gate.values())
    summary["noise_outlier"] = {"noise_mm": NOISE_MM, "outlier_rate": OUTLIER_RATES,
                                "settle_s": {str(m): g.tolist() for m, g in noise_grids.items()}}
    summary["camera_best_by_delay"] = [{"delay_ms": float(d * 1000), "best_settle_s": float(b)}
                                       for d, b in zip(cam[3], cam[4])]
    summary["figures"] = [str(f.relative_to(REPO_ROOT)) for f in files]
    run_dir = runlog.new_run("sim-beam", cfg, {"mode": "sim-beam"})
    (run_dir / "summary.json").write_text(json.dumps(summary, indent=2, default=float))
    print(f"Phase 3 gate: {'PASS' if summary['gate_pass'] else 'FAIL'} {gate}")
    print(f"Figures: {', '.join(summary['figures'])}\nSaved to {run_dir}")

    if args.save:
        if not summary["gate_pass"]:
            print("Not writing to config.json: the Phase 3 gate failed.")
            return
        cfg["beam"]["pid"].update({"kp": round(choice["kp"], 4), "ki": ki, "kd": round(choice["kd"], 4)})
        save_config(cfg, args.config)


if __name__ == "__main__":
    main()
