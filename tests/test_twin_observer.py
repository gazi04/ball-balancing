"""Twin observer (digital twin plan T6, TW-D4/D5): Kalman filter on [x, v, b] driven by the
reconstructed servo command, checked on synthetic sessions with a known truth."""

import csv
import json
import time

import numpy as np
import pytest

from ball_balancing.config import DEFAULT_CONFIG
from ball_balancing.twin import Twin, load_run, run_twin, synth_session

SETPOINTS = [-30, 40, 0, 50, -40, 0, 30, -50, 20, 0, -20, 45]


def rich_script():
    """Open-loop A steps, then closed loop with a setpoint step every 1.5 s (excitation; no
    push: e_H measures the model, not unmodelled disturbances)."""
    s = [(1.0, "A 95"), (1.8, "A 85"), (2.6, "A 90"), (3.0, "!place 0"), (3.5, "E")]
    s += [(5 + 1.5 * i, f"T {v}") for i, v in enumerate(SETPOINTS)]
    return s + [(5 + 1.5 * len(SETPOINTS) + 1, "S")]


def _cfg():
    return json.loads(json.dumps(DEFAULT_CONFIG))


@pytest.fixture(scope="module")
def sessions(tmp_path_factory):
    """Two seeds, sigma 2 mm, 3 % outliers, 2 % dropouts (the beam.sim defaults)."""
    out = []
    for seed in (0, 1):
        d = synth_session(rich_script(), None, _cfg(), tmp_path_factory.mktemp("t6") / f"s{seed}", seed=seed)
        with open(d / "synthetic_sensor.csv", newline="") as f:
            truth = {int(r["t_board_ms"]): (r["kind"], float(r["x_true_mm"])) for r in csv.DictReader(f)}
        out.append((load_run(d), truth))
    return out


def test_sessions_have_the_planned_noise(sessions):
    for _, truth in sessions:
        kinds = [k for k, _ in truth.values()]
        assert kinds.count("outlier") / len(kinds) == pytest.approx(0.03, abs=0.015)
        assert kinds.count("dropout") / len(kinds) == pytest.approx(0.02, abs=0.015)


def test_nis_is_consistent(sessions):
    for (rows, events, cfg), _ in sessions:
        _, s = run_twin(rows, events, cfg)
        assert 0.7 <= s["nis_mean"] <= 1.3, s
        assert s["model_valid_frac"] > 0.98


def test_open_loop_horizon_error_small(sessions):
    for (rows, events, cfg), _ in sessions:
        _, s = run_twin(rows, events, cfg)
        assert s["e_H_n"] >= 30
        assert s["e_H_rms_mm"] < 5.0, s


def test_outliers_are_gated(sessions):
    for (rows, events, cfg), truth in sessions:
        recs, _ = run_twin(rows, events, cfg)
        kinds = [truth.get(r["t_ms"], ("?", 0))[0] for r in recs]
        out = [r["gated"] for r, k in zip(recs, kinds) if k == "outlier"]
        good = [r["gated"] for r, k in zip(recs, kinds) if k == "ok"]
        assert len(out) >= 15 and np.mean(out) >= 0.9
        assert np.mean(good) < 0.03  # only the ball put down by hand (one re-init)


def test_estimate_tracks_the_true_ball(sessions):
    for (rows, events, cfg), truth in sessions:
        recs, _ = run_twin(rows, events, cfg)
        # skip the hand placement (~3.1 s): the ball jumps, 5 readings are gated before re-init
        err = [r["x"] - truth[r["t_ms"]][1] for r in recs
               if r["model_valid"] and r["t_ms"] in truth and not 3000 <= r["t_ms"] < 3500]
        assert np.sqrt(np.mean(np.square(err))) < 1.5  # better than the 2 mm sensor


def test_wrong_ratio_doubles_the_horizon_error(sessions):
    for (rows, events, cfg), _ in sessions:
        _, ok = run_twin(rows, events, cfg)
        _, bad = run_twin(rows, events, cfg, {"ratio": cfg["beam"]["linkage_ratio"] * 1.2})
        assert bad["e_H_rms_mm"] >= 2.0 * ok["e_H_rms_mm"], (ok, bad)


def test_fast_enough(sessions):
    (rows, events, cfg), _ = sessions[0]
    t = time.process_time()
    run_twin(rows, events, cfg)
    assert (time.process_time() - t) / len(rows) < 1e-3  # < 1 ms per sample


def test_bias_finds_a_level_offset(tmp_path):
    """The real beam sits 0.5 deg off level: b converges to k g sin(0.5 deg)."""
    from ball_balancing.sim.model import BALL_FACTOR, G_MM

    cfg = _cfg()
    script = [(0.5, "E"), (4.0, "T 30"), (8.0, "T 0"), (12.0, "S")]
    d = synth_session(script, {"offset_deg": 0.5}, cfg, tmp_path / "off")
    recs, s = run_twin(*load_run(d))
    want = BALL_FACTOR["pingpong"] * G_MM * np.sin(np.radians(0.5))
    assert s["b_final_mm_s2"] == pytest.approx(want, rel=0.25)


def test_no_ball_and_stopped_runs_are_not_valid():
    cfg = _cfg()
    tw = Twin(cfg)
    rows = [{"t_ms": 30 * i, "dist_mm": d, "flags": 1} for i, d in enumerate([-1.0] * 10 + [480.0] * 10)]
    recs = [tw.step(r, 90.0) for r in rows]
    assert not any(r["model_valid"] for r in recs)  # empty beam: no echo, then the far end cap
    assert all(r["gated"] for r in recs[10:]) and not any(r["gated"] for r in recs[:10])


def test_reinit_after_ball_put_elsewhere():
    cfg = _cfg()
    tw = Twin(cfg)
    d0 = cfg["beam"]["d_center_mm"]
    recs = [tw.step({"t_ms": 30 * i, "dist_mm": d0, "flags": 0}, 90.0) for i in range(20)]
    recs += [tw.step({"t_ms": 30 * i, "dist_mm": d0 + 60.0, "flags": 0}, 90.0) for i in range(20, 32)]
    gated = [r["gated"] for r in recs[20:]]
    assert gated[:5] == [1] * 5 and not any(gated[6:])  # 5 rejected, then re-init, then tracking
    assert recs[-1]["x"] == pytest.approx(60.0, abs=1.0)
