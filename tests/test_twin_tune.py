"""Q tuning of the twin (digital twin plan T7): the choice rule, and that the shipped defaults
meet it on a fresh synthetic session."""

import json

import pytest

from ball_balancing.config import DEFAULT_CONFIG
from ball_balancing.twin import (TUNE_MISMATCH, _mismatched, choose_q, excitation_script, load_run,
                                 run_twin, synth_session)


def row(qv, qb, nis, eh, mis, fault):
    return {"q_v": qv, "q_b": qb, "nis": nis, "e_H_mm": eh, "nis_mismatch_worst": mis, "fault_gain_min": fault}


def test_choose_q_most_robust_accepted():
    table = [row(0.5, 0.5, 0.97, 2.4, 1.52, 2.7),   # overconfident when the calibration is off
             row(2, 2, 0.96, 2.5, 1.25, 2.4),
             row(2, 10, 0.96, 2.6, 1.16, 2.2),     # most robust that still sees the fault
             row(10, 10, 0.95, 2.7, 1.08, 1.9),    # fault no longer 2x visible
             row(50, 50, 1.5, 3.1, 1.01, 1.5)]     # NIS outside the band
    best = choose_q(table)
    assert (best["q_v"], best["q_b"]) == (2, 10)
    assert [r["accepted"] for r in table] == [False, True, True, False, False]
    assert choose_q([row(1, 1, 0.9, 2, 1.5, 1.0)]) is None


def test_mismatch_helper():
    cfg = json.loads(json.dumps(DEFAULT_CONFIG))
    assert _mismatched(cfg, {"ratio": 1.1})["ratio"] == pytest.approx(0.165)
    assert _mismatched(cfg, {"delay_ms": "+10"})["delay_ms"] == pytest.approx(15.0)
    assert _mismatched(cfg, {"neutral": "+0.5"})["neutral"] == pytest.approx(90.5)


def test_defaults_meet_the_rule_on_a_fresh_seed(tmp_path):
    cfg = json.loads(json.dumps(DEFAULT_CONFIG))
    assert (cfg["beam"]["twin"]["q_v"], cfg["beam"]["twin"]["q_b"]) == (0.5, 10.0)
    rows, events, c = load_run(synth_session(excitation_script(), None, cfg, tmp_path / "s", seed=7))
    _, ok = run_twin(rows, events, c)
    _, fault = run_twin(rows, events, c, {"ratio": c["beam"]["linkage_ratio"] * 1.2})
    worst = max(run_twin(rows, events, c, _mismatched(c, m))[1]["nis_mean"] for m in TUNE_MISMATCH)
    assert 0.8 <= ok["nis_mean"] <= 1.2
    assert worst <= 1.3
    assert fault["e_H_rms_mm"] >= 2.0 * ok["e_H_rms_mm"]
