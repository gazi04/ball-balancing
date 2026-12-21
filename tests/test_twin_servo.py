"""Servo command reconstruction (digital twin plan T5, TW-D3, TW-D6): one test per table row,
the time mapping, and end to end against the FakeESP's own servo writes."""

import csv
import json

import numpy as np
import pytest

from ball_balancing.config import DEFAULT_CONFIG
from ball_balancing.twin import board_times, load_run, servo_commands, synth_session

EN, INV, OUT, WD = 16, 1, 2, 8
CFG = {"beam": {"neutral_deg": 90.0, "linkage_ratio": 0.15, "sign": 1}}


def rows_(spec):
    """spec: [(t_ms, flags, u_deg)]; laptop t_s = board + 2 ms, so a command sent at t_s
    reaches the board at 1000 t_s + 2 ms and a reply at t_s was sent at 1000 t_s ms."""
    return [{"t_s": t / 1000 + 0.002, "t_ms": t, "dist_mm": 105.0, "x_mm": 0.0, "v_mm_s": 0.0,
             "u_deg": u, "flags": f} for t, f, u in spec]


def ev(*items):
    """items: (t_s, line, reply) -> tx + rx events (reply None = no rx)."""
    out = []
    for t, line, reply in items:
        out.append((t, "tx", line))
        if reply is not None:
            out.append((t + 0.004, "rx", reply))
    return sorted(out, key=lambda e: e[0])


def run(spec, events=(), cfg=CFG):
    return servo_commands(rows_(spec), list(events), cfg)


# ------------------------------------------------ table rows (TW-D3)
def test_enabled_accepted_uses_firmware_conversion():
    out = run([(0, EN, 0.0), (30, EN, 1.5), (60, EN, -0.75)])
    np.testing.assert_allclose(out["servo"], [90.0, 100.0, 85.0])


def test_enabled_rejected_keeps_the_servo():
    out = run([(0, EN, 1.5), (30, EN | INV, 3.0), (60, EN | OUT, 3.0), (90, EN, 0.0)])
    np.testing.assert_allclose(out["servo"], [100.0, 100.0, 100.0, 90.0])


def test_watchdog_goes_to_neutral():
    out = run([(0, EN, 1.5), (30, EN | INV, 1.5), (240, EN | INV | WD, 0.0)])
    np.testing.assert_allclose(out["servo"], [100.0, 100.0, 90.0])


def test_stopped_rows_do_not_move_the_servo():
    out = run([(0, 0, 3.0), (30, INV, 3.0)])  # u is computed while stopped, but not applied
    np.testing.assert_allclose(out["servo"], [90.0, 90.0])


def test_stopped_a_c_n_and_clamp():
    spec = [(t, 0, 0.0) for t in range(0, 300, 30)]
    out = run(spec, ev((0.040, "A 95", "OK A 95.0"), (0.100, "C", "OK C"),
                       (0.160, "N 93", "OK N 93.0"), (0.220, "A 200", "OK A 180.0")))
    np.testing.assert_allclose(out["servo"], [90, 90, 95, 95, 90, 90, 93, 93, 180, 180])
    assert out["neutral"][-1] == 93.0


def test_refused_commands_do_nothing():
    spec = [(0, EN, 0.0), (30, EN, 0.0), (60, EN, 0.0)]
    out = run(spec, ev((0.010, "A 120", "ERR busy: A"), (0.040, "A 1 2", "ERR bad: A 1 2")))
    np.testing.assert_allclose(out["servo"], [90.0, 90.0, 90.0])


def test_s_returns_to_neutral():
    out = run([(0, EN, 1.5), (30, 0, 1.5)], ev((0.020, "S", "OK S")))
    np.testing.assert_allclose(out["servo"], [100.0, 90.0])
    assert out["changes"][-1] == (pytest.approx(22.0), 90.0)  # receipt = send + 2 ms


def test_n_and_k_while_enabled_change_the_conversion_not_the_servo():
    spec = [(0, EN, 1.5), (30, EN | INV, 0.0), (60, EN, 1.5)]
    out = run(spec, ev((0.010, "N 80", "OK N 80.0"), (0.015, "K 0.3 -1 8 105", "OK K 0.3000 -1 8.00 105.0")))
    np.testing.assert_allclose(out["servo"], [100.0, 100.0, 75.0])  # 80 - 1.5 / 0.3
    assert out["sign"].tolist() == [1, -1, -1] and out["ratio"][-1] == 0.3


def test_sweep_rows_invalid_until_ok_sweep_then_neutral():
    spec = [(t, 0, 0.0) for t in range(0, 2400, 30)]
    events = [(0.100, "tx", "SWEEP"), (0.500, "tx", "A 100"), (0.504, "rx", "ERR busy: A"),
              (1.9, "rx", "OK SWEEP")]
    out = run(spec, events)
    t = np.arange(0, 2400, 30)
    assert out["valid"][t < 102].all() and not out["valid"][(t >= 102) & (t < 1900)].any()
    assert out["valid"][t >= 1900].all()
    np.testing.assert_allclose(out["servo"][t >= 1900], 90.0)


def test_replies_paired_by_command_not_position():
    """OK SWEEP arrives after the replies of later commands."""
    spec = [(t, 0, 0.0) for t in range(0, 1500, 30)]
    events = [(0.1, "tx", "SWEEP"), (0.2, "tx", "N 95"), (0.204, "rx", "OK N 95.0"),
              (1.2, "rx", "OK SWEEP"), (1.3, "tx", "A 70"), (1.304, "rx", "OK A 70.0")]
    out = run(spec, events)
    t = np.arange(0, 1500, 30)
    assert out["neutral"][t >= 210].tolist() == [95.0] * int((t >= 210).sum())
    np.testing.assert_allclose(out["servo"][(t >= 1200) & (t < 1302)], 95.0)  # sweep ends at the new neutral
    np.testing.assert_allclose(out["servo"][t >= 1302], 70.0)


def test_config_values_are_the_start():
    cfg = {"beam": {"neutral_deg": 93.0, "linkage_ratio": 0.2, "sign": -1}}
    out = run([(0, 0, 0.0), (30, EN, 1.0)], cfg=cfg)
    np.testing.assert_allclose(out["servo"], [93.0, 88.0])


# ------------------------------------------------ time base (TW-D6)
def test_board_times_remove_jitter_and_follow_drift():
    rng = np.random.default_rng(0)
    t_ms = np.arange(0, 60000, 30)
    drift = 50e-6  # laptop clock 50 ppm fast
    t_s = (t_ms * (1 + drift) + 2.0 + rng.uniform(0, 1.0, t_ms.size)) / 1000 - 0.08
    rows = [{"t_s": a, "t_ms": int(b)} for a, b in zip(t_s, t_ms)]
    probe_board = np.array([1000.0, 30000.0, 59000.0])  # a reply sent at these board times
    probe_laptop = (probe_board * (1 + drift) + 2.0) / 1000 - 0.08
    rx, tx = board_times(rows, probe_laptop)
    np.testing.assert_allclose(rx, probe_board, atol=0.15)
    np.testing.assert_allclose(tx - rx, 4.0)  # a command arrives one link later, a reply left one earlier


# ------------------------------------------------ end to end (synthetic session)
@pytest.fixture(scope="module")
def synth(tmp_path_factory):
    cfg = json.loads(json.dumps(DEFAULT_CONFIG))
    script = [(1.0, "A 95"), (1.6, "C"), (2.2, "N 92"), (2.8, "A 85"), (3.4, "N 90"), (3.6, "!place 0"),
              (4.0, "E"), (6.0, "T -30"), (7.0, "!push 150"), (9.0, "S"), (9.5, "A 100")]
    d = synth_session(script, None, cfg, tmp_path_factory.mktemp("t5") / "run", duration=10.5)
    with open(d / "synthetic_servo.csv", newline="") as f:
        truth = [(float(a), float(b)) for a, b in list(csv.reader(f))[1:]]
    return load_run(d), truth


def test_reconstruction_equals_fakeesp_servo(synth):
    (rows, events, cfg), truth = synth
    out = servo_commands(rows, events, cfg)
    tt = np.array([t for t, _ in truth])
    tv = np.array([v for _, v in truth])
    t = np.array([r["t_ms"] for r in rows], float)
    true = tv[np.searchsorted(tt, t + 1e-6, side="right") - 1]
    # u_deg has 3 decimals in the D line: servo error <= 0.0005 / ratio
    assert np.max(np.abs(true - out["servo"])) <= 0.0005 / cfg["beam"]["linkage_ratio"] + 1e-9
    assert out["valid"].all()


def test_command_times_match_board_receipt(synth):
    (rows, events, cfg), truth = synth
    out = servo_commands(rows, events, cfg)
    for deg in (95.0, 85.0, 100.0):  # A commands: change time vs the FakeESP's write time
        got = [t for t, v in out["changes"] if v == deg][0]
        true = [t for t, v in truth if v == deg][0]
        assert got == pytest.approx(true, abs=1.1)  # within the 0-1 ms arrival jitter
