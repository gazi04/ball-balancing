from dataclasses import replace

import numpy as np
import pytest

from ball_balancing.analysis.metrics import step_metrics
from ball_balancing.config import DEFAULT_CONFIG
from ball_balancing.controllers import PID
from ball_balancing.sim.model import BALL_FACTOR, G_MM, SimParams, simulate

QUIET = SimParams(noise_mm=0.0, servo_deadband_deg=0.0, servo_res_deg=1e-6, servo_tau_s=1e-3,
                  servo_rate_dps=1e6, delay_s=0.0)


class ConstTilt:
    """Stand-in controller: always the same tilt."""

    def __init__(self, deg):
        self.kp = self.ki = self.kd = 0.0
        self.deg = deg

    def reset(self):
        pass

    def update(self, x, target, dt):
        return self.deg


def test_ball_at_rest_on_level_plate_stays():
    r = simulate(ConstTilt(0.0), QUIET, 30.0, duration=2.0)
    assert np.allclose(r["x"], 30.0)


def test_constant_tilt_gives_constant_acceleration():
    deg, t_end = 1.0, 1.0
    r = simulate(ConstTilt(deg), QUIET, 0.0, duration=t_end)
    a = BALL_FACTOR["pingpong"] * G_MM * np.sin(np.radians(deg))
    assert r["x"][-1, 0] == pytest.approx(0.5 * a * r["t"][-1] ** 2, rel=0.03)


def test_ball_falls_off_edge():
    r = simulate(ConstTilt(5.0), QUIET, 0.0, duration=3.0)
    assert r["fell"][0] and r["t_fell"][0] < 3.0


def test_p_only_cannot_balance_but_pd_can():
    p = SimParams(delay_s=0.12)
    m = lambda pid: step_metrics(*(lambda r: (r["t"], r["x"]))(simulate(pid, p, 80.0)))
    assert np.isinf(m(PID(0.03, 0, 0))["settle_s"][0])
    pd = m(PID(0.03, 0, 0.03))
    assert pd["settle_s"][0] < 3.0 and pd["overshoot_mm"][0] < 15.0


def test_too_much_delay_destabilises():
    p = SimParams(delay_s=np.array([0.1, 0.5]))
    r = simulate(PID(0.03, 0, 0.03), p, 80.0)
    s = step_metrics(r["t"], r["x"])["settle_s"]
    assert np.isfinite(s[0]) and np.isinf(s[1])


def test_integral_removes_level_offset():
    p = SimParams(level_offset_deg=0.5)
    r = simulate(PID(np.array([0.037, 0.037]), np.array([0.0, 0.01]), 0.029), p, 0.0, duration=15.0)
    sse = step_metrics(r["t"], r["x"])["sse_mm"]
    assert sse[0] > 5.0 and sse[1] < 1.0


def test_params_from_config_use_measured_latency():
    cfg = {**DEFAULT_CONFIG, "latency_ms": {"servo": 100.0}}
    p = SimParams.from_config(cfg)
    assert p.delay_s == pytest.approx(0.105)  # + processing_ms
    assert p.plate_half_mm == 125.0
    assert replace(p, delay_s=0.2).delay_s == 0.2


def test_step_metrics_definitions():
    t = np.arange(0, 5, 0.1)
    x = np.where(t < 1.0, 50.0, np.where(t < 2.0, -12.0, 3.0))
    m = step_metrics(t, x)
    assert m["settle_s"][0] == pytest.approx(2.0)
    assert m["overshoot_mm"][0] == pytest.approx(12.0)
    assert m["sse_mm"][0] == pytest.approx(3.0)


# ---------------------------------------------------------------- beam (Phase 3)
from ball_balancing.controllers import BeamLoop  # noqa: E402
from ball_balancing.filters import BeamFilter  # noqa: E402
from ball_balancing.sim.model import simulate_beam  # noqa: E402
from ball_balancing.sim.study import beam_runner, settle_of  # noqa: E402

BEAM = DEFAULT_CONFIG["beam"]
BEAM_CFG = DEFAULT_CONFIG


def beam_loop(kp, ki, kd, median_n=3):
    f = BEAM["filter"]
    return BeamLoop(PID(kp, ki, kd, tilt_max_deg=8.0), BeamFilter(median_n, f["jump_mm"], f["min_mm"], f["max_mm"]),
                    BEAM["d_center_mm"], 0.0)


def quiet_beam(**kw):
    return SimParams.from_beam_config(BEAM_CFG, noise_mm=0.0, outlier_rate=0.0, dropout_rate=0.0, **kw)


def test_from_beam_config_values():
    p = SimParams.from_beam_config(BEAM_CFG)
    s = BEAM["sim"]
    assert p.frame_rate == pytest.approx(1000 / BEAM["filter"]["period_ms"])
    assert p.delay_s == pytest.approx(s["delay_ms"] / 1000)
    assert p.travel_mm == tuple(BEAM["travel_mm"]) and p.tilt_limit_deg == s["tilt_limit_deg"]
    assert p.servo_frame_s == pytest.approx(s["servo_frame_ms"] / 1000)
    assert p.d_center_mm == BEAM["d_center_mm"] and p.linkage_ratio == BEAM["linkage_ratio"]


def test_beam_ball_at_pivot_stays_without_noise():
    r = simulate_beam(beam_loop(0.07, 0.0, 0.04), quiet_beam(), 0.0, duration=2.0)
    assert np.allclose(r["x"], 0.0) and not r["fell"].any()
    assert np.all(r["flags"] == 0)


def test_beam_pd_balances_p_only_falls_off_sensor_end():
    r = simulate_beam(beam_loop(np.array([0.07, 0.07]), 0.0, np.array([0.04, 0.0])),
                      SimParams.from_beam_config(BEAM_CFG), 80.0)
    m = step_metrics(r["t"], r["x"])
    assert np.isfinite(m["settle_s"][0]) and m["settle_s"][0] < 2.0 and not r["fell"][0]
    assert r["fell"][1]  # swings past the pivot and hits the short (sensor-side) end stop
    assert r["x"][:, 1].min() == pytest.approx(BEAM["travel_mm"][0], abs=0.5)


def test_servo_latches_only_on_pwm_frames():
    """A command issued at t=0 with 5 ms delay reaches the servo at the next 20 ms PWM frame,
    not at 5 ms (QUIET servo, sampled every 2 ms so the tilt record is fine-grained)."""
    fast = replace(QUIET, frame_rate=500.0, delay_s=0.005)
    for frame_s, first_move in ((0.0, 0.005), (0.02, 0.02)):
        r = simulate(ConstTilt(2.0), replace(fast, servo_frame_s=frame_s), 0.0, duration=0.1)
        moved = r["t"][np.abs(r["tilt"][:, 0]) > 1e-9]
        assert moved[0] == pytest.approx(first_move + fast.dt, abs=1.5 * fast.dt)


def test_median_helps_against_outliers():
    p = SimParams.from_beam_config(BEAM_CFG, noise_mm=2.0, outlier_rate=np.repeat(0.15, 16))
    x0 = np.full(16, 80.0)
    s1 = step_metrics(*(lambda r: (r["t"], r["x"]))(
        simulate_beam(beam_loop(0.074, 0.0, 0.041, median_n=1), p, x0, seed=4)))["settle_s"]
    s3 = step_metrics(*(lambda r: (r["t"], r["x"]))(
        simulate_beam(beam_loop(0.074, 0.0, 0.041, median_n=3), p, x0, seed=4)))["settle_s"]
    assert np.median(s3) < np.median(s1)


def test_beam_runner_smoke_grid():
    run = beam_runner(BEAM)
    kp, kd = (a.ravel() for a in np.meshgrid([0.01, 0.03, 0.07, 0.12], [0.005, 0.02, 0.04, 0.08]))
    _, m = settle_of(run, SimParams.from_beam_config(BEAM_CFG), kp, 0.0, kd)
    i = int(np.argmin(np.abs(kp - 0.07) + np.abs(kd - 0.04)))
    assert np.isfinite(m["settle_s"][i])
    assert not np.isfinite(m["settle_s"]).all()  # some pairs fail: the map is informative
