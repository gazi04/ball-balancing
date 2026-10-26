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
