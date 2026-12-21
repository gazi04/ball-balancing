"""ServoChain / ball_accel / travel_clamp (digital twin plan T2, TW-D1).

The sim's bit-identity is checked by test_sim_golden.py; these tests pin the parts' own
behaviour, including the twin's absolute-servo form (TW-D2).
"""

import numpy as np
import pytest

from ball_balancing.sim.model import G_MM, SimParams, ServoChain, ball_accel, travel_clamp

DT = 0.002


def _run_chain(chain, cmd, seconds, t0=0.0):
    out = []
    for i in range(int(round(seconds / DT))):
        out.append(chain.step(cmd, t0 + i * DT, DT).copy())
    return np.array(out)


def test_step_settles_with_lag_and_quantisation():
    ch = ServoChain(1, ratio=0.15, tau_s=0.03, rate_dps=600.0, deadband_deg=0.5, res_deg=0.1)
    tilt = _run_chain(ch, np.array([20.04]), 0.5)
    assert ch.held[0] == pytest.approx(20.0)  # rounded to the 0.1 deg resolution
    assert tilt[-1, 0] == pytest.approx(20.0 * 0.15, abs=1e-6)
    # first-order lag: after one tau about 63 % of the way (the rate limit is not hit: 20 deg)
    assert tilt[int(0.03 / DT) - 1, 0] / tilt[-1, 0] == pytest.approx(1 - np.exp(-1), abs=0.03)


def test_deadband_holds_small_changes():
    ch = ServoChain(1, ratio=0.15, deadband_deg=0.5)
    _run_chain(ch, np.array([10.0]), 0.3)
    _run_chain(ch, np.array([10.4]), 0.3)  # inside the dead band: no new target
    assert ch.held[0] == pytest.approx(10.0)
    _run_chain(ch, np.array([10.6]), 0.3)
    assert ch.held[0] == pytest.approx(10.6)


def test_rate_limit():
    ch = ServoChain(1, ratio=1.0, tau_s=0.001, rate_dps=100.0, tilt_limit_deg=90.0)
    _run_chain(ch, np.array([50.0]), 0.1)
    assert ch.servo[0] == pytest.approx(10.0, abs=1e-9)  # 100 deg/s for 0.1 s


def test_pwm_frame_latches_once_per_frame():
    ch = ServoChain(1, ratio=1.0, deadband_deg=0.0, res_deg=0.01, frame_s=0.02, tilt_limit_deg=90.0)
    ch.step(np.array([1.0]), 0.0, DT)  # frame 0 latches
    ch.step(np.array([5.0]), 0.010, DT)  # still frame 0: ignored
    assert ch.held[0] == pytest.approx(1.0)
    ch.step(np.array([5.0]), 0.020, DT)  # frame 1
    assert ch.held[0] == pytest.approx(5.0)


def test_tilt_limit_and_offset():
    ch = ServoChain(2, ratio=0.15, offset=np.array([0.0, 1.0]), tilt_limit_deg=5.0, tau_s=0.001,
                    rate_dps=1e6)
    tilt = _run_chain(ch, np.array([100.0, 0.0]), 0.05)[-1]
    assert tilt[0] == 5.0  # 15 deg wanted, clipped
    assert tilt[1] == pytest.approx(1.0)  # level offset with the servo at neutral


def test_absolute_twin_form_matches_relative_sim_form():
    """TW-D2: absolute servo degrees around the true neutral, with the sign in the ratio,
    give the same tilt as the sim's relative form."""
    neutral, ratio, sign = 93.0, 0.17, -1
    rel = ServoChain(1, ratio=ratio)
    absolute = ServoChain(1, ratio=sign * ratio, ref=neutral)
    for i, servo_rel in enumerate([0.0, 12.0, -7.5, 3.0]):
        for j in range(100):
            t = (i * 100 + j) * DT
            a = rel.step(np.array([servo_rel]), t, DT)
            b = absolute.step(np.array([neutral + sign * servo_rel]), t, DT)
            assert b[0] == pytest.approx(a[0], abs=1e-9)
    assert absolute.servo[0] == pytest.approx(neutral + sign * rel.servo[0], abs=1e-9)


def test_array_parameters_match_scalar_runs():
    """Identification (T9) runs N parameter sets at once: column j == scalar run with set j."""
    taus, ratios = np.array([0.02, 0.05, 0.1]), np.array([0.13, 0.15, 0.19])
    many = ServoChain(3, ratio=ratios, tau_s=taus)
    got = _run_chain(many, np.full(3, 15.0), 0.3)
    for j in range(3):
        one = ServoChain(1, ratio=ratios[j], tau_s=taus[j])
        np.testing.assert_array_equal(got[:, j], _run_chain(one, np.array([15.0]), 0.3)[:, 0])


def test_from_params_uses_sim_fields():
    p = SimParams(linkage_ratio=0.17, gain_error=1.2, level_offset_deg=0.5, servo_tau_s=0.04,
                  servo_frame_s=0.02, tilt_limit_deg=8.0)
    ch = ServoChain.from_params(p, 4)
    assert (ch.ratio, ch.gain_error, ch.offset, ch.tau_s, ch.frame_s, ch.tilt_limit_deg) == (
        0.17, 1.2, 0.5, 0.04, 0.02, 8.0)
    assert ch.servo.shape == (4,) and not ch.servo.any()


def test_ball_accel():
    k = 0.6 * G_MM
    assert ball_accel(0.0, 0.0, k) == 0.0
    assert ball_accel(5.0, 0.0, k) == pytest.approx(k * np.sin(np.radians(5.0)))
    assert ball_accel(0.0, 100.0, k, friction_per_s=0.5) == pytest.approx(-50.0)


def test_travel_clamp():
    x, v = np.array([0.0, -80.0, 160.0]), np.array([1.0, -5.0, 5.0])
    fell, t_fell = np.zeros(3, bool), np.full(3, np.inf)
    travel_clamp(x, v, fell, t_fell, 1.25, -70.0, 150.0)
    assert fell.tolist() == [False, True, True]
    assert x.tolist() == [0.0, -70.0, 150.0] and v.tolist() == [1.0, 0.0, 0.0]
    assert t_fell[1] == t_fell[2] == 1.25
    travel_clamp(x, v, fell, t_fell, 2.0, -70.0, 150.0)  # already lost: time kept
    assert t_fell[1] == 1.25
