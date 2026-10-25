import numpy as np
import pytest

from ball_balancing.controllers import PID

DT = 1 / 30


def test_proportional_sign():
    # ball right of target -> tilt negative (accelerate it back toward -x)
    assert PID(0.03, 0, 0).update(50.0, 0.0, DT) == pytest.approx(-1.5)


def test_no_derivative_kick_on_target_jump():
    pid = PID(0.0, 0.0, 0.05)
    pid.update(10.0, 0.0, DT)
    assert pid.update(10.0, 100.0, DT) == 0.0  # target moved, ball didn't


def test_derivative_brakes_a_moving_ball():
    pid = PID(0.0, 0.0, 0.05, d_cutoff_hz=1e6)  # ~no filter
    pid.update(0.0, 0.0, DT)
    u = pid.update(3.0, 0.0, DT)  # moving +90 mm/s
    assert u == pytest.approx(-0.05 * 90, rel=1e-3)


def test_output_clamped():
    assert PID(1.0, 0, 0, tilt_max_deg=10).update(500.0, 0.0, DT) == -10.0


def test_integral_clamped_and_zoned():
    pid = PID(0.0, 1.0, 0.0, i_max_deg=2.0, i_zone_mm=20.0)
    for _ in range(300):
        u = pid.update(-15.0, 0.0, DT)  # inside the zone, constant error
    assert u == pytest.approx(2.0)  # saturated at i_max
    far = PID(0.0, 1.0, 0.0, i_zone_mm=20.0)
    for _ in range(300):
        assert far.update(-80.0, 0.0, DT) == 0.0  # outside the zone: no windup


def test_arrays_match_scalars():
    kps = np.array([0.01, 0.03])
    vec = PID(kps, 0.01, 0.02)
    scal = [PID(k, 0.01, 0.02) for k in kps]
    for x in (40.0, 35.0, 28.0, 20.0):
        u_vec = vec.update(np.full(2, x), 0.0, DT)
        u_sc = [s.update(x, 0.0, DT) for s in scal]
        assert u_vec == pytest.approx(u_sc)
