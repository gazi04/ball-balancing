import pytest

from ball_balancing.controllers import F_CLAMP, F_INVALID, F_OUTLIER, PID, BeamLoop
from ball_balancing.filters import ACCEPTED, INVALID, MAX_REJECTS, OUTLIER, BeamFilter


def test_out_of_range_and_no_echo_are_invalid():
    f = BeamFilter(min_mm=20, max_mm=400)
    for d in (None, -1, 10, 401):
        assert f.update(d) == (INVALID, None)
    assert f.buf == []  # invalid readings never enter the median


def test_median_removes_single_spike():
    f = BeamFilter(median_n=3, jump_mm=1000)
    out = [f.update(d)[1] for d in (100, 102, 300, 104)]
    assert out == [100, 101, 102, 104]  # median of [100,102,300] = 102, not 300


def test_jump_gate_rejects_then_gives_up():
    f = BeamFilter(median_n=1, jump_mm=50)
    assert f.update(100) == (ACCEPTED, 100)
    for _ in range(MAX_REJECTS):
        assert f.update(250) == (OUTLIER, None)
    assert f.update(250) == (ACCEPTED, 250)  # ball really is there


def test_median_n_limits():
    with pytest.raises(ValueError):
        BeamFilter(median_n=8)


def test_beamloop_holds_on_rejected_reading_and_accumulates_dt():
    loop = BeamLoop(PID(0.03, 0.0, 0.03), BeamFilter(median_n=1), d_center_mm=150)
    assert loop.step(160, 0.03) == 0
    x, u = loop.x, loop.u
    assert x == 10
    assert loop.step(-1, 0.03) == F_INVALID
    assert (loop.x, loop.u) == (x, u)
    assert loop.dt_acc == pytest.approx(0.03)
    loop.step(163, 0.03)
    assert loop.dt_acc == 0  # PID got the full 60 ms since its last update


def test_beamloop_outlier_and_clamp_flags():
    loop = BeamLoop(PID(1.0, 0.0, 0.0, tilt_max_deg=5.0), BeamFilter(median_n=1, jump_mm=50),
                    d_center_mm=150)
    assert loop.step(150, 0.03) == 0
    assert loop.step(300, 0.03) == F_OUTLIER
    assert loop.step(160, 0.03) == F_CLAMP  # kp*e = -10 deg -> clamped to -5
    assert loop.u == -5.0
