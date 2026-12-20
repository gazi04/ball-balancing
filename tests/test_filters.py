import numpy as np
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


def _noisy_sequences(n_cols=12, n=200, seed=5):
    """Distances with noise, spikes, no-echo (-1) and out-of-range readings."""
    rng = np.random.default_rng(seed)
    t = np.arange(n)[:, None]
    d = 150 + 60 * np.sin(t / 15 + np.arange(n_cols)) + rng.normal(0, 3, (n, n_cols))
    r = rng.random((n, n_cols))
    d = np.where(r < 0.05, -1.0, np.where(r < 0.12, rng.uniform(0, 450, (n, n_cols)), d))
    return d


@pytest.mark.parametrize("median_n", [1, 3, 4])
def test_beamfilter_array_matches_scalar(median_n):
    d = _noisy_sequences()
    vec = BeamFilter(median_n=median_n, jump_mm=40)
    scal = [BeamFilter(median_n=median_n, jump_mm=40) for _ in range(d.shape[1])]
    for row in d:
        s_vec, m_vec = vec.update(row)
        for c, f in enumerate(scal):
            s, m = f.update(float(row[c]))
            assert s_vec[c] == s
            assert (np.isnan(m_vec[c]) if m is None else m_vec[c] == m)


def test_beamloop_array_matches_scalar():
    d = _noisy_sequences()
    kp = np.linspace(0.01, 0.06, d.shape[1])
    vec = BeamLoop(PID(kp, 0.01, 0.03, tilt_max_deg=5.0), BeamFilter(median_n=3), 150.0, 10.0)
    scal = [BeamLoop(PID(float(k), 0.01, 0.03, tilt_max_deg=5.0), BeamFilter(median_n=3), 150.0, 10.0)
            for k in kp]
    for row in d:
        flags = vec.step(row, 0.03)
        for c, lp in enumerate(scal):
            assert flags[c] == lp.step(float(row[c]), 0.03)
            assert vec.x[c] == pytest.approx(lp.x, abs=1e-9)
            assert vec.v[c] == pytest.approx(lp.v, abs=1e-9)
            assert vec.u[c] == pytest.approx(lp.u, abs=1e-9)
