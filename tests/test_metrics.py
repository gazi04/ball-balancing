import pytest

from ball_balancing.analysis.metrics import loop_stats, sensor_stats


def test_loop_stats_counts_gap():
    t = [0, 30, 60, 150, 180]  # 150 - 60 = 3 periods: 2 samples missing
    s = loop_stats(t, 30)
    assert s["n"] == 5 and s["period_median_ms"] == 30.0 and s["period_max_ms"] == 90.0
    assert s["missing"] == 2
    assert s["late_frac"] == pytest.approx(0.25)
    assert s["rate_hz"] == pytest.approx(4 / 0.18)


def test_loop_stats_short():
    assert loop_stats([5], 30) == {"n": 1}


def test_sensor_stats_fractions():
    dist = [100.0, -1.0, 102.0, 180.0]
    flags = [16, 1 | 16, 4 | 16, 2]  # ok, invalid, clamped, outlier (stopped)
    s = sensor_stats(dist, flags)
    assert s["invalid_frac"] == 0.25 and s["outlier_frac"] == 0.25 and s["clamp_frac"] == 0.25
    assert s["enabled_frac"] == 0.75
    assert s["valid_n"] == 3 and s["dist_min_mm"] == 100.0 and s["dist_max_mm"] == 180.0
