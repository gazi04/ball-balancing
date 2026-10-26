import numpy as np
import pytest

from ball_balancing.latency import MIN_DELTA, ChangeDetector, stats


def noisy(level, rng, shape=(12, 12), sigma=1.0):
    return (level + rng.normal(0, sigma, shape)).astype(np.float32)


def test_detector_ignores_noise_and_sees_step():
    rng = np.random.default_rng(0)
    det = ChangeDetector([noisy(50, rng) for _ in range(10)])
    assert det.thresh >= MIN_DELTA
    assert det.metric(noisy(50, rng)) < det.thresh  # same scene
    assert det.metric(noisy(120, rng)) > det.thresh  # LED on / marker moved


def test_small_led_in_big_box():
    # The first real run: 190x198 box around a ~5x5 px LED. A whole-box mean change
    # was ~0.1 grey levels (lost in noise); the top-pixel metric must still see it.
    rng = np.random.default_rng(1)
    shape = (198, 190)
    det = ChangeDetector([noisy(60, rng, shape, sigma=2.0) for _ in range(10)])
    led_on = noisy(60, rng, shape, sigma=2.0)
    led_on[100:105, 90:95] += 120
    assert det.metric(noisy(60, rng, shape, sigma=2.0)) < det.thresh
    assert det.metric(led_on) > det.thresh


def test_threshold_floor_on_static_scene():
    det = ChangeDetector([np.full((5, 5), 80, np.float32)] * 10)
    assert det.thresh == MIN_DELTA
    assert det.metric(np.full((5, 5), 82, np.float32)) < det.thresh


def test_stats():
    s = stats([10, 20, 30, 40, 50])
    assert s["n"] == 5
    assert s["median_ms"] == 30
    assert s["min_ms"] == 10 and s["max_ms"] == 50
    assert s["p95_ms"] == pytest.approx(48)
    assert stats([]) == {"n": 0}
