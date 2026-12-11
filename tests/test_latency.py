import pytest

from ball_balancing.latency import run_serial, stats
from ball_balancing.link import Link


def test_stats():
    s = stats([10, 20, 30, 40, 50])
    assert s["n"] == 5
    assert s["median_ms"] == 30
    assert s["min_ms"] == 10 and s["max_ms"] == 50
    assert s["p95_ms"] == pytest.approx(48)
    assert stats([]) == {"n": 0}


def test_run_serial_against_fake_esp():
    link = Link("fake")
    rows = []
    try:
        run_serial(link, 5, rows)
    finally:
        link.close()
    assert [r["ping"] for r in rows] == [1, 2, 3, 4, 5]
    assert all(r["rtt_ms"] is not None and r["rtt_ms"] >= 0 for r in rows)
