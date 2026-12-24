import time

import pytest

from ball_balancing.controllers import PID, BeamLoop
from ball_balancing.filters import BeamFilter
from ball_balancing.link import FW_VERSION, Link


@pytest.fixture
def link():
    lk = Link("fake")
    yield lk
    lk.close()


def test_handshake_reads_version(link):
    assert link.version == FW_VERSION


def test_ping(link):
    t_send = link.send("?")
    t_recv, text = link.expect("PONG")
    assert text.startswith("PONG ") and text.endswith(FW_VERSION)
    assert t_recv >= t_send


@pytest.mark.parametrize(
    "cmd, reply",
    [
        ("T -12.5", "OK T -12.5"),
        ("G 0.03 0.01 0.02", "OK G 0.0300 0.0100 0.0200 5.00 2.00 20.0"),
        ("G 0.03 0.01 0.02 4 1.5 15", "OK G 0.0300 0.0100 0.0200 4.00 1.50 15.0"),
        ("G 0.03 0.01", "ERR bad: G 0.03 0.01"),
        ("N 92.5", "OK N 92.5"),
        ("N 200", "ERR bad: N 200"),
        ("K 0.17 -1 6 148", "OK K 0.1700 -1 6.00 148.0"),
        ("K 0.17 2 6 148", "ERR bad: K 0.17 2 6 148"),
        ("F 5 40 20 400 30", "OK F 5 40.0 20.0 400.0 30"),
        ("F 8 40 20 400 30", "ERR bad: F 8 40 20 400 30"),
        ("F 3 40 20 400 10", "ERR bad: F 3 40 20 400 10"),
        ("A 200", "OK A 180.0"),
        ("C", "OK C"),
        ("SWEEP", "OK SWEEP"),
        ("T abc", "ERR bad: T abc"),
        ("bogus", "ERR unknown: bogus"),
    ],
)
def test_replies(link, cmd, reply):
    link.send(cmd)
    _, text = link.lines.get(timeout=1.0)
    assert text == reply


def test_calibration_commands_rejected_while_enabled(link):
    for cmd, reply in [("E", "OK E"), ("A 90", "ERR busy: A"), ("C", "ERR busy: C"),
                       ("SWEEP", "ERR busy: SWEEP"), ("R 150", "ERR busy: R"), ("S", "OK S"),
                       ("A 90", "OK A 90.0")]:
        link.send(cmd)
        assert link.lines.get(timeout=1.0)[1] == reply


def test_replay_matches_python_beamloop(link):
    """What the parity test does against the real firmware, here against FakeESP."""
    link.send("G 0.03 0.005 0.025 5 2 20")
    link.send("K 0.15 1 5 150")
    link.send("T 10")
    for _ in range(3):
        link.lines.get(timeout=1.0)
    ref = BeamLoop(PID(0.03, 0.005, 0.025, tilt_max_deg=5.0), BeamFilter(), 150.0, 10.0)
    for d in [150, 152, 155, -1, 160, 400.5, 230, 165, 170, 172]:
        link.send(f"R {d} 30")
        _, text = link.expect("RD")
        flags = ref.step(d, 0.030)
        _, dist, x, v, u, f = text.split()
        assert int(f) == flags
        assert float(x) == pytest.approx(ref.x, abs=1e-3)
        assert float(v) == pytest.approx(ref.v, abs=1e-3)
        assert float(u) == pytest.approx(ref.u, abs=1e-4)


def test_expect_times_out(link):
    assert link.expect("PONG", timeout=0.1) is None


def test_parse_d():
    from ball_balancing.link import parse_d

    assert parse_d("D 120 -1.0 2.50 -3.10 0.125 17") == {
        "t_ms": 120, "dist_mm": -1.0, "x_mm": 2.5, "v_mm_s": -3.1, "u_deg": 0.125, "flags": 17}
    for bad in ("D 120 1 2", "D x 1 2 3 4 5", "OK T 1", ""):
        assert parse_d(bad) is None


def test_fake_without_sensor_sends_no_telemetry(link):
    assert link.expect("D", timeout=0.2) is None


def test_fake_telemetry_period_and_watchdog():
    from ball_balancing.link import FakeESP, parse_d

    lk = Link("fake", fake=FakeESP(sensor=lambda t: -1.0))  # never an echo
    try:
        stopped = [parse_d(lk.expect("D")[1]) for _ in range(5)]
        assert all(d["flags"] == 1 for d in stopped)  # invalid, not enabled
        assert [b["t_ms"] - a["t_ms"] for a, b in zip(stopped, stopped[1:])] == [30] * 4
        lk.send("E")
        assert lk.expect("OK")[1] == "OK E"
        t_on = parse_d(lk.expect("D")[1])["t_ms"]
        time.sleep(0.35)
        late = [parse_d(t) for _, t in list(_drain(lk)) if t.startswith("D ")]
        late = [d for d in late if d["t_ms"] - t_on > 240]
        assert late and all(d["flags"] == 1 | 8 | 16 for d in late)
    finally:
        lk.close()


def _drain(lk):
    while not lk.lines.empty():
        yield lk.lines.get_nowait()


def test_camera_source_over_the_link():
    """M lines through the real Link: answered by D, refused with the wrong source."""
    lk = Link("fake")
    try:
        lk.send("M 150")
        assert lk.expect("ERR")[1] == "ERR source: M"
        lk.send("I 1")
        assert lk.expect("OK")[1] == "OK I 1"
        lk.send("M 172.5")
        d = lk.expect("D")[1].split()
        assert d[2:4] == ["172.5", "22.50"] and int(d[6]) & 1 == 0
        silent = lk.expect("D", timeout=0.5)[1].split()  # nothing sent: the board reports it
        assert silent[2] == "-1.0" and int(silent[6]) == 1 | 32
    finally:
        lk.close()
