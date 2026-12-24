"""Bench test of firmware v1.1 on the real board (plan §7 "Firmware tests").

Same test for both sketches (same protocol): Arduino Uno (`firmware/ball_balancing_uno`,
first choice) or ESP8266 NodeMCU (`firmware/ball_balancing`, fallback). Run manually with
the board connected (skipped otherwise):

    BB_PORT=/dev/ttyUSB0 uv run pytest tests/hw -v -s    # Uno (CH340 clone; genuine Uno: /dev/ttyACM0) or NodeMCU

Safe for the bench: the servo moves only a few degrees around 90 (C, A 95, N, SWEEP
±30°). Run it BEFORE the servo is linked to the beam, or with the push rod unhooked:
SWEEP ±30° servo is ±4.5° beam at ratio 0.15, but a wrong ratio could hit the ears.
Works with or without the HC-SR04 wired: sensor checks report what they see and only
assert what must hold either way.
"""

import os
import statistics
import time

import pytest

from ball_balancing.controllers import PID, BeamLoop
from ball_balancing.filters import BeamFilter
from ball_balancing.link import FW_VERSION, Link

PORT = os.environ.get("BB_PORT")
pytestmark = pytest.mark.skipif(not PORT, reason="set BB_PORT=/dev/ttyUSB0 to run on hardware")

F_INVALID, F_OUTLIER, F_CLAMP, F_WATCHDOG, F_ENABLED, F_SILENT = 1, 2, 4, 8, 16, 32
PERIOD_MS = 30  # firmware default loop period


@pytest.fixture(scope="module")
def link():
    lk = Link(PORT)  # opening resets the board; waits for READY
    yield lk
    lk.send("S")
    lk.close()


@pytest.fixture(autouse=True)
def stopped(link):
    """Every test starts stopped, with firmware defaults and an empty queue."""
    link.send("S")
    for cmd in ("I 0", "G 0.028 0 0.028 5 2 20", "K 0.15 1 5 150", "F 3 50 20 400 30", "T 0", "N 90"):
        link.send(cmd)
    time.sleep(0.2)
    link.drain()
    yield


def reply(link, timeout=1.0):
    """Next non-telemetry line (skips D lines)."""
    deadline = time.perf_counter() + timeout
    while (left := deadline - time.perf_counter()) > 0:
        try:
            _, text = link.lines.get(timeout=left)
        except Exception:
            break
        if not text.startswith("D "):
            return text
    return None


def telemetry(link, seconds):
    """Parsed D lines for `seconds`: list of (t_ms, dist, x, v, u, flags)."""
    out, end = [], time.perf_counter() + seconds
    while time.perf_counter() < end:
        got = link.expect("D", timeout=end - time.perf_counter())
        if got is None:
            break
        p = got[1].split()
        if len(p) == 7:
            out.append((int(p[1]), float(p[2]), float(p[3]), float(p[4]), float(p[5]), int(p[6])))
    return out


def test_version(link):
    assert link.version == FW_VERSION


def test_ping(link):
    link.send("?")
    got = link.expect("PONG", timeout=1.0)
    assert got is not None
    assert got[1].split()[2] == FW_VERSION


def test_telemetry_rate_and_flags(link):
    d = telemetry(link, 3.0)
    assert len(d) > 50, "too few D lines"
    gaps = [b[0] - a[0] for a, b in zip(d, d[1:])]
    late = sum(g > 1.5 * PERIOD_MS for g in gaps) / len(gaps)
    print(f"\n  D lines {len(d)}, period median {statistics.median(gaps)} ms, "
          f"min {min(gaps)}, max {max(gaps)}, late {late:.1%}")
    assert abs(statistics.median(gaps) - PERIOD_MS) <= 2
    assert late < 0.05
    assert all(not f & F_ENABLED for *_, f in d), "enabled bit set while stopped"
    for _, dist, *_, f in d:  # no echo <=> invalid flag
        if dist < 0:
            assert f & F_INVALID


def test_sensor_report(link):
    """Report only: what the HC-SR04 sees (no sensor -> all invalid)."""
    d = telemetry(link, 2.0)
    valid = [dist for _, dist, *_, f in d if not f & F_INVALID]
    print(f"\n  samples {len(d)}, valid {len(valid)} ({len(valid) / max(len(d), 1):.0%})")
    if len(valid) > 2:
        print(f"  dist mean {statistics.mean(valid):.1f} mm, sigma {statistics.stdev(valid):.2f} mm, "
              f"range {min(valid):.1f}..{max(valid):.1f}")


@pytest.mark.parametrize(
    "cmd, expected",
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
        ("A 95", "OK A 95.0"),
        ("C", "OK C"),
        ("T abc", "ERR bad: T abc"),
        ("I 1", "OK I 1"),
        ("I 2", "ERR bad: I 2"),
        ("M 100", "ERR source: M"),
        ("M abc", "ERR bad: M abc"),
        ("bogus", "ERR unknown: bogus"),
    ],
)
def test_replies(link, cmd, expected):
    link.send(cmd)
    assert reply(link) == expected


def test_sweep_is_non_blocking(link):
    link.send("SWEEP")
    t0 = time.perf_counter()
    d, done = [], None
    while time.perf_counter() - t0 < 4.0 and done is None:
        got = link.lines.get(timeout=4.0)[1]
        if got.startswith("D "):
            d.append(int(got.split()[1]))
        else:
            done = got
    took = time.perf_counter() - t0
    print(f"\n  SWEEP took {took:.2f} s, {len(d)} D lines meanwhile")
    assert done == "OK SWEEP"
    assert 1.5 < took < 3.0
    # ESP8266: each servo write blocks until the next 20 ms PWM frame, so during SWEEP every
    # other sample is skipped (gaps ~60 ms). Uno: writes do not block (gaps ~30 ms).
    # Fine while stopped either way; it must not stall.
    gaps = [b - a for a, b in zip(d, d[1:])]
    assert gaps and max(gaps) <= 3 * PERIOD_MS, "telemetry stalled during SWEEP"


def test_enabled_loop_rate_with_servo_writes(link):
    """Control path: one blocking servo write per valid sample must not cost loop rate.
    Needs valid echoes (sensor wired, target 30-300 mm away). Moves the servo: rod unhooked!"""
    if sum(not f & F_INVALID for *_, f in telemetry(link, 0.5)) < 10:
        pytest.skip("needs the HC-SR04 seeing a target")
    link.send("K 0.15 1 3 150")  # small tilt clamp: servo stays within ±20 deg of neutral
    link.send("E")
    d = telemetry(link, 3.0)
    link.send("S")
    gaps = [b[0] - a[0] for a, b in zip(d, d[1:])]
    late = sum(g > 1.5 * PERIOD_MS for g in gaps) / len(gaps)
    print(f"\n  enabled: period median {statistics.median(gaps)} ms, max {max(gaps)}, late {late:.1%}")
    assert abs(statistics.median(gaps) - PERIOD_MS) <= 2
    assert late < 0.05


def test_calibration_commands_rejected_while_enabled(link):
    link.send("E")
    assert reply(link) == "OK E"
    for cmd in ("A", "C", "SWEEP", "R", "I"):
        link.send({"A": "A 90", "I": "I 1"}.get(cmd, cmd))
        assert reply(link) == f"ERR busy: {cmd}"
    link.send("S")
    assert reply(link) == "OK S"
    link.send("A 90")
    assert reply(link) == "OK A 90.0"


def test_watchdog_levels_without_readings(link):
    """Needs no valid echo (sensor unplugged or pointing at nothing in range)."""
    if any(not f & F_INVALID for *_, f in telemetry(link, 0.5)):
        pytest.skip("sensor sees something in range; watchdog needs ~200 ms of invalid readings")
    link.send("E")
    d = telemetry(link, 0.6)
    link.send("S")
    t_on = d[0][0]
    # u in D stays the last computed value; the servo itself goes to neutral (check by eye).
    late = [f for t, *_, f in d if t - t_on > 260]
    assert late and all(f & F_WATCHDOG and f & F_ENABLED for f in late)


def test_replay_parity_with_python_beamloop(link):
    """D3 parity test: firmware filter + PID vs filters.BeamFilter + controllers.BeamLoop."""
    for cmd in ("G 0.03 0.005 0.025 5 2 20", "K 0.15 1 5 150", "T 10"):
        link.send(cmd)
        assert reply(link).startswith("OK")
    ref = BeamLoop(PID(0.03, 0.005, 0.025, tilt_max_deg=5.0), BeamFilter(), 150.0, 10.0)
    seq = [150, 152, 155, -1, 160, 400.5, 230, 165, 170, 172, 175, 171, 168, 30, 166, 164]
    worst = 0.0
    for dist in seq:
        link.send(f"R {dist} 30")
        got = link.expect("RD", timeout=1.0)
        assert got is not None, f"no RD for R {dist}"
        flags = ref.step(dist, 0.030)
        _, _, x, v, u, f = got[1].split()
        assert int(f) == flags
        assert float(x) == pytest.approx(ref.x, abs=1e-2)
        assert float(v) == pytest.approx(ref.v, abs=1e-1)
        worst = max(worst, abs(float(u) - ref.u))
    print(f"\n  parity: worst |u_fw - u_py| = {worst:.5f} deg")
    assert worst < 0.01  # plan D3 tolerance


# --- camera source (I 1 / M). No sensor and no camera needed; rod unhooked: the servo moves.


def send_positions(link, positions, period=1 / 30):
    """One M per frame period. Returns [(position, reply time in s or None, D fields or None)]."""
    out, due = [], time.perf_counter()
    for pos in positions:
        time.sleep(max(0.0, due - time.perf_counter()))
        due += period
        t0 = link.send(f"M {pos:.1f}")
        got = link.expect("D", timeout=0.025)
        out.append((pos, got and got[0] - t0, got and [float(v) for v in got[1].split()[1:]]))
    return out


def test_camera_stream_enabled(link):
    """300 frames at 30 fps while enabled: every position arrives intact and is answered."""
    for cmd in ("K 0.15 1 3 150", "I 1", "E"):  # 3 deg clamp: servo within +-20 deg of neutral
        link.send(cmd)
        assert reply(link).startswith("OK")
    out = send_positions(link, [150 + (i * 7 % 41) / 10 for i in range(300)])
    link.send("S")
    answered = [o for o in out if o[2]]
    ms = sorted(1000 * o[1] for o in answered)
    print(f"\n  M -> D: {len(answered)}/300 answered, median {statistics.median(ms):.1f} ms, "
          f"max {ms[-1]:.1f} ms")
    assert len(answered) >= 297
    assert all(d[1] == pytest.approx(pos, abs=0.051) for pos, _, d in answered), "corrupted position"
    assert all(int(d[5]) & F_ENABLED and not int(d[5]) & (F_SILENT | F_INVALID) for *_, d in answered)


def test_silent_laptop_trips_watchdog_and_recovers(link):
    for cmd in ("K 0.15 1 3 150", "I 1", "E"):
        link.send(cmd)
        assert reply(link).startswith("OK")
    t_last = send_positions(link, [160] * 15)[-1][2][0]
    d = telemetry(link, 0.6)  # no M: the board must level by itself (check the servo by eye)
    trip = next(t for t, *_, f in d if f & F_WATCHDOG)
    print(f"\n  watchdog {trip - t_last} ms after the last position")
    assert 195 <= trip - t_last <= 215
    assert all(f & F_SILENT for t, *_, f in d if t > trip)
    back = [o[2] for o in send_positions(link, [165] * 5) if o[2]]
    link.send("S")
    assert back and not int(back[-1][5]) & F_WATCHDOG
    assert max(abs(b[4]) for b in back) < 0.6  # position part 0.42 deg: no kick from a false speed
