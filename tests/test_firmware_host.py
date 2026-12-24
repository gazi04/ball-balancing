"""The real sketches, compiled for the laptop (tests/host), against FakeESP line by line.

FakeESP is a second implementation, so on its own it cannot show a bug in the firmware. Not
covered here: the board itself (serial, timers, 16-bit int, servo) -> tests/hw.
"""

import shutil
import subprocess

import numpy as np
import pytest

from ball_balancing.config import DEFAULT_CONFIG, REPO_ROOT
from ball_balancing.controllers import F_ENABLED, F_INVALID, F_OUTLIER, F_SILENT, F_WATCHDOG
from ball_balancing.link import FW_VERSION, FakeESP, beam_commands

HOST = REPO_ROOT / "tests" / "host"
SKETCHES = {"uno": "ball_balancing_uno", "esp8266": "ball_balancing"}
pytestmark = pytest.mark.skipif(shutil.which("g++") is None, reason="needs g++")

SETUP = ["K 0.15 1 8 150", "F 3 50 30 280 30", "G 0.0367 0.01 0.029 5 2 20", "I 1"]


@pytest.fixture(scope="module", params=SKETCHES)
def board(request, tmp_path_factory):
    name = SKETCHES[request.param]
    exe = tmp_path_factory.mktemp("fw") / name
    subprocess.run(["g++", "-std=c++17", "-O1", f"-I{HOST}",
                    f'-DSKETCH="{REPO_ROOT}/firmware/{name}/{name}.ino"',
                    str(HOST / "run.cpp"), "-o", str(exe)], check=True)

    def run(script, end_s):
        """script: [(t_s, line)] -> (lines [(t_s, text)], servo [(t_s, us)])"""
        text = "".join(f"{round(t * 1e6)} {line}\n" for t, line in [*script, (end_s, "=end")])
        out = subprocess.run([str(exe)], input=text, capture_output=True, text=True,
                             check=True, timeout=30).stdout
        lines, servo = [], []
        for row in out.splitlines():
            t, body = row.split(" ", 1)
            if body.startswith("SERVO "):
                servo.append((int(t) / 1e6, int(body.split()[1])))
            else:
                lines.append((int(t) / 1e6, body))
        return lines, servo

    return run


def fake_run(script, end_s):
    now = [0.0]
    servo = []
    fake = FakeESP(clock=lambda: now[0])
    us = lambda d: 500 + int(np.floor(1900 * min(max(d, 0), 180) / 180 + 0.5))
    fake.servo_listener = lambda t, d: servo.append((t, us(d)))
    for t, line in script:
        now[0] = t
        fake.write((line + "\n").encode())
    now[0] = end_s
    fake.tick_due()
    lines = []
    while not fake._out.empty():
        lines.append(fake._out.get_nowait().decode().strip())
    return lines, servo


def d_rows(lines):
    return [[float(v) for v in text.split()[1:]] for text in lines if text.startswith("D ")]


def assert_same(board, script, end_s):
    """Same lines in the same order; numbers within float32 rounding, times within 1 ms."""
    real, real_servo = board(script, end_s)
    fake, fake_servo = fake_run(script, end_s)
    real = [text for t, text in real]
    assert len(real) == len(fake), (real[-5:], fake[-5:])
    for a, b in zip(real, fake):
        if not a.startswith("D "):
            assert a.replace(a.split()[1], "", 1) == b.replace(b.split()[1], "", 1) if (
                a.startswith("PONG")) else a == b
            continue
        x, y = d_rows([a])[0], d_rows([b])[0]
        # silent samples: the simulated loop is 0.1 ms late each time, which adds up
        late = 10 if int(x[5]) & F_SILENT else 1
        assert abs(x[0] - y[0]) <= late and x[1] == y[1] and x[5] == y[5], (a, b)
        assert x[2:5] == pytest.approx(y[2:5], abs=0.03), (a, b)
    last = lambda s: s[-1][1]
    assert abs(last(real_servo) - last(fake_servo)) <= 1
    return d_rows(real), real_servo


def stream(t0, t1, pos, seed=None, period=1 / 30):
    """M lines at 30 fps; pos(t) in mm. With a seed: 2 ms arrival jitter."""
    rng = np.random.default_rng(seed)
    out, t = [], t0
    while t < t1:
        at = t + (rng.uniform(0, 0.004) if seed is not None else 0)
        out.append((round(at, 6), f"M {pos(t):.1f}"))
        t += period
    return out


def start(*more):
    return [(0.010 + 0.002 * i, c) for i, c in enumerate([*SETUP, *more])]


def test_replies(board):
    script = ["?", "I 1", "I 2", "I", "M", "M 1 2", "M abc", "I 0", "M 100", "I 1", "E", "I 0", "R 100",
              "S", "I 0", *beam_commands(DEFAULT_CONFIG["beam"]), "R 150 30", "bogus", "T abc"]
    script = [(0.005 + 0.0002 * i, c) for i, c in enumerate(script)]
    lines, _ = board(script, 0.012)
    texts = [t for _, t in lines]
    assert texts[0] == f"READY {FW_VERSION}"
    for want in ("OK I 1", "ERR bad: I 2", "ERR bad: M", "ERR bad: M abc", "ERR source: M", "ERR busy: I"):
        assert want in texts
    assert_same(board, script, 0.012)


@pytest.mark.parametrize("seed", range(4))
def test_balancing_stream(board, seed):
    rng = np.random.default_rng(100 + seed)

    def pos(t):
        if 3.0 < t < 3.09:  # three wrong detections in a row: the median lets them through
            return 275.0
        r = rng.random()
        if r < 0.05:
            return -1.0 if r < 0.035 else rng.uniform(0, 400)
        return 150 + 50 * np.cos(4 * t) + rng.normal(0, 1)

    rows, servo = assert_same(board, [*start("E"), *stream(0.03, 6.0, pos, seed)], 6.02)
    assert len(rows) >= 178 and len(servo) > 150
    assert not any(int(r[5]) & F_SILENT for r in rows)
    assert any(int(r[5]) & F_OUTLIER for r in rows) and any(int(r[5]) & F_INVALID for r in rows)


def test_one_lost_frame_is_not_silence(board):
    s = [m for i, m in enumerate(stream(0.03, 2.0, lambda t: 150, seed=1)) if i % 5]
    rows, _ = assert_same(board, [*start("E"), *s], 2.0)
    assert not any(int(r[5]) & (F_SILENT | F_INVALID) for r in rows)


def test_silent_laptop_levels_the_beam_after_200_ms(board):
    script = [*start("E"), *stream(0.03, 1.0, lambda t: 190)]
    t_last = script[-1][0]
    rows, servo = assert_same(board, script, 2.0)
    t_level, us = servo[-1]
    assert us == 1450  # neutral 90 deg
    assert 0.200 <= t_level - t_last <= 0.203
    after = [int(r[5]) for r in rows if r[0] / 1000 > t_level + 0.01]
    assert after and all(f == F_INVALID | F_WATCHDOG | F_ENABLED | F_SILENT for f in after)


def test_ball_not_found_levels_too_but_is_not_silent(board):
    script = [*start("E"), *stream(0.03, 1.0, lambda t: 190), *stream(1.03, 2.0, lambda t: -1)]
    rows, servo = assert_same(board, script, 2.0)
    assert servo[-1][1] == 1450 and 1.195 < servo[-1][0] < 1.24
    assert not any(int(r[5]) & F_SILENT for r in rows)


@pytest.mark.parametrize("gap", ["silent", "not found"])
def test_no_kick_when_the_ball_comes_back(board, gap):
    script = [*start("E"), *stream(0.03, 1.0, lambda t: 150)]
    if gap == "not found":
        script += stream(1.03, 5.99, lambda t: -1)
    rows, _ = assert_same(board, [*script, *stream(6.03, 6.4, lambda t: 165)], 6.4)
    back = [abs(r[4]) for r in rows if r[0] >= 6029]
    assert 0.5 < max(back) < 0.7  # P part 0.55 deg; firmware 1.0 gave 7.6


def test_ultrasonic_still_works(board):
    script = [(0.01, "=dist 150"), *[(0.012 + 0.002 * i, c) for i, c in enumerate(SETUP[:3])],
              (0.03, "E"), (1.0, "=dist -1"), (2.0, "=dist 165")]
    lines, servo = board(script, 2.5)
    rows = d_rows([t for _, t in lines])
    assert len(rows) == pytest.approx(2.5 / 0.030, abs=3)
    assert all(abs(r[1] - 150) < 0.3 for r in rows if 60 < r[0] < 1000)
    lost = [int(r[5]) for r in rows if 1300 < r[0] < 2000]
    assert lost and all(f == F_INVALID | F_WATCHDOG | F_ENABLED for f in lost)
    assert max(abs(r[4]) for r in rows if r[0] > 2050) < 0.7
    # I 1 stops the trigger; I 0 brings the echo back
    lines, _ = board([(0.01, "=dist 150"), (0.1, "I 1"), (1.0, "I 0")], 1.5)
    rows = d_rows([t for _, t in lines])
    assert all(r[1] == -1 and int(r[5]) & F_SILENT for r in rows if 110 < r[0] < 1000)
    assert all(abs(r[1] - 150) < 0.3 for r in rows if r[0] > 1035)


def test_micros_wrap(board):
    """micros() overflows after 71.6 min: no false silence, no lost samples."""
    t0 = 2**32 / 1e6 - 1.0
    script = [(0.01, "I 1"), (t0 - 0.05, "E"), *stream(t0, t0 + 2.0, lambda t: 150)]
    lines, servo = board(script, t0 + 2.0)
    rows = [r for r in d_rows([t for _, t in lines]) if r[0] / 1000 > t0 - 0.002]
    assert len(rows) >= 60 and all(int(r[5]) == F_ENABLED for r in rows)
