"""DelayLine, the FakeESP clock and the plant-backed fake ball (digital twin plan T3, TW-D7)."""

import json

import numpy as np
import pytest

from ball_balancing.beam import ball_plant
from ball_balancing.config import DEFAULT_CONFIG
from ball_balancing.link import FW_VERSION, FakeESP, parse_d
from ball_balancing.sim.model import DelayLine


# ---------------------------------------------------------------- DelayLine
def test_delay_line_holds_init_then_delays():
    d = DelayLine(1, 0.020, init=90.0)
    assert d.at(0.0)[0] == 90.0
    d.push(0.100, 100.0)
    assert d.at(0.119)[0] == 90.0
    assert d.at(0.120)[0] == 100.0  # exactly at send time + delay
    d.push(0.130, 95.0)
    assert d.at(0.149)[0] == 100.0 and d.at(0.150)[0] == 95.0


def test_delay_line_gaps_same_time_and_pruning():
    d = DelayLine(1, 0.010)
    d.push(0.0, 1.0)
    d.push(0.0, 2.0)  # same time: the later one wins
    d.push(0.5, 3.0)  # long gap: value held
    assert d.at(0.3)[0] == 2.0
    d.push(0.6, 4.0)
    assert d.at(0.7)[0] == 4.0
    assert len(d.times) == 1  # entries before the current one were dropped
    with pytest.raises(ValueError):
        d.push(0.2, 5.0)


def test_delay_line_per_column_delay():
    d = DelayLine(3, np.array([0.0, 0.02, 0.05]), init=0.0)
    d.push(0.1, [1.0, 2.0, 3.0])
    np.testing.assert_array_equal(d.at(0.13), [1.0, 2.0, 0.0])
    np.testing.assert_array_equal(d.at(0.15), [1.0, 2.0, 3.0])


# ---------------------------------------------------------------- FakeESP clock
class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def _beam(**sim):
    beam = json.loads(json.dumps(DEFAULT_CONFIG["beam"]))
    beam["sim"].update(sim)
    return beam


def _lines(fake):
    out = []
    while not fake._out.empty():
        out.append(fake._out.get_nowait().decode().strip())
    return out


def test_simulated_clock_drives_ticks_without_real_time():
    clk = Clock()
    fake = FakeESP(sensor=lambda t: 105.0, clock=clk)
    assert _lines(fake) == [f"READY {FW_VERSION}"]
    clk.t = 0.995
    fake.tick_due()
    d = [parse_d(l) for l in _lines(fake)]
    assert [r["t_ms"] for r in d] == [30 * i for i in range(34)]  # 0 .. 990 ms
    fake.write(b"?\n")
    assert _lines(fake) == [f"PONG 995 {FW_VERSION}"]


def test_servo_listener_gets_board_times():
    clk, got = Clock(), []
    fake = FakeESP(sensor=lambda t: -1.0, clock=clk)
    fake.servo_listener = lambda t, deg: got.append((round(t, 3), deg))
    clk.t = 0.5
    fake.write(b"A 100\n")
    assert got[-1] == (0.5, 100.0)
    fake.write(b"S\n")
    assert got[-1] == (0.5, 90.0)


def test_ticks_run_before_a_command():
    clk = Clock()
    fake = FakeESP(sensor=lambda t: 105.0, clock=clk)
    _lines(fake)
    clk.t = 0.1
    fake.write(b"T 0\n")
    out = _lines(fake)
    assert [l.split()[0] for l in out] == ["D", "D", "D", "D", "OK"]  # 0, 30, 60, 90 ms, then OK


# ---------------------------------------------------------------- plant-backed ball
def test_tilt_follows_servo_step_with_delay_and_lag():
    delay, tau = 0.020, 0.030
    beam = _beam(delay_ms=delay * 1000, servo_tau_s=tau, servo_frame_ms=0.0,
                 noise_mm=0.0, outlier_rate=0.0, dropout_rate=0.0)
    clk = Clock()
    fake = FakeESP(clock=clk)  # servo starts at 90
    plant = ball_plant(fake, beam, neutral=90.0, ratio=0.17, sign=-1)
    plant.advance(0.0)
    clk.t = 0.1
    plant.advance(0.1)
    fake.write(b"A 100\n")  # +10 servo deg at t = 0.1 -> tilt -1.7 deg in the end
    t, tilt = [], []
    for i in range(1, 201):
        ti = 0.1 + i * 0.002
        plant.advance(ti)
        t.append(ti)
        tilt.append(plant.state["tilt"])
    t, tilt = np.array(t), np.array(tilt)
    before = t < 0.1 + delay
    assert np.all(tilt[before] == 0.0)  # nothing before the delay is over
    assert tilt[t > 0.1 + delay + 0.003][0] < 0.0  # moves right after
    i_tau = np.argmin(np.abs(t - (0.1 + delay + tau)))
    assert tilt[i_tau] / -1.7 == pytest.approx(1 - np.exp(-1), abs=0.06)  # first-order lag
    assert tilt[-1] == pytest.approx(-1.7, abs=1e-3)
    assert plant.state["v"] < 0.0  # ball rolls toward -x (far end up)


def test_plant_sensor_noise_outliers_dropouts():
    beam = _beam(noise_mm=2.0, outlier_rate=0.05, dropout_rate=0.05)
    fake = FakeESP(clock=Clock())
    plant = ball_plant(fake, beam, neutral=90.0, seed=3)
    d = np.array([plant(i * 0.03) for i in range(4000)])
    assert np.mean(d == -1.0) == pytest.approx(0.05, abs=0.012)
    good = d[np.abs(d - beam["d_center_mm"]) < 10]
    assert np.std(good) == pytest.approx(2.0, rel=0.1)
    assert np.mean((d != -1.0) & (np.abs(d - beam["d_center_mm"]) >= 10)) > 0.03  # outliers
    assert plant.truth["noise_mm"] == 2.0 and plant.truth["sign"] == -1


def test_plant_is_deterministic_with_a_simulated_clock():
    def session():
        clk = Clock()
        fake = FakeESP(clock=clk)
        fake.sensor = ball_plant(fake, _beam(), seed=7)
        out = []
        for i, line in enumerate([b"A 96\n", b"A 84\n", b"S\n"]):
            clk.t = 0.4 * (i + 1)
            fake.write(line)
            out += _lines(fake)
        return out

    a, b = session(), session()
    assert a == b and sum(l.startswith("D ") for l in a) == 41  # 0 .. 1200 ms


def test_ball_stops_at_travel_end_and_rolls_back():
    beam = _beam(noise_mm=0.0, outlier_rate=0.0, dropout_rate=0.0, servo_frame_ms=0.0)
    clk = Clock()
    fake = FakeESP(clock=clk)
    plant = ball_plant(fake, beam, neutral=90.0, sign=-1)
    plant.advance(0.0)
    fake.write(b"A 80\n")  # far end down: ball runs to +x
    plant.advance(3.0)
    assert plant.state["x"] == beam["travel_mm"][1] and plant.state["v"] == 0.0
    fake.write(b"A 100\n")
    plant.advance(3.5)
    assert plant.state["x"] < beam["travel_mm"][1]
