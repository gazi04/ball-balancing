import json
import math
import threading
import time

import numpy as np
import pytest

from ball_balancing import calib
from ball_balancing.beam import Calibrator, Recorder, ball_plant, push_config
from ball_balancing.config import DEFAULT_CONFIG
from ball_balancing.link import FakeESP, Link

K_PP = 3 / 5 * calib.G_MM_S2


# ---------------------------------------------------------------- pure math
def test_fit_accel_exact():
    t = np.linspace(0, 1, 30)
    x = 5 + 10 * t + 0.5 * 120 * t**2
    f = calib.fit_accel(t + 7.0, x)  # offset time base must not matter
    assert f["a"] == pytest.approx(120) and f["v0"] == pytest.approx(10) and f["x0"] == pytest.approx(5)
    assert calib.fit_accel(t[:5], x[:5]) is None


def test_tilt_from_accel_roundtrip():
    a = K_PP * math.sin(math.radians(1.5))
    assert calib.tilt_from_accel(a) == pytest.approx(1.5)
    assert calib.tilt_from_accel(-a, "pingpong") == pytest.approx(-1.5)
    assert calib.tilt_from_accel(1e9) == pytest.approx(90)  # clipped, no domain error


@pytest.mark.parametrize("sign", [1, -1])
def test_sign_and_ratio(sign):
    ratio, delta = 0.16, 5.0
    a = K_PP * math.sin(math.radians(sign * ratio * delta))
    r = calib.sign_and_ratio(a, delta)
    assert r["sign"] == sign and r["ratio"] == pytest.approx(ratio)
    assert calib.sign_and_ratio(a, -delta)["sign"] == -sign


def test_average_steps_cancels_neutral_offset():
    ratio, sign, offset_servo = 0.17, -1, 3.0  # true neutral is 3 servo deg above the guess
    acc = lambda d: K_PP * math.sin(math.radians(sign * (d - offset_servo) * ratio))
    both = calib.average_steps([{"delta": 5, "a": acc(5)}, {"delta": -5, "a": acc(-5)}])
    r = calib.sign_and_ratio(both["a_step"], both["delta"])
    assert r["sign"] == sign and r["ratio"] == pytest.approx(ratio, rel=1e-3)
    corr = calib.neutral_correction(both["a_offset"], ratio, sign)
    assert corr == pytest.approx(offset_servo, rel=1e-3)
    assert calib.average_steps([{"delta": 5, "a": 1.0}]) is None


def test_neutral_correction_direction():
    # ball accelerates toward +x -> +x end is down -> servo must move by -sign*tilt/ratio
    a = K_PP * math.sin(math.radians(0.5))
    assert calib.neutral_correction(a, 0.1, 1) == pytest.approx(-5)
    assert calib.neutral_correction(a, 0.1, -1) == pytest.approx(5)


def test_fit_accel_ignores_unflagged_spikes():
    """Raw spikes that the firmware median absorbed (not flagged) must not bend the fit."""
    rng = np.random.default_rng(1)
    t = np.arange(0, 0.8, 0.03)
    x = 3.0 + 10.0 * t + 0.5 * 120.0 * t**2 + rng.normal(0, 2.0, t.size)
    x[[4, 11, 19]] = [180.0, -40.0, 230.0]
    f = calib.fit_accel(t, x)
    assert 3 <= f["rejected"] <= 4 and f["a"] == pytest.approx(120.0, rel=0.1) and f["rms"] < 3.0
    assert abs(calib.fit_accel(t, x, reject=False)["a"] - 120.0) > 20  # what it was before (30 % off)


def test_motion_window_single_spike_near_end_does_not_stop():
    rows = [{"t_ms": 1000 + 30 * i, "dist_mm": 105 + 2 * i, "flags": 0} for i in range(40)]
    rows[12]["dist_mm"] = 290.0  # one spike beyond the end margin
    t, x = calib.motion_window(rows, 1000, 105, (30, 300), (-70, 150), skip_s=0.15)
    assert len(x) == 40 - 5 - 1 and 185.0 not in x  # only the spike is dropped


def test_robust_mean_drops_no_echo_and_outliers():
    m = calib.robust_mean([-1, 100, 101, 99, 100, 250, -1])
    assert m["mean_mm"] == pytest.approx(100) and m["n"] == 4 and m["rejected"] == 1
    assert calib.robust_mean([-1, -1]) is None


def test_motion_window_skips_start_and_stops_at_end():
    rows = [{"t_ms": 1000 + 30 * i, "dist_mm": 105 + 5 * i, "flags": 0} for i in range(40)]
    rows[10]["flags"] = calib.F_INVALID
    t, x = calib.motion_window(rows, 1000, 105, (30, 300), (-70, 150), skip_s=0.15)
    assert t[0] == pytest.approx(1.15)          # 150 ms skipped
    assert 1.3 not in t                          # invalid row dropped
    assert x.max() <= 150 - 15 and len(x) < 40   # stopped before the end


# ---------------------------------------------------------------- Calibrator on the fake plant
@pytest.fixture
def setup(tmp_path):
    beam = json.loads(json.dumps(DEFAULT_CONFIG["beam"]))
    fake = FakeESP()
    plant = ball_plant(fake, beam)  # beam.sim noise, outliers, dropouts; truth: neutral 93, ratio 0.17, sign -1
    fake.sensor = plant
    link = Link("fake", fake=fake)
    push_config(link, beam)
    rec = Recorder(link, tmp_path, beam["filter"]["period_ms"])
    stop = threading.Event()

    def poll():
        while not stop.is_set():
            rec.poll()
            time.sleep(0.02)

    th = threading.Thread(target=poll, daemon=True)
    th.start()
    lines = []
    conf = tmp_path / "config.json"
    conf.write_text(json.dumps({"serial_port": "fake"}))
    cal = Calibrator(rec, beam, conf, out=lines.append, plant=plant)
    time.sleep(0.1)
    yield cal, plant, lines, conf, fake
    stop.set()
    th.join()
    rec.close()
    link.close()


def test_full_calibration_finds_the_plant(setup):
    cal, plant, lines, conf, fake = setup
    truth = plant.truth

    # step both ways at the wrong neutral (90): sign + ratio, and the neutral offset
    plant.place(0)
    cal.handle(":step 5 0.8")
    plant.place(0)
    cal.handle(":step -5 0.8")
    assert cal.cal["sign"] == truth["sign"]
    assert cal.cal["linkage_ratio"] == pytest.approx(truth["linkage_ratio"], rel=0.08)
    assert fake.servo_deg == pytest.approx(90)  # servo back at neutral after each step
    assert fake.sign == truth["sign"]           # pushed to the ESP with K
    assert any(":neutral 9" in l for l in lines)

    # drift at the wrong neutral -> suggests ~93
    plant.place(0)
    cal.handle(":drift 2.0")  # the default; 1 s is too short for ±0.6° at 2 mm noise
    sug = [l for l in lines if "suggest neutral" in l][-1]
    assert float(sug.split("suggest neutral ")[1].split()[0]) == pytest.approx(truth["neutral_deg"], abs=0.6)

    # set neutral, then d_center with the ball resting at the pivot
    cal.handle(f":neutral {truth['neutral_deg']}")
    assert fake.neutral == truth["neutral_deg"]
    time.sleep(0.3)  # let the servo (lag + rate limit) reach the new neutral before placing the ball
    plant.place(0)
    cal.handle(":center 0.8")
    assert cal.cal["d_center_mm"] == pytest.approx(cal.beam["d_center_mm"], abs=1.5)

    cal.handle(":save")
    saved = json.loads(conf.read_text())
    assert saved["serial_port"] == "fake"
    assert set(saved["beam"]) == {"sign", "linkage_ratio", "neutral_deg", "d_center_mm"}
    assert saved["beam"]["neutral_deg"] == truth["neutral_deg"]
    assert cal.cal == {}


def test_inclinometer_ratio_and_errors(setup):
    cal, plant, lines, conf, fake = setup
    cal.handle(":ratio 10 -1.6")
    assert cal.cal == {"sign": -1, "linkage_ratio": 0.16}
    assert fake.sign == -1 and fake.ratio == pytest.approx(0.16)
    cal.handle(":step 50")
    assert "step must be" in lines[-1]
    cal.handle(":nope")
    assert "unknown" in lines[-1]
    cal.handle(":step x")
    assert "bad number" in lines[-1]
    cal.handle(":neutral")
    assert "wrong arguments" in lines[-1]


def test_refuses_while_enabled(setup):
    cal, plant, lines, conf, fake = setup
    cal.rec.send("E")
    time.sleep(0.2)
    cal.handle(":step 5")
    assert "refused" in lines[-1]
    cal.rec.send("S")
