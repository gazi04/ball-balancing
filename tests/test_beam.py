import csv
import json
import time

import pytest

from ball_balancing.beam import Recorder, demo_sensor, push_config, save_plot
from ball_balancing.config import DEFAULT_CONFIG
from ball_balancing.link import FakeESP, Link


@pytest.fixture
def beam():
    return json.loads(json.dumps(DEFAULT_CONFIG["beam"]))  # fresh copy per test


@pytest.fixture
def fake_link(beam):
    lk = Link("fake", fake=FakeESP(sensor=demo_sensor(beam["d_center_mm"])))
    yield lk
    lk.close()


def test_push_config_all_ok(fake_link, beam):
    done = push_config(fake_link, beam)
    assert [c.split()[0] for c, _ in done] == ["S", "I", "N", "K", "F", "G", "T"]
    assert all(r.startswith("OK") for _, r in done)


def test_push_config_rejects_bad_value(beam):
    beam["filter"]["median_n"] = 9  # firmware allows 1..7
    lk = Link("fake")
    try:
        with pytest.raises(RuntimeError, match="F 9"):
            push_config(lk, beam)
    finally:
        lk.close()


def test_recorder_writes_run_files(fake_link, beam, tmp_path):
    push_config(fake_link, beam)
    rec = Recorder(fake_link, tmp_path, beam["filter"]["period_ms"])
    rec.send("T 20")
    end = time.perf_counter() + 1.0
    while time.perf_counter() < end:
        rec.poll()
        time.sleep(0.02)
    rec.poll()
    rec.close()

    rows = list(csv.DictReader(open(tmp_path / "telemetry.csv")))
    assert list(rows[0]) == ["t_s", "t_ms", "dist_mm", "x_mm", "v_mm_s", "u_deg", "flags"]
    assert len(rows) >= 25
    events = list(csv.reader(open(tmp_path / "events.csv")))
    assert ["tx", "T 20"] == events[1][1:] and ["rx", "OK T 20.0"] in [e[1:] for e in events]

    s = rec.summary()
    assert s["loop"]["rate_hz"] == pytest.approx(1000 / beam["filter"]["period_ms"], rel=0.02)
    assert s["loop"]["missing"] == 0
    assert s["sensor"]["valid_n"] > 0 and s["sensor"]["enabled_frac"] == 0.0

    save_plot(tmp_path / "plot.png", rec.rows, beam, "test")
    assert (tmp_path / "plot.png").stat().st_size > 0


def test_demo_sensor_is_seeded():
    a, b = demo_sensor(105.0, seed=1), demo_sensor(105.0, seed=1)
    assert [a(t / 10) for t in range(20)] == [b(t / 10) for t in range(20)]
