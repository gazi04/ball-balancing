import csv
import json

import numpy as np
import pytest

from ball_balancing import sensor_report as sr
from ball_balancing.config import DEFAULT_CONFIG

OFFSET = 33.0  # reading = position - OFFSET (ball radius + sensor depth)
PERIOD = 30


def make_run(logs, stamp, note, dist, period_ms=PERIOD):
    d = logs / f"{stamp}_beam"
    d.mkdir(parents=True)
    (d / "meta.json").write_text(json.dumps({"tag": "beam", "note": note}))
    (d / "config.json").write_text(json.dumps({"beam": {"filter": {"period_ms": period_ms}}}))
    with open(d / "telemetry.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "t_ms", "dist_mm", "x_mm", "v_mm_s", "u_deg", "flags"])
        for i, v in enumerate(dist):
            w.writerow([i * period_ms / 1000, 1000 + i * period_ms, round(float(v), 1), 0, 0, 0, 0])
    return d


def good_test(logs, rng, noise=1.5, empty=None, roll=None):
    """A full, healthy sensor test: empty, six stills, roll, remove/replace."""
    n = 333
    make_run(logs, "20261220-160000", "empty beam",
             empty if empty is not None else np.full(n, 505.0) + rng.normal(0, 3, n))
    for i, (mark, pos) in enumerate(sr.MARKS_MM.items()):
        make_run(logs, f"20261220-1601{i:02d}", f"still {mark} {pos:.0f}mm",
                 pos - OFFSET + rng.normal(0, noise, n))
    if roll is None:
        path = np.concatenate([np.linspace(60, 266, 160), np.linspace(266, 60, 160)])
        roll = np.tile(path, 2) - OFFSET + rng.normal(0, 1, 640)
    make_run(logs, "20261220-160200", "slow roll", roll)
    rr = np.concatenate([np.full(60, 97.0), np.full(60, 505.0)] * 3)
    make_run(logs, "20261220-160300", "remove/replace", rr)


@pytest.fixture
def cfg():
    return json.loads(json.dumps(DEFAULT_CONFIG))


@pytest.fixture
def rng():
    return np.random.default_rng(0)


@pytest.mark.parametrize("note,key", [
    ("still P3 130mm", ("still", 130.0)),
    ("Still 95.5 mm", ("still", 95.5)),
    ("still P6", ("still", 266.0)),
    ("empty beam", ("empty", None)),
    ("slow roll", ("roll", None)),
    ("remove/replace", ("remove", None)),
    ("smoke test, empty beam", None),
    ("", None),
    ("random", None),
])
def test_classify(note, key):
    assert sr.classify(note) == key


def test_healthy_test_passes(tmp_path, cfg, rng):
    good_test(tmp_path, rng)
    rep = sr.analyse(sr.find_runs(tmp_path), cfg)
    assert rep["overall"] == "pass", rep["checks"]
    lin = rep["checks"]["linearity"]
    assert lin["slope"] == pytest.approx(1.0, abs=0.01)
    assert lin["offset_mean_mm"] == pytest.approx(OFFSET, abs=1)
    s = rep["suggested"]
    assert s["beam.d_center_mm"] == pytest.approx(130 - OFFSET, abs=1)
    assert s["beam.filter.min_mm"] == 20.0  # 27 - 10 clamped to the HC-SR04 minimum
    assert s["beam.filter.max_mm"] == pytest.approx(266 - OFFSET + 10, abs=2)
    assert s["beam.sim.noise_mm"] == pytest.approx(1.5, abs=0.3)
    assert rep["checks"]["remove_replace"]["transitions"] >= 4
    assert rep["checks"]["near_end"]["status"] == "usable"  # 27 mm < default gate 30 mm
    assert any("below the range gate" in n for n in rep["notes"])


def test_far_barrier_echo_is_not_the_ball(tmp_path, cfg, rng):
    """Empty V-channel reads the barrier, 28 mm (one ball diameter) beyond the ball at P6."""
    good_test(tmp_path, rng, empty=266 - OFFSET + 28 + rng.normal(0, 2, 333))
    rep = sr.analyse(sr.find_runs(tmp_path), cfg)
    assert rep["checks"]["empty_beam"]["status"] == "pass"
    assert rep["suggested"]["beam.filter.max_mm"] < rep["checks"]["empty_beam"]["median_echo_mm"] - 10


def test_noisy_sensor_grades(tmp_path, cfg, rng):
    good_test(tmp_path, rng, noise=5.0)
    rep = sr.analyse(sr.find_runs(tmp_path), cfg)
    assert rep["checks"]["noise"]["status"] == "usable"
    assert rep["overall"] == "usable"


def test_rail_echo_fails_empty_beam(tmp_path, cfg, rng):
    empty = np.full(333, 505.0)
    empty[::5] = 140.0  # 20 % short echoes
    good_test(tmp_path, rng, empty=empty)
    rep = sr.analyse(sr.find_runs(tmp_path), cfg)
    assert rep["checks"]["empty_beam"]["status"] == "fail"
    assert rep["overall"] == "fail"
    assert any("Empty-beam echo" in n for n in rep["notes"])


def test_roll_gap_detected(tmp_path, cfg, rng):
    path = np.concatenate([np.linspace(60, 266, 160), np.linspace(266, 60, 160)]) - OFFSET
    path[100:120] = -1  # 600 ms lost
    good_test(tmp_path, rng, roll=path)
    rep = sr.analyse(sr.find_runs(tmp_path), cfg)
    assert rep["checks"]["roll"]["longest_gap_ms"] == pytest.approx(600)
    assert rep["checks"]["roll"]["status"] == "fail"


def test_outliers_and_dropouts_counted():
    d = np.full(100, 100.0)
    d[:5] = -1     # 5 % no echo
    d[5:8] = 300   # 3 % outliers
    s = sr.still_stats(d)
    assert s["dropout_frac"] == pytest.approx(0.05)
    assert s["outlier_frac"] == pytest.approx(0.03)
    assert s["mean_mm"] == pytest.approx(100)
    assert s["std_mm"] == pytest.approx(0)


def test_latest_run_wins_and_since(tmp_path, cfg):
    make_run(tmp_path, "20261220-100000", "still P3 130mm", np.full(50, 80.0))
    make_run(tmp_path, "20261220-110000", "still P3 130mm", np.full(50, 97.0))
    make_run(tmp_path, "20261220-090000", "smoke test, empty beam", np.full(50, 500.0))
    runs = sr.find_runs(tmp_path)
    assert list(runs) == [("still", 130.0)]
    assert runs[("still", 130.0)]["dist"][0] == 97.0
    assert sr.find_runs(tmp_path, since="20261220-120000") == {}


def test_missing_runs_reported(tmp_path, cfg):
    make_run(tmp_path, "20261220-100000", "still P3 130mm", np.full(50, 97.0))
    rep = sr.analyse(sr.find_runs(tmp_path), cfg)
    assert rep["overall"] == "missing"
    assert any("Missing runs" in n for n in rep["notes"])


def test_main_writes_report_and_saves_only_suggested_keys(tmp_path, rng):
    logs = tmp_path / "logs"
    good_test(logs, rng)
    conf = tmp_path / "config.json"
    conf.write_text(json.dumps({"serial_port": "/dev/ttyUSB0", "beam": {"pid": {"kp": 0.07}}}))
    assert sr.main(["--logs", str(logs), "--config", str(conf), "--save"]) == 0
    out = next(logs.glob("*_sensor-report"))
    assert (out / "report.md").read_text().startswith("# Sensor test report")
    assert json.loads((out / "summary.json").read_text())["overall"] == "pass"
    assert (out / "plot.png").stat().st_size > 0
    saved = json.loads(conf.read_text())
    assert saved["serial_port"] == "/dev/ttyUSB0" and saved["beam"]["pid"] == {"kp": 0.07}
    assert saved["beam"]["d_center_mm"] == pytest.approx(97, abs=1)
    assert set(saved["beam"]["filter"]) == {"min_mm", "max_mm"}
    assert set(saved["beam"]["sim"]) == {"noise_mm", "outlier_rate", "dropout_rate"}


def test_main_refuses_save_on_fail(tmp_path, rng):
    logs = tmp_path / "logs"
    empty = np.full(333, 505.0)
    empty[::3] = 140.0
    good_test(logs, rng, empty=empty)
    conf = tmp_path / "config.json"
    conf.write_text("{}")
    assert sr.main(["--logs", str(logs), "--config", str(conf), "--save"]) == 1
    assert json.loads(conf.read_text()) == {}
