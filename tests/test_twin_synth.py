"""Synthetic sessions (digital twin plan T4, TW-D7): bb-beam run folders in simulated time."""

import csv
import gc
import json
import re
import threading
import time

import numpy as np
import pytest

from ball_balancing.beam import Recorder, demo_sensor, push_config
from ball_balancing.config import DEFAULT_CONFIG
from ball_balancing.link import FakeESP, Link
from ball_balancing.twin import default_script, synth_session

FILES = ("telemetry.csv", "events.csv", "summary.json", "config.json", "meta.json")


def _cfg():
    return json.loads(json.dumps(DEFAULT_CONFIG))


def _csv(path):
    with open(path, newline="") as f:
        return list(csv.reader(f))


def _decimals(v):
    return len(v.split(".")[1]) if "." in v else 0


def _shape(rows):
    """Per column: is every value an int, and the most decimals seen."""
    head, body = rows[0], rows[1:]
    out = {}
    for j, name in enumerate(head):
        col = [r[j] for r in body]
        out[name] = (all(re.fullmatch(r"-?\d+", v) for v in col), max(_decimals(v) for v in col))
    return out


@pytest.fixture(scope="module")
def session(tmp_path_factory):
    return synth_session(cfg=_cfg(), out_dir=tmp_path_factory.mktemp("synth") / "run")


@pytest.fixture(scope="module")
def recorder_run(tmp_path_factory):
    """A short real Recorder run on the threaded FakeESP: the format reference."""
    d = tmp_path_factory.mktemp("rec")
    beam = _cfg()["beam"]
    link = Link("fake", fake=FakeESP(sensor=demo_sensor(beam["d_center_mm"])))
    pushed = push_config(link, beam)
    rec = Recorder(link, d, beam["filter"]["period_ms"])
    for cmd, reply in pushed:
        rec.event(rec.t0, "tx", cmd)
        rec.event(rec.t0, "rx", reply)
    stop = time.perf_counter() + 0.6
    while time.perf_counter() < stop:
        rec.poll()
        time.sleep(0.02)
    rec.send("A 95")
    time.sleep(0.05)
    rec.send("S")
    time.sleep(0.1)
    rec.poll()
    link.close()
    rec.close()
    return d


def test_files_present(session):
    for name in FILES:
        assert (session / name).is_file(), name


def test_telemetry_format_equals_recorder(session, recorder_run):
    syn, real = _csv(session / "telemetry.csv"), _csv(recorder_run / "telemetry.csv")
    assert syn[0] == real[0] == ["t_s", "t_ms", "dist_mm", "x_mm", "v_mm_s", "u_deg", "flags"]
    s, r = _shape(syn), _shape(real)
    for name in ("t_ms", "flags"):
        assert s[name][0] and r[name][0], name  # integers
    for name in ("dist_mm", "x_mm", "v_mm_s", "u_deg"):
        assert not s[name][0] and s[name][1] == r[name][1], name  # same decimals as the firmware format
    assert s["t_s"][1] <= 4 and r["t_s"][1] <= 4  # Recorder rounds the laptop time to 0.1 ms


def test_events_format_equals_recorder(session, recorder_run):
    syn, real = _csv(session / "events.csv"), _csv(recorder_run / "events.csv")
    assert syn[0] == real[0] == ["t_s", "dir", "text"]
    assert syn[1:15] == real[1:15]  # the config push, logged at t_s 0
    assert {r[1] for r in syn[1:]} == {"tx", "rx"}
    assert syn[-2][1:] == ["tx", "S"] and syn[-1][1:] == ["rx", "OK S"]  # S on exit
    for row in syn[1:]:
        float(row[0])
        assert _decimals(row[0]) <= 4


def test_summary_and_meta_keys(session, recorder_run):
    s = json.loads((session / "summary.json").read_text())
    assert set(s) == {"loop", "sensor"}
    assert s["loop"]["rate_hz"] == pytest.approx(1000 / 30) and s["loop"]["missing"] == 0
    meta = json.loads((session / "meta.json").read_text())
    for key in ("tag", "started", "git", "port", "firmware", "note", "pushed"):
        assert key in meta, key
    truth = meta["synthetic"]["truth"]
    assert truth["ratio"] == DEFAULT_CONFIG["beam"]["linkage_ratio"] and truth["sign"] == 1
    assert json.loads((session / "config.json").read_text()) == DEFAULT_CONFIG


def test_timing_of_commands_and_replies(session):
    ev = _csv(session / "events.csv")[15:]
    pairs = [(float(a[0]), float(b[0])) for a, b in zip(ev, ev[1:]) if a[1] == "tx" and b[1] == "rx"]
    assert pairs and all(0.004 <= round(rx - tx, 6) <= 0.0055 for tx, rx in pairs)  # 2 ms each way + jitter
    script_tx = [float(r[0]) for r in ev if r[1] == "tx"][:-1]
    assert script_tx == [t for t, line in default_script(DEFAULT_CONFIG["beam"]) if not line.startswith("!")]
    tel = _csv(session / "telemetry.csv")[1:]
    lag = [float(r[0]) - int(r[1]) / 1000 for r in tel]  # t_s starts at the Recorder, t_ms at the board
    assert max(lag) - min(lag) <= 0.0011  # constant offset (link) + jitter only


def test_no_plant_actions_in_the_log(session):
    assert not any(r[2].startswith("!") for r in _csv(session / "events.csv"))


def test_closed_loop_follows_the_setpoints(session):
    tel = _csv(session / "telemetry.csv")[1:]
    t = np.array([float(r[0]) for r in tel])
    x = np.array([float(r[3]) for r in tel])
    flags = np.array([int(r[6]) for r in tel])
    for (a, b), target in [((9.5, 10.5), -30), ((12.5, 13.5), 40), ((18.0, 19.0), 0)]:
        m = (t >= a) & (t < b)
        assert x[m].mean() == pytest.approx(target, abs=6), (a, target)
    assert np.all(flags[(t >= 5) & (t < 19)] & 16)  # enabled from E to S
    assert not np.any(flags[t > 19.1] & 16)


def test_same_seed_same_files(tmp_path):
    a = synth_session(cfg=_cfg(), out_dir=tmp_path / "a", seed=4, duration=6)
    b = synth_session(cfg=_cfg(), out_dir=tmp_path / "b", seed=4, duration=6)
    c = synth_session(cfg=_cfg(), out_dir=tmp_path / "c", seed=5, duration=6)
    for name in FILES:
        assert (a / name).read_bytes() == (b / name).read_bytes(), name
    assert (a / "telemetry.csv").read_bytes() != (c / "telemetry.csv").read_bytes()


def test_truth_changes_the_physics(tmp_path):
    """Open loop A step: with the true sign flipped the ball rolls the other way."""
    script = [(0.5, "A 95")]
    runs = {}
    for sign in (1, -1):
        d = synth_session(script, {"sign": sign, "noise_mm": 0.0, "outlier_rate": 0.0,
                                   "dropout_rate": 0.0}, _cfg(), tmp_path / str(sign), duration=1.5)
        tel = _csv(d / "telemetry.csv")[1:]
        runs[sign] = float(tel[-1][2]) - DEFAULT_CONFIG["beam"]["d_center_mm"]
        assert json.loads((d / "meta.json").read_text())["synthetic"]["truth"]["noise_mm"] == 0.0
    assert runs[1] > 10 and runs[-1] < -10
    with pytest.raises(ValueError):
        synth_session([], {"no_such_key": 1}, _cfg(), tmp_path / "bad")


def test_sixty_second_session_is_fast(tmp_path):
    synth_session(cfg=_cfg(), out_dir=tmp_path / "warm", duration=2)  # one-time setup not counted
    # The cycle collector is off while timing: in the full suite, module fixtures keep large heaps
    # alive and every collection scans them (2 s instead of 0.85 s), which is not this code's cost.
    best = np.inf
    gc.collect()
    gc.disable()
    try:
        for i in range(2):  # best of two wall-clock runs: robust to a busy machine
            t = time.perf_counter()
            synth_session(cfg=_cfg(), out_dir=tmp_path / f"long{i}", duration=60)
            best = min(best, time.perf_counter() - t)
    finally:
        gc.enable()
    assert best < 1.0


def test_no_threads_no_sleep(tmp_path, monkeypatch):
    monkeypatch.setattr(time, "sleep", lambda s: pytest.fail("synth_session slept"))
    before = threading.active_count()
    synth_session(cfg=_cfg(), out_dir=tmp_path / "x", duration=3)
    assert threading.active_count() == before
