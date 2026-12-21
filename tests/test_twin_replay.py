"""bb-twin replay (digital twin plan T8, TW-D8): twin.csv / twin_summary.json / twin.png in the
run folder, on synthetic runs, on an empty-beam run and through the CLI."""

import csv
import hashlib
import json
import shutil

import numpy as np
import pytest

from ball_balancing import runlog, twin
from ball_balancing.config import DEFAULT_CONFIG
from ball_balancing.twin import TWIN_COLUMNS, Twin, replay, synth_session


def _cfg():
    return json.loads(json.dumps(DEFAULT_CONFIG))


def _md5(p):
    return hashlib.md5(p.read_bytes()).hexdigest()


@pytest.fixture(scope="module")
def synth_run(tmp_path_factory):
    return synth_session(None, None, _cfg(), tmp_path_factory.mktemp("t8") / "run", duration=12)


def test_replay_writes_files_and_leaves_telemetry(synth_run):
    before = _md5(synth_run / "telemetry.csv")
    s = replay(synth_run)
    assert _md5(synth_run / "telemetry.csv") == before
    for name in ("twin.csv", "twin_summary.json", "twin.png"):
        assert (synth_run / name).is_file(), name
    with open(synth_run / "twin.csv", newline="") as f:
        rows = list(csv.reader(f))
    with open(synth_run / "telemetry.csv", newline="") as f:
        n_tel = sum(1 for _ in f) - 1
    assert rows[0] == [c for c, _ in TWIN_COLUMNS] and len(rows) - 1 == n_tel
    saved = json.loads((synth_run / "twin_summary.json").read_text())
    assert saved == s and s["twin_version"] == twin.TWIN_VERSION
    assert s["synthetic_truth"]["sign"] == 1 and 0.7 <= s["nis_mean"] <= 1.3
    assert s["q_v"] == DEFAULT_CONFIG["beam"]["twin"]["q_v"]


def test_twin_csv_cells(synth_run):
    replay(synth_run, plot=False)
    with open(synth_run / "twin.csv", newline="") as f:
        rows = list(csv.DictReader(f))
    assert {r["model_valid"] for r in rows} <= {"0", "1"} and {r["gated"] for r in rows} <= {"0", "1"}
    dropout = [r for r in rows if r["z_mm"] == ""]
    assert dropout and all(r["r_mm"] == "" and r["nis"] == "" for r in dropout)  # empty = not computed
    assert sum(r["e_H_mm"] != "" for r in rows) >= 10


def test_params_change_the_result(synth_run):
    ok = replay(synth_run, plot=False)
    bad = replay(synth_run, {"ratio": 0.18}, plot=False)
    assert bad["params"] == {"ratio": 0.18} and bad["e_H_rms_mm"] > ok["e_H_rms_mm"]


def _write_run(d, dists, flags=0):
    d.mkdir(parents=True)
    with open(d / "telemetry.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "t_ms", "dist_mm", "x_mm", "v_mm_s", "u_deg", "flags"])
        for i, dist in enumerate(dists):
            w.writerow([round(0.03 * i + 0.002, 4), 30 * i, dist, 0.0, 0.0, 0.0, flags])
    with open(d / "events.csv", "w", newline="") as f:
        csv.writer(f).writerow(["t_s", "dir", "text"])
    (d / "config.json").write_text(json.dumps({"beam": {"d_center_mm": 105.0}}))  # partial, old-style
    return d


def test_empty_beam_is_never_valid(tmp_path):
    rng = np.random.default_rng(0)
    d = _write_run(tmp_path / "empty", list(rng.choice([-1.0, 480.0, 512.3], 300)), flags=1)
    s = replay(d)
    assert s["model_valid_frac"] == 0.0 and s["nis_mean"] is None and s["e_H_n"] == 0
    assert (d / "twin.png").is_file()


def test_reading_beyond_the_travel_is_not_the_ball():
    tw = Twin(_cfg())
    hi = DEFAULT_CONFIG["beam"]["travel_mm"][1]
    d0 = DEFAULT_CONFIG["beam"]["d_center_mm"]
    recs = [tw.step({"t_ms": 30 * i, "dist_mm": d0 + hi + 40.0, "flags": 0}, 90.0) for i in range(20)]
    assert not any(r["model_valid"] for r in recs) and all(r["gated"] for r in recs)


def test_bias_stays_physical():
    """A ball held by hand off to one side while the model says it must roll: b saturates at
    the largest acceleration the beam can produce, not beyond."""
    cfg = _cfg()
    tw = Twin(cfg)
    d0 = cfg["beam"]["d_center_mm"]
    for i in range(400):  # servo far off neutral (model: big tilt), ball held still
        tw.step({"t_ms": 30 * i, "dist_mm": d0 + 20.0, "flags": 0}, 60.0)
    assert abs(tw.s[2]) <= tw.b_max + 1e-9


def test_empty_telemetry_is_reported(tmp_path):
    d = _write_run(tmp_path / "none", [])
    with pytest.raises(ValueError):
        replay(d)


def test_cli_replay_by_name_and_latest(tmp_path, monkeypatch, synth_run, capsys):
    logs = tmp_path / "logs"
    logs.mkdir()
    shutil.copytree(synth_run, logs / "20261220-120000_synth-beam")
    shutil.copytree(synth_run, logs / "20261220-130000_beam")
    monkeypatch.setattr(runlog, "LOGS_DIR", logs)
    twin.main(["replay", "20261220-12", "--no-plot"])
    twin.main(["replay", "latest", "--no-plot", "--param", "ratio=0.18"])
    out = capsys.readouterr().out
    assert "20261220-120000_synth-beam:" in out and "20261220-130000_beam:" in out
    s = json.loads((logs / "20261220-130000_beam" / "twin_summary.json").read_text())
    assert s["params"] == {"ratio": 0.18}
    with pytest.raises(SystemExit):
        twin.main(["replay", "nosuchrun"])
