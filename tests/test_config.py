import json

import pytest

from ball_balancing.config import DEFAULT_CONFIG, REPO_ROOT, load_config
from ball_balancing.controllers import BeamLoop


def test_missing_file_gives_defaults(tmp_path):
    assert load_config(tmp_path / "none.json") == DEFAULT_CONFIG


def test_partial_beam_section_keeps_other_defaults(tmp_path):
    path = tmp_path / "config.json"
    path.write_text(json.dumps({
        "beam": {"d_center_mm": 120.0, "travel_mm": [-60.0, 140.0], "pid": {"kp": 0.02}},
        "camera_index": 0,  # unknown (camera-era) keys survive
    }))
    cfg = load_config(path)
    beam = cfg["beam"]
    assert beam["d_center_mm"] == 120.0
    assert beam["travel_mm"] == [-60.0, 140.0]  # lists replace
    assert beam["pid"]["kp"] == 0.02
    assert beam["pid"]["kd"] == DEFAULT_CONFIG["beam"]["pid"]["kd"]
    assert beam["filter"] == DEFAULT_CONFIG["beam"]["filter"]
    assert cfg["pid"] == DEFAULT_CONFIG["pid"]
    assert cfg["camera_index"] == 0


def test_load_does_not_mutate_defaults(tmp_path):
    path = tmp_path / "config.json"
    path.write_text(json.dumps({"beam": {"filter": {"median_n": 5}}}))
    load_config(path)
    assert DEFAULT_CONFIG["beam"]["filter"]["median_n"] == 3


def test_example_config_beam_matches_defaults():
    example = json.loads((REPO_ROOT / "config.example.json").read_text())
    assert example["beam"] == DEFAULT_CONFIG["beam"]


def test_beamloop_from_config():
    beam = DEFAULT_CONFIG["beam"]
    loop = BeamLoop.from_config(beam)
    assert loop.d_center == beam["d_center_mm"] and loop.target == beam["target_mm"]
    assert loop.pid.kp == beam["pid"]["kp"] and loop.pid.tilt_max == beam["pid"]["tilt_max_deg"]
    f = beam["filter"]
    assert (loop.filt.median_n, loop.filt.min_mm, loop.filt.max_mm) == (
        f["median_n"], f["min_mm"], f["max_mm"])
    assert loop.step(beam["d_center_mm"], 0.03) == 0  # ball at the pivot: accepted
    assert loop.x == pytest.approx(0.0)
