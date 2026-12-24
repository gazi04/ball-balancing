import json

import pytest

from ball_balancing.config import DEFAULT_CONFIG, REPO_ROOT, load_config
from ball_balancing.controllers import BeamLoop
from ball_balancing.link import Link, beam_commands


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


def test_beam_commands_fit_firmware_line_buffer():
    for line in beam_commands(DEFAULT_CONFIG["beam"]):
        assert len(line) < 96  # firmware lineBuf[96]


def test_beam_commands_accepted_by_fake_esp():
    """FakeESP applies the firmware's argument checks, so exact OK echoes mean the
    default beam values are legal for firmware v1.1."""
    expected = [
        "OK I 0",
        "OK N 90.0",
        "OK K 0.1500 1 8.00 116.0",
        "OK F 3 50.0 30.0 265.0 30",
        "OK G 0.0280 0.0000 0.0280 5.00 2.00 20.0",
        "OK T 0.0",
    ]
    link = Link("fake")
    try:
        for line, want in zip(beam_commands(DEFAULT_CONFIG["beam"]), expected, strict=True):
            link.send(line)
            assert link.lines.get(timeout=1.0)[1] == want
    finally:
        link.close()


def test_beam_commands_use_int_fields():
    beam = json.loads(json.dumps(DEFAULT_CONFIG["beam"]))
    beam["sign"], beam["filter"]["median_n"], beam["filter"]["period_ms"] = -1.0, 5.0, 40.0
    cmds = beam_commands(beam)
    assert cmds[2].split()[2] == "-1"
    assert cmds[3].split()[1] == "5" and cmds[3].split()[5] == "40"


def test_beam_source_selects_the_input():
    beam = json.loads(json.dumps(DEFAULT_CONFIG["beam"]))
    assert beam_commands(beam)[0] == "I 0"  # nothing sends M lines yet
    beam["source"] = "camera"
    assert beam_commands(beam)[0] == "I 1"
    beam["source"] = "webcam"
    with pytest.raises(KeyError):
        beam_commands(beam)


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


def test_example_config_camera_matches_defaults():
    example = json.loads((REPO_ROOT / "config.example.json").read_text())
    assert example["camera"] == DEFAULT_CONFIG["camera"]
