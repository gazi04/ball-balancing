import json

from ball_balancing.config import DEFAULT_CONFIG, load_config


def test_missing_file_gives_defaults(tmp_path):
    assert load_config(tmp_path / "none.json") == DEFAULT_CONFIG


def test_partial_section_keeps_other_defaults(tmp_path):
    path = tmp_path / "config.json"
    path.write_text(json.dumps({
        "pid": {"kp": 0.02},
        "sim": {"noise_mm": 1.0},
        "camera_index": 0,  # unknown keys survive
    }))
    cfg = load_config(path)
    assert cfg["pid"]["kp"] == 0.02
    assert cfg["pid"]["kd"] == DEFAULT_CONFIG["pid"]["kd"]
    assert cfg["sim"]["noise_mm"] == 1.0
    assert cfg["sim"]["ball"] == DEFAULT_CONFIG["sim"]["ball"]
    assert cfg["baud"] == DEFAULT_CONFIG["baud"]
    assert cfg["camera_index"] == 0


def test_load_does_not_mutate_defaults(tmp_path):
    path = tmp_path / "config.json"
    path.write_text(json.dumps({"pid": {"kp": 0.5}}))
    load_config(path)
    assert DEFAULT_CONFIG["pid"]["kp"] == 0.028
