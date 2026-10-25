"""Load and save config.json (all hardware-dependent values live here)."""

import copy
import json
from pathlib import Path

CONFIG_PATH = Path("config.json")  # relative to the working directory (repo root)

DEFAULT_CONFIG = {
    "camera_index": 0,
    "frame_width": 640,
    "frame_height": 480,
    "plate_width_mm": 250,
    "plate_height_mm": 250,
    "hsv_low": [5, 120, 120],  # orange (OpenCV hue range is 0-179)
    "hsv_high": [25, 255, 255],
    "min_radius_px": 5,
    "max_radius_px": 80,
    "corners_px": [],  # [[x,y] x4] in order TL, TR, BR, BL
}


def load_config(path=CONFIG_PATH):
    cfg = copy.deepcopy(DEFAULT_CONFIG)  # deep: corner clicks must not mutate the defaults
    path = Path(path)
    if path.exists():
        cfg.update(json.loads(path.read_text()))
    return cfg


def save_config(cfg, path=CONFIG_PATH):
    path = Path(path)
    path.write_text(json.dumps(cfg, indent=2))
    print(f"Saved settings to {path.resolve()}")
