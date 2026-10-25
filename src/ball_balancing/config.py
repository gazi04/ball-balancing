"""Load and save config.json (all hardware-dependent values live here)."""

import copy
import json
from pathlib import Path

CONFIG_PATH = Path("config.json")  # relative to the working directory (repo root)

DEFAULT_CONFIG = {
    "camera_index": 0,
    "frame_width": 640,
    "frame_height": 480,
    "camera_fourcc": "MJPG",
    "camera_fps": 30,
    # 1 halves the frame rate on this webcam (driver has no free buffer while we hold
    # one); 2 keeps 30 fps, and CaptureThread already drops stale frames.
    "camera_buffersize": 2,
    # v4l2-ctl controls; {} = leave the camera on its auto settings.
    # exposure_time_absolute is in 100 us units (<= 330 keeps 30 fps).
    "camera_controls": {
        "auto_exposure": 1,  # 1 = manual, 3 = aperture priority (auto)
        "exposure_dynamic_framerate": 0,  # never drop fps in dim light
        "exposure_time_absolute": 156,
        "white_balance_automatic": 0,
        "white_balance_temperature": 4000,
        "backlight_compensation": 0,
    },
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
