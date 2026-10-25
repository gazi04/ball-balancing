"""Load and save config.json (all hardware-dependent values live here)."""

import copy
import json
from pathlib import Path

# Anchored to the repo (src/ball_balancing/config.py -> repo root), not the working
# directory, so every command finds the same config whichever folder it is run from.
REPO_ROOT = Path(__file__).resolve().parents[2]
CONFIG_PATH = REPO_ROOT / "config.json"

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
    "serial_port": "/dev/ttyUSB0",
    "baud": 115200,
    "latency_servo_angles": [80, 100],  # bb-latency servo test steps between these
    # Per-axis PID (output = plate tilt). Start values: loop-shaping estimate (plan
    # Phase 2); `bb-sim --save` replaces them with the simulation's robust choice.
    "pid": {
        "kp": 0.028,  # deg per mm of error
        "ki": 0.0,  # deg per (mm * s)
        "kd": 0.028,  # deg per mm/s of ball speed
        "d_cutoff_hz": 5.0,  # velocity low-pass
        "tilt_max_deg": 10.0,
        "i_max_deg": 2.0,
        "i_zone_mm": 20.0,  # integrate only this close to the target (anti-windup)
    },
    # Simulation model (sim/model.py). Loop delay comes from latency_ms.servo + processing_ms.
    "sim": {
        "ball": "pingpong",  # or "solid" (marble)
        "noise_mm": 0.5,  # camera position noise, 1 sigma (measure with a still ball)
        "friction_per_s": 0.0,  # 0 = smooth plate (worst case); felt > 0
        "linkage_ratio": 0.15,  # plate deg per servo deg ~ arm radius / rod distance (TBD)
        "servo_rate_dps": 600.0,
        "servo_tau_s": 0.03,
        "servo_deadband_deg": 0.5,
        "servo_res_deg": 0.1,
        "processing_ms": 5.0,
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
