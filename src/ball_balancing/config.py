"""Load and save config.json (all hardware-dependent values live here)."""

import copy
import json
from pathlib import Path

# Anchored to the repo (src/ball_balancing/config.py -> repo root), not the working
# directory, so every command finds the same config whichever folder it is run from.
REPO_ROOT = Path(__file__).resolve().parents[2]
CONFIG_PATH = REPO_ROOT / "config.json"

DEFAULT_CONFIG = {
    "serial_port": "/dev/ttyUSB0",
    "baud": 115200,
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
    "plate_width_mm": 250,  # sim travel limit (±width/2); beam values come in plan Phase 3
}


def _merge(dst, src):
    """Overlay src onto dst in place: nested dicts merge, everything else replaces."""
    for k, v in src.items():
        if isinstance(v, dict) and isinstance(dst.get(k), dict):
            _merge(dst[k], v)
        else:
            dst[k] = v
    return dst


def load_config(path=CONFIG_PATH):
    cfg = copy.deepcopy(DEFAULT_CONFIG)  # deep: callers may mutate nested dicts
    path = Path(path)
    if path.exists():
        # deep merge: a partial section (e.g. only pid.kp) keeps the other defaults
        _merge(cfg, json.loads(path.read_text()))
    return cfg


def save_config(cfg, path=CONFIG_PATH):
    path = Path(path)
    path.write_text(json.dumps(cfg, indent=2))
    print(f"Saved settings to {path.resolve()}")
