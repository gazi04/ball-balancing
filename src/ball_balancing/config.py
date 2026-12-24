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
    # Webcam that measures the ball (plan D8; placement: docs/camera-setup.md, tool: bb-cam).
    # The camera-era top-level keys (camera_index, camera_controls, ...) are no longer read.
    "camera": {
        "index": 0,
        "width": 640,
        "height": 480,
        "fourcc": "MJPG",
        "fps": 30,
        # 1 halves the frame rate on this webcam (driver has no free buffer while we hold one)
        "buffersize": 2,
        "controls": {  # v4l2-ctl; {} = leave the webcam on its automatic settings
            "auto_exposure": 1,  # 1 = manual, 3 = automatic
            "exposure_dynamic_framerate": 0,  # never drop fps in dim light
            # x 100 us. 100 or 200 only: whole periods of the 100 Hz lamp flicker (50 Hz mains)
            "exposure_time_absolute": 100,
            "white_balance_automatic": 0,
            "white_balance_temperature": 4000,
            "backlight_compensation": 0,
        },
        "ball_mm": 28.0,
        "marks_mm": [0.0, 130.0, 300.0],  # rim marks from the S mark: S end, pivot, far end
        "view": {},  # written by bb-cam: mark pixels, px_per_mm, reference picture
        "track": {},  # written by bb-track: ball colour, line to mm; cleared by a new view
    },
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
    "plate_width_mm": 250,  # camera-era sim travel limit (±width/2); the beam uses beam.travel_mm
    # 1D beam (plan Phase 3 step 1; geometry from docs/1d-prototype-build-specs.md). All TBD
    # until measured in Phase 4. bb-beam pushes these to the ESP (link.beam_commands).
    "beam": {
        # who measures the ball: "ultrasonic" (HC-SR04 on the board) or "camera" (laptop sends M
        # lines, plan D8; nothing sends them yet, so keep "ultrasonic")
        "source": "ultrasonic",
        "neutral_deg": 90.0,  # servo angle with the beam level (N; calibrate with A)
        "linkage_ratio": 0.15,  # beam deg per servo deg = horn radius / 8 cm tab distance
        "sign": 1,  # +1 / -1: makes +tilt pull the tab down (open-loop sign check)
        "d_center_mm": 116.0,  # sensor reading with the ball at the pivot: x = d - d_center
        "travel_mm": [-70.0, 136.0],  # ball x limits around the pivot (asymmetric)
        "target_mm": 0.0,  # setpoint (T); 0 = pivot
        "filter": {  # F: firmware BeamFilter + loop period
            "median_n": 3,
            "jump_mm": 50.0,
            "min_mm": 30.0,  # range gate; expected ball readings ~46-252 mm
            "max_mm": 265.0,  # below the far barrier's own echo (~280 mm)
            "period_ms": 30,  # loop = sensor period, 25-100 ms
        },
        "pid": {  # G + K's tilt limit; same keys as the camera `pid` (PID.from_config)
            "kp": 0.028,
            "ki": 0.0,
            "kd": 0.028,
            "d_cutoff_hz": 5.0,
            "tilt_max_deg": 8.0,  # ears stop the beam at ~±10°
            "i_max_deg": 2.0,
            "i_zone_mm": 20.0,
        },
        # Beam simulation (sim/model.py SimParams.from_beam_config). ESTIMATES until Phase 4
        # measures them: noise/outliers from still-ball runs, delay + tau from the step test.
        "sim": {
            "ball": "solid_v93",  # solid rubber ball in the 93 deg V-channel; or "pingpong", "solid" (flat)
            "delay_ms": 5.0,  # echo + compute + servo onset; PWM frame and sampling are simulated
            "noise_mm": 2.0,  # ultrasonic noise on a round ball, 1 sigma
            "outlier_rate": 0.03,  # readings replaced by a random 0-400 mm echo
            "dropout_rate": 0.02,  # readings with no echo
            "friction_per_s": 0.0,
            "servo_rate_dps": 600.0,  # SG90 ~0.1 s / 60 deg
            "servo_tau_s": 0.03,
            "servo_deadband_deg": 0.5,
            "servo_res_deg": 0.1,
            "servo_frame_ms": 20.0,  # 50 Hz PWM: new width latched once per frame (measured)
            "tilt_limit_deg": 10.0,  # beam hits the ear tops
        },
        # Digital twin (twin.py, docs/digital-twin-plan.md TW-D4/D5/D8). R = sim.noise_mm^2.
        "twin": {
            # q_v, q_b chosen by twin.tune_q (T7, 2026-12-20): the most robust pair that keeps a
            # +20 % ratio fault 2x visible in e_H (table: docs/digital-twin-plan.md T7)
            "q_v": 0.5,  # velocity process noise, (mm/s)^2 per s
            "q_b": 10.0,  # bias random walk, (mm/s^2)^2 per s
            "gate": 4.0,  # innovation gate in sigma
            "horizon_s": 0.5,  # open-loop horizon of e_H
            "window_s": 5.0,  # sliding window of the monitor
            "thresholds": {},  # learned from healthy runs (T12)
            "live": False,  # run the twin inside bb-beam (T14)
        },
    },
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
        # deep merge: a partial section (e.g. only beam.d_center_mm) keeps the other defaults
        _merge(cfg, json.loads(path.read_text()))
    return cfg


def save_config(cfg, path=CONFIG_PATH):
    path = Path(path)
    path.write_text(json.dumps(cfg, indent=2))
    print(f"Saved settings to {path.resolve()}")


def update_config_keys(values, path=CONFIG_PATH):
    """Write only these keys into config.json, e.g. {"beam.d_center_mm": 97.0}; everything
    else in the file stays as it is (unlike save_config, defaults are not copied in)."""
    path = Path(path)
    raw = json.loads(path.read_text()) if path.exists() else {}
    for dotted, v in values.items():
        node = raw
        *parents, leaf = dotted.split(".")
        for k in parents:
            node = node.setdefault(k, {})
        node[leaf] = v
    path.write_text(json.dumps(raw, indent=2))
    print(f"Saved {len(values)} values to {path.resolve()}")
