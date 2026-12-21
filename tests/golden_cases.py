"""Golden cases for the simulation (digital twin plan T1, docs/digital-twin-plan.md).

Each case runs `simulate` or `simulate_beam` with EXPLICIT parameters (not from config, so a
change of config defaults does not touch them) and returns the result dict. Together they
exercise every branch of the plant loop `sim/model._run`: delay and gain-error arrays,
friction, level offset, PWM-frame latch, servo dead band / resolution / rate limit, tilt
limit, travel limits (a ball that falls off), a push, a callable target, and the beam
sensor model (noise, outliers, dropouts) with the firmware twin BeamLoop.

tests/test_sim_golden.py compares these runs bit-for-bit with tests/data/sim_golden.npz,
written by tests/data/make_golden.py. Never regenerate the file in the same change as a
refactor of sim/model.py (T2): the point is that the refactor reproduces it.
"""

import numpy as np

from ball_balancing.controllers import PID, BeamLoop
from ball_balancing.filters import BeamFilter
from ball_balancing.sim.model import SimParams, simulate, simulate_beam


def camera_vectorised():
    """Camera loop, 3 columns: gains, delay and linkage error all arrays; friction, offset, push."""
    p = SimParams(
        delay_s=np.array([0.08, 0.115, 0.15]),
        frame_rate=30.0,
        noise_mm=0.5,
        friction_per_s=0.3,
        linkage_ratio=0.15,
        gain_error=np.array([1.0, 0.8, 1.2]),
        level_offset_deg=0.3,
        plate_half_mm=125.0,
    )
    pid = PID(np.array([0.03, 0.037, 0.045]), np.array([0.0, 0.01, 0.02]), 0.029, tilt_max_deg=10.0)
    return simulate(pid, p, np.array([80.0, -60.0, 40.0]), target=0.0, duration=3.0,
                    push=(1.5, 150.0), seed=1)


def camera_pwm_tilt_limit():
    """Camera loop with PWM latch, coarse dead band/resolution, slow servo, a low tilt limit
    and a moving (callable) target."""
    p = SimParams(
        delay_s=0.1,
        frame_rate=30.0,
        noise_mm=1.0,
        servo_rate_dps=200.0,
        servo_tau_s=0.05,
        servo_deadband_deg=1.0,
        servo_res_deg=0.5,
        servo_frame_s=0.02,
        tilt_limit_deg=2.0,
        plate_half_mm=125.0,
    )
    pid = PID(np.array([0.06, 0.1]), 0.0, np.array([0.03, 0.05]), tilt_max_deg=8.0)
    return simulate(pid, p, np.array([100.0, -100.0]), target=lambda t: 30.0 * np.sin(t),
                    duration=3.0, seed=2)


def beam_vectorised():
    """Beam loop, 4 columns: BeamLoop with array gains, ultrasonic noise/outliers/dropouts,
    PWM latch, asymmetric travel; column 3 has no gain and falls off the far end."""
    p = SimParams(
        delay_s=np.array([0.005, 0.02, 0.05, 0.005]),
        frame_rate=1000.0 / 30,
        noise_mm=2.0,
        linkage_ratio=0.15,
        gain_error=np.array([1.0, 1.1, 0.9, 1.0]),
        servo_frame_s=0.02,
        tilt_limit_deg=10.0,
        travel_mm=(-70.0, 150.0),
        outlier_rate=0.05,
        dropout_rate=0.03,
        d_center_mm=105.0,
        level_offset_deg=0.5,
    )
    pid = PID(np.array([0.07, 0.05, 0.09, 0.0]), np.array([0.01, 0.0, 0.02, 0.0]),
              np.array([0.04, 0.03, 0.05, 0.0]), tilt_max_deg=8.0, d_cutoff_hz=5.0,
              i_max_deg=2.0, i_zone_mm=20.0)
    loop = BeamLoop(pid, BeamFilter(3, 50.0, 30.0, 300.0), d_center_mm=105.0)
    return simulate_beam(loop, p, np.array([80.0, -40.0, 120.0, 60.0]), target=0.0, duration=3.0,
                         push=(2.0, -100.0), seed=3)


CASES = {
    "camera_vectorised": camera_vectorised,
    "camera_pwm_tilt_limit": camera_pwm_tilt_limit,
    "beam_vectorised": beam_vectorised,
}


def run_all():
    """{"<case>/<key>": array} for every case and every result key."""
    out = {}
    for name, fn in CASES.items():
        for key, val in fn().items():
            out[f"{name}/{key}"] = np.asarray(val)
    return out
