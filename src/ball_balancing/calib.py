"""Calibration math for the beam (plan Phase 4 step 2). Pure: no I/O, no clock.

Used by the `:` commands of bb-beam (beam.Calibrator). Order of the calibration:
  1. d_center   ball held at the pivot, beam level -> mean raw reading
  2. neutral    servo angle with the beam level: by eye with `:servo`, or from the
                ball's drift acceleration at the current neutral (`:drift`)
  3. sign       open-loop step: servo +delta from neutral; the ball must accelerate
  4. ratio      toward +x for +tilt. a = k * g * sin(tilt) gives the beam tilt, and
                tilt / servo delta the linkage ratio (`:step`); or by inclinometer (`:ratio`)

Frames and units as everywhere (plan §2): x = d - d_center, +x away from the sensor,
+tilt = +x end down, servo = neutral + sign * tilt / ratio, mm, s, degrees.
"""

import math

import numpy as np

from .sim.model import BALL_FACTOR

G_MM_S2 = 9810.0
F_INVALID, F_OUTLIER = 1, 2
OUTLIER_MM = 20.0


def robust_mean(dist):
    """Mean / std / count of the raw readings within OUTLIER_MM of their median (no echo dropped).

    Returns None if there is no echo at all."""
    d = np.asarray(dist, float)
    d = d[d > 0]
    if d.size == 0:
        return None
    med = np.median(d)
    inl = d[np.abs(d - med) <= OUTLIER_MM]
    return {"mean_mm": float(inl.mean()), "std_mm": float(inl.std(ddof=1)) if inl.size > 1 else 0.0,
            "n": int(inl.size), "rejected": int(d.size - inl.size)}


def _robust_sigma(r):
    return 1.4826 * float(np.median(np.abs(r - np.median(r))))


def fit_accel(t_s, x_mm, reject=True):
    """Least-squares x = x0 + v0 t + a t^2 / 2. Returns dict(a, v0, x0, rms, n, rejected) or
    None (< 6 points).

    With `reject`, raw ultrasonic spikes that the firmware's median absorbed (so not flagged)
    are dropped before the fit: points off the running median of 5 neighbours by more than
    4 robust sigma (at least 5 mm), then, after a first fit, points off the parabola by more
    than 4 robust sigma (at least 3 mm); then the final fit."""
    t = np.asarray(t_s, float)
    x = np.asarray(x_mm, float)
    if t.size < 6 or np.ptp(t) <= 0:
        return None
    t = t - t[0]
    keep = np.ones(t.size, bool)
    if reject:
        pad = np.pad(x, 2, mode="edge")
        dev = x - np.median(np.lib.stride_tricks.sliding_window_view(pad, 5), axis=1)
        keep = np.abs(dev) <= max(4.0 * _robust_sigma(dev), 5.0)
        if keep.sum() >= 6:
            c = np.polyfit(t[keep], x[keep], 2)
            res = x - np.polyval(c, t)
            keep &= np.abs(res) <= max(4.0 * _robust_sigma(res[keep]), 3.0)
        if keep.sum() < 6:
            keep[:] = True
    c2, c1, c0 = np.polyfit(t[keep], x[keep], 2)
    res = x - (c0 + c1 * t + c2 * t * t)
    rms = float(np.sqrt(np.mean(res[keep] ** 2)))
    return {"a": float(2 * c2), "v0": float(c1), "x0": float(c0), "rms": rms,
            "n": int(keep.sum()), "rejected": int((~keep).sum())}


def tilt_from_accel(a_mm_s2, ball="pingpong"):
    """Beam tilt (deg) that gives ball acceleration a: a = k g sin(tilt)."""
    s = a_mm_s2 / (BALL_FACTOR[ball] * G_MM_S2)
    return math.degrees(math.asin(max(-1.0, min(1.0, s))))


def sign_and_ratio(a_mm_s2, servo_delta_deg, ball="pingpong"):
    """From an open-loop step of `servo_delta_deg` away from neutral and the measured ball
    acceleration: sign (+1 if +servo tilts the +x end down) and linkage ratio (beam deg per
    servo deg). The ball is assumed level-neutral; drift at neutral biases the result, so
    calibrate neutral first or average a + and a - step (`average_steps`)."""
    tilt = tilt_from_accel(a_mm_s2, ball)
    sign = 1 if tilt * servo_delta_deg > 0 else -1
    return {"sign": sign, "ratio": abs(tilt / servo_delta_deg), "tilt_deg": tilt}


def average_steps(results):
    """Combine sign_and_ratio results of steps in both directions (cancels a neutral offset).

    Each item: dict(delta, a). Pairs a(+delta) and a(-delta): the neutral offset adds the
    same acceleration to both, so (a+ - a-)/2 is the part caused by the step."""
    plus = [r for r in results if r["delta"] > 0]
    minus = [r for r in results if r["delta"] < 0]
    if not plus or not minus:
        return None
    d = (np.mean([r["delta"] for r in plus]) - np.mean([r["delta"] for r in minus])) / 2
    a_step = (np.mean([r["a"] for r in plus]) - np.mean([r["a"] for r in minus])) / 2
    a_offset = (np.mean([r["a"] for r in plus]) + np.mean([r["a"] for r in minus])) / 2
    return {"delta": float(d), "a_step": float(a_step), "a_offset": float(a_offset)}


def neutral_correction(a_drift_mm_s2, ratio, sign, ball="pingpong"):
    """Servo degrees to ADD to neutral so the drift acceleration at neutral becomes zero.

    The ball accelerating toward +x means the +x end is down by tilt_from_accel(a); level
    it with -tilt, i.e. servo -= sign * tilt / ratio."""
    return -sign * tilt_from_accel(a_drift_mm_s2, ball) / ratio


def motion_window(rows, t_from_ms, d_center, gate, travel, skip_s=0.15, end_margin_mm=15.0):
    """(t_s, x_mm) of the valid raw readings of a step / drift run, ready for fit_accel.

    rows: D telemetry dicts. Starts `skip_s` after t_from_ms (servo + beam response),
    uses raw dist inside the range gate and not flagged invalid / outlier, and stops at
    the second reading in a row within end_margin_mm of a travel limit (the ball hits an
    end; a single reading out there is a spike and is only dropped)."""
    lo, hi = travel[0] + end_margin_mm, travel[1] - end_margin_mm
    t, x = [], []
    near_end = False
    for r in rows:
        if r["t_ms"] < t_from_ms + skip_s * 1000:
            continue
        d = r["dist_mm"]
        if r["flags"] & (F_INVALID | F_OUTLIER) or not (gate[0] <= d <= gate[1]):
            continue
        xi = d - d_center
        if not lo <= xi <= hi:
            if near_end:
                break
            near_end = True
            continue
        near_end = False
        t.append(r["t_ms"] / 1000.0)
        x.append(xi)
    return np.array(t), np.array(x)
