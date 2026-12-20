"""Evaluation metrics (plan §6). Work on (frames,) or (frames, N) arrays."""

import numpy as np

BAND_MM = 10.0  # "settled" = within this distance of the target
TAIL_S = 2.0  # steady-state window at the end of the run


def step_metrics(t, x, target=0.0, band_mm=BAND_MM, tail_s=TAIL_S):
    """Step response from x[0] toward target.

    settle_s     first time after which |x - target| < band for the rest of the run
                 (inf if never; a ball that fell off never settles)
    overshoot_mm largest distance past the target, along the step direction
    residual_mm  max |error| in the final tail_s (limit cycles, drift)
    sse_mm       mean |error| in the final tail_s (steady-state error)
    """
    t = np.asarray(t)
    e = np.asarray(x, float) - target
    if e.ndim == 1:
        e = e[:, None]
    outside = np.abs(e) >= band_mm
    last_out = len(t) - 1 - np.argmax(outside[::-1], axis=0)
    settle = np.where(
        ~outside.any(axis=0),
        t[0],
        np.where(last_out == len(t) - 1, np.inf, t[np.minimum(last_out + 1, len(t) - 1)]),
    )
    direction = np.sign(e[0])
    overshoot = np.maximum(0.0, (-e * direction).max(axis=0))
    tail = t >= t[-1] - tail_s
    return {
        "settle_s": settle,
        "overshoot_mm": overshoot,
        "residual_mm": np.abs(e[tail]).max(axis=0),
        "sse_mm": np.abs(e[tail]).mean(axis=0),
    }


# Telemetry flag bits (firmware / controllers.F_*), repeated here to keep metrics import-free.
_F_INVALID, _F_OUTLIER, _F_CLAMP, _F_ENABLED = 1, 2, 4, 16


def loop_stats(t_ms, period_ms):
    """Loop rate from the ESP's D timestamps (plan §6 "Loop rate").

    late_frac  fraction of intervals > 1.5 x the nominal period
    missing    samples estimated lost from the gaps (dropped telemetry or skipped ticks)
    """
    t = np.asarray(t_ms, float)
    if t.size < 2:
        return {"n": int(t.size)}
    gaps = np.diff(t)
    return {
        "n": int(t.size),
        "duration_s": float((t[-1] - t[0]) / 1000),
        "rate_hz": float(1000 * (t.size - 1) / (t[-1] - t[0])) if t[-1] > t[0] else 0.0,
        "period_median_ms": float(np.median(gaps)),
        "period_max_ms": float(gaps.max()),
        "late_frac": float(np.mean(gaps > 1.5 * period_ms)),
        "missing": int(np.sum(np.maximum(np.round(gaps / period_ms) - 1, 0))),
    }


def sensor_stats(dist_mm, flags):
    """Sensor quality and flag fractions (plan §6 "Sensor quality", "Control effort").

    Distance stats use valid readings only; their std is the sensor noise only when the
    ball is held still.
    """
    d = np.asarray(dist_mm, float)
    f = np.asarray(flags, int)
    if d.size == 0:
        return {"n": 0}
    valid = d[(f & _F_INVALID) == 0]
    out = {
        "n": int(d.size),
        "invalid_frac": float(np.mean(f & _F_INVALID > 0)),
        "outlier_frac": float(np.mean(f & _F_OUTLIER > 0)),
        "clamp_frac": float(np.mean(f & _F_CLAMP > 0)),
        "enabled_frac": float(np.mean(f & _F_ENABLED > 0)),
        "valid_n": int(valid.size),
    }
    if valid.size:
        out.update({
            "dist_mean_mm": float(valid.mean()),
            "dist_std_mm": float(valid.std(ddof=1)) if valid.size > 1 else 0.0,
            "dist_min_mm": float(valid.min()),
            "dist_max_mm": float(valid.max()),
        })
    return out
