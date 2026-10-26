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
