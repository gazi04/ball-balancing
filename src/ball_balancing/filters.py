"""Measurement filters. Pure: no I/O, no clock.

BeamFilter is the Python twin of the firmware's BeamFilter
(firmware/ball_balancing/ball_balancing.ino): keep the two identical, the parity test
(`R` command) compares them.
"""

import numpy as np

MEDIAN_MAX = 7
MAX_REJECTS = 3  # the jump gate gives up after this many rejections in a row

ACCEPTED, INVALID, OUTLIER = 0, 1, 2  # values match the firmware's flag bits


class BeamFilter:
    """Ultrasonic distance cleanup, one reading at a time.

    1. range check: readings outside [min_mm, max_mm] (and "no echo" = -1 / None)
       are INVALID and don't enter the median buffer
    2. median of the last `median_n` in-range readings
    3. jump gate: a median more than `jump_mm` away from the last accepted value is an
       OUTLIER and is dropped, but at most MAX_REJECTS times in a row (after that the
       ball really moved, so the new value is accepted)
    """

    def __init__(self, median_n=3, jump_mm=50.0, min_mm=20.0, max_mm=400.0):
        if not (1 <= median_n <= MEDIAN_MAX):
            raise ValueError(f"median_n must be 1..{MEDIAN_MAX}")
        self.median_n = int(median_n)
        self.jump_mm, self.min_mm, self.max_mm = jump_mm, min_mm, max_mm
        self.reset()

    def reset(self):
        self.buf = []
        self.rejects = 0
        self.last = None

    def update(self, d):
        """d in mm (None or -1 = no echo) -> (status, filtered distance or None)."""
        if d is None or not (self.min_mm <= d <= self.max_mm):
            return INVALID, None
        self.buf.append(d)
        if len(self.buf) > self.median_n:
            self.buf.pop(0)
        m = float(np.median(self.buf))
        if self.last is not None and abs(m - self.last) > self.jump_mm and self.rejects < MAX_REJECTS:
            self.rejects += 1
            return OUTLIER, None
        self.rejects = 0
        self.last = m
        return ACCEPTED, m
