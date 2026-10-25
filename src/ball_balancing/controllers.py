"""Controllers. Pure: no I/O and no clock (the caller passes dt).

They work on floats or on numpy arrays (one independent controller per array element),
so the simulation can test many gain sets at once with the same code the hardware
loop runs.
"""

import numpy as np


class PID:
    """One axis. Output = plate tilt in degrees; positive tilt accelerates the ball toward +x.

    - derivative on the measurement (no output kick when the target jumps),
      with a first-order low-pass on the velocity (camera positions are noisy)
    - integral term clamped to +-i_max_deg of tilt, and only integrating while the ball
      is within i_zone_mm of the target (anti-windup: a long trip to the target would
      otherwise charge the integral and push the ball past it afterwards)
    - output clamped to +-tilt_max_deg

    Units: kp deg/mm, kd deg/(mm/s), ki deg/(mm*s).
    """

    def __init__(self, kp, ki, kd, tilt_max_deg=10.0, d_cutoff_hz=5.0, i_max_deg=2.0,
                 i_zone_mm=20.0):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.tilt_max = tilt_max_deg
        self.d_cutoff_hz = d_cutoff_hz
        self.i_max = i_max_deg
        self.i_zone = i_zone_mm
        self.reset()

    @classmethod
    def from_config(cls, pid_cfg):
        return cls(
            pid_cfg["kp"],
            pid_cfg["ki"],
            pid_cfg["kd"],
            pid_cfg["tilt_max_deg"],
            pid_cfg["d_cutoff_hz"],
            pid_cfg["i_max_deg"],
            pid_cfg["i_zone_mm"],
        )

    def reset(self):
        self.x_prev = None
        self.v = 0.0  # filtered velocity estimate, mm/s
        self.i_term = 0.0  # integral contribution, degrees

    def update(self, x, target, dt):
        """x, target in mm, dt in s -> tilt in degrees."""
        if self.x_prev is None:
            self.x_prev = x
        v_raw = (x - self.x_prev) / dt
        self.x_prev = x
        alpha = dt / (dt + 1.0 / (2 * np.pi * self.d_cutoff_hz))
        self.v = self.v + alpha * (v_raw - self.v)
        e = target - x
        near = np.abs(e) < self.i_zone
        self.i_term = np.clip(
            self.i_term + np.where(near, self.ki * e * dt, 0.0), -self.i_max, self.i_max
        )
        u = self.kp * e - self.kd * self.v + self.i_term
        return np.clip(u, -self.tilt_max, self.tilt_max)
