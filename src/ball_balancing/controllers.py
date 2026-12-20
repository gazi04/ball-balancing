"""Controllers. Pure: no I/O and no clock (the caller passes dt).

They work on floats or on numpy arrays (one independent controller per array element),
so the simulation can test many gain sets at once with the same code the hardware
loop runs.
"""

import numpy as np

from .filters import BeamFilter


class PID:
    """One axis. Output = tilt in degrees; positive tilt accelerates the ball toward +x.

    - derivative on the measurement (no output kick when the target jumps),
      with a first-order low-pass on the velocity (measured positions are noisy)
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
        self.u_raw = self.kp * e - self.kd * self.v + self.i_term  # before the clamp
        return np.clip(self.u_raw, -self.tilt_max, self.tilt_max)



# Telemetry flag bits, as in the firmware.
F_INVALID, F_OUTLIER, F_CLAMP, F_WATCHDOG, F_ENABLED = 1, 2, 4, 8, 16


class BeamLoop:
    """One sample of the firmware's control step: BeamFilter -> x = d - d_center -> PID.

    Python twin of BeamLoop in firmware/ball_balancing/ball_balancing.ino (scalar only).
    dt accumulates over rejected readings, so the PID always gets the time since its
    last update. step() returns the flags F_INVALID / F_OUTLIER / F_CLAMP (0 = ok);
    x, v and u keep their last accepted values when a reading is rejected.
    """

    def __init__(self, pid, filt, d_center_mm=150.0, target_mm=0.0):
        self.pid, self.filt = pid, filt
        self.d_center = d_center_mm
        self.target = target_mm
        self.reset()

    @classmethod
    def from_config(cls, beam):
        """From the config `beam` section (same values bb-beam pushes to the ESP)."""
        f = beam["filter"]
        return cls(
            PID.from_config(beam["pid"]),
            BeamFilter(f["median_n"], f["jump_mm"], f["min_mm"], f["max_mm"]),
            beam["d_center_mm"],
            beam["target_mm"],
        )

    def reset(self):
        self.filt.reset()
        self.pid.reset()
        self.x = 0.0
        self.u = 0.0
        self.dt_acc = 0.0

    @property
    def v(self):
        return float(self.pid.v)

    def step(self, dist_mm, dt):
        self.dt_acc += dt
        status, d = self.filt.update(dist_mm)
        if status:  # filters.INVALID == F_INVALID, filters.OUTLIER == F_OUTLIER
            return status
        self.x = d - self.d_center
        self.u = float(self.pid.update(self.x, self.target, self.dt_acc))
        self.dt_acc = 0.0
        return F_CLAMP if abs(self.pid.u_raw) > self.pid.tilt_max else 0
