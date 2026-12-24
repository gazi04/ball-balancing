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
        elif isinstance(self.x_prev, np.ndarray):
            # NaN = this column has no previous sample yet (BeamLoop array path)
            self.x_prev = np.where(np.isnan(self.x_prev), x, self.x_prev)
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
F_INVALID, F_OUTLIER, F_CLAMP, F_WATCHDOG, F_ENABLED, F_SILENT = 1, 2, 4, 8, 16, 32


class BeamLoop:
    """One sample of the firmware's control step: BeamFilter -> x = d - d_center -> PID.

    Python twin of BeamLoop in firmware/ball_balancing/ball_balancing.ino.
    dt accumulates over rejected readings, so the PID always gets the time since its
    last update. step() returns the flags F_INVALID / F_OUTLIER / F_CLAMP (0 = ok);
    x, v and u keep their last accepted values when a reading is rejected.

    A scalar reading runs the firmware-identical scalar path (parity tests). An array
    of readings (N columns, e.g. N simulations with array gains) runs every column as
    its own loop: rejected columns keep their PID state untouched.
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
        v = self.pid.v
        return v if isinstance(v, np.ndarray) and v.ndim > 0 else float(v)

    def step(self, dist_mm, dt):
        if isinstance(dist_mm, np.ndarray) and dist_mm.ndim > 0:
            return self._step_array(dist_mm, dt)
        self.dt_acc += dt
        status, d = self.filt.update(dist_mm)
        if status:  # filters.INVALID == F_INVALID, filters.OUTLIER == F_OUTLIER
            return status
        self.x = d - self.d_center
        self.u = float(self.pid.update(self.x, self.target, self.dt_acc))
        self.dt_acc = 0.0
        return F_CLAMP if abs(self.pid.u_raw) > self.pid.tilt_max else 0

    def _step_array(self, dist, dt):
        n = dist.shape[0]
        pid = self.pid
        if not (isinstance(self.x, np.ndarray) and self.x.shape == (n,)):
            self.x, self.u = np.full(n, float(self.x)), np.full(n, float(self.u))
            self.dt_acc = np.full(n, float(self.dt_acc))
            pid.x_prev = np.full(n, np.nan)
            pid.v = np.broadcast_to(np.asarray(pid.v, float), (n,)).copy()
            pid.i_term = np.broadcast_to(np.asarray(pid.i_term, float), (n,)).copy()
            pid.u_raw = np.zeros(n)
        self.dt_acc = self.dt_acc + dt
        status, d = self.filt.update(dist)
        acc = status == 0
        x_new = np.where(acc, d - self.d_center, self.x)
        saved = (pid.x_prev.copy(), pid.v.copy(), pid.i_term.copy(), np.asarray(pid.u_raw).copy())
        u = pid.update(x_new, self.target, self.dt_acc)
        pid.x_prev, pid.v, pid.i_term, pid.u_raw = (
            np.where(acc, np.broadcast_to(new, (n,)), old)
            for new, old in zip((pid.x_prev, pid.v, pid.i_term, pid.u_raw), saved))
        self.u = np.where(acc, u, self.u)
        self.x = x_new
        self.dt_acc = np.where(acc, 0.0, self.dt_acc)
        clamp = np.where(np.abs(pid.u_raw) > pid.tilt_max, F_CLAMP, 0)
        return np.where(acc, clamp, status)
