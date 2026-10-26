"""One plate axis: ball physics + servo + loop delay + camera noise.

Signal chain per time step (dt = 2 ms):

  camera frame (30 Hz): measured x = true x + noise  ->  controller -> tilt command
  command takes effect `delay_s` later (camera + processing + serial + servo onset)
  firmware: tilt -> servo angle (assumed linkage ratio), servo dead band + resolution
  servo moves toward its target: first-order lag, limited speed
  plate tilt = servo angle * real linkage ratio (+ level offset)
  ball: x'' = k * g * sin(tilt) - friction * x'   (rolling without slipping)

Everything is vectorised: x0, the controller gains, delay_s and gain_error may be
arrays, and N independent simulations run side by side.
"""

from dataclasses import dataclass, fields

import numpy as np

G_MM = 9810.0  # mm/s^2
BALL_FACTOR = {"pingpong": 3 / 5, "solid": 5 / 7}  # m r^2 / (m r^2 + J), spec §5.1
PLATE_TILT_LIMIT_DEG = 15.0  # mechanical stop


@dataclass
class SimParams:
    delay_s: float = 0.12  # total loop delay; array allowed
    frame_rate: float = 30.0
    noise_mm: float = 0.5  # camera position noise (1 sigma)
    ball: str = "pingpong"
    friction_per_s: float = 0.0  # viscous rolling friction (felt > 0)
    linkage_ratio: float = 0.15  # plate deg per servo deg (TBD on hardware)
    gain_error: float = 1.0  # real / assumed linkage ratio (calibration error); array allowed
    servo_rate_dps: float = 600.0  # SG90: ~0.1 s / 60 deg
    servo_tau_s: float = 0.03
    servo_deadband_deg: float = 0.5
    servo_res_deg: float = 0.1  # writeMicroseconds resolution
    level_offset_deg: float = 0.0  # plate tilt when the servo is at "neutral"
    plate_half_mm: float = 125.0
    dt: float = 0.002

    @classmethod
    def from_config(cls, cfg, **overrides):
        """Sim parameters from config.json: "sim" section + measured latency."""
        known = {f.name for f in fields(cls)}
        values = {k: v for k, v in cfg["sim"].items() if k in known}
        lat = cfg.get("latency_ms", {})
        if "servo" in lat:
            values["delay_s"] = (lat["servo"] + cfg["sim"].get("processing_ms", 0.0)) / 1000
        values["plate_half_mm"] = cfg["plate_width_mm"] / 2
        values.update(overrides)
        return cls(**values)


def simulate(controller, p, x0, target=0.0, duration=8.0, push=None, seed=0):
    """Run N simulations at once.

    target: mm, or a function t -> mm (path following).
    push: (t_s, dv_mm_s) adds a velocity kick (finger push) at time t_s.
    Returns dict with per-frame arrays t (F,), x, x_meas, u, tilt (F, N) and per-run
    fell (bool) / t_fell (s, inf if the ball stayed on).
    """
    rng = np.random.default_rng(seed)
    n = np.broadcast(
        np.asarray(x0), np.asarray(controller.kp), np.asarray(controller.ki),
        np.asarray(controller.kd), np.asarray(p.delay_s), np.asarray(p.gain_error),
    ).size
    cols = np.arange(n)
    delay = np.broadcast_to(np.asarray(p.delay_s, float), (n,))
    gain_error = np.broadcast_to(np.asarray(p.gain_error, float), (n,))
    k_ball = BALL_FACTOR[p.ball] * G_MM
    fps, dt = p.frame_rate, p.dt

    x = np.broadcast_to(np.asarray(x0, float), (n,)).copy()
    v = np.zeros(n)
    servo = np.zeros(n)  # servo angle relative to neutral, deg
    held = np.zeros(n)  # servo target after dead band / quantisation
    fell = np.zeros(n, bool)
    t_fell = np.full(n, np.inf)

    n_frames = int(duration * fps) + 1
    hist = np.zeros((n_frames, n))  # tilt command issued at each frame
    rec = {"t": [], "x": [], "x_meas": [], "u": [], "tilt": []}
    tilt = np.full(n, p.level_offset_deg)
    controller.reset()

    frame = 0
    for i in range(int(round(duration / dt))):
        t = i * dt
        if frame < n_frames and t >= frame / fps - 1e-9:
            tgt = target(t) if callable(target) else target
            meas = x + rng.normal(0.0, p.noise_mm, n)
            u = np.broadcast_to(controller.update(meas, tgt, 1.0 / fps), (n,))
            hist[frame] = u
            for key, val in (("t", t), ("x", x.copy()), ("x_meas", meas), ("u", u.copy()), ("tilt", tilt.copy())):
                rec[key].append(val)
            frame += 1

        # command in effect now: latest frame k with k/fps + delay <= t
        k_eff = np.floor((t - delay) * fps + 1e-9).astype(int)
        u_eff = np.where(k_eff >= 0, hist[np.clip(k_eff, 0, n_frames - 1), cols], 0.0)

        # firmware + servo
        servo_cmd = u_eff / p.linkage_ratio
        moved = np.abs(servo_cmd - held) > p.servo_deadband_deg
        held = np.where(moved, np.round(servo_cmd / p.servo_res_deg) * p.servo_res_deg, held)
        step = (held - servo) * min(dt / p.servo_tau_s, 1.0)
        servo += np.clip(step, -p.servo_rate_dps * dt, p.servo_rate_dps * dt)
        tilt = np.clip(
            servo * p.linkage_ratio * gain_error + p.level_offset_deg,
            -PLATE_TILT_LIMIT_DEG, PLATE_TILT_LIMIT_DEG,
        )

        # ball
        a = k_ball * np.sin(np.radians(tilt)) - p.friction_per_s * v
        v += a * dt
        if push is not None and abs(t - push[0]) < dt / 2:
            v += push[1]
        x += v * dt
        off = (np.abs(x) > p.plate_half_mm) & ~fell
        fell |= off
        t_fell[off] = t
        x[fell] = np.clip(x[fell], -p.plate_half_mm, p.plate_half_mm)
        v[fell] = 0.0

    out = {k: np.asarray(vals) for k, vals in rec.items()}
    out["fell"], out["t_fell"] = fell, t_fell
    return out
