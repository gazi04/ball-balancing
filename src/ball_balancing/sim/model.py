"""One axis: ball physics + servo + loop delay + sensor. Two front ends share the plant:

  simulate       camera loop (Phase 2): 30 Hz frames, measured x = true x + Gaussian noise
                 -> controller (PID) -> tilt command
  simulate_beam  ultrasonic beam loop (Phase 3): every loop period the sensor reads
                 d = x + d_center + noise, with outliers and missing echoes; the firmware
                 twin controllers.BeamLoop (BeamFilter -> PID) turns it into a tilt command

Plant, per time step (dt = 2 ms):

  command takes effect `delay_s` later (camera chain, or echo + compute + servo onset)
  firmware: tilt -> servo angle (assumed linkage ratio), servo dead band + resolution;
            with servo_frame_s > 0 a new pulse width is latched only every PWM frame
  servo moves toward its target: first-order lag, limited speed
  tilt = servo angle * real linkage ratio (+ level offset), mechanical tilt limit
  ball: x'' = k * g * sin(tilt) - friction * x'   (rolling without slipping)
  leaving the travel limits = ball lost (`fell`)

Everything is vectorised: x0, the controller gains, delay_s and gain_error may be
arrays, and N independent simulations run side by side.
"""

import collections
from dataclasses import dataclass, fields

import numpy as np

G_MM = 9810.0  # mm/s^2
BALL_FACTOR = {"pingpong": 3 / 5, "solid": 5 / 7}  # m r^2 / (m r^2 + J), spec §5.1
PLATE_TILT_LIMIT_DEG = 15.0  # mechanical stop of the camera-era plate
OUTLIER_MAX_MM = 400.0  # ultrasonic outliers: uniform 0..this (rails, far end, multipath)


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
    # beam / ultrasonic additions (defaults = camera behaviour)
    tilt_limit_deg: float = PLATE_TILT_LIMIT_DEG
    travel_mm: tuple | None = None  # (min, max) ball x; None = ±plate_half_mm
    servo_frame_s: float = 0.0  # PWM frame: new pulse width latched only this often (0 = always)
    outlier_rate: float = 0.0  # fraction of readings replaced by uniform 0..OUTLIER_MAX_MM
    dropout_rate: float = 0.0  # fraction of readings with no echo (-1)
    d_center_mm: float = 150.0  # sensor reading with the ball at the pivot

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

    @classmethod
    def from_beam_config(cls, cfg, **overrides):
        """Sim parameters for the 1D beam from config `beam` (geometry, filter period) and
        `beam.sim` (estimates until measured in Phase 4)."""
        b = cfg["beam"]
        s = b["sim"]
        values = {
            "delay_s": s["delay_ms"] / 1000,
            "frame_rate": 1000.0 / b["filter"]["period_ms"],
            "noise_mm": s["noise_mm"],
            "ball": s["ball"],
            "friction_per_s": s["friction_per_s"],
            "linkage_ratio": b["linkage_ratio"],
            "servo_rate_dps": s["servo_rate_dps"],
            "servo_tau_s": s["servo_tau_s"],
            "servo_deadband_deg": s["servo_deadband_deg"],
            "servo_res_deg": s["servo_res_deg"],
            "servo_frame_s": s["servo_frame_ms"] / 1000,
            "tilt_limit_deg": s["tilt_limit_deg"],
            "travel_mm": tuple(b["travel_mm"]),
            "outlier_rate": s["outlier_rate"],
            "dropout_rate": s["dropout_rate"],
            "d_center_mm": b["d_center_mm"],
        }
        values.update(overrides)
        return cls(**values)


def _run(p, n, x0, duration, sample, push):
    """Shared time loop. `sample(t)` is called at every sensor sample with the true
    state in `st` and returns (tilt command (n,), dict of extra per-sample records)."""
    cols = np.arange(n)
    delay = np.broadcast_to(np.asarray(p.delay_s, float), (n,))
    gain_error = np.broadcast_to(np.asarray(p.gain_error, float), (n,))
    k_ball = BALL_FACTOR[p.ball] * G_MM
    fps, dt = p.frame_rate, p.dt
    lo, hi = p.travel_mm if p.travel_mm is not None else (-p.plate_half_mm, p.plate_half_mm)

    st = {"x": np.broadcast_to(np.asarray(x0, float), (n,)).copy(), "tilt": np.full(n, p.level_offset_deg)}
    v = np.zeros(n)
    servo = np.zeros(n)  # servo angle relative to neutral, deg
    held = np.zeros(n)  # servo target after dead band / quantisation
    fell = np.zeros(n, bool)
    t_fell = np.full(n, np.inf)
    pwm_frame = -1

    n_frames = int(duration * fps) + 1
    hist = np.zeros((n_frames, n))  # tilt command issued at each sample
    rec = collections.defaultdict(list)

    frame = 0
    for i in range(int(round(duration / dt))):
        t = i * dt
        x = st["x"]
        if frame < n_frames and t >= frame / fps - 1e-9:
            u, extra = sample(t, st)
            hist[frame] = u
            rec["t"].append(t)
            rec["x"].append(x.copy())
            for key, val in extra.items():
                rec[key].append(val)
            rec["u"].append(u.copy())
            rec["tilt"].append(st["tilt"].copy())
            frame += 1

        # command in effect now: latest sample k with k/fps + delay <= t
        k_eff = np.floor((t - delay) * fps + 1e-9).astype(int)
        u_eff = np.where(k_eff >= 0, hist[np.clip(k_eff, 0, n_frames - 1), cols], 0.0)

        # firmware + servo (with a PWM frame, the servo only sees a new width once per frame)
        latch = True
        if p.servo_frame_s > 0:
            f = int(t / p.servo_frame_s + 1e-9)
            latch, pwm_frame = f != pwm_frame, f
        if latch:
            servo_cmd = u_eff / p.linkage_ratio
            moved = np.abs(servo_cmd - held) > p.servo_deadband_deg
            held = np.where(moved, np.round(servo_cmd / p.servo_res_deg) * p.servo_res_deg, held)
        step = (held - servo) * min(dt / p.servo_tau_s, 1.0)
        servo += np.clip(step, -p.servo_rate_dps * dt, p.servo_rate_dps * dt)
        st["tilt"] = np.clip(
            servo * p.linkage_ratio * gain_error + p.level_offset_deg,
            -p.tilt_limit_deg, p.tilt_limit_deg,
        )

        # ball
        a = k_ball * np.sin(np.radians(st["tilt"])) - p.friction_per_s * v
        v += a * dt
        if push is not None and abs(t - push[0]) < dt / 2:
            v += push[1]
        x += v * dt
        off = ((x < lo) | (x > hi)) & ~fell
        fell |= off
        t_fell[off] = t
        x[fell] = np.clip(x[fell], lo, hi)
        v[fell] = 0.0

    out = {k: np.asarray(vals) for k, vals in rec.items()}
    out["fell"], out["t_fell"] = fell, t_fell
    return out


def _n_runs(*arrays):
    return np.broadcast(*(np.asarray(a) for a in arrays)).size


def simulate(controller, p, x0, target=0.0, duration=8.0, push=None, seed=0):
    """Camera loop: run N simulations at once.

    target: mm, or a function t -> mm (path following).
    push: (t_s, dv_mm_s) adds a velocity kick (finger push) at time t_s.
    Returns dict with per-frame arrays t (F,), x, x_meas, u, tilt (F, N) and per-run
    fell (bool) / t_fell (s, inf if the ball stayed on).
    """
    rng = np.random.default_rng(seed)
    n = _n_runs(x0, controller.kp, controller.ki, controller.kd, p.delay_s, p.gain_error)
    controller.reset()

    def sample(t, st):
        tgt = target(t) if callable(target) else target
        meas = st["x"] + rng.normal(0.0, p.noise_mm, n)
        u = np.broadcast_to(controller.update(meas, tgt, 1.0 / p.frame_rate), (n,))
        return u, {"x_meas": meas}

    return _run(p, n, x0, duration, sample, push)


def simulate_beam(loop, p, x0, target=0.0, duration=8.0, push=None, seed=0):
    """Ultrasonic beam loop with the firmware twin `loop` (controllers.BeamLoop, array gains
    allowed): run N simulations at once.

    Each loop period: d = x + d_center + N(0, noise_mm); a fraction dropout_rate has no
    echo (-1), a fraction outlier_rate is replaced by uniform 0..OUTLIER_MAX_MM.
    loop.step(d, period) -> flags; the command is loop.u (held when a reading is rejected).
    Returns simulate()'s keys plus dist (raw readings) and flags (F, N).
    """
    rng = np.random.default_rng(seed)
    pid = loop.pid
    n = _n_runs(x0, pid.kp, pid.ki, pid.kd, p.delay_s, p.gain_error)
    loop.reset()
    period = 1.0 / p.frame_rate

    def sample(t, st):
        loop.target = target(t) if callable(target) else target
        d = st["x"] + p.d_center_mm + rng.normal(0.0, p.noise_mm, n)
        r = rng.random(n)
        spike = rng.uniform(0.0, OUTLIER_MAX_MM, n)
        d = np.where(r < p.dropout_rate, -1.0, np.where(r < p.dropout_rate + p.outlier_rate, spike, d))
        flags = loop.step(d, period)
        u = np.broadcast_to(np.asarray(loop.u, float), (n,))
        return u, {"dist": d, "flags": np.asarray(flags)}

    return _run(p, n, x0, duration, sample, push)
