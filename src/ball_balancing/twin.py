"""Digital twin of the 1D beam (implementation plan §3.1, docs/digital-twin-plan.md).

Servo command reconstruction (T5, TW-D3, TW-D6): `load_run` reads a run folder,
`servo_commands` rebuilds what the board commanded the servo to from the telemetry flags and
the commands in events.csv, on the board's t_ms time base (`board_times`).

Synthetic sessions (T4, TW-D7). `synth_session` runs a scripted bb-beam session in
simulated time against the firmware mirror (FakeESP) and the plant-backed fake ball
(beam.ball_plant), and writes a run folder in exactly the bb-beam format, through the same
beam.Recorder. Replay, identification and monitoring are tested on these sessions, whose
truth is known.

Timing (TW-D3, TW-D7): laptop time 0 = board time 0 (port opened). A command is logged `tx`
at laptop time t and reaches the board at t + LINK_S; a line the board sends at board time
t_b arrives at t_b + LINK_S + jitter (uniform 0..JITTER_S). Like bb-beam: the beam config is
pushed first (S N K F G T; logged at t_s 0, the Recorder start), D lines from before the
Recorder starts are not recorded, and S is sent on exit.

Script: a list of (t_s, line), t_s = laptop time in s. A line starting with "!" acts on the
fake ball instead of going to the board, and is not logged (the run files must look like a
real run): "!push <dv mm/s>" (a flick), "!place <x mm>" (ball put down at rest).
"""

import copy
import csv
import json
import queue
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from . import runlog
from .beam import Recorder, ball_plant
from .config import DEFAULT_CONFIG, _merge, load_config
from .controllers import F_ENABLED, F_INVALID, F_OUTLIER, F_WATCHDOG
from .link import D_FIELDS, FW_VERSION, FakeESP, beam_commands

LINK_S = 0.002  # one-way laptop <-> board (USB serial at 115200, short line)
JITTER_S = 0.001  # extra laptop-side arrival jitter, uniform
PUSH_START_S = 0.05  # config push starts this long after the port is opened
TRUTH_KEYS = ("neutral", "ratio", "sign", "offset_deg", "x0")


class _Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def default_script(beam):
    """2 s stopped, open-loop A steps of +-5 servo deg around the configured neutral, ball put
    back, E, setpoint steps T -30 / +40 / 0, a push, S."""
    n = float(beam["neutral_deg"])
    return [
        (2.0, f"A {n + 5:g}"),
        (2.8, f"A {n - 5:g}"),
        (3.6, f"A {n:g}"),
        (4.0, "!place 0"),
        (4.5, "E"),
        (7.5, "T -30"),
        (10.5, "T 40"),
        (13.5, "T 0"),
        (16.0, "!push 200"),
        (19.0, "S"),
    ]


def default_truth(beam):
    """The real beam = what the config says (calibration right); a fault = a different truth."""
    return {"neutral": float(beam["neutral_deg"]), "ratio": float(beam["linkage_ratio"]),
            "sign": int(beam["sign"]), "offset_deg": 0.0, "x0": 0.0}


def synth_session(script=None, truth=None, cfg=None, out_dir=None, seed=0, duration=None,
                  note="synthetic", plot=False):
    """Run a scripted session in simulated time; write a bb-beam run folder to out_dir
    (default: logs/<timestamp>_synth-beam). Returns the folder path.

    truth: overrides of default_truth (neutral, ratio, sign, offset_deg, x0) and of beam.sim
    (delay_ms, noise_mm, outlier_rate, servo_tau_s, ...). duration: laptop seconds before the
    exit S (default: last script time + 1 s). Same arguments -> the same files."""
    cfg = json.loads(json.dumps(cfg if cfg is not None else load_config()))
    beam = cfg["beam"]
    beam["source"] = "ultrasonic"  # the synthetic ball is read by the board's own sensor
    script = sorted(default_script(beam) if script is None else script, key=lambda e: e[0])
    tr = {**default_truth(beam), **(truth or {})}
    sim_over = {k: v for k, v in tr.items() if k not in TRUTH_KEYS}
    unknown = set(sim_over) - set(beam["sim"])
    if unknown:
        raise ValueError(f"unknown truth keys: {sorted(unknown)}")
    if duration is None:
        duration = (script[-1][0] if script else 0.0) + 1.0
    rng = np.random.default_rng(seed)

    clock = _Clock()
    fake = FakeESP(clock=clock)
    plant = ball_plant(fake, beam, neutral=tr["neutral"], ratio=tr["ratio"], sign=tr["sign"],
                       x0=tr["x0"], seed=seed + 1, offset_deg=tr["offset_deg"], **sim_over)
    fake.sensor = plant
    fake._out.get_nowait()  # READY, read by the Link handshake
    servo_log = []  # the FakeESP's every servo write (board s, deg): truth for T5 / T6
    to_plant = fake.servo_listener

    def listen(t_b, deg):
        servo_log.append((t_b, deg))
        to_plant(t_b, deg)

    fake.servo_listener = listen

    meta = {"port": "synthetic", "firmware": FW_VERSION, "note": note, "pushed": True,
            "synthetic": {"truth": {**plant.truth, **tr}, "script": [list(e) for e in script],
                          "seed": seed, "duration_s": duration, "link_s": LINK_S,
                          "jitter_s": JITTER_S}}
    if out_dir is None:
        run_dir = runlog.new_run("synth-beam", cfg, meta, root=runlog.LOGS_DIR)
    else:
        run_dir = Path(out_dir)
        run_dir.mkdir(parents=True, exist_ok=True)
        (run_dir / "config.json").write_text(json.dumps(cfg, indent=2))
        (run_dir / "meta.json").write_text(json.dumps(
            {"tag": "synth-beam", "started": "synthetic", "git": runlog._git_state(), **meta}, indent=2))

    link = SimpleNamespace(lines=queue.Queue(), other=[])
    pending = []  # (laptop arrival time, text), in board order

    def board_until(t_board):
        """Run the board up to t_board; collect what it sends."""
        clock.t = max(clock.t, t_board)
        fake.tick_due()
        _drain()

    def _drain():
        while True:
            try:
                text = fake._out.get_nowait().decode().strip()
            except queue.Empty:
                return
            t_b = int(text.split()[1]) / 1000.0 if text.startswith("D ") else clock.t
            pending.append((t_b + LINK_S + rng.uniform(0.0, JITTER_S), text))

    def send(t_laptop, line):
        board_until(t_laptop + LINK_S)
        fake.write((line + "\n").encode())
        _drain()

    # config push before the Recorder exists (bb-beam: push_config, then runlog + Recorder)
    t = PUSH_START_S
    pushed = []
    for cmd in ["S", *beam_commands(beam)]:
        send(t, cmd)
        replies = [p for p in pending if not p[1].startswith("D ")]
        if not replies or not replies[-1][1].startswith("OK"):
            raise RuntimeError(f"FakeESP rejected '{cmd}': {replies[-1][1] if replies else None}")
        pushed.append((cmd, replies[-1][1]))
        t = replies[-1][0] + 0.0005
        pending.clear()  # D lines during the push go to link.other, never recorded

    rec = Recorder(link, run_dir, beam["filter"]["period_ms"])
    rec.t0 = t
    for cmd, reply in pushed:
        rec.event(rec.t0, "tx", cmd)
        rec.event(rec.t0, "rx", reply)

    def deliver(until):
        """Hand every line that has arrived by laptop time `until` to the Recorder."""
        pending.sort(key=lambda p: p[0])
        while pending and pending[0][0] <= until:
            link.lines.put(pending.pop(0))
        rec.poll()

    t_end = rec.t0 + duration
    for t_s, line in script:
        t_l = rec.t0 + t_s
        if t_l > t_end:
            break
        board_until(t_l)
        deliver(t_l)
        if line.startswith("!"):
            word, arg = line[1:].split()
            plant.advance(clock.t)
            if word == "push":
                plant.state["v"] += float(arg)
            elif word == "place":
                plant.place(float(arg))
            else:
                raise ValueError(f"unknown plant action: {line}")
            continue
        rec.event(t_l, "tx", line)
        send(t_l, line)
    board_until(t_end)
    deliver(t_end)
    rec.event(t_end, "tx", "S")  # bb-beam always stops the board on exit
    send(t_end, "S")
    board_until(t_end + 0.1)  # bb-beam waits 0.1 s, then polls once more
    deliver(t_end + 0.1)

    with open(run_dir / "synthetic_servo.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_board_ms", "servo_deg"])
        w.writerows([round(t_b * 1000, 3), deg] for t_b, deg in servo_log)
    with open(run_dir / "synthetic_sensor.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_board_ms", "x_true_mm", "kind"])
        w.writerows([int(round(t_b * 1000)), round(x, 4), kind] for t_b, x, kind in plant.log)

    summary = rec.summary()
    (run_dir / "summary.json").write_text(json.dumps(summary, indent=2))
    rec.close()
    if plot:
        from .beam import save_plot
        save_plot(run_dir / "plot.png", rec.rows, beam, f"{run_dir.name}  {note}")
    return run_dir


# ---------------------------------------------------------------- run files (T5)
def load_run(run_dir):
    """A bb-beam (or synthetic) run folder -> (rows, events, cfg). rows: telemetry dicts with
    numbers; events: (t_s, dir, text) tuples; cfg: the run's config.json snapshot, deep-merged
    over today's defaults (older runs predate keys such as beam.sim / beam.twin)."""
    run_dir = Path(run_dir)
    with open(run_dir / "telemetry.csv", newline="") as f:
        rows = [{"t_s": float(r["t_s"]), "t_ms": int(r["t_ms"]),
                 **{k: float(r[k]) for k in D_FIELDS[1:-1]}, "flags": int(r["flags"])}
                for r in csv.DictReader(f)]
    with open(run_dir / "events.csv", newline="") as f:
        events = [(float(r["t_s"]), r["dir"], r["text"]) for r in csv.DictReader(f)]
    cfg = copy.deepcopy(DEFAULT_CONFIG)
    _merge(cfg, json.loads((run_dir / "config.json").read_text()))
    return rows, events, cfg


def board_times(rows, t_s, link_ms=LINK_S * 1000, window=33):
    """Laptop times (s) -> board time (ms) (TW-D6), returned as (rx, tx):
    rx = when the board sent a line that arrived at t_s, tx = when a command sent at t_s
    reached the board.

    off = t_ms - 1000 t_s of the D rows = clock offset - arrival delay (link + jitter); a
    rolling max over `window` rows removes the jitter, linear interpolation follows clock
    drift, outside the rows the nearest offset holds. So rx = 1000 t_s + off, and
    tx = rx + 2 link_ms (the clock offset is off + link, plus the command's own trip)."""
    t_s = np.atleast_1d(np.asarray(t_s, float))
    if not rows:
        raise ValueError("board_times: no telemetry rows")
    lt = np.array([r["t_s"] for r in rows])
    off = np.array([r["t_ms"] for r in rows], float) - 1000.0 * lt
    if off.size >= window:
        pad = np.pad(off, window // 2, mode="edge")
        off = np.lib.stride_tricks.sliding_window_view(pad, window).max(axis=1)[: lt.size]
    rx = 1000.0 * t_s + np.interp(t_s, lt, off)
    return rx, rx + 2.0 * link_ms


_SERVO_CMDS = {"S", "N", "K", "A", "C", "SWEEP", "E"}


def _reply_matches(cmd, line, reply):
    w = reply.split()
    if not w:
        return False
    if w[0] == "OK":
        return len(w) > 1 and w[1] == cmd
    if reply.startswith("ERR busy:"):
        return reply.split(":", 1)[1].strip() == cmd
    if reply.startswith(("ERR bad:", "ERR unknown:")):
        return reply.split(":", 1)[1].strip() == line
    return False


def _accepted_commands(events):
    """[(t_s tx, t_s of the reply, line)] of the servo-relevant commands the board said OK to.
    Replies are paired by command word, not position (OK SWEEP comes when the sweep ends)."""
    rx = [(i, t, text) for i, (t, d, text) in enumerate(events) if d == "rx"]
    used, out = set(), []
    for i, (t, d, line) in enumerate(events):
        if d != "tx" or not line.split():
            continue
        cmd = line.split()[0]
        if cmd not in _SERVO_CMDS:
            continue
        for j, t_r, text in rx:
            if j > i and j not in used and _reply_matches(cmd, line, text):
                used.add(j)
                if text.startswith("OK"):
                    out.append((t, t_r, line))
                break
    return out


def servo_commands(rows, events, cfg, link_ms=LINK_S * 1000):
    """Rebuild the servo command of a run (TW-D3). Returns a dict:

      servo     (n,) servo command (abs deg) in effect right after each row's sample
      valid     (n,) bool, False while a SWEEP runs (servo path not modelled)
      neutral, ratio, sign   (n,) the firmware's conversion values at each row
      changes   [(t_ms, servo_deg)] every change of the command, in board time; t_ms is
                fractional for commands (board receive time), the sample time for loop writes

    Rules: enabled + accepted reading -> neutral + sign*u/ratio (firmware values); enabled +
    rejected -> unchanged; watchdog -> neutral; S -> neutral; while stopped N -> the new
    neutral, A -> clamp(deg, 0, 180), C -> 90; SWEEP from its send to OK SWEEP -> invalid,
    then neutral. A command acts on receipt (send time mapped to t_ms + link_ms); only
    commands answered with OK count. On a tie the sample comes first (as in FakeESP).
    """
    b = cfg["beam"]
    fw = {"neutral": float(b["neutral_deg"]), "ratio": float(b["linkage_ratio"]), "sign": int(b["sign"])}
    cmds = _accepted_commands(events)
    if cmds:
        _, tx_ms = board_times(rows, [c[0] for c in cmds], link_ms)
        rx_ms, _ = board_times(rows, [c[1] for c in cmds], link_ms)
    queue_ = []  # (board ms, order, kind, payload)
    for k, (_, _, line) in enumerate(cmds):
        word, *args = line.split()
        if word == "SWEEP":
            queue_.append((tx_ms[k], 1, "sweep_on", None))
            queue_.append((rx_ms[k], 1, "sweep_off", None))
        else:
            queue_.append((tx_ms[k], 1, word, [float(a) for a in args]))
    for i, r in enumerate(rows):
        queue_.append((float(r["t_ms"]), 0, "row", i))
    queue_.sort(key=lambda e: (e[0], e[1]))

    n = len(rows)
    out = {"servo": np.empty(n), "valid": np.ones(n, bool), "neutral": np.empty(n),
           "ratio": np.empty(n), "sign": np.empty(n, int), "changes": []}
    servo = fw["neutral"]
    enabled = sweeping = False
    changes = out["changes"]

    def set_servo(t, deg):
        nonlocal servo
        if deg != servo or not changes:
            changes.append((t, deg))
        servo = deg

    set_servo(queue_[0][0] if queue_ else 0.0, servo)
    for t, _, kind, p in queue_:
        if kind == "row":
            r = rows[p]
            f = r["flags"]
            enabled = bool(f & F_ENABLED)
            if enabled:
                if f & F_WATCHDOG:
                    set_servo(t, fw["neutral"])
                elif not f & (F_INVALID | F_OUTLIER):
                    set_servo(t, fw["neutral"] + fw["sign"] * r["u_deg"] / fw["ratio"])
            out["servo"][p], out["valid"][p] = servo, not sweeping
            out["neutral"][p], out["ratio"][p], out["sign"][p] = fw["neutral"], fw["ratio"], fw["sign"]
        elif kind == "S":
            enabled = sweeping = False
            set_servo(t, fw["neutral"])
        elif kind == "E":
            enabled = True
        elif kind == "N":
            fw["neutral"] = p[0]
            if not (enabled or sweeping):
                set_servo(t, fw["neutral"])
        elif kind == "K":
            fw["ratio"], fw["sign"] = p[0], int(p[1])
        elif kind == "A":
            set_servo(t, min(max(p[0], 0.0), 180.0))
        elif kind == "C":
            set_servo(t, 90.0)
        elif kind == "sweep_on":
            sweeping = True
        elif kind == "sweep_off":
            sweeping = False
            set_servo(t, fw["neutral"])
    return out


# ---------------------------------------------------------------- observer (T6)
REINIT_S = 0.5  # no accepted reading for this long -> re-init at the next one (TW-D4)
TRAVEL_MARGIN_MM = 10.0  # a reading further outside the travel than this is not the ball (end cap,
                         # hand, wrong d_center): treated like an out-of-gate reading
REINIT_GATED = 5  # this many gated readings in a row = the ball really is elsewhere (placed,
                  # pushed): re-init at the next one (5 random outliers in a row: ~1e-8)
P0 = (50.0**2, 300.0**2, 200.0**2)  # initial variances of x (mm), v (mm/s), b (mm/s^2)
HORIZON_SIGMA_MM = 3.0  # start an e_H copy only when the start state's own uncertainty,
                        # carried to the horizon sqrt((F_H P F_H^T)[0,0]), is below this (mm;
                        # settled filter ~1.9 mm at the default Q): after a (re-)init an
                        # unconverged v / b (strongly correlated) is not model error


class Twin:
    """Kalman filter on [x, v, b] driven by the known servo command (TW-D4, TW-D5).

    The plant is the sim's: commands -> DelayLine -> ServoChain (absolute servo degrees, true
    neutral / sign * ratio, TW-D2) -> tilt -> ball_accel, in 2 ms steps on the board's t_ms.
    The tilt does not depend on the ball, so it is computed once per step and drives both the
    filter and the open-loop horizon copies. b is a constant acceleration bias (neutral offset,
    sag): a monitor signal itself (tilt offset = asin(b / (k g))).

    command(t_ms, deg): a servo command change (from servo_commands' change list).
    step(row, servo_cmd=None, valid=True) -> dict for twin.csv: integrate to the row, update
    with the raw reading z = dist - d_center, then (if given) apply the row's own servo write.

    params override the true plant (default: the config; TW-D2): neutral, ratio, sign,
    offset_deg, and any beam.sim key (delay_ms, servo_tau_s, friction_per_s, ...).
    """

    def __init__(self, cfg, params=None):
        from .sim.model import BALL_FACTOR, DT_PLANT, G_MM, DelayLine, ServoChain

        b = cfg["beam"]
        p = {"neutral": float(b["neutral_deg"]), "ratio": float(b["linkage_ratio"]),
             "sign": int(b["sign"]), "offset_deg": 0.0, **b["sim"], **(params or {})}
        tw = b.get("twin", {})
        self.p, self.cfg = p, cfg
        self.q_v, self.q_b = float(tw.get("q_v", 0.5)), float(tw.get("q_b", 10.0))
        self.gate = float(tw.get("gate", 4.0))
        self.horizon_s = float(tw.get("horizon_s", 0.5))
        self.R = float(p["noise_mm"]) ** 2
        self.d_center = float(b["d_center_mm"])
        self.gate_mm = (float(b["filter"]["min_mm"]), float(b["filter"]["max_mm"]))
        self.lo, self.hi = (float(v) for v in b["travel_mm"])
        self.k = BALL_FACTOR[p["ball"]] * G_MM
        self.b_max = self.k * float(np.sin(np.radians(p["tilt_limit_deg"])))  # largest physical bias
        self.fr = float(p["friction_per_s"])
        self.dt = DT_PLANT
        self._DelayLine, self._ServoChain = DelayLine, ServoChain
        self.chain = self.delay = None
        self.t = None  # model time, s
        self.s = np.zeros(3)  # x, v, b
        self.P = np.diag(P0)
        self.init = False
        self.t_update = -np.inf  # last accepted measurement, s
        self.n_gated = 0  # gated readings in a row
        self.horizons = []  # open-loop copies: dict(t0, x, v, b)
        self.t_last_horizon = -np.inf
        d, fr = self.dt, self.fr
        self._F1 = np.array([[1.0, d * (1 - fr * d), d * d], [0.0, 1 - fr * d, d], [0.0, 0.0, 1.0]])
        self._Fn = {}

    # -- plant
    def _start(self, t_s, servo_deg):
        p = self.p
        self.delay = self._DelayLine(1, p["delay_ms"] / 1000.0, servo_deg)
        self.chain = self._ServoChain(
            1, ratio=p["sign"] * p["ratio"], ref=p["neutral"], offset=p["offset_deg"],
            tau_s=p["servo_tau_s"], rate_dps=p["servo_rate_dps"], deadband_deg=p["servo_deadband_deg"],
            res_deg=p["servo_res_deg"], frame_s=p["servo_frame_ms"] / 1000.0,
            tilt_limit_deg=p["tilt_limit_deg"], servo0=servo_deg)
        self.t = t_s

    def command(self, t_ms, deg):
        if self.delay is None:
            self._start(t_ms / 1000.0, deg)
        self.delay.push(t_ms / 1000.0, deg)

    def _fn(self, n):
        if n not in self._Fn:
            self._Fn[n] = np.linalg.matrix_power(self._F1, n)
        return self._Fn[n]

    def _advance(self, t_new):
        """Integrate filter mean, covariance and horizon copies from self.t to t_new."""
        from .sim.model import ball_accel

        n = int((t_new - self.t) / self.dt + 1e-9)
        if n <= 0:
            return
        x, v, bb = (float(a) for a in self.s)
        hs = self.horizons
        dt, fr, k, lo, hi = self.dt, self.fr, self.k, self.lo, self.hi
        t = self.t
        for _ in range(n):
            tilt = float(self.chain.step(self.delay.at(t), t, dt)[0])
            a_in = float(ball_accel(tilt, 0.0, k))
            v += (a_in + bb - fr * v) * dt
            x += v * dt
            if not lo <= x <= hi:
                x, v = min(max(x, lo), hi), 0.0
            for h in hs:
                h["v"] += (a_in + h["b"] - fr * h["v"]) * dt
                h["x"] += h["v"] * dt
                if not lo <= h["x"] <= hi:
                    h["x"], h["v"] = min(max(h["x"], lo), hi), 0.0
            t += dt
        self.t = t
        self.s[:] = (x, v, bb)
        T = n * dt
        F = self._fn(n)
        self.P = F @ self.P @ F.T + np.diag([0.0, self.q_v * T, self.q_b * T])

    # -- one telemetry row
    def step(self, row, servo_cmd=None, valid=True):
        t_ms = row["t_ms"]
        t_s = t_ms / 1000.0
        if self.delay is None:
            self._start(t_s, servo_cmd if servo_cmd is not None else self.p["neutral"])
        self._advance(t_s)
        dist = row["dist_mm"]
        out = {"t_ms": t_ms, "z": np.nan, "x_prior": float(self.s[0]), "x": np.nan, "v": np.nan,
               "b": np.nan, "r": np.nan, "nis": np.nan, "gated": 0, "e_H": np.nan,
               "servo_cmd": np.nan, "model_valid": 0}
        seen = (dist >= 0 and self.gate_mm[0] <= dist <= self.gate_mm[1]
                and self.lo - TRAVEL_MARGIN_MM <= dist - self.d_center <= self.hi + TRAVEL_MARGIN_MM)
        reinit = False
        if dist >= 0 and not seen:
            out["gated"] = 1  # a reading, but outside the range gate
        if seen:
            z = dist - self.d_center
            out["z"] = z
            if not self.init or t_s - self.t_update > REINIT_S or self.n_gated >= REINIT_GATED:
                self.n_gated = 0
                self.s[:] = (z, 0.0, self.s[2])
                self.P = np.diag(P0)
                self.P[2, 2] = self.P[2, 2] if not self.init else max(self.P[2, 2], 50.0**2)
                self.init, reinit = True, True
                self.t_update = t_s
                self.horizons.clear()
            else:
                r = z - self.s[0]
                S = self.P[0, 0] + self.R
                out["r"], out["nis"] = r, r * r / S
                if r * r > self.gate**2 * S:
                    out["gated"] = 1
                    self.n_gated += 1
                else:
                    self.n_gated = 0
                    K = self.P[:, 0] / S
                    self.s += K * r
                    self.P -= np.outer(K, self.P[0, :])
                    self.s[2] = min(max(self.s[2], -self.b_max), self.b_max)
                    self.t_update = t_s
        ok = valid and self.init and not reinit and t_s - self.t_update <= REINIT_S
        out["model_valid"] = int(ok)
        if not ok:
            self.horizons.clear()
        out["x"], out["v"], out["b"] = (float(a) for a in self.s)

        # open-loop horizon error: compare copies that are H old with an accepted reading
        if ok and seen and not out["gated"]:
            done = [h for h in self.horizons if t_s - h["t0"] >= self.horizon_s - 1e-9]
            for h in done:
                if t_s - h["t0"] <= self.horizon_s + 0.1:
                    out["e_H"] = out["z"] - h["x"]
                self.horizons.remove(h)
        FH = self._fn(int(round(self.horizon_s / self.dt)))[0]
        settled = FH @ self.P @ FH < HORIZON_SIGMA_MM**2
        if ok and settled and t_s - self.t_last_horizon >= self.horizon_s - 1e-9:
            self.horizons.append({"t0": t_s, "x": out["x"], "v": out["v"], "b": out["b"]})
            self.t_last_horizon = t_s
        if servo_cmd is not None:
            self.command(t_ms, servo_cmd)
            out["servo_cmd"] = servo_cmd
        return out


def run_twin(rows, events, cfg, params=None):
    """Replay a run through the twin: commands from servo_commands, one Twin.step per row.
    Returns (records, summary)."""
    sc = servo_commands(rows, events, cfg)
    tw = Twin(cfg, params)
    changes = sc["changes"]
    j = 0
    recs = []
    for i, row in enumerate(rows):
        while j < len(changes) and changes[j][0] < row["t_ms"]:
            tw.command(*changes[j])
            j += 1
        rec = tw.step(row, valid=bool(sc["valid"][i]))
        rec["servo_cmd"] = float(sc["servo"][i])
        recs.append(rec)
    return recs, twin_summary(recs)


def twin_summary(recs):
    valid = np.array([r["model_valid"] for r in recs], bool)
    nis = np.array([r["nis"] for r in recs])
    gated = np.array([r["gated"] for r in recs], bool)
    r = np.array([r["r"] for r in recs])
    e = np.array([r_["e_H"] for r_ in recs])
    upd = valid & ~np.isnan(nis) & ~gated
    out = {"n": len(recs), "model_valid_frac": float(valid.mean()) if recs else 0.0,
           "nis_mean": float(np.mean(nis[upd])) if upd.any() else None,
           "r_rms_mm": float(np.sqrt(np.mean(r[upd] ** 2))) if upd.any() else None,
           "gated_frac": float(gated[valid].mean()) if valid.any() else None,
           "e_H_rms_mm": float(np.sqrt(np.nanmean(e ** 2))) if np.isfinite(e).any() else None,
           "e_H_n": int(np.isfinite(e).sum()),
           "b_final_mm_s2": float(recs[-1]["b"]) if recs and np.isfinite(recs[-1]["b"]) else None}
    return out


# ---------------------------------------------------------------- Q tuning (T7)
def excitation_script(setpoints=(-30, 40, 0, 50, -40, 0, 30, -50, 20, 0, -20, 45), every_s=1.5):
    """Open-loop A steps, ball put back, then closed loop with a setpoint step every `every_s`
    (no push: unmodelled on purpose). Uses neutral 90 (the default config)."""
    s = [(1.0, "A 95"), (1.8, "A 85"), (2.6, "A 90"), (3.0, "!place 0"), (3.5, "E")]
    s += [(5 + every_s * i, f"T {v}") for i, v in enumerate(setpoints)]
    return s + [(5 + every_s * len(setpoints) + 1, "S")]


TUNE_MISMATCH = ({"ratio": 0.9}, {"ratio": 1.1}, {"servo_tau_s": 1.5}, {"delay_ms": "+10"},
                 {"neutral": "+0.5"})  # realistic calibration errors (factor, or "+offset")


def _mismatched(cfg, m):
    b = cfg["beam"]
    base = {"ratio": b["linkage_ratio"], "neutral": b["neutral_deg"], **b["sim"]}
    out = {}
    for k, v in m.items():
        out[k] = base[k] + float(v) if isinstance(v, str) else base[k] * v
    return out


def tune_q(cfg, seeds=(0, 1, 2), grid=(0.5, 2.0, 10.0, 50.0), out_dir=None,
           nis_band=(0.8, 1.2), nis_mismatch_max=1.3, fault_ratio=1.2, fault_gain=2.0):
    """Choose beam.twin q_v, q_b from synthetic sessions (T7). For every (q_v, q_b) on the grid:
      healthy   mean NIS and e_H RMS with the true parameters,
      mismatch  worst mean NIS when the twin's parameters are a little wrong (TUNE_MISMATCH),
      fault     e_H with linkage ratio x fault_ratio / healthy e_H, worst session.
    Accepted: healthy NIS inside nis_band, mismatch NIS <= nis_mismatch_max (still consistent,
    T6's band, with a real calibration), fault >= fault_gain (faults stay visible).
    Choice: the most robust accepted pair (lowest mismatch NIS), ties -> smaller healthy e_H.
    The two goals pull apart (a model error raises both NIS and e_H): a smaller Q sees faults
    better but is overconfident with a slightly wrong calibration. Returns (choice, table)."""
    import tempfile

    cfg = json.loads(json.dumps(cfg))
    tmp = tempfile.TemporaryDirectory() if out_dir is None else None
    root = Path(out_dir or tmp.name)
    runs = [load_run(synth_session(excitation_script(), None, cfg, root / f"tune{s}", seed=s))
            for s in seeds]
    table = []
    for qv in grid:
        for qb in grid:
            c = json.loads(json.dumps(cfg))
            c["beam"]["twin"].update(q_v=qv, q_b=qb)
            nis, eh, gain, worst = [], [], [], 0.0
            for rows, events, _ in runs:
                _, s = run_twin(rows, events, c)
                _, f = run_twin(rows, events, c, {"ratio": c["beam"]["linkage_ratio"] * fault_ratio})
                nis.append(s["nis_mean"])
                eh.append(s["e_H_rms_mm"] if s["e_H_rms_mm"] is not None else np.inf)
                gain.append(f["e_H_rms_mm"] / s["e_H_rms_mm"] if s["e_H_rms_mm"] and f["e_H_rms_mm"] else 0.0)
                for m in TUNE_MISMATCH:
                    worst = max(worst, run_twin(rows, events, c, _mismatched(c, m))[1]["nis_mean"])
            table.append({"q_v": qv, "q_b": qb, "nis": float(np.mean(nis)), "e_H_mm": float(np.mean(eh)),
                          "nis_mismatch_worst": worst, "fault_gain_min": float(min(gain))})
    if tmp is not None:
        tmp.cleanup()
    return choose_q(table, nis_band, nis_mismatch_max, fault_gain), table


def choose_q(table, nis_band=(0.8, 1.2), nis_mismatch_max=1.3, fault_gain=2.0):
    """The tune_q rule on its table (marks each row "accepted"); None if nothing passes."""
    for r in table:
        r["accepted"] = bool(nis_band[0] <= r["nis"] <= nis_band[1]
                             and r["nis_mismatch_worst"] <= nis_mismatch_max
                             and r["fault_gain_min"] >= fault_gain)
    ok = [r for r in table if r["accepted"]]
    return min(ok, key=lambda r: (round(r["nis_mismatch_worst"], 3), r["e_H_mm"])) if ok else None


# ---------------------------------------------------------------- replay CLI (T8)
TWIN_COLUMNS = (("t_ms", "t_ms"), ("z_mm", "z"), ("x_prior_mm", "x_prior"), ("x_mm", "x"),
                ("v_mm_s", "v"), ("b_mm_s2", "b"), ("r_mm", "r"), ("nis", "nis"), ("gated", "gated"),
                ("e_H_mm", "e_H"), ("servo_cmd_deg", "servo_cmd"), ("model_valid", "model_valid"))
TWIN_VERSION = 1


def _cell(v):
    if isinstance(v, (int, np.integer)):
        return int(v)
    v = float(v)
    return "" if not np.isfinite(v) else round(v, 4)


def replay(run_dir, params=None, cfg_override=None, plot=True):
    """Replay a run folder through the twin (TW-D8): writes twin.csv, twin_summary.json and
    twin.png into it (telemetry.csv is never changed). Returns the summary dict."""
    run_dir = Path(run_dir)
    rows, events, cfg = load_run(run_dir)
    if cfg_override:
        _merge(cfg, cfg_override)
    if not rows:
        raise ValueError(f"{run_dir}: telemetry.csv has no rows")
    recs, summary = run_twin(rows, events, cfg, params)
    with open(run_dir / "twin.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow([c for c, _ in TWIN_COLUMNS])
        for r in recs:
            w.writerow([_cell(r[k]) for _, k in TWIN_COLUMNS])
    tw = cfg["beam"]["twin"]
    summary = {"run": run_dir.name, "twin_version": TWIN_VERSION, **summary,
               "q_v": tw["q_v"], "q_b": tw["q_b"], "gate": tw["gate"], "horizon_s": tw["horizon_s"],
               "params": params or {}}
    meta = run_dir / "meta.json"
    if meta.exists():
        syn = json.loads(meta.read_text()).get("synthetic")
        if syn:
            summary["synthetic_truth"] = syn["truth"]
    (run_dir / "twin_summary.json").write_text(json.dumps(summary, indent=2))
    if plot:
        save_twin_plot(run_dir / "twin.png", recs, f"{run_dir.name}  twin replay")
    return summary


def save_twin_plot(path, recs, title):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    a = {k: np.array([r[k] for r in recs], float) for _, k in TWIN_COLUMNS}
    t = (a["t_ms"] - a["t_ms"][0]) / 1000.0
    valid = a["model_valid"] > 0
    fig, ax = plt.subplots(4, 1, figsize=(11, 9), sharex=True)
    ax[0].plot(t, a["z"], ".", ms=2, color="0.6", label="z (raw)")
    ax[0].plot(t, np.where(valid, a["x"], np.nan), lw=1.2, label="x̂")
    g = a["gated"] > 0
    ax[0].plot(t[g], a["z"][g], "x", ms=4, color="tab:red", label="gated")
    ax[0].set_ylabel("x (mm)")
    s = ax[0].twinx()
    s.plot(t, a["servo_cmd"], lw=0.8, color="tab:green", alpha=0.6)
    s.set_ylabel("servo cmd (deg)", color="tab:green")
    ax[0].legend(loc="upper left", fontsize=8)
    ax[1].plot(t, np.where(valid, a["r"], np.nan), lw=0.8)
    ax[1].set_ylabel("r = z − x̂⁻ (mm)")
    e = np.isfinite(a["e_H"])
    ax[2].plot(t[e], a["e_H"][e], "o-", ms=3, lw=0.8)
    ax[2].axhline(0, color="0.7", lw=0.5)
    ax[2].set_ylabel("e_H (mm)")
    ax[3].plot(t, np.where(valid, a["b"], np.nan), lw=1)
    ax[3].set_ylabel("b̂ (mm/s²)")
    ax[3].set_xlabel("t (s, board)")
    for x in ax:
        x.grid(alpha=0.3)
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def _parse_kv(items):
    out = {}
    for it in items or []:
        k, _, v = it.partition("=")
        if not _:
            raise SystemExit(f"expected key=value, got '{it}'")
        out[k] = float(v)
    return out


def _find_run(name):
    p = Path(name)
    if p.is_dir():
        return p
    runs = sorted(d for d in runlog.LOGS_DIR.glob("*") if (d / "telemetry.csv").exists())
    if name == "latest":
        if not runs:
            raise SystemExit("no runs in logs/")
        return runs[-1]
    hits = [d for d in runs if d.name == name or d.name.startswith(name)]
    if len(hits) != 1:
        raise SystemExit(f"run '{name}': {len(hits)} matches in {runlog.LOGS_DIR}")
    return hits[0]


def main(argv=None):
    import argparse

    ap = argparse.ArgumentParser(prog="bb-twin", description="Digital twin of the 1D beam (docs/digital-twin-plan.md).")
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("replay", help="replay run folders: twin.csv, twin_summary.json, twin.png")
    r.add_argument("runs", nargs="+", help="run folder path, its name (or prefix) in logs/, or 'latest'")
    r.add_argument("--param", action="append", metavar="KEY=VALUE",
                   help="override the twin's plant: neutral, ratio, sign, offset_deg or a beam.sim key")
    r.add_argument("--no-plot", action="store_true")
    i = sub.add_parser("identify", help="fit ratio, neutral, servo lag, friction to runs with excitation")
    i.add_argument("runs", nargs="+", help="run folders (path, name / prefix in logs/, or 'latest')")
    i.add_argument("--fit-delay", action="store_true", help="also fit the pure delay (weakly determined)")
    i.add_argument("--window", type=float, default=2.0, help="window length, s (default 2)")
    i.add_argument("--save", action="store_true", help="write the identified values to config.json (TW-D8 keys)")
    s = sub.add_parser("synth", help="write a synthetic run with a known truth (logs/*_synth-beam)")
    s.add_argument("--truth", action="append", metavar="KEY=VALUE",
                   help="the real beam differs from the config: neutral, ratio, sign, offset_deg, x0 or a beam.sim key")
    s.add_argument("--script", choices=("default", "excitation"), default="default")
    s.add_argument("--seed", type=int, default=0)
    s.add_argument("--duration", type=float)
    s.add_argument("--replay", action="store_true", help="replay it right away")
    args = ap.parse_args(argv)

    if args.cmd == "synth":
        cfg = load_config()
        script = excitation_script() if args.script == "excitation" else None
        d = synth_session(script, _parse_kv(args.truth), cfg, seed=args.seed, duration=args.duration,
                          note=f"synthetic {args.script}", plot=True)
        print(f"Synthetic run: {d}")
        if args.replay:
            _print_summary(replay(d))
        return
    if args.cmd == "identify":
        _identify_cli(args)
        return
    params = _parse_kv(args.param)
    for name in args.runs:
        d = _find_run(name)
        try:
            _print_summary(replay(d, params, plot=not args.no_plot))
        except ValueError as e:
            print(f"{d.name}: skipped ({e})")


def _identify_cli(args):
    from .config import CONFIG_PATH, update_config_keys

    dirs = [_find_run(n) for n in args.runs]
    loaded = [load_run(d) for d in dirs]
    cfg = load_config()
    try:
        res = identify(loaded, cfg, window_s=args.window, step_s=args.window / 2, fit_delay=args.fit_delay)
    except ValueError as e:
        raise SystemExit(str(e))
    keys = identified_config_keys(res)
    out = runlog.new_run("twin-identify", cfg, {"runs": [d.name for d in dirs]}, root=runlog.LOGS_DIR)
    (out / "result.json").write_text(json.dumps({**res, "config_keys": keys}, indent=2))
    b = cfg["beam"]
    p = res["params"]
    print(f"{res['windows']} windows from {len(dirs)} run(s); cost {res['cost_mm2']:.2f} mm² "
          f"(config values: {res['cost_nominal_mm2']:.2f})")
    print(f"  linkage_ratio  {b['linkage_ratio']} -> {p['ratio']:.4f}   (sign {b['sign']} from config)")
    print(f"  neutral_deg    {b['neutral_deg']} -> {p['neutral']:.2f}")
    print(f"  lag d + tau    {b['sim']['delay_ms'] + 1000 * b['sim']['servo_tau_s']:.0f} ms -> {res['lag_ms']:.0f} ms "
          f"(delay {p['delay_ms']:.1f} ms{' fitted' if args.fit_delay else ' kept'}, tau {1000 * p['servo_tau_s']:.0f} ms)")
    print(f"  friction       {b['sim']['friction_per_s']} -> {p['friction_per_s']:.3f} /s")
    print(f"Saved to {out}")
    if res["at_edge"]:
        print(f"WARNING: {', '.join(res['at_edge'])} at the edge of the search range: not converged")
    if args.save:
        if res["at_edge"]:
            raise SystemExit("not saved (fit at the edge of the search range)")
        update_config_keys(keys, CONFIG_PATH)
        print(f"Wrote {', '.join(keys)} to {CONFIG_PATH}")


def _print_summary(s):
    f = lambda v, fmt: "—" if v is None else format(v, fmt)
    print(f"{s['run']}: {s['n']} rows, model valid {s['model_valid_frac']:.0%}, "
          f"NIS {f(s['nis_mean'], '.2f')}, r RMS {f(s['r_rms_mm'], '.2f')} mm, "
          f"gated {f(s['gated_frac'], '.1%')}, e_H RMS {f(s['e_H_rms_mm'], '.2f')} mm (n {s['e_H_n']}), "
          f"b {f(s['b_final_mm_s2'], '.1f')} mm/s²")


if __name__ == "__main__":
    main()


# ---------------------------------------------------------------- identification (T9)
ID_KEYS = ("ratio", "neutral", "delay_ms", "servo_tau_s", "friction_per_s")


def _id_data(rows, events, cfg, window_s, step_s, end_margin_mm=15.0):
    """Per run: the servo command changes, the usable readings and the windows.
    Readings: accepted by the nominal twin (not gated, model valid); windows: >= 8 of them,
    none near a travel end (a ball at the stop does not follow the model)."""
    recs, _ = run_twin(rows, events, cfg)
    sc = servo_commands(rows, events, cfg)
    t = np.array([r["t_ms"] for r in rows], float)
    z = np.array([r["z"] for r in recs], float)
    use = np.array([r["model_valid"] == 1 and r["gated"] == 0 and np.isfinite(r["z"]) for r in recs])
    lo, hi = (float(v) for v in cfg["beam"]["travel_mm"])
    near_end = (z < lo + end_margin_mm) | (z > hi - end_margin_mm)
    wins = []
    w0 = t[0]
    while w0 + window_s * 1000 <= t[-1]:
        inw = (t >= w0) & (t < w0 + window_s * 1000)
        sel = np.flatnonzero(inw & use)
        bad_rows = inw & ~use & np.isfinite(z) & sc["valid"]
        if len(sel) >= 8 and not near_end[sel].any() and sc["valid"][inw].all() and bad_rows.sum() <= 2:
            wins.append((w0, sel))
        w0 += step_s * 1000
    return {"t": t, "z": z, "changes": sc["changes"], "windows": wins}


def _simulate_free(data, cfg, cand, dt=None):
    """Open-loop ball from rest for N candidate parameter sets (columns), sampled at the rows.
    Returns p (rows, N): position response to the recorded servo commands."""
    from .sim.model import BALL_FACTOR, DT_PLANT, G_MM, DelayLine, ServoChain

    dt = dt or DT_PLANT
    b, s = cfg["beam"], cfg["beam"]["sim"]
    n = len(cand["ratio"])
    ch = data["changes"]
    t_rows = data["t"] / 1000.0
    t0 = t_rows[0]
    delay = DelayLine(n, cand["delay_ms"] / 1000.0, ch[0][1] if ch else b["neutral_deg"])
    for tc, deg in ch:
        delay.push(max(tc / 1000.0, t0), deg)
    chain = ServoChain(n, ratio=int(b["sign"]) * cand["ratio"], ref=cand["neutral"], tau_s=cand["servo_tau_s"],
                       rate_dps=s["servo_rate_dps"], deadband_deg=s["servo_deadband_deg"],
                       res_deg=s["servo_res_deg"], frame_s=s["servo_frame_ms"] / 1000.0,
                       tilt_limit_deg=s["tilt_limit_deg"], servo0=ch[0][1] if ch else b["neutral_deg"])
    k = BALL_FACTOR[s["ball"]] * G_MM
    fr = cand["friction_per_s"]
    x, v = np.zeros(n), np.zeros(n)
    idx = np.round((t_rows - t0) / dt).astype(int)
    out = np.empty((len(t_rows), n))
    j = 0
    for i in range(idx[-1] + 1):
        while j < len(idx) and idx[j] == i:
            out[j] = x
            j += 1
        tt = t0 + i * dt
        tilt = chain.step(delay.at(tt), tt, dt)
        v += (k * np.sin(np.radians(tilt)) - fr * v) * dt
        x += v * dt
    return out


def _cost(datas, cfg, cand):
    """Sum over windows of the least-squares residual after fitting the start position and
    speed per window (the ball response is linear in them); mean squared residual (mm^2)."""
    dt = 0.002
    n = len(cand["ratio"])
    q = 1.0 - cand["friction_per_s"] * dt
    total, count = np.zeros(n), 0
    for d in datas:
        p = _simulate_free(d, cfg, cand)
        for w0, sel in d["windows"]:
            m = np.round((d["t"][sel] - w0) / (dt * 1000)).astype(float)[:, None]
            g = np.where(q < 1.0, dt * q * (1 - q**m) / np.where(q < 1.0, 1 - q, 1.0), m * dt)  # v0 basis
            y = d["z"][sel][:, None] - p[sel]
            one = np.ones_like(g)
            s11, s12, s22 = one.sum(0), g.sum(0), (g * g).sum(0)
            r1, r2 = y.sum(0), (g * y).sum(0)
            det = s11 * s22 - s12 * s12
            x0 = (s22 * r1 - s12 * r2) / det
            v0 = (s11 * r2 - s12 * r1) / det
            res = y - x0 - g * v0
            total += (res**2).sum(0)
            count += len(sel)
    return total / max(count, 1)


def identify(runs, cfg=None, rounds=3, window_s=2.0, step_s=1.0, grids=None, fit_delay=False):
    """Fit the plant to runs with excitation (T9). runs: run folders or (rows, events, cfg).
    Stages per round: (ratio, neutral) grid, then the servo lag, then friction_per_s; each
    round narrows the grids around the best point. The sign is taken from the config.

    Lag: the ball position is the tilt integrated twice, so a pure delay d and the servo lag
    tau mostly shift the response by d + tau, and the 20 ms PWM frame quantises d further: from
    ball data only the total lag d + tau is identifiable. By default d stays at its configured
    value (echo + compute, measurable on the board) and tau is fitted, so tau carries the
    total lag; fit_delay=True fits (d, tau) on a grid anyway (weakly determined).

    Windows of 2 s: the PID reacts to the measurement noise, so in closed-loop data the commands
    correlate with earlier noise in the same window; with the start state fitted per window
    this biases the lag low (1 s windows: up to -24 ms; 2 s: <= -9 ms on synthetic truths).
    Returns dict(params, lag_ms, cost_mm2, cost_nominal_mm2, windows, history, at_edge)."""
    loaded = [load_run(r) if isinstance(r, (str, Path)) else r for r in runs]
    cfg = json.loads(json.dumps(cfg if cfg is not None else loaded[0][2]))
    b = cfg["beam"]
    datas = [_id_data(rows, ev, c, window_s, step_s) for rows, ev, c in loaded]
    n_win = sum(len(d["windows"]) for d in datas)
    if n_win < 5:
        raise ValueError(f"identify: only {n_win} usable windows; needs runs with excitation (:step, setpoint steps)")
    best = {"ratio": float(b["linkage_ratio"]), "neutral": float(b["neutral_deg"]),
            "delay_ms": float(b["sim"]["delay_ms"]), "servo_tau_s": float(b["sim"]["servo_tau_s"]),
            "friction_per_s": float(b["sim"]["friction_per_s"])}
    span = {"ratio": 0.4 * best["ratio"], "neutral": 3.0, "delay_ms": 25.0, "servo_tau_s": 0.06,
            "friction_per_s": 1.0, **(grids or {})}

    def evaluate(points):
        cand = {k: np.array([pt.get(k, best[k]) for pt in points], float) for k in ID_KEYS}
        return _cost(datas, cfg, cand)

    def axis(k, nn):
        lo = best[k] - span[k]
        if k in ("ratio", "servo_tau_s"):
            lo = max(lo, 0.2 * best[k] if k == "ratio" else 0.005)
        elif k in ("delay_ms", "friction_per_s"):
            lo = max(lo, 0.0)
        return np.linspace(lo, best[k] + span[k], nn)

    nominal = float(evaluate([{}])[0])
    history, at_edge = [], []
    lag_stage = (("delay_ms", "servo_tau_s"), 9) if fit_delay else (("servo_tau_s",), 13)
    for rnd in range(rounds):
        for keys, nn in ((("ratio", "neutral"), 13), lag_stage, (("friction_per_s",), 9)):
            axes = [axis(k, nn) for k in keys]
            mesh = np.meshgrid(*axes, indexing="ij")
            points = [dict(zip(keys, vals)) for vals in zip(*(m.ravel() for m in mesh))]
            cost = evaluate(points)
            i = int(np.argmin(cost))
            best.update({k: float(points[i][k]) for k in keys})
            if rnd == 0:  # the wide first grid must contain the minimum
                idx = np.unravel_index(i, tuple(len(a) for a in axes))
                at_edge += [k for k, j, a in zip(keys, idx, axes) if j in (0, len(a) - 1)
                            and not (k in ("delay_ms", "friction_per_s") and a[j] == 0.0)]
            history.append({"round": rnd + 1, "stage": "+".join(keys), "best": dict(best), "cost_mm2": float(cost[i])})
            for k, a in zip(keys, axes):  # next round: +-2 grid steps around the best point
                span[k] = 2.0 * (a[1] - a[0])
    final = float(evaluate([{}])[0])
    return {"params": best, "lag_ms": best["delay_ms"] + 1000.0 * best["servo_tau_s"], "cost_mm2": final,
            "cost_nominal_mm2": nominal, "windows": n_win, "history": history, "fit_delay": fit_delay,
            "at_edge": sorted(set(at_edge))}


def identified_config_keys(result):
    """identify() result -> the existing config keys (TW-D8) for config.update_config_keys.
    The delay only when it was fitted (otherwise tau carries the total lag)."""
    p = result["params"]
    out = {"beam.linkage_ratio": round(p["ratio"], 4), "beam.neutral_deg": round(p["neutral"], 1),
           "beam.sim.servo_tau_s": round(p["servo_tau_s"], 3),
           "beam.sim.friction_per_s": round(p["friction_per_s"], 3)}
    if result.get("fit_delay"):
        out["beam.sim.delay_ms"] = round(p["delay_ms"], 1)
    return out
