"""
bb-beam: the laptop side of the 1D beam. Pushes the `beam` config to the ESP, records
its D telemetry and shows it live (plan §10, Phase 4 step 1).

On connect it sends S, then I N K F G T from config (link.beam_commands) and checks every
OK. It never enables the controller by itself: type E in the terminal to start
balancing, S to stop. Any line typed in the terminal is sent to the ESP as is (T 20,
G ..., A 95, ...); q quits. On exit it always sends S (servo to neutral).
Lines starting with ':' are calibration helpers (Calibrator, plan Phase 4 step 2):
:center, :neutral, :drift, :step, :ratio, :show, :save -- :help lists them.

Results go to logs/<timestamp>_beam/:
  telemetry.csv  one row per D line: t_s (laptop arrival, s since start) + ESP fields
  events.csv     every command sent (tx), every non-D line received (rx), calibration results (cal)
  summary.json   loop rate + sensor quality (analysis.metrics)
  plot.png       the whole run

Usage (from the repo root):
  uv run bb-beam                       # port from config, live plot until closed
  uv run bb-beam --seconds 30 --note "ball still at 100 mm"
  uv run bb-beam --port fake           # no hardware: FakeESP with a demo sensor
  uv run bb-beam --port fake --plant   # simulated ball that rolls with the servo (practise :step)
"""

import argparse
import collections
import csv
import json
import queue
import signal
import sys
import threading
import time

import numpy as np

from . import calib, runlog
from .analysis.metrics import loop_stats, sensor_stats
from .config import CONFIG_PATH, load_config, update_config_keys
from .controllers import F_ENABLED, F_INVALID
from .link import D_FIELDS, FakeESP, Link, beam_commands, parse_d

PLOT_WINDOW_S = 10.0


def push_config(link, beam, timeout=1.0):
    """Stop the ESP, then send the beam config. Returns [(command, reply)].

    Raises RuntimeError on an ERR reply or no reply, naming the command."""
    done = []
    for cmd in ["S", *beam_commands(beam)]:
        link.send(cmd)
        reply = None
        deadline = time.perf_counter() + timeout
        while (left := deadline - time.perf_counter()) > 0:
            try:
                t, text = link.lines.get(timeout=left)
            except queue.Empty:
                break
            if text.startswith("D "):
                link.other.append((t, text))
                continue
            reply = text
            break
        if reply is None or not reply.startswith("OK"):
            raise RuntimeError(f"ESP rejected '{cmd}': {reply or 'no reply'}")
        done.append((cmd, reply))
    return done


def demo_sensor(d_center_mm, seed=0):
    """Fake HC-SR04 for --port fake: ball swinging ±40 mm around the pivot (6 s period),
    2 mm noise, 2 % +80 mm outliers, 1 % missing echoes."""
    rng = np.random.default_rng(seed)

    def read(t_s):
        r = rng.random()
        if r < 0.01:
            return -1.0
        d = d_center_mm + 40.0 * np.sin(2 * np.pi * t_s / 6.0) + rng.normal(0.0, 2.0)
        return d + 80.0 if r < 0.03 else d

    return read


class Recorder:
    """Moves lines from the link into the run files; keeps the run in memory for the
    plot and the summary. poll() is called from one thread; send() from any."""

    def __init__(self, link, run_dir, period_ms, window_s=PLOT_WINDOW_S):
        self.link, self.run_dir, self.period_ms = link, run_dir, period_ms
        self.t0 = time.perf_counter()
        self.rows = []
        self.recent = collections.deque()
        self.window_s = window_s
        self.last_rx = ""
        self._send_lock = threading.Lock()
        self._event_lock = threading.Lock()
        self._tel_f = open(run_dir / "telemetry.csv", "w", newline="")
        self._tel = csv.DictWriter(self._tel_f, fieldnames=["t_s", *D_FIELDS])
        self._tel.writeheader()
        self._ev_f = open(run_dir / "events.csv", "w", newline="")
        self._ev = csv.writer(self._ev_f)
        self._ev.writerow(["t_s", "dir", "text"])
        self.bad_lines = 0
        self.rx_seq = 0  # count of non-D lines received (Calibrator waits on it)

    def _t(self, t_perf):
        return round(t_perf - self.t0, 4)

    def event(self, t_perf, direction, text):
        with self._event_lock:
            self._ev.writerow([self._t(t_perf), direction, text])
            self._ev_f.flush()

    def send(self, line):
        with self._send_lock:
            t = self.link.send(line)
        self.event(t, "tx", line)

    def poll(self):
        """Drain everything received so far. Returns the number of D rows added."""
        added = 0
        while True:
            try:
                t, text = self.link.lines.get_nowait()
            except queue.Empty:
                break
            if text.startswith("D "):
                d = parse_d(text)
                if d is None:
                    self.bad_lines += 1
                    continue
                row = {"t_s": self._t(t), **d}
                self._tel.writerow(row)
                self.rows.append(row)
                self.recent.append(row)
                added += 1
            else:
                self.last_rx = text
                self.rx_seq += 1
                self.event(t, "rx", text)
        if added:
            self._tel_f.flush()
            while self.recent and self.recent[-1]["t_s"] - self.recent[0]["t_s"] > self.window_s:
                self.recent.popleft()
        return added

    def summary(self):
        t = [r["t_ms"] for r in self.rows]
        out = {"loop": loop_stats(t, self.period_ms),
               "sensor": sensor_stats([r["dist_mm"] for r in self.rows],
                                      [r["flags"] for r in self.rows])}
        if self.bad_lines:
            out["bad_lines"] = self.bad_lines
        return out

    def close(self):
        self._tel_f.close()
        self._ev_f.close()


def ball_plant(fake, beam, neutral=93.0, ratio=0.17, sign=-1, ball=None, x0=0.0, seed=0,
               offset_deg=0.0, **sim):
    """Fake beam for --port fake --plant: a ball that rolls when the FakeESP servo moves.

    The TRUE neutral / ratio / sign differ from the config defaults on purpose, so the
    calibration commands have something to find. Same physics as the sim (digital twin plan
    TW-D7): every servo write of the FakeESP goes into a DelayLine (beam.sim delay_ms), then
    ServoChain in absolute servo degrees (PWM frame, dead band, resolution, lag, rate,
    tilt = sign * ratio * (servo - neutral) + offset_deg, ear limit) and ball_accel, in 2 ms
    steps. The ball stops at the travel ends (v = 0) and can roll back; place(x) puts it back
    at rest (the `:place` command). Sensor = x + d_center + beam.sim noise, outliers
    (uniform 0..400 mm) and dropouts (-1). Keyword overrides of beam.sim (e.g. noise_mm=0)
    go in **sim; a different truth (ratio, offset_deg, delay_ms, ...) = a fault.
    """
    from .sim.model import BALL_FACTOR, DT_PLANT, G_MM, OUTLIER_MAX_MM, DelayLine, ServoChain, ball_accel

    s = {**beam["sim"], **sim}
    ball = ball or s["ball"]
    rng = np.random.default_rng(seed)
    k = BALL_FACTOR[ball] * G_MM
    lo, hi = beam["travel_mm"]
    delay = DelayLine(1, s["delay_ms"] / 1000.0, fake.servo_deg)
    chain = ServoChain(1, ratio=sign * ratio, ref=neutral, offset=offset_deg, tau_s=s["servo_tau_s"],
                       rate_dps=s["servo_rate_dps"], deadband_deg=s["servo_deadband_deg"],
                       res_deg=s["servo_res_deg"], frame_s=s["servo_frame_ms"] / 1000.0,
                       tilt_limit_deg=s["tilt_limit_deg"], servo0=fake.servo_deg)
    st = {"x": float(x0), "v": 0.0, "t": None, "tilt": float(chain.tilt()[0])}
    log = []  # (t_s, true x, "ok" | "outlier" | "dropout") per reading: truth for twin tests
    fake.servo_listener = delay.push

    def advance(t_s):
        """Integrate the plant up to t_s (2 ms steps; the remainder waits for the next call)."""
        if st["t"] is None:
            st["t"] = t_s
            return
        for _ in range(int((t_s - st["t"]) / DT_PLANT + 1e-9)):
            t = st["t"]
            st["tilt"] = float(chain.step(delay.at(t), t, DT_PLANT)[0])
            st["v"] += float(ball_accel(st["tilt"], st["v"], k, s["friction_per_s"])) * DT_PLANT
            st["x"] += st["v"] * DT_PLANT
            if not lo <= st["x"] <= hi:
                st["x"], st["v"] = min(max(st["x"], lo), hi), 0.0
            st["t"] = t + DT_PLANT

    def read(t_s):
        advance(t_s)
        r = rng.random(2)
        if r[0] < s["dropout_rate"]:
            log.append((t_s, st["x"], "dropout"))
            return -1.0
        if r[1] < s["outlier_rate"]:
            log.append((t_s, st["x"], "outlier"))
            return float(rng.uniform(0.0, OUTLIER_MAX_MM))
        log.append((t_s, st["x"], "ok"))
        return st["x"] + beam["d_center_mm"] + float(rng.normal(0.0, s["noise_mm"]))

    def place(x):
        st["x"], st["v"] = float(x), 0.0

    read.advance, read.place, read.state, read.log = advance, place, st, log
    read.truth = {"neutral_deg": neutral, "linkage_ratio": ratio, "sign": sign, "ball": ball,
                  "offset_deg": offset_deg, **{k: s[k] for k in ("delay_ms", "servo_tau_s",
                  "noise_mm", "outlier_rate", "dropout_rate", "friction_per_s")}}
    return read


CAL_HELP = """Calibration commands (plan Phase 4 step 2; firmware must be stopped; do them in order):
  :center [s]        ball held still AT THE PIVOT, beam level -> d_center (default 3 s)
  :neutral <deg>     move the servo to <deg> and use it as neutral (adjust until the ball rests)
  :drift [s]         release the ball at rest near the pivot -> suggested neutral (default 2 s)
  :step <deg> [s]    open loop: servo neutral+<deg> for s (default 1.5 s), ball released at
                     rest near the pivot -> sign + linkage ratio. Do one + and one - step.
  :ratio <servo_deg> <beam_deg>   by inclinometer instead (+beam_deg = far end down)
  :show              current vs calibrated values      :save   write calibrated values to config.json
  :steps-clear       forget the :step results          :help   this text"""


class Calibrator:
    """The `:` commands typed in bb-beam. Runs in the terminal thread: sends commands
    through the Recorder and reads the D rows the main thread collects (rec.rows).
    New values are pushed to the ESP at once (N / K) and written to config.json only on :save."""

    def __init__(self, rec, beam, config_path=CONFIG_PATH, out=print, plant=None):
        self.rec, self.beam, self.config_path, self.out, self.plant = rec, beam, config_path, out, plant
        self.ball = beam.get("sim", {}).get("ball", "pingpong")
        self.cal = {}    # calibrated values, config keys without "beam."
        self.steps = []  # dict(delta, a) per :step

    # -- helpers
    def value(self, key):
        return self.cal.get(key, self.beam[key])

    def _cmd(self, line, timeout=1.0):
        """Send and wait for the reply (next non-D line). Returns the reply text or None."""
        seq = self.rec.rx_seq
        self.rec.send(line)
        end = time.perf_counter() + timeout
        while time.perf_counter() < end:
            if self.rec.rx_seq != seq:
                return self.rec.last_rx
            time.sleep(0.01)
        return None

    def _stopped(self):
        rows = self.rec.rows
        if rows and rows[-1]["flags"] & F_ENABLED:
            self.out("  refused: controller is enabled; type S first")
            return False
        return True

    def _record(self, seconds):
        """Rows received during the next `seconds` (ESP time base)."""
        start = len(self.rec.rows)
        time.sleep(seconds)
        time.sleep(0.15)  # let the main thread poll the tail
        return list(self.rec.rows[start:])

    def _push_k(self):
        p = self.beam["pid"]
        return self._cmd(f"K {self.value('linkage_ratio')} {int(self.value('sign'))} "
                         f"{p['tilt_max_deg']} {self.value('d_center_mm')}")

    def _log(self, text):
        self.rec.event(time.perf_counter(), "cal", text)
        self.out("  " + text)

    def _gate(self):
        f = self.beam["filter"]
        return (f["min_mm"], f["max_mm"])

    # -- commands
    def handle(self, line):
        parts = line[1:].split()
        if not parts:
            return self.out(CAL_HELP)
        cmd, args = parts[0].lower(), parts[1:]
        try:
            nums = [float(a) for a in args]
        except ValueError:
            return self.out(f"  bad number in: {line}")
        fn = {"help": self.help, "center": self.center, "neutral": self.neutral, "drift": self.drift,
              "step": self.step, "ratio": self.ratio, "show": self.show, "save": self.save,
              "steps-clear": self.steps_clear, "place": self.place}.get(cmd)
        if fn is None:
            return self.out(f"  unknown: {line}   (:help)")
        try:
            fn(*nums)
        except TypeError:
            self.out(f"  wrong arguments: {line}   (:help)")

    def help(self):
        self.out(CAL_HELP)

    def center(self, seconds=3.0):
        self.out(f"  hold the ball still at the pivot, beam level... ({seconds:g} s)")
        rows = self._record(seconds)
        m = calib.robust_mean([r["dist_mm"] for r in rows])
        if m is None:
            return self.out("  no echo: is the ball in front of the sensor?")
        self.cal["d_center_mm"] = round(m["mean_mm"], 1)
        reply = self._push_k()
        self._log(f"d_center_mm = {self.cal['d_center_mm']} (std {m['std_mm']:.2f} mm, n {m['n']}, "
                  f"rejected {m['rejected']})  -> {reply}")

    def neutral(self, deg):
        if not self._stopped():
            return
        if not 0 <= deg <= 180:
            return self.out("  neutral must be 0..180")
        reply = self._cmd(f"N {deg}")
        if not (reply or "").startswith("OK"):
            return self.out(f"  ESP: {reply}")
        self.cal["neutral_deg"] = round(deg, 1)
        self._log(f"neutral_deg = {self.cal['neutral_deg']}  -> {reply}")

    def drift(self, seconds=2.0):
        if not self._stopped():
            return
        self.out(f"  release the ball at rest near the pivot now ({seconds:g} s)")
        rows = self._record(seconds)
        if not rows:
            return self.out("  no telemetry")
        t, x = calib.motion_window(rows, rows[0]["t_ms"], self.value("d_center_mm"), self._gate(),
                                   self.beam["travel_mm"], skip_s=0.0)
        fit = calib.fit_accel(t, x)
        if fit is None:
            return self.out("  too few valid readings for a fit")
        corr = calib.neutral_correction(fit["a"], self.value("linkage_ratio"), int(self.value("sign")),
                                        self.ball)
        new = round(self.value("neutral_deg") + corr, 1)
        self._log(f"drift a = {fit['a']:.1f} mm/s^2 (fit rms {fit['rms']:.1f} mm, n {fit['n']}) at "
                  f"neutral {self.value('neutral_deg')} -> suggest neutral {new}  "
                  f"(uses ratio {self.value('linkage_ratio')}, sign {int(self.value('sign'))})")
        if abs(fit["a"]) < 15:
            self.out("  drift is tiny: neutral is good")
        else:
            self.out(f"  type  :neutral {new}  then :drift again")

    def step(self, delta, seconds=1.5):
        if not self._stopped():
            return
        if not 0 < abs(delta) <= 20:
            return self.out("  step must be 0 < |deg| <= 20 servo degrees")
        n0 = self.value("neutral_deg")
        self.out(f"  ball at rest near the pivot; servo {n0} -> {n0 + delta:g} for {seconds:g} s")
        start = len(self.rec.rows)
        reply = self._cmd(f"A {n0 + delta}")
        if not (reply or "").startswith("OK"):
            self._cmd(f"A {n0}")
            return self.out(f"  ESP: {reply}")
        time.sleep(seconds)
        self._cmd(f"A {n0}")
        time.sleep(0.15)
        rows = list(self.rec.rows[start:])
        if not rows:
            return self.out("  no telemetry")
        t, x = calib.motion_window(rows, rows[0]["t_ms"], self.value("d_center_mm"), self._gate(),
                                   self.beam["travel_mm"])
        fit = calib.fit_accel(t, x)
        if fit is None:
            return self.out("  too few valid readings for a fit (ball hit an end at once? use a smaller step)")
        one = calib.sign_and_ratio(fit["a"], delta, self.ball)
        self.steps.append({"delta": delta, "a": fit["a"]})
        self._log(f"step {delta:+g}: a = {fit['a']:.1f} mm/s^2 (rms {fit['rms']:.1f} mm, n {fit['n']}) "
                  f"-> tilt {one['tilt_deg']:.2f} deg, sign {one['sign']:+d}, ratio {one['ratio']:.4f}")
        both = calib.average_steps(self.steps)
        if both is None:
            return self.out("  now a step the other way (e.g. :step %g) to cancel the neutral offset" % -delta)
        res = calib.sign_and_ratio(both["a_step"], both["delta"], self.ball)
        self.cal["sign"] = res["sign"]
        self.cal["linkage_ratio"] = round(res["ratio"], 4)
        reply = self._push_k()
        corr = calib.neutral_correction(both["a_offset"], res["ratio"], res["sign"], self.ball)
        self._log(f"from {len(self.steps)} steps: sign {res['sign']:+d}, linkage_ratio "
                  f"{self.cal['linkage_ratio']}  -> {reply}")
        if abs(both["a_offset"]) >= 15:
            self.out(f"  neutral offset seen (a {both['a_offset']:.0f} mm/s^2): try  "
                     f":neutral {round(n0 + corr, 1)}")

    def ratio(self, servo_deg, beam_deg):
        if servo_deg == 0 or beam_deg == 0:
            return self.out("  both angles must be non-zero")
        self.cal["sign"] = 1 if servo_deg * beam_deg > 0 else -1
        self.cal["linkage_ratio"] = round(abs(beam_deg / servo_deg), 4)
        reply = self._push_k()
        self._log(f"inclinometer: sign {self.cal['sign']:+d}, linkage_ratio {self.cal['linkage_ratio']}"
                  f"  -> {reply}")

    def steps_clear(self):
        self.steps.clear()
        self.out("  step results cleared")

    def show(self):
        for k in ("d_center_mm", "neutral_deg", "sign", "linkage_ratio"):
            new = self.cal.get(k)
            self.out(f"  {k:14s} config {self.beam[k]!s:8s}" + (f" -> {new}" if new is not None else ""))
        if self.plant is not None:
            self.out(f"  (fake plant truth: {self.plant.truth})")

    def save(self):
        if not self.cal:
            return self.out("  nothing calibrated yet")
        update_config_keys({f"beam.{k}": v for k, v in self.cal.items()}, self.config_path)
        self.beam.update(self.cal)
        self._log("saved " + ", ".join(f"{k}={v}" for k, v in self.cal.items()))
        self.cal.clear()

    def place(self, x_mm=0.0):
        if self.plant is None:
            return self.out("  :place only works with --port fake --plant")
        self.plant.place(x_mm)
        self.out(f"  fake ball placed at x = {x_mm:g} mm")


def _arrays(rows):
    a = {k: np.array([r[k] for r in rows], float) for k in ("t_s", "dist_mm", "x_mm", "v_mm_s", "u_deg")}
    a["flags"] = np.array([r["flags"] for r in rows], int)
    return a


def _draw(axes, rows, beam):
    """Draw x / v / u for `rows` on three axes (used live and for plot.png)."""
    for ax in axes:
        ax.cla()
        ax.grid(True, alpha=0.3)
    if not rows:
        return
    a = _arrays(rows)
    t = a["t_s"]
    ok = (a["flags"] & F_INVALID) == 0
    ax_x, ax_v, ax_u = axes
    ax_x.plot(t[ok], a["dist_mm"][ok] - beam["d_center_mm"], ".", ms=2, color="0.6", label="raw")
    ax_x.plot(t, a["x_mm"], lw=1.2, label="x")
    ax_x.axhline(beam["target_mm"], color="k", ls="--", lw=0.8)
    for lim in beam["travel_mm"]:
        ax_x.axhline(lim, color="r", lw=0.8, alpha=0.5)
    ax_x.set_ylabel("x [mm]")
    ax_x.legend(loc="upper left", fontsize=7)
    ax_v.plot(t, a["v_mm_s"], lw=1)
    ax_v.set_ylabel("v [mm/s]")
    tilt = beam["pid"]["tilt_max_deg"]
    ax_u.plot(t, a["u_deg"], lw=1)
    for lim in (-tilt, tilt):
        ax_u.axhline(lim, color="r", lw=0.8, alpha=0.5)
    ax_u.set_ylabel("u [deg]")
    ax_u.set_xlabel("t [s]")


def _status(rec):
    rows = list(rec.recent)
    if not rows:
        return "waiting for telemetry"
    f = np.array([r["flags"] for r in rows])
    lp = loop_stats([r["t_ms"] for r in rows], rec.period_ms)
    state = "ENABLED" if f[-1] & F_ENABLED else "stopped"
    return (f"{state}   {lp.get('rate_hz', 0):.1f} Hz   invalid {np.mean(f & F_INVALID > 0):.0%}"
            f"   last: {rec.last_rx}")


def save_plot(path, rows, beam, title):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(9, 6))
    _draw(axes, rows, beam)
    fig.suptitle(title, fontsize=9)
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)


def run_live(rec, beam, stop, deadline):
    import matplotlib

    matplotlib.use("TkAgg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(9, 6))
    fig.canvas.mpl_connect("close_event", lambda _e: stop.set())

    def update(_frame):
        rec.poll()
        if stop.is_set() or (deadline and time.perf_counter() > deadline):
            stop.set()
            plt.close(fig)
            return
        _draw(axes, list(rec.recent), beam)
        fig.suptitle(_status(rec), fontsize=9)

    anim = FuncAnimation(fig, update, interval=100, cache_frame_data=False)  # noqa: F841 (keep ref)
    plt.show()


def run_headless(rec, stop, deadline):
    last = 0.0
    while not stop.is_set() and not (deadline and time.perf_counter() > deadline):
        rec.poll()
        if time.perf_counter() - last > 2.0:
            last = time.perf_counter()
            print("  " + _status(rec))
        time.sleep(0.05)
    rec.poll()


def _stdin_loop(rec, stop, cal=None):
    for line in sys.stdin:
        line = line.strip()
        if not line:
            continue
        if line.lower() in ("q", "quit", "exit"):
            stop.set()
            return
        try:
            if line.startswith(":") and cal is not None:
                cal.handle(line)  # calibration helper, not sent as is
                continue
            rec.send(line)
        except OSError:
            stop.set()
            return


def main():
    ap = argparse.ArgumentParser(description="1D beam: push config, record telemetry, live plot.")
    ap.add_argument("--port", help="serial port (default: serial_port in config), 'fake' = no hardware")
    ap.add_argument("--seconds", type=float, default=0, help="stop after this long (0 = until closed / q)")
    ap.add_argument("--no-plot", action="store_true", help="no live window, status lines only")
    ap.add_argument("--no-push", action="store_true", help="don't send the beam config on connect")
    ap.add_argument("--note", default="", help="free text saved in meta.json")
    ap.add_argument("--config", default=CONFIG_PATH, help="path to config.json")
    ap.add_argument("--plant", action="store_true",
                    help="with --port fake: simulated ball that rolls with the servo (practice :step etc.)")
    args = ap.parse_args()

    cfg = load_config(args.config)
    beam = cfg["beam"]
    port = args.port or cfg["serial_port"]
    try:
        plant = None
        if port == "fake":
            fake = FakeESP()
            if args.plant:
                plant = ball_plant(fake, beam)
            fake.sensor = plant or demo_sensor(beam["d_center_mm"])
        else:
            fake = None
        link = Link(port, cfg["baud"], fake=fake)
    except (OSError, ConnectionError) as e:  # serial.SerialException is an OSError
        raise SystemExit(f"Setup failed: {e}")
    print(f"Connected to {port} (firmware {link.version or 'unknown'})")

    pushed = []
    if not args.no_push:
        try:
            pushed = push_config(link, beam)
        except (RuntimeError, OSError) as e:
            link.close()
            raise SystemExit(f"Config push failed: {e}")
        print("Config pushed: " + "  ".join(r for _, r in pushed))

    meta = {"port": port, "firmware": link.version, "note": args.note, "pushed": not args.no_push}
    run_dir = runlog.new_run("beam", cfg, meta)
    rec = Recorder(link, run_dir, beam["filter"]["period_ms"])
    for cmd, reply in pushed:
        rec.event(rec.t0, "tx", cmd)
        rec.event(rec.t0, "rx", reply)
    print(f"Recording to {run_dir}")
    print("Type a command for the ESP (E = enable, S = stop, T <mm>, ...), q to quit.")
    print("Calibration: :help  (:center, :neutral, :drift, :step, :ratio, :show, :save)")
    cal = Calibrator(rec, beam, args.config, plant=plant)

    stop = threading.Event()
    threading.Thread(target=_stdin_loop, args=(rec, stop, cal), daemon=True).start()
    deadline = time.perf_counter() + args.seconds if args.seconds > 0 else None
    aborted = None
    try:
        if args.no_plot:
            run_headless(rec, stop, deadline)
        else:
            run_live(rec, beam, stop, deadline)
    except KeyboardInterrupt:
        aborted = "user"
    except OSError as e:  # ESP unplugged mid-run
        aborted = str(e)
    finally:
        # Ctrl+C can arrive twice (terminal + `uv run`); finish the shutdown regardless.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        try:
            rec.send("S")  # always leave the beam level and the controller off
            time.sleep(0.1)
        except OSError:
            pass
        rec.poll()
        link.close()
        rec.close()

    summary = rec.summary()
    if aborted:
        summary["aborted"] = aborted
    (run_dir / "summary.json").write_text(json.dumps(summary, indent=2))
    if rec.rows:
        save_plot(run_dir / "plot.png", rec.rows, beam, f"bb-beam {run_dir.name}  {args.note}")

    lp, sn = summary["loop"], summary["sensor"]
    print(f"\n  samples {lp['n']}   rate {lp.get('rate_hz', 0):.1f} Hz   late {lp.get('late_frac', 0):.1%}"
          f"   missing {lp.get('missing', 0)}")
    if sn.get("n"):
        print(f"  invalid {sn['invalid_frac']:.1%}   outlier {sn['outlier_frac']:.1%}"
              + (f"   dist {sn['dist_mean_mm']:.1f} ± {sn['dist_std_mm']:.2f} mm" if sn["valid_n"] else ""))
    print(f"Saved to {run_dir}")


if __name__ == "__main__":
    main()
