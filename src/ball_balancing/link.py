"""Serial link to the ESP8266: line-based ASCII protocol, background reader, READY handshake.

Use port="fake" for an in-process FakeESP (tests / development without hardware).
"""

import collections
import queue
import threading
import time

from .controllers import F_ENABLED, F_INVALID, F_OUTLIER, F_SILENT, F_WATCHDOG, PID, BeamLoop
from .filters import MEDIAN_MAX, BeamFilter

FW_VERSION = "1.1"  # firmware version this code expects
SOURCES = {"ultrasonic": 0, "camera": 1}  # beam.source -> I command


def beam_commands(beam):
    """Config `beam` section -> the lines that set the ESP up, in push order (protocol §4).

    I (sample source, resets filter + PID), N, K, F (resets the filter), G (6-argument form), T. The firmware answers each with
    `OK ...` or `ERR bad: ...`; the caller checks the replies.
    """
    f, p = beam["filter"], beam["pid"]
    return [
        f"I {SOURCES[beam['source']]}",
        f"N {beam['neutral_deg']}",
        f"K {beam['linkage_ratio']} {int(beam['sign'])} {p['tilt_max_deg']} {beam['d_center_mm']}",
        f"F {int(f['median_n'])} {f['jump_mm']} {f['min_mm']} {f['max_mm']} {int(f['period_ms'])}",
        f"G {p['kp']} {p['ki']} {p['kd']} {p['d_cutoff_hz']} {p['i_max_deg']} {p['i_zone_mm']}",
        f"T {beam['target_mm']}",
    ]


D_FIELDS = ("t_ms", "dist_mm", "x_mm", "v_mm_s", "u_deg", "flags")


def parse_d(text):
    """Telemetry line `D <t_ms> <dist_mm> <x_mm> <v_mm_s> <u_deg> <flags>` -> dict, else None."""
    p = text.split()
    if len(p) != 7 or p[0] != "D":
        return None
    try:
        return {"t_ms": int(p[1]), "dist_mm": float(p[2]), "x_mm": float(p[3]),
                "v_mm_s": float(p[4]), "u_deg": float(p[5]), "flags": int(p[6])}
    except ValueError:
        return None


class Link:
    def __init__(self, port, baud=115200, ready_timeout=4.0, fake=None):
        if port == "fake":
            self._ser = fake or FakeESP()  # pass FakeESP(sensor=...) for telemetry
        else:
            import serial

            self._ser = serial.Serial(port, baud, timeout=0.05)
        self.lines = queue.Queue()  # (t_recv, text), t_recv = perf_counter() on arrival
        self.other = collections.deque(maxlen=200)  # lines skipped by expect()
        self._running = True
        self._thread = threading.Thread(target=self._read_loop, daemon=True)
        self._thread.start()
        self.version = self._handshake(ready_timeout)

    def _read_loop(self):
        while self._running:
            try:
                raw = self._ser.readline()
            except Exception:  # port closed / unplugged
                break
            if raw:
                t = time.perf_counter()
                text = raw.decode(errors="ignore").strip()
                if text:
                    self.lines.put((t, text))

    def _handshake(self, timeout):
        """Opening the port resets the ESP: wait for "READY <version>".
        Boards that don't reset on open get a ping instead."""
        got = self.expect("READY", timeout)
        if got is None:
            self.send("?")
            got = self.expect("PONG", 1.0)
            if got is None:
                raise ConnectionError(
                    "ESP did not answer (no READY, no PONG). Check port and firmware."
                )
            parts = got[1].split()  # PONG <t_ms> <version>
            version = parts[2] if len(parts) > 2 else None
        else:
            parts = got[1].split()  # READY <version>
            version = parts[1] if len(parts) > 1 else None
        if version != FW_VERSION:
            print(f"Warning: firmware version {version}, expected {FW_VERSION}. Re-flash?")
        return version

    def drain(self):
        """Move all lines received so far to self.other (call before a timed command)."""
        while True:
            try:
                self.other.append(self.lines.get_nowait())
            except queue.Empty:
                return

    def send(self, text):
        """Send one line; returns perf_counter() taken just before the write."""
        t = time.perf_counter()
        self._ser.write((text + "\n").encode())
        return t

    def expect(self, prefix, timeout=1.0):
        """Next line whose first word is `prefix`, as (t_recv, text); None on timeout."""
        deadline = time.perf_counter() + timeout
        while (left := deadline - time.perf_counter()) > 0:
            try:
                t, text = self.lines.get(timeout=left)
            except queue.Empty:
                break
            if text.split()[0] == prefix:
                return t, text
            self.other.append((t, text))
        return None

    def close(self):
        self._running = False
        self._thread.join(timeout=1.0)
        self._ser.close()


class FakeESP:
    """In-process stand-in for firmware/ball_balancing (v1.1): same commands, checks and
    reply formats, same compiled-in defaults, and the same filter + PID for `R` (via
    BeamLoop). SWEEP finishes at once.

    Telemetry is opt-in: with `sensor(t_s) -> dist_mm` (-1 = no echo) it sends a `D` line
    every loop period like the firmware's processSample (live filter + PID, 200 ms watchdog
    on accepted readings, enabled bit). Without a sensor it sends no `D` lines.

    Source 1 (`I 1`, camera): `sensor` is not read; each `M <pos>` is one sample answered by
    its `D` line. Without an M for 75 ms a -1 sample runs (F_SILENT), and the watchdog is
    checked on time, as serviceCamera in the firmware.

    clock() -> seconds (default time.monotonic) can be a simulated clock (digital twin plan
    TW-D7): nothing else reads real time. Every servo change calls servo_listener(t_s, deg),
    t_s on the board's time base (tick time for loop writes), so a plant (beam.ball_plant) can
    feed the servo into its delay line. Before a command is handled, the ticks that are due
    run first, as in the firmware loop.
    """

    WATCHDOG_MS = 200
    SILENCE_S = 0.075

    def __init__(self, sensor=None, clock=time.monotonic):
        self.servo_listener = None
        self._tick_s = None  # board time of the sample being processed
        self._out = queue.Queue()
        self.clock = clock
        self._t0 = clock()
        self._lock = threading.Lock()  # reader thread (ticks) vs writer (commands)
        self.sensor = sensor
        self._next_tick_ms = 0.0
        self._last_accepted_ms = 0
        self._watchdog = False
        self.camera = False  # source 1
        self._last_sample_s = None  # camera: board time of the last sample, None = none yet
        self._source_s = 0.0  # camera: when the source was chosen
        self.enabled = False
        self.neutral, self.ratio, self.sign, self.period_ms = 90.0, 0.15, 1, 30.0
        self.servo_deg = self.neutral
        self.live, self.replay = (
            BeamLoop(PID(0.028, 0.0, 0.028, tilt_max_deg=5.0), BeamFilter()) for _ in range(2)
        )
        self._out.put(f"READY {FW_VERSION}\n".encode())

    @property
    def servo_deg(self):
        return self._servo_deg

    @servo_deg.setter
    def servo_deg(self, deg):
        self._servo_deg = deg
        if self.servo_listener is not None:
            self.servo_listener(self._tick_s if self._tick_s is not None else self.now_s(), deg)

    def now_s(self):
        return self.clock() - self._t0

    def _ms(self):
        return int(self.now_s() * 1000)

    def _reply(self, line):
        if not line:
            return None
        cmd, *words = line.split(" ")
        words = [w for w in words if w]
        try:
            a = [float(w) for w in words]
        except ValueError:
            return f"ERR bad: {line}"
        if len(a) > 6:
            return f"ERR bad: {line}"
        n, loops = len(a), (self.live, self.replay)

        if cmd == "?" and n == 0:
            return f"PONG {self._ms()} {FW_VERSION}"
        if cmd == "E" and n == 0:
            self.live.pid.reset()
            self._watchdog = False
            self._last_accepted_ms = self._ms()
            self.enabled = True
            return "OK E"
        if cmd == "S" and n == 0:
            self.enabled = False
            self._watchdog = False
            for b in loops:
                b.reset()
            self.servo_deg = self.neutral
            return "OK S"
        if cmd == "M" and n == 1:
            return self._camera_sample(a[0], self.now_s()) if self.camera else "ERR source: M"
        if cmd == "T" and n == 1:
            for b in loops:
                b.target = a[0]
            return f"OK T {a[0]:.1f}"
        if cmd == "G" and n in (3, 6):
            if n == 6 and (a[3] <= 0 or a[4] < 0 or a[5] < 0):
                return f"ERR bad: {line}"
            for b in loops:
                b.pid.kp, b.pid.ki, b.pid.kd = a[:3]
                if n == 6:
                    b.pid.d_cutoff_hz, b.pid.i_max, b.pid.i_zone = a[3:]
            p = self.live.pid
            return f"OK G {p.kp:.4f} {p.ki:.4f} {p.kd:.4f} {p.d_cutoff_hz:.2f} {p.i_max:.2f} {p.i_zone:.1f}"
        if cmd == "N" and n == 1 and 0 <= a[0] <= 180:
            self.neutral = a[0]
            if not self.enabled:
                self.servo_deg = self.neutral
            return f"OK N {self.neutral:.1f}"
        if cmd == "K" and n == 4 and a[0] > 0 and a[1] in (1, -1) and a[2] > 0:
            self.ratio, self.sign = a[0], int(a[1])
            for b in loops:
                b.pid.tilt_max, b.d_center = a[2], a[3]
            return f"OK K {self.ratio:.4f} {self.sign} {a[2]:.2f} {a[3]:.1f}"
        if (cmd == "F" and n == 5 and 1 <= a[0] <= MEDIAN_MAX and a[0] == int(a[0])
                and a[1] > 0 and a[2] < a[3] and 25 <= a[4] <= 100):
            for b in loops:
                b.filt = BeamFilter(int(a[0]), a[1], a[2], a[3])
            self.period_ms = a[4]
            return f"OK F {int(a[0])} {a[1]:.1f} {a[2]:.1f} {a[3]:.1f} {a[4]:.0f}"
        if cmd in ("A", "C", "SWEEP", "R", "I"):
            if self.enabled:
                return f"ERR busy: {cmd}"
            if cmd == "A" and n == 1:
                self.servo_deg = min(max(a[0], 0.0), 180.0)
                return f"OK A {self.servo_deg:.1f}"
            if cmd == "C" and n == 0:
                self.servo_deg = 90.0
                return "OK C"
            if cmd == "SWEEP" and n == 0:
                self.servo_deg = self.neutral
                return "OK SWEEP"
            if cmd == "I" and n == 1 and a[0] in (0, 1):
                self.camera = a[0] == 1
                self._watchdog = False
                for b in loops:
                    b.reset()
                self._source_s, self._last_sample_s = self.now_s(), None
                self._next_tick_ms = self._ms() + self.period_ms
                return f"OK I {int(self.camera)}"
            if cmd == "R" and (n == 1 or (n == 2 and a[1] > 0)):
                dt = (a[1] if n == 2 else self.period_ms) * 1e-3
                r = self.replay
                f = r.step(a[0], dt)
                return f"RD {a[0]:.1f} {r.x:.3f} {r.v:.3f} {r.u:.4f} {f}"
            return f"ERR bad: {line}"
        if cmd in ("?", "E", "S", "T", "G", "N", "K", "F", "M"):
            return f"ERR bad: {line}"
        return f"ERR unknown: {line}"

    def _tick(self, t_ms):
        """One sensor sample."""
        return self._at(t_ms, float(self.sensor(t_ms / 1000.0)), self.period_ms / 1000.0, 0)

    def _camera_sample(self, pos, t_s, extra_flags=0):
        """One M line, or the -1 sample of a silent laptop. dt = time since the last sample."""
        dt = self.period_ms / 1000.0 if self._last_sample_s is None else t_s - self._last_sample_s
        self._last_sample_s = t_s
        return self._at(int(t_s * 1000 + 1e-6), pos, max(dt, 0.001), extra_flags)

    def _at(self, t_ms, *sample):
        self._tick_s = t_ms / 1000.0
        try:
            return self._sample(t_ms, *sample)
        finally:
            self._tick_s = None

    def _sample(self, t_ms, dist, dt, extra_flags):
        """processSample in the firmware: filter + PID, watchdog, servo, telemetry line."""
        flags = self.live.step(dist, dt) | extra_flags
        if not flags & (F_INVALID | F_OUTLIER):
            self._last_accepted_ms = t_ms
        if self.enabled:
            flags |= F_ENABLED
            if t_ms - self._last_accepted_ms > self.WATCHDOG_MS:
                if not self._watchdog:
                    self.servo_deg = self.neutral
                    self._watchdog = True
                self.live.filt.reset()  # old positions would give a false speed afterwards
                self.live.pid.reset()
                self.live.dt_acc = 0.0
                flags |= F_WATCHDOG
            elif not flags & (F_INVALID | F_OUTLIER):
                self._watchdog = False
                self.servo_deg = self.neutral + self.sign * self.live.u / self.ratio
        b = self.live
        return f"D {t_ms} {dist:.1f} {b.x:.2f} {b.v:.2f} {b.u:.3f} {flags}"

    def tick_due(self):
        """Run every sample that is due by clock(); their D lines go to the output queue."""
        if self.camera:
            return self._camera_due()
        if self.sensor is None:
            return
        now = self._ms()
        while self._next_tick_ms <= now:
            t = int(self._next_tick_ms)
            self._next_tick_ms += self.period_ms
            self._out.put((self._tick(t) + "\n").encode())

    def _camera_due(self):
        """serviceCamera in the firmware: samples the board takes without an M line."""
        now = self.now_s()
        while True:
            last = self._source_s if self._last_sample_s is None else self._last_sample_s
            silent_at = due = last + self.SILENCE_S
            if self.enabled and not self._watchdog:
                due = min(due, (self._last_accepted_ms + self.WATCHDOG_MS + 1) / 1000.0)
            if due > now:
                return
            flags = F_SILENT if due >= silent_at else 0
            self._out.put((self._camera_sample(-1.0, due, flags) + "\n").encode())

    def write(self, data):
        with self._lock:
            self.tick_due()
            for line in data.decode().splitlines():
                reply = self._reply(line.strip("\r"))
                if reply:
                    self._out.put((reply + "\n").encode())

    def readline(self):
        with self._lock:
            self.tick_due()
        try:
            return self._out.get(timeout=0.01 if self.sensor is not None or self.camera else 0.05)
        except queue.Empty:
            return b""

    def close(self):
        pass
