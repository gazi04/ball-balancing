"""Serial link to the ESP8266: line-based ASCII protocol, background reader, READY handshake.

Use port="fake" for an in-process FakeESP (tests / development without hardware).
"""

import collections
import queue
import threading
import time

FW_VERSION = "0.2"  # firmware version this code expects


class Link:
    def __init__(self, port, baud=115200, ready_timeout=4.0):
        if port == "fake":
            self._ser = FakeESP()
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
    """Stand-in for the firmware with the same replies (see firmware/ball_balancing)."""

    def __init__(self):
        self._out = queue.Queue()
        self._t0 = time.monotonic()
        self._out.put(f"READY {FW_VERSION}\n".encode())

    def _reply(self, line):
        ms = int((time.monotonic() - self._t0) * 1000)
        cmd, *args = line.split() or [""]
        try:
            if cmd == "?" and not args:
                return f"PONG {ms} {FW_VERSION}"
            if cmd == "LED" and args in (["0"], ["1"]):
                return f"OK LED {args[0]}"
            if cmd == "A" and len(args) == 2:
                a, b = (min(max(float(v), 0.0), 180.0) for v in args)
                return f"OK A {a:.1f} {b:.1f}"
            if cmd == "P" and len(args) == 2:
                return f"D {ms} {float(args[0]):.1f} {float(args[1]):.1f}"
            if cmd == "L" and not args:
                return f"D {ms} lost"
            if cmd == "C" and not args:
                return "OK C"
        except ValueError:
            pass
        return f"ERR unknown: {line}" if line else None

    def write(self, data):
        for line in data.decode().splitlines():
            reply = self._reply(line.strip())
            if reply:
                self._out.put((reply + "\n").encode())

    def readline(self):
        try:
            return self._out.get(timeout=0.05)
        except queue.Empty:
            return b""

    def close(self):
        pass
