"""Webcam setup: fixed exposure / white balance (v4l2-ctl), MJPG, newest-frame capture thread.
All settings come from the `camera` section of the config."""

import shutil
import subprocess
import threading
import time
from collections import deque

import cv2

# Applied first: exposure_time_absolute / white_balance_temperature are only
# writable once the matching auto mode is off.
AUTO_CONTROLS = ("auto_exposure", "exposure_dynamic_framerate", "white_balance_automatic")


def _split(controls):
    auto = {k: v for k, v in controls.items() if k in AUTO_CONTROLS}
    rest = {k: v for k, v in controls.items() if k not in AUTO_CONTROLS}
    return auto, rest


def _set(device, group):
    if not group:
        return
    arg = ",".join(f"{k}={v}" for k, v in group.items())
    r = subprocess.run(["v4l2-ctl", "-d", device, "-c", arg], capture_output=True, text=True)
    if r.returncode != 0:
        print(f"v4l2-ctl: {r.stderr.strip()}")


def read_controls(device, names):
    """Current values {name: int}; {} if v4l2-ctl is missing or fails."""
    if not names or shutil.which("v4l2-ctl") is None:
        return {}
    r = subprocess.run(
        ["v4l2-ctl", "-d", device, "-C", ",".join(names)], capture_output=True, text=True
    )
    values = {}
    for line in r.stdout.splitlines():
        k, _, v = line.partition(":")
        try:
            values[k.strip()] = int(v.split()[0])  # menus print "1 (Manual Mode)"
        except (IndexError, ValueError):
            pass
    return values


def apply_controls(device, controls):
    """Set the camera controls and return the values read back ({} if not possible)."""
    if not controls:
        return {}
    if shutil.which("v4l2-ctl") is None:
        print("v4l2-ctl not found: camera controls not applied (install v4l-utils)")
        return {}
    auto, rest = _split(controls)
    _set(device, auto)
    _set(device, rest)
    return read_controls(device, list(controls))


def restore_controls(device, saved):
    """Put back values from read_controls: the auto modes last, because they lock the others."""
    auto, rest = _split(saved)
    _set(device, rest)
    _set(device, auto)


class CameraSource:
    """The webcam with the config's fixed settings. Reads frames continuously and keeps only the
    newest one, so the consumer never gets a stale buffered frame. Each frame is stamped with
    time.perf_counter() right after the driver hands it over. stop() restores the controls the
    webcam had before (otherwise manual exposure would stay on for video calls)."""

    def __init__(self, cam):
        self.device = f"/dev/video{cam['index']}"
        self._saved = read_controls(self.device, list(cam["controls"]))
        self.cap = cv2.VideoCapture(cam["index"], cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise SystemExit(
                f"Could not open the webcam ({self.device}). Is another program using it? "
                "Otherwise check camera.index in config.json."
            )
        self.controls = {}
        self._cond = threading.Condition()
        self._frame, self._t, self._seq = None, 0.0, 0
        self._times = deque(maxlen=600)
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        try:
            if cam.get("fourcc"):
                self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*cam["fourcc"]))
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, cam["width"])
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cam["height"])
            self.cap.set(cv2.CAP_PROP_FPS, cam["fps"])
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, cam["buffersize"])
            ok, frame = self.cap.read()  # start streaming first; some drivers reset controls then
            if not ok:
                raise SystemExit("The webcam opened but gives no picture.")
            if frame.shape[1::-1] != (cam["width"], cam["height"]):
                raise SystemExit(
                    f"The webcam gives {frame.shape[1]}x{frame.shape[0]}, "
                    f"not {cam['width']}x{cam['height']}."
                )
            self.set_controls(cam["controls"])
        except BaseException:
            self.cap.release()
            restore_controls(self.device, self._saved)
            raise
        self._thread.start()

    def set_controls(self, controls):
        self.controls = apply_controls(self.device, controls)
        return self.controls

    def _loop(self):
        while self._running:
            ok, frame = self.cap.read()
            t = time.perf_counter()
            with self._cond:
                if not ok:
                    self._running = False
                else:
                    self._frame, self._t = frame, t
                    self._seq += 1
                    self._times.append(t)
                self._cond.notify_all()

    def read(self, after_seq=0, timeout=1.0):
        """Newest (seq, t, frame) with seq > after_seq, or None on timeout / camera failure."""
        with self._cond:
            self._cond.wait_for(lambda: self._seq > after_seq or not self._running, timeout)
            if self._seq <= after_seq:
                return None
            return self._seq, self._t, self._frame

    def times_since(self, t0):
        """Arrival times of every frame since t0, also those the consumer skipped."""
        with self._cond:
            return [t for t in self._times if t >= t0]

    def stop(self):
        self._running = False
        self._thread.join(timeout=1.0)
        self.cap.release()
        restore_controls(self.device, self._saved)


class StillSource:
    """A picture file played as a camera (bb-cam --image, tests). No webcam involved."""

    def __init__(self, path, fps=30):
        self.frame = cv2.imread(str(path))
        if self.frame is None:
            raise SystemExit(f"Could not read the picture {path}")
        self.controls, self._period, self._times = {}, 1.0 / fps, []

    def set_controls(self, controls):
        return {}

    def read(self, after_seq=0, timeout=1.0):
        time.sleep(self._period)
        self._times.append(time.perf_counter())
        return after_seq + 1, self._times[-1], self.frame

    def times_since(self, t0):
        return [t for t in self._times if t >= t0]

    def stop(self):
        pass
