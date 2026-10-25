"""Webcam setup: fixed exposure / white balance (v4l2-ctl), MJPG, newest-frame capture thread."""

import shutil
import subprocess
import threading
import time

import cv2

# Applied first: exposure_time_absolute / white_balance_temperature are only
# writable once the matching auto mode is off.
AUTO_CONTROLS = ("auto_exposure", "exposure_dynamic_framerate", "white_balance_automatic")


def apply_v4l2_controls(device, controls):
    """Set camera controls with v4l2-ctl and return the values read back ({} if not possible)."""
    if not controls:
        return {}
    if shutil.which("v4l2-ctl") is None:
        print("v4l2-ctl not found: camera controls not applied (install v4l-utils)")
        return {}
    first = {k: v for k, v in controls.items() if k in AUTO_CONTROLS}
    rest = {k: v for k, v in controls.items() if k not in AUTO_CONTROLS}
    for group in (first, rest):
        if group:
            arg = ",".join(f"{k}={v}" for k, v in group.items())
            r = subprocess.run(
                ["v4l2-ctl", "-d", device, "-c", arg], capture_output=True, text=True
            )
            if r.returncode != 0:
                print(f"v4l2-ctl: {r.stderr.strip()}")
    r = subprocess.run(
        ["v4l2-ctl", "-d", device, "-C", ",".join(controls)],
        capture_output=True,
        text=True,
    )
    readback = {}
    for line in r.stdout.splitlines():
        k, _, v = line.partition(":")
        readback[k.strip()] = v.strip()
    return readback


def open_camera(cfg):
    cap = cv2.VideoCapture(cfg["camera_index"], cv2.CAP_V4L2)
    if not cap.isOpened():
        raise SystemExit(
            "Could not open the webcam. Check camera_index in config.json."
        )
    if cfg.get("camera_fourcc"):
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*cfg["camera_fourcc"]))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, cfg["frame_width"])
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg["frame_height"])
    cap.set(cv2.CAP_PROP_FPS, cfg["camera_fps"])
    cap.set(cv2.CAP_PROP_BUFFERSIZE, cfg["camera_buffersize"])
    cap.read()  # start streaming first; some drivers reset controls on stream start
    applied = apply_v4l2_controls(f"/dev/video{cfg['camera_index']}", cfg["camera_controls"])
    if applied:
        print("Camera controls:", ", ".join(f"{k}={v}" for k, v in applied.items()))
    return cap


class CaptureThread:
    """Reads frames continuously and keeps only the newest one, so the consumer never
    gets a stale buffered frame. Each frame is stamped with time.perf_counter() right
    after the driver hands it over (t_grab)."""

    def __init__(self, cap):
        self.cap = cap
        self._cond = threading.Condition()
        self._frame = None
        self._t = 0.0
        self._seq = 0
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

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
                self._cond.notify_all()

    def read(self, after_seq=0, timeout=1.0):
        """Newest (seq, t_grab, frame) with seq > after_seq, or None on timeout / camera failure."""
        with self._cond:
            self._cond.wait_for(
                lambda: self._seq > after_seq or not self._running, timeout
            )
            if self._seq <= after_seq:
                return None
            return self._seq, self._t, self._frame

    def stop(self):
        self._running = False
        self._thread.join(timeout=1.0)
        self.cap.release()
