"""Webcam control handling with a fake v4l2-ctl and a fake capture; never opens a real camera."""

import subprocess

import numpy as np
import pytest

from ball_balancing import camera
from ball_balancing.config import DEFAULT_CONFIG

AUTO = {"auto_exposure": 3, "exposure_dynamic_framerate": 1, "exposure_time_absolute": 156,
        "white_balance_automatic": 1, "white_balance_temperature": 4600, "backlight_compensation": 1}


@pytest.fixture
def v4l2(monkeypatch):
    """Webcam controls like the real driver: locked while their auto mode is on."""
    state = dict(AUTO)

    def run(cmd, **_):
        assert cmd[0] == "v4l2-ctl"
        out, err, code = "", "", 0
        if cmd[3] == "-c":
            for item in cmd[4].split(","):
                k, v = item.split("=")
                locked = (k == "exposure_time_absolute" and state["auto_exposure"] == 3) or (
                    k == "white_balance_temperature" and state["white_balance_automatic"] == 1)
                if locked:
                    err, code = f"{k}: Input/output error", 1
                else:
                    state[k] = int(v)
        else:
            for k in cmd[4].split(","):
                out += f"{k}: {state[k]}" + (" (Manual Mode)" if k == "auto_exposure" else "") + "\n"
        return subprocess.CompletedProcess(cmd, code, out, err)

    monkeypatch.setattr(camera.shutil, "which", lambda _: "/usr/bin/v4l2-ctl")
    monkeypatch.setattr(camera.subprocess, "run", run)
    return state


class FakeCapture:
    size = (640, 480)
    opened = True

    def __init__(self, *_):
        self.released = False

    def isOpened(self):
        return self.opened

    def set(self, *_):
        return True

    def read(self):
        return True, np.zeros((self.size[1], self.size[0], 3), np.uint8)

    def release(self):
        self.released = True


def test_controls_applied_read_back_and_restored(v4l2, monkeypatch, capsys):
    monkeypatch.setattr(camera.cv2, "VideoCapture", FakeCapture)
    cam = DEFAULT_CONFIG["camera"]
    src = camera.CameraSource(cam)
    assert src.controls == cam["controls"]
    assert v4l2 == cam["controls"]
    seq, _, frame = src.read()
    assert frame.shape == (480, 640, 3)
    assert src.read(seq)[0] > seq
    src.stop()
    assert v4l2 == AUTO
    assert "error" not in capsys.readouterr().out


def test_controls_restored_when_size_is_wrong(v4l2, monkeypatch):
    monkeypatch.setattr(camera.cv2, "VideoCapture", FakeCapture)
    with pytest.raises(SystemExit, match="640x480"):
        camera.CameraSource({**DEFAULT_CONFIG["camera"], "height": 360})
    assert v4l2 == AUTO


def test_busy_webcam_message(v4l2, monkeypatch):
    monkeypatch.setattr(camera.cv2, "VideoCapture", type("C", (FakeCapture,), {"opened": False}))
    with pytest.raises(SystemExit, match="Could not open"):
        camera.CameraSource(DEFAULT_CONFIG["camera"])
