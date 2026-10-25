"""Webcam setup."""

import cv2


def open_camera(cfg):
    cap = cv2.VideoCapture(cfg["camera_index"])
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, cfg["frame_width"])
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg["frame_height"])
    if not cap.isOpened():
        raise SystemExit(
            "Could not open the webcam. Check camera_index in config.json."
        )
    return cap
