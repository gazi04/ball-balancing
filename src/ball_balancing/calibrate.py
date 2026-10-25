"""HSV threshold trackbars (shown in the "mask" window)."""

import cv2


def setup_trackbars(cfg):
    cv2.namedWindow("mask")
    names = ["H low", "S low", "V low", "H high", "S high", "V high"]
    values = cfg["hsv_low"] + cfg["hsv_high"]
    maxes = [179, 255, 255, 179, 255, 255]
    for name, val, mx in zip(names, values, maxes):
        cv2.createTrackbar(name, "mask", val, mx, lambda _: None)


def read_trackbars(cfg):
    g = lambda n: cv2.getTrackbarPos(n, "mask")
    cfg["hsv_low"] = [g("H low"), g("S low"), g("V low")]
    cfg["hsv_high"] = [g("H high"), g("S high"), g("V high")]
