"""Ball detection and pixel -> plate (mm) conversion."""

import cv2
import numpy as np


def make_transform(cfg):
    """Homography from image pixels to plate millimetres, origin at the plate center.
    +X = toward the right edge, +Y = toward the bottom edge of the image (plate front)."""
    if len(cfg["corners_px"]) != 4:
        return None
    w, h = cfg["plate_width_mm"], cfg["plate_height_mm"]
    src = np.float32(cfg["corners_px"])
    dst = np.float32(
        [[-w / 2, -h / 2], [w / 2, -h / 2], [w / 2, h / 2], [-w / 2, h / 2]]
    )
    return cv2.getPerspectiveTransform(src, dst)


def detect_ball(frame, cfg):
    """Return (cx, cy, radius) in pixels of the largest ball-colored blob, or None, plus the mask."""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array(cfg["hsv_low"]), np.array(cfg["hsv_high"]))
    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None, mask
    largest = max(contours, key=cv2.contourArea)
    (x, y), r = cv2.minEnclosingCircle(largest)
    if not (cfg["min_radius_px"] <= r <= cfg["max_radius_px"]):
        return None, mask
    m = cv2.moments(largest)
    if m["m00"] == 0:
        return None, mask
    return (m["m10"] / m["m00"], m["m01"] / m["m00"], r), mask


def pixels_to_mm(transform, cx, cy):
    pt = cv2.perspectiveTransform(np.float32([[[cx, cy]]]), transform)
    return float(pt[0, 0, 0]), float(pt[0, 0, 1])
