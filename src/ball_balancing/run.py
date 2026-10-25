"""
Ball tracker for the ball-on-plate project (Phase 1).

What it does:
  1. Opens the laptop webcam.
  2. Finds an orange ball using HSV color thresholding (tune with the sliders).
  3. Lets you click the 4 plate corners (top-left, top-right, bottom-right, bottom-left)
     and converts the ball position from pixels to millimetres with (0, 0) at the plate center.
  4. Optionally sends "P <x_mm> <y_mm>" to the ESP8266 over USB serial.

Keys:
  s = save settings to config.json      r = reset corners      q / Esc = quit

Usage (from the repo root):
  uv run bb-run                          # tracking only
  uv run bb-run --port /dev/ttyUSB0      # also send positions to the ESP
"""

import argparse
import time

import cv2
import numpy as np

from .calibrate import read_trackbars, setup_trackbars
from .camera import open_camera
from .config import CONFIG_PATH, load_config, save_config
from .vision import detect_ball, make_transform, pixels_to_mm


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", help="serial port of the ESP8266, e.g. /dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--config", default=CONFIG_PATH, help="path to config.json")
    args = ap.parse_args()

    cfg = load_config(args.config)
    esp = None
    if args.port:
        import serial

        esp = serial.Serial(args.port, args.baud, timeout=0)
        time.sleep(2)  # the ESP resets when the port opens

    cap = open_camera(cfg)

    def on_click(event, x, y, *_):
        if event == cv2.EVENT_LBUTTONDOWN and len(cfg["corners_px"]) < 4:
            cfg["corners_px"].append([x, y])
            print(f"Corner {len(cfg['corners_px'])}/4: ({x}, {y})")

    cv2.namedWindow("camera")
    cv2.setMouseCallback("camera", on_click)
    setup_trackbars(cfg)
    print(
        "Click plate corners in order: top-left, top-right, bottom-right, bottom-left."
    )

    transform, n_corners = make_transform(cfg), len(cfg["corners_px"])
    t_prev = time.time()
    fps = 0.0

    while True:
        ok, frame = cap.read()
        if not ok:
            print("Frame grab failed")
            break
        read_trackbars(cfg)
        if len(cfg["corners_px"]) != n_corners:
            n_corners = len(cfg["corners_px"])
            transform = make_transform(cfg)

        ball, mask = detect_ball(frame, cfg)

        for i, (x, y) in enumerate(cfg["corners_px"]):
            cv2.circle(frame, (x, y), 5, (255, 255, 0), -1)
            cv2.putText(
                frame,
                str(i + 1),
                (x + 6, y - 6),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (255, 255, 0),
                1,
            )
        if len(cfg["corners_px"]) == 4:
            cv2.polylines(frame, [np.int32(cfg["corners_px"])], True, (255, 255, 0), 1)

        status = "no ball"
        if ball:
            cx, cy, r = ball
            cv2.circle(frame, (int(cx), int(cy)), int(r), (0, 255, 0), 2)
            cv2.circle(frame, (int(cx), int(cy)), 2, (0, 0, 255), -1)
            status = f"px=({cx:.0f},{cy:.0f})"
            if transform is not None:
                x_mm, y_mm = pixels_to_mm(transform, cx, cy)
                status = f"x={x_mm:+6.1f} mm  y={y_mm:+6.1f} mm"
                if esp:
                    esp.write(f"P {x_mm:.1f} {y_mm:.1f}\n".encode())
        elif esp:
            esp.write(b"L\n")

        if esp:  # print anything the ESP sends back
            while esp.in_waiting:
                line = esp.readline().decode(errors="ignore").strip()
                if line:
                    print("ESP:", line)

        now = time.time()
        fps = 0.9 * fps + 0.1 / max(now - t_prev, 1e-6)
        t_prev = now
        cv2.putText(
            frame,
            f"{status}   {fps:4.1f} fps",
            (10, 25),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (0, 255, 255),
            2,
        )

        cv2.imshow("camera", frame)
        cv2.imshow("mask", mask)
        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27):
            break
        if key == ord("s"):
            save_config(cfg, args.config)
        if key == ord("r"):
            cfg["corners_px"] = []
            print("Corners reset.")

    cap.release()
    cv2.destroyAllWindows()
    if esp:
        esp.close()


if __name__ == "__main__":
    main()
