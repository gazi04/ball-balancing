"""
bb-track: find the ball in the webcam picture and turn it into mm along the beam
(docs/ball-tracking.md). Needs a camera view saved by bb-cam.

  picture -> channel band -> colour distance to the ball -> ball-sized blob -> centre (px)
          -> position along the line S mark - far mark -> straight-line fit -> mm from the S mark

BallTracker(cam).find(frame) is the part other programs use. The window calibrates it:
  click   the ball: learns its colour (hold the beam level)
  c       ball lies still at the place shown at the top: average 1 s
  u       undo the last place
  s       check the calibration and save it in config.json (camera.track)
  m       5 s test with a still ball: noise, lost pictures, computing time
  r       start again      q / Esc   quit

Stores numbers only, no pictures.

Usage (from the repo root):
  uv run bb-track                        # calibrate, or show the live position if calibrated
  uv run bb-track --at 70 130 190 250    # places in mm from the S mark, by ruler
  uv run bb-track --image photo.png      # a picture file instead of the webcam
"""

import argparse
import json
import time
from collections import namedtuple
from pathlib import Path

import cv2
import numpy as np

from . import runlog
from .camera import CameraSource, StillSource
from .camview import along, channel_strip, check, px_per_mm
from .config import CONFIG_PATH, load_config, update_config_keys

# Blob rules, relative to the expected ball diameter. The height may be small: the near wall of
# the channel can hide the lower part.
WIDTH = (0.70, 1.35)
HEIGHT = (0.35, 1.35)
MIN_FILL = 0.5  # of the blob's bounding box

L_WEIGHTS = (0.0, 0.25)  # brightness ignored / counted a little (white, grey, black balls)
DIST_RANGE = (8.0, 45.0)  # allowed colour limits, Lab units
LIMIT_AT = 0.65  # colour limit between own spread (0) and nearest background (1)
MIN_SEPARATION = 1.5  # nearest background colour / spread of the ball's own colour
BAND = 1.3  # half height of the searched band, ball diameters: ball radius + 8 deg of tilt

DEFAULT_AT = (70.0, 130.0, 190.0, 250.0)
CAPTURE_S, MEASURE_S = 1.0, 5.0
MIN_POINTS = 3
MIN_COVER = 0.5  # of the span between the outer rim marks
MAX_LOST = 0.05
MAX_RESIDUAL_MM = 3.0
MAX_SCALE_ERROR = 0.10

Ball = namedtuple("Ball", "pos_mm x_px y_px width_px")


# --- colour ----------------------------------------------------------------------------------


def _lab(bgr):
    return cv2.cvtColor(cv2.blur(bgr, (3, 3)), cv2.COLOR_BGR2LAB).astype(np.float32)


def colour_distance2(bgr, lab, weight_l):
    """Squared Lab distance of every pixel to the colour `lab`, brightness scaled by weight_l."""
    w = np.float32([weight_l, 1, 1])
    m = np.hstack([np.diag(w), -(np.float32(lab) * w)[:, None]]).astype(np.float32)
    d = cv2.transform(_lab(bgr), m)
    return cv2.transform(cv2.multiply(d, d), np.ones((1, 3), np.float32))


def learn_colour(frame, centre, radius_px, strip):
    """Colour model from one picture: the ball's median colour, and a limit between the ball's
    own spread and the nearest colours of the background inside `strip`."""
    yy, xx = np.mgrid[: frame.shape[0], : frame.shape[1]]
    r = np.hypot(xx - centre[0], yy - centre[1])
    core, inner = r < 0.5 * radius_px, r < 0.8 * radius_px
    background = strip & (r > 1.5 * radius_px)
    lab = np.median(_lab(frame)[core], axis=0)
    best = None
    for w in L_WEIGHTS:
        d = np.sqrt(colour_distance2(frame, lab, w))
        # 75 %: the shiny spot and a hidden lower part are not the ball's colour
        own, near = np.percentile(d[inner], 75), np.percentile(d[background], 1)
        separation = float(near / max(own, 2.0))
        if best is None or separation > best["separation"]:
            limit = np.clip(own + LIMIT_AT * (near - own), *DIST_RANGE)
            best = {"lab": [round(float(v), 1) for v in lab], "weight_l": w,
                    "max_dist": round(float(limit), 1), "separation": round(separation, 2)}
    return best


def find_blob(d2, mask, max_dist, want_px):
    """Largest ball-sized blob closer than max_dist: (x, y, width) or None."""
    near = cv2.bitwise_and(cv2.inRange(d2, 0, max_dist**2), mask)
    n, _, stats, centres = cv2.connectedComponentsWithStats(near)
    best = None
    for k in range(1, n):
        _, _, w, h, area = stats[k]
        if (WIDTH[0] * want_px <= w <= WIDTH[1] * want_px
                and HEIGHT[0] * want_px <= h <= HEIGHT[1] * want_px
                and area >= MIN_FILL * w * h and (best is None or area > stats[best][4])):
            best = k
    if best is None:
        return None
    return float(centres[best][0]), float(centres[best][1]), int(stats[best][2])


# --- position --------------------------------------------------------------------------------


def coarse_mm(rim_px, marks_mm, pt):
    """mm along the line through the outer rim marks. A few mm off: the ball is behind the marks."""
    return marks_mm[0] + along(rim_px, pt) * (marks_mm[2] - marks_mm[0])


def ball_offset_px(rim_px, pt):
    """Distance of the ball's centre from the line through the outer rim marks."""
    a, b, p = (np.float64(v) for v in (rim_px[0], rim_px[2], pt))
    d = (b - a) / np.hypot(*(b - a))
    return float(d[0] * (p - a)[1] - d[1] * (p - a)[0])


def fit_line(points):
    """points [(coarse mm, true mm)] -> ((slope, offset), largest error in mm). A line is as good
    as a curve here (ruler errors matter more) and takes up badly clicked rim marks."""
    c, x = np.array(points, float).T
    slope, offset = np.polyfit(c, x, 1)
    return (float(slope), float(offset)), float(np.abs(slope * c + offset - x).max())


class BallTracker:
    """cam = the `camera` config section. ValueError if view or calibration is missing or old."""

    def __init__(self, cam, track=None):
        view = cam["view"]
        if not view:
            raise ValueError("no camera view: run bb-cam first")
        track = cam["track"] if track is None else track
        if not track:
            raise ValueError("ball tracking is not calibrated: run bb-track")
        if track["reference"] != view["reference"]:
            raise ValueError("the camera view is newer than the ball calibration: run bb-track again")
        self.rim, self.marks_mm = view["rim_px"], cam["marks_mm"]
        self.want_px = cam["ball_mm"] * view["px_per_mm"]
        self.lab, self.weight_l, self.max_dist = track["lab"], track["weight_l"], track["max_dist"]
        self.slope, self.offset = track["line"]
        mask = band((cam["height"], cam["width"]), self.rim, track["offset_px"], self.want_px)
        ys, xs = np.nonzero(mask)
        self.x0, self.y0 = int(xs.min()), int(ys.min())
        self.x1, self.y1 = int(xs.max()) + 1, int(ys.max()) + 1
        self.mask = mask[self.y0 : self.y1, self.x0 : self.x1].astype(np.uint8) * 255

    def find(self, frame):
        """Ball(pos_mm, x_px, y_px, width_px), or None if no ball-sized blob is there."""
        crop = frame[self.y0 : self.y1, self.x0 : self.x1]
        hit = find_blob(colour_distance2(crop, self.lab, self.weight_l), self.mask,
                        self.max_dist, self.want_px)
        if hit is None:
            return None
        x, y = hit[0] + self.x0, hit[1] + self.y0
        pos = self.slope * coarse_mm(self.rim, self.marks_mm, (x, y)) + self.offset
        return Ball(pos, x, y, hit[2])


def band(shape, rim_px, offset_px, want_px):
    """Boolean image: where the ball can be, also with the beam tilted."""
    a, b = np.float64(rim_px[0]), np.float64(rim_px[2])
    d = (b - a) / np.hypot(*(b - a))
    shift = offset_px * np.array([-d[1], d[0]])
    return channel_strip(shape, [a + shift, None, b + shift], BAND * want_px)


# --- session: everything the window does, without a window -----------------------------------


class Session:
    def __init__(self, cam, at=DEFAULT_AT):
        self.cam, self.at = cam, list(at)
        self.want_px = cam["ball_mm"] * px_per_mm(cam["view"]["rim_px"], cam["marks_mm"])
        self.frame = self.ball = None
        self.reset()
        try:
            self.tracker = BallTracker(cam)
            self.calibrated, self.message = True, "saved calibration loaded (r = start again)"
        except ValueError as e:
            if cam["track"]:  # there is one, but it cannot be used: say why
                self.message = str(e)

    def reset(self):
        self.colour = self.tracker = self._run = None
        self.points = []  # dict(at, coarse, std, lost) per place
        self.measures = []
        self.calibrated = False  # the tracker's mm are trusted
        self.message = ""

    def track(self, line=(1.0, 0.0)):
        """The config section for the current colour and a line."""
        return {**self.colour, "line": [round(float(v), 5) for v in line],
                "points": [[p["at"], round(p["coarse"], 2)] for p in self.points],
                "reference": self.cam["view"]["reference"]}

    def prompt(self):
        if self._run is not None:
            return "measuring, do not touch ..."
        if self.calibrated:
            return "m = 5 s test with a still ball, r = calibrate again"
        if self.colour is None:
            return "beam level, then click the ball"
        if len(self.points) < len(self.at):
            return f"ball at {self.at[len(self.points)]:g} mm from the S mark, then c  (u = undo)"
        return "all places done: s = save"

    def click(self, x, y):
        if self.frame is None or self._run is not None:
            return
        if self.calibrated or self.points:
            self.message = "press r first to learn a new colour"
            return
        rim, centre, colour = self.cam["view"]["rim_px"], (x, y), None
        for final in (False, True):  # the second time around the blob's own centre
            offset = ball_offset_px(rim, centre)
            strip = band(self.frame.shape, rim, offset, self.want_px)
            if not strip[min(max(int(centre[1]), 0), strip.shape[0] - 1),
                         min(max(int(centre[0]), 0), strip.shape[1] - 1)]:
                self.message = "click the ball on the channel"
                return
            colour = learn_colour(self.frame, centre, self.want_px / 2, strip)
            if final and colour["separation"] < MIN_SEPARATION:
                self.message = "ball and background look too alike: other ball or plain paper in the channel"
                return
            hit = find_blob(colour_distance2(self.frame, colour["lab"], colour["weight_l"]),
                            strip.astype(np.uint8) * 255, colour["max_dist"], self.want_px)
            if hit is None:
                self.message = "no ball-sized spot there: click the middle of the ball"
                return
            centre = hit[:2]
        self.colour = {**colour, "offset_px": round(ball_offset_px(rim, centre), 1)}
        self.tracker = BallTracker(self.cam, self.track())
        self.message = f"colour learned, separation {colour['separation']:.1f} (needs {MIN_SEPARATION})"

    def _start(self, kind, seconds):
        self._run = {"kind": kind, "seconds": seconds, "t0": None, "pos": [], "lost": 0, "ms": []}
        self.message = ""

    def capture(self):
        if self.calibrated or self.colour is None:
            self.message = "press r first" if self.calibrated else "first click the ball"
        elif len(self.points) < len(self.at):
            self._start("place", CAPTURE_S)

    def measure(self):
        if self.calibrated:
            self._start("test", MEASURE_S)
        else:
            self.message = "first calibrate and save"

    def undo(self):
        if self.points and self._run is None and not self.calibrated:
            self.points.pop()

    def add_frame(self, t, frame):
        self.frame = frame
        if self.tracker is None:
            self.ball = None
            return
        t0 = time.perf_counter()
        self.ball = self.tracker.find(frame)
        ms = 1000 * (time.perf_counter() - t0)
        run = self._run
        if run is None:
            return
        run["t0"] = t if run["t0"] is None else run["t0"]
        run["ms"].append(ms)
        if self.ball is None:
            run["lost"] += 1
        else:
            run["pos"].append(self.ball.pos_mm)
        if t - run["t0"] >= run["seconds"]:
            self._run = None
            self._finish(run)

    def _finish(self, run):
        n = len(run["pos"]) + run["lost"]
        lost = run["lost"] / n
        if not run["pos"]:
            self.message = "ball not found"
            return
        mean, std = float(np.mean(run["pos"])), float(np.std(run["pos"]))
        if run["kind"] == "place":
            if lost > MAX_LOST or std > 1.0:
                self.message = f"not usable: {100 * lost:.0f} % lost, noise {std:.1f} mm. Ball still? c again"
                return
            self.points.append({"at": self.at[len(self.points)], "coarse": mean, "std": std, "lost": lost})
            self.message = f"{self.points[-1]['at']:g} mm done (noise {std:.2f} mm)"
            return
        result = {"mean_mm": round(mean, 2), "noise_mm": round(std, 3), "lost": round(lost, 4),
                  "n": n, "ms_median": round(float(np.median(run["ms"])), 2),
                  "ms_max": round(max(run["ms"]), 2)}
        self.measures.append(result)
        self.message = f"{mean:.1f} mm, noise {std:.2f} mm, lost {100 * lost:.1f} %"
        print(f"  still ball: {self.message}, {n} pictures, "
              f"computing {result['ms_median']} ms (max {result['ms_max']})")

    def grade(self):
        """(problems [text], line, largest error). No problems = may be saved."""
        if len(self.points) < MIN_POINTS:
            return [f"only {len(self.points)} places, need {MIN_POINTS}"], None, None
        m = self.cam["marks_mm"]
        at = [p["at"] for p in self.points]
        if (max(at) - min(at)) < MIN_COVER * (m[2] - m[0]):
            return ["the places are too close together"], None, None
        line, err = fit_line([(p["coarse"], p["at"]) for p in self.points])
        problems = []
        if err > MAX_RESIDUAL_MM:
            problems.append(f"places do not fit a line: {err:.1f} mm off (<= {MAX_RESIDUAL_MM:g})")
        if abs(line[0] - 1) > MAX_SCALE_ERROR:
            problems.append(f"scale {line[0]:.2f} instead of ~1: wrong --at or --marks values")
        return problems, line, err

    def save(self, config_path, write_config, root=None):
        """True if the calibration was good. Writes a report, and the config if allowed."""
        if self.calibrated:
            self.message = "already saved"
            return True
        problems, line, err = self.grade()
        if problems:
            self.message = "not saved: " + problems[0]
            print("\n".join(f"  FAIL  {p}" for p in problems))
            return False
        track = self.track(line)
        run = runlog.new_run("track", {"camera": self.cam}, {"max_error_mm": err},
                             root=root or runlog.LOGS_DIR)
        (run / "report.json").write_text(json.dumps(
            {"track": track, "places": self.points, "max_error_mm": err}, indent=2))
        for p in self.points:
            print(f"  {p['at']:6.1f} mm: error {line[0] * p['coarse'] + line[1] - p['at']:+.1f} mm, "
                  f"noise {p['std']:.2f} mm, lost {100 * p['lost']:.0f} %")
        print(f"  largest error {err:.1f} mm. Report: {run}")
        if write_config:
            update_config_keys({"camera.track": track}, config_path)
        else:
            print("  config.json not changed (picture file)")
        self.cam["track"] = track
        self.tracker, self.calibrated = BallTracker(self.cam), True
        self.message = f"calibration OK, largest error {err:.1f} mm"
        return True


# --- window ----------------------------------------------------------------------------------


def draw(session):
    img = session.frame.copy()
    h, w = img.shape[:2]
    t, ball = session.tracker, session.ball
    if t is not None:
        cv2.rectangle(img, (t.x0, t.y0), (t.x1 - 1, t.y1 - 1), (120, 120, 120), 1)
    if ball is not None:
        c = (int(round(ball.x_px)), int(round(ball.y_px)))
        cv2.circle(img, c, int(round(session.want_px / 2)), (0, 255, 0), 1)
        cv2.drawMarker(img, c, (0, 255, 0), cv2.MARKER_CROSS, 8, 1)
    if t is None:
        state = ""
    elif ball is None:
        state = "no ball"
    else:
        state = f"{ball.pos_mm:.1f} mm" + ("" if session.calibrated else " (rough)")
    cv2.rectangle(img, (0, 0), (w, 38), (0, 0, 0), -1)
    for text, at, size in ((session.prompt(), (8, 15), 0.45), (session.message, (8, 32), 0.45),
                           (state, (8, h - 12), 0.8)):
        cv2.putText(img, text, at, cv2.FONT_HERSHEY_SIMPLEX, size, (0, 255, 255), 1)
    return img


def run_window(source, session, config_path, write_config):
    name = "bb-track"
    cam = session.cam
    cv2.namedWindow(name, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
    cv2.resizeWindow(name, int(1.5 * cam["width"]), int(1.5 * cam["height"]))
    cv2.setMouseCallback(
        name, lambda ev, x, y, *_: session.click(x, y) if ev == cv2.EVENT_LBUTTONDOWN else None
    )
    seq = 0
    try:
        while True:
            got = source.read(seq)
            if got is None:
                raise SystemExit("The webcam stopped sending pictures.")
            seq, t, frame = got
            session.add_frame(t, frame)
            cv2.imshow(name, draw(session))
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                return
            if key == ord("r"):
                session.reset()
            elif key == ord("c"):
                session.capture()
            elif key == ord("u"):
                session.undo()
            elif key == ord("m"):
                session.measure()
            elif key == ord("s"):
                session.save(config_path, write_config)
    finally:
        cv2.destroyAllWindows()


def main(argv=None):
    ap = argparse.ArgumentParser(description="Calibrate and show the ball position from the webcam.")
    ap.add_argument("--at", type=float, nargs="+", default=list(DEFAULT_AT), metavar="MM",
                    help="calibration places, mm from the S mark")
    ap.add_argument("--image", help="use this picture file instead of the webcam")
    ap.add_argument("--config", default=CONFIG_PATH, help="path to config.json")
    args = ap.parse_args(argv)

    cam = load_config(args.config)["camera"]
    if not cam["view"]:
        raise SystemExit("No camera view yet: run bb-cam first and save a PASS result.")
    lo, hi = cam["marks_mm"][0], cam["marks_mm"][2]
    if len(args.at) < MIN_POINTS or not all(lo < v < hi for v in args.at):
        ap.error(f"--at needs at least {MIN_POINTS} places between {lo:g} and {hi:g} mm")

    source = StillSource(args.image, cam["fps"]) if args.image else CameraSource(cam)
    try:
        if not check(source, cam):
            raise SystemExit(1)
        write = not (args.image and Path(args.config).resolve() == CONFIG_PATH)
        run_window(source, Session(cam, args.at), args.config, write)
    finally:
        source.stop()


if __name__ == "__main__":
    main()
