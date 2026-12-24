"""
bb-cam: place the webcam for the beam and check that the place is good (docs/camera-setup.md).

Keys in the window:
  click   the marks in the order shown at the top (3 on the channel rim, 2 on the base)
  b       ball mode: put the ball at the S end, middle and far end, click its centre each time
  t       3 s test of frame rate and light (hands off, nothing moving)
  e       exposure 10 ms <-> 20 ms (both are flicker-free under 50 Hz lamps)
  s       print the report and store it with the picture in logs/<timestamp>_cam-view/
  r       start again      q / Esc   quit

A picture is stored only when s is pressed. The marks go into config.json (camera.view) only if
nothing failed and both base marks are usable. The webcam's own settings are restored on exit.

Usage (from the repo root):
  uv run bb-cam --marks 0 130 300      # mm of the rim marks from the S mark, by ruler
  uv run bb-cam --size 640x360         # another picture size
  uv run bb-cam --check                # before a session: did the camera or the base move?
  uv run bb-cam --image photo.png      # a picture file instead of the webcam
"""

import argparse
import json
import time
from pathlib import Path

import cv2
import numpy as np

from . import runlog
from .camera import CameraSource, StillSource
from .config import CONFIG_PATH, load_config, update_config_keys

# Pass limits (reasons: docs/camera-setup.md)
MIN_BORDER_PX = 40  # +-8 deg of tilt moves the end marks by ~23 px
MIN_PX_PER_MM = 1.0
MAX_SLOPE_DEG = 5.0
MAX_PIVOT_OFF = 0.08  # pivot mark vs where the ruler puts it, fraction of the span
BALL_WIDTH = (0.80, 1.25)  # measured / expected
MAX_OTHER = 0.2  # ball-coloured pixels elsewhere on the channel, fraction of the ball's area
MIN_FPS = 28.0
MAX_LATE = 0.05
BRIGHTNESS = (60, 200)
MAX_CLIPPED = 0.02
MAX_FLICKER = 0.01
MAX_SHIFT_PX = 2.0
MIN_SCORE = 0.7  # template match; plain cardboard gives ~0.1, a cross > 0.9

COLOUR_DIST = 20.0  # Lab distance that still counts as the ball's colour
PATCH, SEARCH = 24, 40  # half size of a mark patch / search range, px
TEST_S = 3.0
EXPOSURES = (100, 200)  # x 100 us: whole periods of the 100 Hz lamp flicker

MARK_NAMES = ("S end", "pivot", "far end", "base left", "base right")
PLACES = ("S end", "middle", "far end")


# --- measurements (pure) ---------------------------------------------------------------------


def px_per_mm(rim_px, marks_mm):
    a, b = np.float64(rim_px[0]), np.float64(rim_px[2])
    return float(np.hypot(*(b - a)) / (marks_mm[2] - marks_mm[0]))


def along(rim_px, pt):
    """Position along the line S mark -> far mark: 0 = S mark, 1 = far mark."""
    a, b = np.float64(rim_px[0]), np.float64(rim_px[2])
    return float((np.float64(pt) - a) @ (b - a) / max((b - a) @ (b - a), 1e-9))


def channel_strip(shape, rim_px, half_px):
    """Boolean image: the band around the line through the outer rim marks."""
    band = np.zeros(shape[:2], np.uint8)
    a, b = (tuple(int(round(v)) for v in rim_px[i]) for i in (0, 2))
    cv2.line(band, a, b, 255, max(1, int(round(2 * half_px))))
    return band > 0


def measure_ball(frame, pt, strip=None):
    """Blob of the clicked colour around pt: centre, width, and how many pixels of that colour are
    elsewhere on the channel. None if the click is not usable. The height is not used: shading
    at the bottom of the ball shortens it even when nothing hides the ball."""
    x, y = int(round(pt[0])), int(round(pt[1]))
    h, w = frame.shape[:2]
    if not (3 <= x < w - 3 and 3 <= y < h - 3):
        return None
    lab = cv2.cvtColor(cv2.GaussianBlur(frame, (0, 0), 1), cv2.COLOR_BGR2LAB).astype(np.float32)
    ref = np.median(lab[y - 3 : y + 4, x - 3 : x + 4].reshape(-1, 3), axis=0)
    dist = np.sqrt((((lab - ref) * (0.5, 1, 1)) ** 2).sum(axis=2))  # lightness counts half
    mask = (dist < COLOUR_DIST).astype(np.uint8)
    _, labels, stats, centres = cv2.connectedComponentsWithStats(mask)
    k = labels[y, x]
    if k == 0:
        return None
    other = (mask > 0) & (labels != k)
    if strip is not None:
        other &= strip
    return {
        "x": float(centres[k][0]),
        "y": float(centres[k][1]),
        "width_px": int(stats[k][cv2.CC_STAT_WIDTH]),
        "other_px": int(other.sum()),
    }


def _patch(gray, pt):
    x, y = int(round(pt[0])), int(round(pt[1]))
    h, w = gray.shape
    if not (PATCH <= x < w - PATCH and PATCH <= y < h - PATCH):
        return None
    return gray[y - PATCH : y + PATCH + 1, x - PATCH : x + PATCH + 1]


def _match(reference, frame, pt):
    """Match scores of the mark's patch over the search area, and the score index of 'not moved'."""
    ref, img = (cv2.cvtColor(f, cv2.COLOR_BGR2GRAY) for f in (reference, frame))
    patch = _patch(ref, pt)
    if patch is None or ref.shape != img.shape or patch.std() < 1e-6:
        return None
    x, y, r = int(round(pt[0])), int(round(pt[1])), PATCH + SEARCH
    x0, y0 = max(0, x - r), max(0, y - r)
    scores = cv2.matchTemplate(
        img[y0 : y + r + 1, x0 : x + r + 1], patch, cv2.TM_CCOEFF_NORMED
    )
    return scores, (x - PATCH - x0, y - PATCH - y0)


def find_mark(reference, frame, pt):
    """(dx, dy, score) of the reference patch around pt in frame; None if it cannot be searched."""
    m = _match(reference, frame, pt)
    if m is None:
        return None
    s, zero = m
    _, score, _, (i, j) = cv2.minMaxLoc(s)

    def peak(a, b, c):  # parabola through the best score and its neighbours
        d = a - 2 * b + c
        return 0.0 if d == 0 else 0.5 * float(a - c) / float(d)

    dx = peak(*s[j, i - 1 : i + 2]) if 0 < i < s.shape[1] - 1 else 0.0
    dy = peak(*s[j - 1 : j + 2, i]) if 0 < j < s.shape[0] - 1 else 0.0
    return i + dx - zero[0], j + dy - zero[1], float(score)


def mark_usable(first, second, pt):
    """Can this mark show a camera shift later? Found at the same place in two different frames,
    and nothing else near it looks the same (a plain edge would match all along its length)."""
    hit = find_mark(first, second, pt)
    if hit is None or hit[2] < MIN_SCORE or np.hypot(*hit[:2]) > MAX_SHIFT_PX:
        return False
    s, (zx, zy) = _match(first, first, pt)
    jj, ii = np.mgrid[: s.shape[0], : s.shape[1]]
    return bool(s[np.hypot(ii - zx, jj - zy) > 8].max() < 0.8)


# --- session: everything the window does, without a window -----------------------------------


class Session:
    def __init__(self, cam):
        self.cam = cam
        self.controls = {}  # values read back from the webcam
        self.frame = None
        self.reset()

    def reset(self):
        self.marks, self.balls, self.light = [], {}, None
        self.ball_mode = False
        self._test = None
        self.test_frame = None
        self.message = ""

    @property
    def rim(self):
        return self.marks[:3]

    @property
    def base(self):
        return self.marks[3:]

    def scale(self):
        return px_per_mm(self.rim, self.cam["marks_mm"])

    def strip(self, shape):
        return channel_strip(shape, self.rim, 1.5 * self.cam["ball_mm"] * self.scale())

    def prompt(self):
        if self._test is not None:
            return "testing light and frame rate, hands off ..."
        if self.ball_mode:
            left = [p for p in PLACES if p not in self.balls]
            return f"ball: click its centre at: {', '.join(left)}" if left else "ball done: t, then s"
        if len(self.marks) < 5:
            hint = "  (or b: skip base marks, trial)" if len(self.marks) >= 3 else ""
            return f"click mark {len(self.marks) + 1}/5: {MARK_NAMES[len(self.marks)]}{hint}"
        return "marks done: b = ball, t = light test, s = report"

    def click(self, x, y):
        if self.frame is None or self._test is not None:
            return
        if not self.ball_mode:
            if len(self.marks) < 5:
                self.marks.append((int(x), int(y)))
            return
        place = PLACES[int(np.clip(along(self.rim, (x, y)) * 3, 0, 2))]
        ball = measure_ball(self.frame, (x, y), self.strip(self.frame.shape))
        if ball is None:
            self.message = "no ball there, click its centre again"
            return
        self.balls[place] = ball
        self.message = f"{place}: {ball['width_px']} px wide, expected {self.expected_px():.0f}"

    def expected_px(self):
        return self.cam["ball_mm"] * self.scale()

    def start_ball(self):
        if len(self.marks) < 3 or self.rim[0] == self.rim[2]:
            self.message = "first click the 3 marks on the channel"
        else:
            self.ball_mode, self.message = True, ""

    def start_test(self, t):
        if len(self.marks) < 3:
            self.message = "first click the 3 marks on the channel"
        else:
            self._test = {"t0": t, "means": [], "medians": [], "clipped": []}

    def settings_changed(self):
        """New exposure: earlier light and colour results no longer hold."""
        self.light, self.balls, self._test, self.test_frame = None, {}, None, None

    def add_frame(self, t, frame, times_since):
        self.frame = frame
        if self._test is None or t < self._test["t0"]:
            return
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        band = gray[self.strip(frame.shape)]
        self._test["means"].append(float(band.mean()))
        self._test["medians"].append(float(np.median(band)))
        self._test["clipped"].append(float((band >= 250).mean()))
        if t - self._test["t0"] < TEST_S:
            return
        d, self._test = self._test, None
        dt = np.diff(times_since(d["t0"]))
        self.light = {
            "fps": float(1 / dt.mean()) if len(dt) else 0.0,
            "late": float((dt > 1.2 / self.cam["fps"]).mean()) if len(dt) else 1.0,
            "brightness": float(np.median(d["medians"])),
            "clipped": float(np.mean(d["clipped"])),
            "flicker": float(np.std(d["means"]) / max(np.mean(d["means"]), 1e-9)),
        }
        self.test_frame = frame.copy()
        self.message = "light test done"

    def base_ok(self):
        if len(self.base) < 2 or self.test_frame is None:
            return None
        return all(mark_usable(self.test_frame, self.frame, p) for p in self.base)

    def grade(self):
        """[(check, status, text)], overall. Status: PASS, FAIL, TODO (not measured yet)."""
        rows = []

        def add(name, ok, text):
            rows.append((name, "PASS" if ok else "FAIL", text))

        def todo(name, text):
            rows.append((name, "TODO", text))

        if len(self.rim) < 3 or self.rim[0] == self.rim[2]:
            todo("channel marks", "click the 3 marks on the channel")
            return rows, "INCOMPLETE"

        h, w = self.frame.shape[:2]
        border = min(min(x, w - 1 - x, y, h - 1 - y) for x, y in self.rim)
        add("whole beam in view", border >= MIN_BORDER_PX,
            f"nearest mark {border} px from the border (>= {MIN_BORDER_PX})")
        scale = self.scale()
        add("scale", scale >= MIN_PX_PER_MM, f"{scale:.2f} px/mm (>= {MIN_PX_PER_MM})")
        dx, dy = np.subtract(self.rim[2], self.rim[0])
        slope = float(np.degrees(np.arctan2(abs(dy), abs(dx))))
        add("beam level in the picture", slope <= MAX_SLOPE_DEG,
            f"{slope:.1f} deg (<= {MAX_SLOPE_DEG:.0f})")
        m = self.cam["marks_mm"]
        off = abs(along(self.rim, self.rim[1]) - (m[1] - m[0]) / (m[2] - m[0]))
        add("pivot mark", off <= MAX_PIVOT_OFF,
            f"{100 * off:.0f} % of the span from the ruler value (<= {100 * MAX_PIVOT_OFF:.0f}); "
            "if not: wrong --marks, wrong click order, or camera not centred")

        want = self.expected_px()
        for place in PLACES:
            ball = self.balls.get(place)
            if ball is None:
                todo(f"ball at {place}", "b, then click the ball there")
                continue
            ratio = ball["width_px"] / want
            other = ball["other_px"] / (np.pi / 4 * want**2)
            add(f"ball at {place}", BALL_WIDTH[0] <= ratio <= BALL_WIDTH[1] and other <= MAX_OTHER,
                f"width {ball['width_px']} px, expected {want:.0f}; "
                f"same colour elsewhere on the channel: {100 * other:.0f} % of a ball")

        if self.light is None:
            todo("light and frame rate", "press t")
        else:
            q = self.light
            add("frame rate", q["fps"] >= MIN_FPS and q["late"] < MAX_LATE,
                f"{q['fps']:.1f} fps, {100 * q['late']:.1f} % late")
            add("brightness", BRIGHTNESS[0] <= q["brightness"] <= BRIGHTNESS[1]
                and q["clipped"] < MAX_CLIPPED,
                f"{q['brightness']:.0f} (60-200), {100 * q['clipped']:.1f} % overexposed")
            add("steady light", q["flicker"] < MAX_FLICKER,
                f"{100 * q['flicker']:.2f} % change (< {100 * MAX_FLICKER:.0f} %)")

        if self.controls:
            wrong = [f"{k}={self.controls.get(k)} (wanted {v})"
                     for k, v in self.cam["controls"].items() if self.controls.get(k) != v]
            add("camera settings locked", not wrong, ", ".join(wrong) or "all as configured")

        base = self.base_ok()
        if base is not None:
            add("base marks usable", base,
                "found again" if base else "not recognised: draw a thicker cross, away from the border")
        elif len(self.base) == 2:
            todo("base marks usable", "press t")

        states = {s for _, s, _ in rows}
        if "FAIL" in states:
            return rows, "FAIL"
        if "TODO" in states:
            return rows, "INCOMPLETE"
        return rows, "PASS" if base else "TRIAL"


def format_report(rows, overall):
    out = [f"  {status:4}  {name}: {text}" for name, status, text in rows]
    out.append(f"RESULT: {overall}")
    if overall == "TRIAL":
        out.append("  View is good, but no base marks: a moved camera could not be noticed later.")
    return "\n".join(out)


def save(session, config_path, write_config, root=None):
    """Report + picture into a run folder; marks into the config if the result is PASS."""
    rows, overall = session.grade()
    cam = session.cam
    run = runlog.new_run("cam-view", {"camera": cam}, {"result": overall},
                         root=root or runlog.LOGS_DIR)
    picture = run / "reference.png"
    cv2.imwrite(str(picture), session.frame)
    report = {
        "result": overall,
        "checks": [dict(zip(("check", "status", "text"), r)) for r in rows],
        "marks_px": session.marks, "marks_mm": cam["marks_mm"],
        "balls": session.balls, "light": session.light, "controls": session.controls,
    }
    (run / "report.json").write_text(json.dumps(report, indent=2))
    print(format_report(rows, overall))
    print(f"Saved report and picture to {run}")
    if overall == "PASS" and write_config:
        update_config_keys({
            **{f"camera.{k}": cam[k] for k in ("width", "height", "controls", "marks_mm", "ball_mm")},
            "camera.view": {
                "rim_px": session.rim, "base_px": session.base, "px_per_mm": session.scale(),
                "reference": str(picture),
            },
            "camera.track": {},  # the ball calibration (bb-track) belonged to the old view
        }, config_path)
    else:
        print("config.json not changed" + ("" if overall == "PASS" else " (result is not PASS)"))
    return run, overall


# --- window ----------------------------------------------------------------------------------


def draw(session):
    img = session.frame.copy()
    for i, (x, y) in enumerate(session.marks):
        colour = (255, 255, 0) if i < 3 else (255, 0, 255)
        cv2.drawMarker(img, (x, y), colour, cv2.MARKER_CROSS, 14, 1)
        cv2.putText(img, MARK_NAMES[i], (x + 8, y - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.4, colour, 1)
    if len(session.rim) == 3:
        cv2.line(img, session.rim[0], session.rim[2], (255, 255, 0), 1)
    for ball in session.balls.values():  # expected size: the user sees how much is hidden
        centre = (int(round(ball["x"])), int(round(ball["y"])))
        cv2.circle(img, centre, int(round(session.expected_px() / 2)), (0, 255, 0), 1)
    h, w = img.shape[:2]
    b = MIN_BORDER_PX
    cv2.rectangle(img, (b, b), (w - 1 - b, h - 1 - b), (120, 120, 120), 1)
    cv2.rectangle(img, (0, 0), (w, 38), (0, 0, 0), -1)
    for text, y in ((session.prompt(), 15), (session.message, 32)):
        cv2.putText(img, text, (8, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
    return img


def run_window(source, session, config_path, write_config):
    session.controls = source.controls
    name = "bb-cam"
    cv2.namedWindow(name, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
    cv2.resizeWindow(name, int(1.5 * session.cam["width"]), int(1.5 * session.cam["height"]))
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
            session.add_frame(t, frame, source.times_since)
            cv2.imshow(name, draw(session))
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                return
            if key == ord("r"):
                session.reset()
            elif key == ord("b"):
                session.start_ball()
            elif key == ord("t"):
                session.start_test(time.perf_counter())
            elif key == ord("e"):
                controls = session.cam["controls"]
                old = controls.get("exposure_time_absolute")
                controls["exposure_time_absolute"] = EXPOSURES[old == EXPOSURES[0]]
                session.controls = source.set_controls(controls)
                session.settings_changed()
                session.message = f"exposure {controls['exposure_time_absolute'] / 10:.0f} ms"
            elif key == ord("s"):
                _, overall = save(session, config_path, write_config)
                session.message = f"result: {overall} (details in the terminal)"
    finally:
        cv2.destroyAllWindows()


def check(source, cam, frames=15):
    """Did the camera or the base move since the view was saved? Prints; returns True if not."""
    view = cam["view"]
    reference = cv2.imread(view["reference"]) if Path(view["reference"]).exists() else None
    if reference is None:
        raise SystemExit(f"Reference picture missing: {view['reference']}. Run bb-cam again.")
    seq, hits = 0, [[], []]
    for i in range(10 + frames):
        got = source.read(seq)
        if got is None:
            raise SystemExit("The webcam stopped sending pictures.")
        seq, _, frame = got
        if frame.shape != reference.shape:
            raise SystemExit("Picture size differs from the saved view. Run bb-cam again.")
        if i >= 10:  # the first frames still have the old exposure
            for k, p in enumerate(view["base_px"]):
                hits[k].append(find_mark(reference, frame, p))
    ok = True
    for name, found in zip(MARK_NAMES[3:], hits):
        dx, dy, score = np.median(np.array(found, float), axis=0)
        shift = float(np.hypot(dx, dy))
        if score < MIN_SCORE:
            good, text = False, "NOT FOUND (covered, other light, or moved far)"
        else:
            good = shift <= MAX_SHIFT_PX
            text = f"moved {shift:.1f} px = {shift / view['px_per_mm']:.1f} mm"
        ok &= good
        print(f"  {'PASS' if good else 'FAIL'}  {name}: {text}")
    print("RESULT: camera and base have not moved" if ok else
          "RESULT: MOVED - put it back until this passes, or run bb-cam again and recalibrate")
    return ok


def main(argv=None):
    ap = argparse.ArgumentParser(description="Place the webcam and check its view of the beam.")
    ap.add_argument("--check", action="store_true", help="compare with the saved view, no window")
    ap.add_argument("--marks", type=float, nargs=3, metavar=("S", "PIVOT", "FAR"),
                    help="positions of the rim marks in mm")
    ap.add_argument("--size", help="picture size, e.g. 640x360")
    ap.add_argument("--image", help="use this picture file instead of the webcam")
    ap.add_argument("--config", default=CONFIG_PATH, help="path to config.json")
    args = ap.parse_args(argv)

    cam = load_config(args.config)["camera"]
    if args.marks:
        if not args.marks[0] < args.marks[1] < args.marks[2]:
            ap.error("--marks must increase: S mark, pivot mark, far mark")
        cam["marks_mm"] = args.marks
    if args.size:
        try:
            cam["width"], cam["height"] = (int(v) for v in args.size.lower().split("x"))
        except ValueError:
            ap.error("--size must look like 640x360")
    if args.check and not cam["view"]:
        raise SystemExit("No saved view yet: run bb-cam first and save a PASS result.")

    source = StillSource(args.image, cam["fps"]) if args.image else CameraSource(cam)
    try:
        if args.check:
            raise SystemExit(0 if check(source, cam) else 1)
        # a picture file must not overwrite the real calibration
        write = not (args.image and Path(args.config).resolve() == CONFIG_PATH)
        run_window(source, Session(cam), args.config, write)
    finally:
        source.stop()


if __name__ == "__main__":
    main()
