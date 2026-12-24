"""Ball tracker on synthetic pictures, drawn through a tilted camera and JPEG-compressed like the
webcam's MJPG. No webcam, no visible window."""

import copy
import functools
import json

import cv2
import numpy as np
import pytest

from ball_balancing import camview, runlog, tracker
from ball_balancing.config import DEFAULT_CONFIG, load_config

PIVOT = 130.0
ORANGE, RED, BLUE, GREEN = (30, 110, 230), (40, 40, 200), (180, 90, 30), (60, 160, 60)
WHITE, BLACK, BROWN = (235, 235, 235), (35, 35, 35), (92, 135, 170)


def project(x, y, z, tilt_deg=0.0, base=False):
    """Beam point (mm from the S mark, across, up) -> pixel. Camera 450 mm away, 40 deg down,
    20 mm off centre. base = a fixed point, does not tilt."""
    t = 0.0 if base else np.radians(tilt_deg)
    x = x - PIVOT
    p = np.array([x * np.cos(t) + z * np.sin(t), y, -x * np.sin(t) + z * np.cos(t)])
    e = np.radians(40)
    c = np.array([40.0, -450 * np.cos(e), 35 + 450 * np.sin(e)])
    f = np.array([40.0, 0, -25.0]) - c
    f /= np.linalg.norm(f)
    r = np.cross(f, [0, 0, 1.0])
    r /= np.linalg.norm(r)
    u = np.cross(r, f)
    q = p - c
    return 320 + 554 * (q @ r) / (q @ f), 240 - 554 * (q @ u) / (q @ f)


RIM = [tuple(int(round(v)) for v in project(m, -25, 24)) for m in (0, 130, 300)]
BASE = [tuple(int(round(v)) for v in project(m, -60, -60, base=True)) for m in (60, 240)]


def scene(mm=None, colour=ORANGE, tilt=0.0, light=1.0, hidden=0.0, seed=0, shift=0, extra=None):
    im = np.full((480, 640, 3), (150, 170, 185), float)
    quad = lambda pts: np.int32([[round(v) for v in project(*p, tilt)] for p in pts])
    cv2.fillPoly(im, [quad([(-5, 25, 24), (305, 25, 24), (305, 0, 0), (-5, 0, 0)])], (100, 145, 180))
    cv2.fillPoly(im, [quad([(-5, -25, 24), (305, -25, 24), (305, 0, 0), (-5, 0, 0)])], (80, 122, 155))
    if mm is not None:
        cx, cy = project(mm, 0, 19.3, tilt)
        edge = project(mm + 14, 0, 19.3, tilt)
        r = np.hypot(edge[0] - cx, edge[1] - cy)
        yy, xx = np.mgrid[:480, :640]
        d = np.hypot(xx - cx, yy - cy)
        shade = np.clip(1.15 - 0.25 * ((yy - cy) / r + 1) - 0.25 * d / r, 0.4, 1.2)
        ball = (d < r) & (yy < cy + r - 2 * r * hidden)
        im[ball] = (np.array(colour) * shade[..., None])[ball]
        im[np.hypot(xx - cx + 5, yy - cy + 7) < 2.5] = 250  # shiny spot
    im = np.ascontiguousarray(im)
    marks = [project(m, -25, 24, tilt) for m in (0, 130, 300)] + list(BASE)
    for x, y in marks:
        x, y = int(round(x)), int(round(y))
        cv2.line(im, (x - 8, y), (x + 8, y), (30, 30, 30), 3)
        cv2.line(im, (x, y - 8), (x, y + 8), (30, 30, 30), 3)
    if extra is not None:
        extra(im)
    if shift:
        im = np.roll(im, shift, axis=1)
    im = cv2.GaussianBlur(im * light, (0, 0), 1)
    im = im + np.random.default_rng(seed).normal(0, 4, im.shape)
    ok, jpg = cv2.imencode(".jpg", np.clip(im, 0, 255).astype(np.uint8), [cv2.IMWRITE_JPEG_QUALITY, 85])
    return cv2.imdecode(jpg, cv2.IMREAD_COLOR)


def cam_cfg():
    cam = copy.deepcopy(DEFAULT_CONFIG["camera"])
    cam["view"] = {"rim_px": [list(p) for p in RIM], "base_px": [list(p) for p in BASE],
                   "px_per_mm": camview.px_per_mm(RIM, cam["marks_mm"]), "reference": "ref.png"}
    return cam


def ball_px(mm):
    return project(mm, 0, 19.3)


def feed(s, seconds, picture):
    for k in range(int(seconds * 30) + 2):
        s.add_frame(k / 30, picture(k))


def calibrated(colour=ORANGE, at=tracker.DEFAULT_AT, true=None, hidden=0.0):
    """A session after click and c at every place; the ball really lies at `true`."""
    s = tracker.Session(cam_cfg(), at)
    s.add_frame(0, scene(at[0], colour, hidden=hidden))
    s.click(*ball_px(at[0]))
    if s.colour is None:
        return s
    for mm in true or at:
        pictures = [scene(mm, colour, hidden=hidden, seed=i) for i in range(4)]
        s.capture()
        feed(s, tracker.CAPTURE_S, lambda k: pictures[k % 4])
    return s


@pytest.fixture(scope="module")
def orange(tmp_path_factory):
    s = calibrated()
    assert s.save(None, False, root=tmp_path_factory.mktemp("logs")), s.message
    return s.tracker


def test_position_over_the_whole_travel(orange):
    for i, mm in enumerate(np.linspace(60, 266, 25)):
        ball = orange.find(scene(mm, seed=i))
        assert ball is not None and ball.pos_mm == pytest.approx(mm, abs=1.0), mm


def test_tilted_beam_stays_in_the_band_and_within_6_mm(orange):
    for tilt in (-8, -4, 4, 8):
        for mm in (62, 130, 200, 264):
            ball = orange.find(scene(mm, tilt=tilt))
            assert ball is not None, (tilt, mm)
            assert abs(ball.pos_mm - mm) < 6.0  # known, not corrected: docs/ball-tracking.md


@pytest.mark.parametrize("light", [0.6, 0.8, 1.25])
def test_light_changes(orange, light):
    for i, mm in enumerate((70, 150, 260)):
        assert orange.find(scene(mm, light=light, seed=i)).pos_mm == pytest.approx(mm, abs=1.5)


@pytest.mark.parametrize("colour", [RED, BLUE, GREEN, WHITE, BLACK])
@pytest.mark.parametrize("hidden", [0.0, 0.25])
def test_other_balls(colour, hidden, tmp_path):
    s = calibrated(colour, hidden=hidden)
    assert s.save(None, False, root=tmp_path), s.message
    for i, mm in enumerate((62, 100, 180, 264)):
        ball = s.tracker.find(scene(mm, colour, hidden=hidden, seed=50 + i))
        assert ball is not None and ball.pos_mm == pytest.approx(mm, abs=2.0)


def test_cardboard_coloured_ball_is_refused():
    s = calibrated(BROWN)
    assert s.colour is None and "alike" in s.message


def test_click_off_centre_or_on_the_shiny_spot():
    x, y = ball_px(130)
    for dx, dy in ((-5, -7), (7, 3), (-6, 5)):
        s = tracker.Session(cam_cfg())
        s.add_frame(0, scene(130))
        s.click(x + dx, y + dy)
        s.add_frame(0, scene(200))
        assert s.ball is not None, (dx, dy, s.message)


def test_click_next_to_the_ball_learns_nothing():
    for pt in (ball_px(220), (320, 20), (639, 479)):
        s = tracker.Session(cam_cfg())
        s.add_frame(0, scene(130))
        s.click(*pt)
        assert s.colour is None and s.message


def test_no_ball_and_hands(orange):
    x, y = (int(v) for v in ball_px(150))
    skin = (120, 150, 205)
    finger = lambda im: cv2.rectangle(im, (x - 11, y - 70), (x + 11, y), skin, -1)
    hand = lambda im: cv2.rectangle(im, (x - 50, y - 90), (x + 50, y + 20), skin, -1)
    big = lambda im: cv2.circle(im, (x, y), 45, ORANGE, -1)
    dot = lambda im: cv2.circle(im, (x, y), 6, ORANGE, -1)
    for i in range(10):
        assert orange.find(scene(seed=i)) is None
    for extra in (finger, hand, big, dot):
        assert orange.find(scene(extra=extra)) is None
    assert orange.find(scene(200, extra=finger)).pos_mm == pytest.approx(200, abs=1.0)
    assert orange.find(scene(200, extra=dot)).pos_mm == pytest.approx(200, abs=1.0)


def test_moving_ball_blur(orange):
    kernel = np.full((1, 9), 1 / 9, np.float32)
    im = cv2.filter2D(scene(170), -1, kernel)
    assert orange.find(im).pos_mm == pytest.approx(170, abs=1.0)


def test_one_wrong_place_is_not_saved(tmp_path):
    s = calibrated(true=(70, 145, 190, 250))
    assert not s.save(tmp_path / "c.json", True, root=tmp_path) and "do not fit" in s.message
    assert not (tmp_path / "c.json").exists() and not s.calibrated


def test_wrong_scale_and_too_few_places(tmp_path):
    s = calibrated(at=(60, 140, 220), true=(100, 160, 220))
    assert not s.save(None, False, root=tmp_path) and "scale" in s.message
    s = calibrated()
    s.undo(), s.undo()
    assert not s.save(None, False, root=tmp_path) and "only 2" in s.message
    s = calibrated(at=(100, 130, 160))
    assert not s.save(None, False, root=tmp_path) and "too close" in s.message


def test_moving_or_missing_ball_is_not_a_place():
    s = calibrated()
    s.undo()
    s.capture()
    feed(s, tracker.CAPTURE_S, lambda k: scene(240 + k / 2))
    assert len(s.points) == 3 and "not usable" in s.message
    s.capture()
    feed(s, tracker.CAPTURE_S, lambda k: scene(250 if k % 5 else None))
    assert len(s.points) == 3 and "not usable" in s.message


def test_tracker_refuses_missing_or_old_calibration(orange):
    cam = cam_cfg()
    with pytest.raises(ValueError, match="not calibrated"):
        tracker.BallTracker(cam)
    s = calibrated()
    cam["track"] = s.track(tracker.fit_line([(p["coarse"], p["at"]) for p in s.points])[0])
    tracker.BallTracker(cam)
    cam["view"]["reference"] = "newer.png"
    with pytest.raises(ValueError, match="newer"):
        tracker.BallTracker(cam)
    old = tracker.Session(cam)
    assert not old.calibrated and "newer" in old.message
    cam["view"] = {}
    with pytest.raises(ValueError, match="bb-cam"):
        tracker.BallTracker(cam)


def test_fit_line():
    (slope, offset), err = tracker.fit_line([(0, 5), (100, 105), (200, 205)])
    assert (slope, offset) == pytest.approx((1, 5)) and err < 1e-9


def test_whole_tool(tmp_path, monkeypatch, capsys):
    """Clicks and keys through main(): camera check, calibrate, save, 5 s test; then start again
    with the saved calibration, and refuse when the camera moved."""
    monkeypatch.setattr(runlog, "LOGS_DIR", tmp_path / "logs")
    ref = tmp_path / "ref.png"
    cv2.imwrite(str(ref), scene(seed=9))
    cam = cam_cfg()
    cam["view"]["reference"] = str(ref)
    cfg = tmp_path / "config.json"
    cfg.write_text(json.dumps({"camera": cam, "beam": {"d_center_mm": 111.0}}))
    now = {"mm": 70.0, "shift": 0, "k": 0}

    picture = functools.lru_cache(None)(lambda mm, seed, shift: scene(mm, seed=seed, shift=shift))

    class Source:
        def __init__(self, *_):
            pass

        def read(self, after_seq=0, timeout=1.0):
            now["k"] += 1
            return after_seq + 1, now["k"] / 30, picture(now["mm"], now["k"] % 4, now["shift"])

        def stop(self):
            pass

    monkeypatch.setattr(tracker, "CameraSource", Source)
    mouse, wait = {}, [("wait", None)]
    steps = wait + [("click", ball_px(70))]
    for mm in tracker.DEFAULT_AT:
        steps += [("move", mm), ("key", "c")] + wait * 32
    steps += [("key", "s"), ("move", 160.0), ("key", "m")] + wait * 153 + [("key", "q")]

    def script(todo):
        todo = iter(todo)

        def wait_key(_):
            kind, v = next(todo)
            if kind == "click":
                mouse["cb"](cv2.EVENT_LBUTTONDOWN, *v, 0, None)
            if kind == "move":
                now["mm"] = v
            return ord(v) if kind == "key" else -1

        return wait_key

    for name in ("namedWindow", "resizeWindow", "imshow"):
        monkeypatch.setattr(cv2, name, lambda *a: None)
    monkeypatch.setattr(cv2, "destroyAllWindows", lambda: None)
    monkeypatch.setattr(cv2, "setMouseCallback", lambda _, cb: mouse.update(cb=cb))
    monkeypatch.setattr(cv2, "waitKey", script(steps))
    tracker.main(["--config", str(cfg)])
    out = capsys.readouterr().out
    assert "still ball: 160." in out or "still ball: 159." in out, out
    saved = load_config(cfg)
    assert saved["beam"]["d_center_mm"] == 111.0
    assert len(saved["camera"]["track"]["points"]) == 4
    ball = tracker.BallTracker(saved["camera"]).find(scene(222))
    assert ball.pos_mm == pytest.approx(222, abs=1.0)

    monkeypatch.setattr(cv2, "waitKey", script([("key", "m")] + wait * 153 + [("key", "q")]))
    tracker.main(["--config", str(cfg)])
    assert "still ball" in capsys.readouterr().out

    now["shift"] = 5
    with pytest.raises(SystemExit) as e:
        tracker.main(["--config", str(cfg)])
    assert e.value.code == 1 and "MOVED" in capsys.readouterr().out


def test_main_needs_a_view(tmp_path):
    with pytest.raises(SystemExit, match="bb-cam"):
        tracker.main(["--config", str(tmp_path / "none.json")])
