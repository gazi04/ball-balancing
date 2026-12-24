"""bb-cam on synthetic pictures: no webcam, no visible window."""

import copy
import json

import cv2
import numpy as np
import pytest

from ball_balancing import camview, runlog
from ball_balancing.config import DEFAULT_CONFIG

RIM = [(100, 300), (291, 300), (540, 300)]  # 440 px = 300 mm: 1.467 px/mm, ball 41 px
BASE = [(180, 410), (470, 410)]
BALL_AT = {"S end": 190, "middle": 300, "far end": 485}
ORANGE, BROWN = (30, 110, 230), (92, 135, 170)


def scene(ball_x=None, colour=ORANGE, hidden=0.0, shift=(0, 0), light=1.0, seed=0, crosses=True,
          r=20.5):
    im = np.full((480, 640, 3), (150, 170, 185), float)
    im[240:320, 80:560] = (95, 140, 175)  # cardboard channel
    im[380:440, 140:510] = (110, 155, 190)  # base
    if ball_x is not None:
        yy, xx = np.mgrid[:480, :640]
        cy = 276
        d = np.hypot(xx - ball_x, yy - cy)
        shade = np.clip(1.15 - 0.25 * ((yy - cy) / r + 1) - 0.25 * d / r, 0.4, 1.2)
        ball = (d < r) & (yy < cy + r - 2 * r * hidden)
        im[ball] = (np.array(colour) * shade[..., None])[ball]
    im = np.ascontiguousarray(im)
    if crosses:
        for x, y in RIM + BASE:
            cv2.line(im, (x - 9, y), (x + 9, y), (30, 30, 30), 3)
            cv2.line(im, (x, y - 9), (x, y + 9), (30, 30, 30), 3)
    im = cv2.warpAffine(im, np.float32([[1, 0, shift[0]], [0, 1, shift[1]]]), (640, 480),
                        borderMode=cv2.BORDER_REPLICATE)
    im = cv2.GaussianBlur(im * light, (0, 0), 1)
    return np.clip(im + np.random.default_rng(seed).normal(0, 4, im.shape), 0, 255).astype(np.uint8)


def cam_cfg(**over):
    return {**copy.deepcopy(DEFAULT_CONFIG["camera"]), **over}


def run_light_test(s, frame=None, flicker=0.0, fps=30.0):
    times = [k / fps for k in range(int(camview.TEST_S * fps) + 2)]
    s.start_test(0.0)
    base = scene() if frame is None else frame
    for k, t in enumerate(times):
        f = base if not flicker else np.clip(base * (1 + flicker * (-1) ** k), 0, 255).astype(np.uint8)
        s.add_frame(t, f, lambda t0: [u for u in times if u <= t])


def session(marks=RIM + BASE, colour=ORANGE, hidden=0.0, places=BALL_AT, light=True, **kw):
    s = camview.Session(cam_cfg())
    s.controls = dict(s.cam["controls"])
    s.add_frame(-1, scene(**kw), None)
    for m in marks:
        s.click(*m)
    s.start_ball()
    for x in places.values():
        s.add_frame(-1, scene(x, colour, hidden, **kw), None)
        s.click(x, 270)
    if light:
        run_light_test(s, scene(**kw))
    s.add_frame(99, scene(**{**kw, "seed": 7}), None)
    return s


def status(s):
    rows, overall = s.grade()
    return {name: st for name, st, _ in rows}, overall


def test_good_view_passes():
    checks, overall = status(session())
    assert overall == "PASS", checks
    assert set(checks.values()) == {"PASS"}


@pytest.mark.parametrize("colour", [ORANGE, (40, 40, 200), (180, 90, 30), (60, 160, 60), (235, 235, 235)])
@pytest.mark.parametrize("hidden", [0.0, 0.2, 0.4])
def test_ball_centre_and_width(colour, hidden):
    ball = camview.measure_ball(scene(300, colour, hidden), (300, 266))
    assert ball["x"] == pytest.approx(300, abs=1.0)
    assert ball["width_px"] == pytest.approx(41, abs=5)


def test_cardboard_coloured_ball_fails():
    checks, overall = status(session(colour=BROWN))
    assert overall == "FAIL" and checks["ball at middle"] == "FAIL"


def test_second_ball_coloured_thing_on_channel_fails():
    s = session()
    s.frame = scene(300)
    cv2.circle(s.frame, (480, 276), 15, ORANGE, -1)
    s.click(300, 270)
    assert status(s)[0]["ball at middle"] == "FAIL"


def test_missing_steps_are_not_a_pass():
    assert status(session(light=False))[1] == "INCOMPLETE"
    assert status(session(places={"middle": 300}))[1] == "INCOMPLETE"
    assert status(session(marks=RIM))[1] == "TRIAL"
    empty = camview.Session(cam_cfg())
    empty.add_frame(0, scene(), None)
    assert empty.grade()[1] == "INCOMPLETE"


def test_marks_without_a_cross_fail():
    checks, overall = status(session(crosses=False))
    assert overall == "FAIL" and checks["base marks usable"] == "FAIL"


def test_plain_edge_is_not_a_mark():
    a, b = scene(crosses=False, seed=1), scene(crosses=False, seed=2)
    assert not camview.mark_usable(a, b, (300, 380))  # long horizontal edge of the base


@pytest.mark.parametrize("marks, check", [
    ([(20, 300), (240, 300), (540, 300)], "whole beam in view"),
    ([(200, 300), (282, 300), (390, 300)], "scale"),
    ([(100, 250), (291, 275), (540, 310)], "beam level in the picture"),
    ([(100, 300), (400, 300), (540, 300)], "pivot mark"),
])
def test_bad_framing_fails(marks, check):
    checks, overall = status(session(marks=marks + BASE))
    assert overall == "FAIL" and checks[check] == "FAIL"


def test_bad_light_fails():
    s = session()
    run_light_test(s, flicker=0.05)
    assert status(s)[0]["steady light"] == "FAIL"
    run_light_test(s, fps=15.0)
    assert status(s)[0]["frame rate"] == "FAIL"
    run_light_test(s, scene(light=0.25))
    assert status(s)[0]["brightness"] == "FAIL"
    run_light_test(s, scene(light=1.8))
    assert status(s)[0]["brightness"] == "FAIL"


def test_unlocked_camera_fails():
    s = session()
    s.controls["auto_exposure"] = 3
    assert status(s)[0]["camera settings locked"] == "FAIL"


def test_exposure_change_drops_old_results():
    s = session()
    s.settings_changed()
    assert s.light is None and not s.balls and len(s.marks) == 5


@pytest.mark.parametrize("light", [1.0, 0.8])
@pytest.mark.parametrize("shift", [(0, 0), (1.5, -0.5), (12, -9)])
def test_find_mark(shift, light):
    ref, im = scene(seed=1), scene(shift=shift, light=light, seed=2)
    for p in BASE:
        dx, dy, score = camview.find_mark(ref, im, p)
        assert score > 0.85 and (dx, dy) == pytest.approx(shift, abs=0.2)


def test_find_mark_far_away_or_at_border():
    assert camview.find_mark(scene(seed=1), scene(shift=(60, 0), seed=2), BASE[0])[2] < camview.MIN_SCORE
    assert camview.find_mark(scene(), scene(), (5, 5)) is None


def test_window_save_and_check(tmp_path, monkeypatch, capsys):
    """The whole tool: clicks and keys through the real loop, then --check on moved pictures."""
    monkeypatch.setattr(runlog, "LOGS_DIR", tmp_path / "logs")
    monkeypatch.setattr(camview, "TEST_S", 0.3)
    monkeypatch.setattr(camview, "MIN_FPS", 5.0)  # timing of a busy test machine is not the subject
    monkeypatch.setattr(camview, "MAX_LATE", 2.0)
    pictures = {n: str(tmp_path / f"{n}.png") for n in ("view", "same", "moved", "far")}
    # three balls in one picture: more than one ball-coloured thing, so allow it here only
    monkeypatch.setattr(camview, "MAX_OTHER", 99)
    view = scene()
    for x in BALL_AT.values():
        one = scene(x)
        view[:, x - 25 : x + 26] = one[:, x - 25 : x + 26]
    for n, im in dict(view=view, same=scene(seed=3), moved=scene(shift=(4, 0), seed=4),
                      far=scene(shift=(70, 0), seed=5)).items():
        cv2.imwrite(pictures[n], im)

    mouse = {}
    steps = [("click", m) for m in RIM + BASE] + [("key", "b")]
    steps += [("click", (x, 270)) for x in BALL_AT.values()]
    steps += [("key", "t")] + [("wait", 0)] * 25 + [("key", "s"), ("key", "q")]
    steps = iter(steps)

    def wait_key(_):
        kind, v = next(steps)
        if kind == "click":
            mouse["cb"](cv2.EVENT_LBUTTONDOWN, *v, 0, None)
        return ord(v) if kind == "key" else -1

    monkeypatch.setattr(cv2, "namedWindow", lambda *a: None)
    monkeypatch.setattr(cv2, "setMouseCallback", lambda _, cb: mouse.update(cb=cb))
    monkeypatch.setattr(cv2, "resizeWindow", lambda *a: None)
    monkeypatch.setattr(cv2, "imshow", lambda *a: None)
    monkeypatch.setattr(cv2, "destroyAllWindows", lambda: None)
    monkeypatch.setattr(cv2, "waitKey", wait_key)
    cfg = tmp_path / "config.json"
    cfg.write_text(json.dumps({"camera_index": 3, "beam": {"d_center_mm": 111.0}}))
    camview.main(["--image", pictures["view"], "--config", str(cfg)])
    out = capsys.readouterr().out
    assert "RESULT: PASS" in out, out

    saved = json.loads(cfg.read_text())
    assert saved["beam"] == {"d_center_mm": 111.0} and saved["camera_index"] == 3
    assert saved["camera"]["view"]["base_px"] == [list(p) for p in BASE]

    def check(name):
        with pytest.raises(SystemExit) as e:
            camview.main(["--check", "--image", pictures[name], "--config", str(cfg)])
        return e.value.code, capsys.readouterr().out

    assert check("same")[0] == 0
    code, out = check("moved")
    assert code == 1 and "moved 4.0 px" in out
    code, out = check("far")
    assert code == 1 and "NOT FOUND" in out


def test_failed_view_is_not_written(tmp_path):
    cfg = tmp_path / "config.json"
    s = session(marks=RIM)
    camview.save(s, cfg, True, root=tmp_path)
    assert not cfg.exists()
