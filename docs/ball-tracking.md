# Ball tracking: from picture to mm

**Goal:** the laptop knows where the ball is on the beam, in mm from the S mark, 30 times a second, and says
"no ball" when it is not sure. Plan Phase 4 step 1b (D8). Tool: `bb-track`.

## Status: NOT DONE on the real camera (as of 2026-12-23)

The program is written and tested on synthetic pictures only. Tick these off:

- [ ] `bb-cam` PASS (`docs/camera-setup.md`), needed first
- [ ] Ball colour learned with separation ≥ 1.5 (§2)
- [ ] Calibration saved, largest error ≤ 3 mm (§2)
- [ ] `m` test at three places, results in §6

## 1. How it works

```
picture -> channel band -> colour compared with the ball -> biggest ball-sized spot -> centre
        -> place along the line S mark - far mark -> straight line -> mm
```

1. **Band:** only the strip where the ball can be is searched, high enough for the beam tilted by 8 deg.
2. **Colour:** learned from one click. The program takes the ball's colour and the background's, and puts the limit between
   them. Brightness is ignored, so shadows matter little; for white, grey or black balls it counts a little if that is better.
3. **Ball-sized spot:** 70-135 % of the expected width, 35-135 % of the height, at least half filled. Anything else is "no ball".
4. **mm:** the ball lies behind the rim marks as the camera sees it, so the marks alone are a few mm off. The ball itself
   is placed at 4 measured places, and a straight line turns the marks' scale into true mm.

## 2. Calibrate

Before: a ball in a strong colour that the channel does not have. Blue, green and red are best, orange works,
**brown does not work**, white and black are weaker in changing light.

```bash
uv run bb-track                       # other places: --at 60 140 220
```

It first checks that camera and base have not moved.

1. Hold the beam level and click the middle of the ball.
2. Put the ball's **centre** at 70 mm from the S mark (ruler), still, hand away. Press `c`, wait 1 s.
3. Same at 130, 190 and 250 mm. `u` takes back the last place.
4. Press `s`. It is saved only if the checks in §3 pass.
5. Press `m` with the ball lying still: 5 s test of noise, lost pictures and computing time. Repeat at three places.

`r` starts again, `q` quits. No pictures are stored, only numbers (`logs/<timestamp>_track/report.json`, `config.json`).

## 3. Limits

| Check | Limit | If it fails |
| --- | --- | --- |
| colour separation | >= 1.5 | other ball, or plain paper in the channel |
| each place | <= 5 % lost, noise <= 1 mm | ball moved, or hand in the picture |
| places | >= 3, covering at least half the distance between S and far mark | add places nearer the ends |
| largest error | <= 3 mm | one place was measured wrong: `u`, repeat |
| scale | within 10 % of the rim marks | wrong `--at` or `--marks` values |

A new `bb-cam` PASS deletes the calibration, because the old mm values no longer hold.

## 4. For other programs

`BallTracker(cam).find(frame)` returns `Ball(pos_mm, x_px, y_px, width_px)` or `None`. The position is the ball's **centre**
from the S mark, so `beam.d_center_mm` becomes the pivot mark (~130 mm).

## 5. What to expect (synthetic pictures and simulation, 2026-12-23)

- Error over the whole travel <= 1 mm with exact places; about 1 mm more from a ruler error of 1 mm.
- Noise of a still ball about 0.05 mm. The real camera will be worse.
- Coloured balls are still found at 60 % light; a white ball is not.
- 25 % of the ball hidden, a finger next to it, or 9 px of motion blur: still found within 1-2 mm.
- 1 ms per picture in a speed test, about 4 ms with the window open.
- **Tilt is not corrected:** up to 5 mm off at 8 deg, 0 when the beam is level. In simulation, settling at 120 ms delay did not
  change (1.16 s). At 150 ms the overshoot grew from 2.2 to 4.7 mm (start +110 mm). If the measured delay is above 150 ms, correct it
  with the three rim marks (below 2 mm in the geometry model).

## 6. Results

| Date | Ball | Separation | Largest error | Noise / lost at S, middle, far | Computing time |
| --- | --- | --- | --- | --- | --- |
| | | | | | |
