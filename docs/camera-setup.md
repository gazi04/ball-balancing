# Camera setup: placing the webcam for the beam

**Goal:** the laptop webcam sees the whole beam and the ball everywhere on it, in steady light, and stays
in that place. Plan Phase 4 step 1b (D8). Everything after this (tracking, calibration, gains) depends on it:
if the camera moves, the measured ball position moves too.

Needs: laptop, beam (channel + ball), pen, tape, ruler, a stable box or books, a lamp. ~20 min.
No Arduino, no servo. If the post is not built yet, do a trial with the channel lying at the right height,
then **repeat on the finished build**. For a trial the two base crosses can be on paper taped to the table: only a
PASS is saved, and `bb-track` needs it.

## Status: NOT DONE (as of 2026-12-23)

The tool is ready; the camera has not been placed yet. Tick these off:

- [ ] Laptop raised ~23 cm, lid ~65° open, front edge ~20 cm from the beam (§1)
- [ ] 5 thick crosses drawn: S end, pivot, far end on the channel rim; 2 on the base (§2)
- [ ] Pivot and far marks measured from the S mark with a ruler (§2)
- [ ] `uv run bb-cam --marks 0 <pivot> <far>` run: marks, `b` ball at 3 places, `t` light test, `s` report (§3)
- [ ] `--size 640x360` tried too, better size kept (§3)
- [ ] Result **PASS on the finished build**, written in §7 (TRIAL without base marks is not enough)

## 1. Place the laptop

```
 side view                                     top view
   lid ~65° open
      \  camera                                S end ======== beam ======== far end
       \   .  40° down                                          ^
  ______\     .   ~45 cm                                        | ~20 cm
 | laptop |      .                                     _________|_________
 |--------|         .                                 |  laptop, centred  |
 | box    |            (o) ball                       |  on the beam      |
 | ~23 cm |          \_/ channel                      |___________________|
 |________|_______ post/base ___ table
```

| Setting | Start value | Why |
| --- | --- | --- |
| Direction | facing the beam's long side, centred on it | same scale at both ends |
| Down angle, camera to beam | 40° (35–45°) | the near wall hides less than 20 % of the ball. Seeing the bottom line of the V means nothing is hidden (from ~45°) |
| Distance camera to beam | ~45 cm (40–50) | 30 cm of beam plus margin, about 1.2–1.5 px per mm |
| Lid | ~65° open | camera points down; the beam sits low in the picture |
| Laptop raised | ~23 cm | gives the 40° |
| Laptop front edge to beam | ~20 cm | same |

These come from a geometry model with an assumed view angle of the webcam. What `bb-cam` shows decides:
if the beam does not fit, move back; if the scale is too low, move closer.

- Laptop and base on the **same table**. Outline both with tape.
- Lamp above or from the side. No window or lamp behind the beam, no direct sun.
- Typing on the laptop shakes the camera: use an external keyboard if you have one.

## 2. Draw the marks

Thick pen crosses, about 15 mm, dark on light tape:

| Mark | Where | Used for |
| --- | --- | --- |
| S end, pivot, far end | on the channel rim that faces the camera; pivot = above the skewer | framing, scale, and the line along which `bb-track` measures |
| base left, base right | on the base plate, visible under the beam, not on moving parts | notice that camera or base moved |

Plain cardboard cannot be recognised again; the crosses are needed. Measure with a ruler: distance from the
S mark to the pivot mark and to the far mark, in mm.

## 3. Run the check

```bash
uv run bb-cam --marks 0 130 300      # your ruler values: S mark = 0, pivot, far
```

1. Keep the beam level. Move the laptop until the beam lies horizontally inside the grey frame.
2. Click the five marks in the order shown at the top.
3. Press `b`. Put the ball at the S end, middle and far end (a small piece of tape stops it rolling) and click its
   centre each time, hand out of the picture. The green circle is the full ball: at least ~80 % of it should be ball.
4. Take the ball and your hands away, press `t`, wait 3 s.
5. Press `s`. The report appears in the terminal.

Other keys: `e` exposure 10 ms / 20 ms, `r` start again, `q` quit. Try `--size 640x360` too and keep the size that
shows more of the beam.

The window shows live video; a picture is stored only when you press `s`, on this computer in
`logs/<timestamp>_cam-view/` (not in git). Look at it before sharing.

## 4. Pass limits

| Check | Limit | If it fails |
| --- | --- | --- |
| whole beam in view | rim marks ≥ 40 px from the border (±8° of tilt moves the end marks ~23 px) | move back or re-centre |
| scale | ≥ 1.0 px/mm | move closer |
| beam level in the picture | ≤ 5° | turn the laptop |
| pivot mark | within 8 % of the span of the ruler value | `--marks` wrong, click order wrong, not centred |
| ball at 3 places | width 80–125 % of expected; other ball-coloured pixels on the channel < 20 % of a ball | higher camera; ball in a brighter colour; cover the channel with plain paper |
| frame rate | ≥ 28 fps, < 5 % late frames | close other programs |
| brightness | 60–200, < 2 % overexposed | more light, or `e`; if too bright, move the lamp |
| steady light | < 1 % change | exposure must be 10 or 20 ms; other lamp; nothing moving |
| camera settings locked | read back as configured | close other camera programs, start again |
| base marks usable | recognised again, unique | thicker cross, further from the border |

**PASS** writes the settings and marks to `config.json` (`camera`). **TRIAL** = view good, but no base marks.
**INCOMPLETE** = a step is missing. **FAIL** = see the table. Only PASS changes `config.json`.

## 5. Before every session

```bash
uv run bb-cam --check
```

Compares the base marks with the stored picture; more than 2 px (about 1.5 mm) = moved. Move the laptop or base
back until it passes, or do section 3 again. A new PASS deletes the ball calibration: run `bb-track` again.

## 6. Why these settings (models, 2026-12-23)

- **Exposure 10 ms:** lamps on 50 Hz mains flicker at 100 Hz. The October value, 15.6 ms, is not a whole number of
  periods: with a strongly flickering lamp the brightness swings by ~20 %. At 10 or 20 ms: 0.2 %.
- **Ball half hidden is still measurable:** on synthetic pictures the centre along the beam stayed within 1 px with
  40 % of the ball hidden. Only the width is graded, because shading makes the height unreliable.
- **Tilt:** the ball rides above the pivot, so a fixed pixel → mm map is off by ≈ 0.6 mm per degree, ≈ 5 mm at 8°.
  It is not corrected: the error disappears when the beam is level (`docs/ball-tracking.md` §5).

## 7. Results

| Date | Build | Size | px/mm | Result | Run folder |
| --- | --- | --- | --- | --- | --- |
| | | | | | |
