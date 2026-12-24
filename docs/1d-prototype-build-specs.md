# 1D Ball-on-Beam Prototype — Final Build Spec (cardboard, 1 cm thick)

> **Purpose:** tell the Claude Code session how the physical 1D prototype looks and how it is built.
> **Supersedes** the mechanical parts of `docs/1d-prototype-update.md` (the folded V-channel, cardboard
> tubes, nested V layers and V-notched saddles were all designed for thin 3–5 mm cardboard and are
> **no longer used**). Electronics, sensor choice and software notes in `docs/1d-prototype-update.md`
> remain valid. Values marked **TBD** must be measured on the real build and kept in config.
>
> **Build status (2026-12-24):** put together, with the servo linkage of §6. In a first test without a ball
> the servo moved the beam; small adjustments are left, and no beam angles are measured yet.

> **Update 2026-12-22 — the beam as built is a V-channel**, not the flat strip with rails. The sensor
> sits inside the V at one end; **28 cm clear length** from the sensor front to the far barrier.
> This replaces pieces A, B and E of §2 and steps 1–6 of §5 (kept as history); §5 "V-channel as
> built" and the geometry table are current.

> **Update 2026-12-23 — no sensor on the beam:** the ball is measured by the laptop webcam (plan D8).
> - Take the HC-SR04 off; keep a stopper at that end (still called the **S end**; +x still points away
>   from it). This frees ~2 cm, so clear length, travel and balance point must be **measured again**.
> - Both stops must hold the ball, but no longer need to suit a sound echo.
> - The camera must see the ball along the whole channel: look down into the V, and keep the area above
>   the channel free. Two marks on the channel at a known distance are needed for calibration.
> - The rails tried on 2026-12-23 only served the ultrasonic sensor; the ball can run in the bare V.
> - Sensor details in §1, §5, §7 and the sensor rows of the geometry table are history.

> **Update 2026-12-24 — leg + slot + pin linkage** instead of the paperclip push rod and plastic tab, and the
> servo now acts **~13 cm** from the pivot (was 8 cm). §6 is current; the rod and tab in §1, §2 and §5 step 10
> are history. Expected linkage ratio ≈ 0.115 (was 0.13–0.19).

---

## 1. Material and key design choices

- **Material:** corrugated cardboard **1 cm thick**, user has 4 sheets, each > 30 × 30 cm.
  Cut with a sharp box cutter + metal ruler in several light passes. Glue: PVA/wood glue for flat
  joints, hot glue for the sensor/servo.
- Because the board is thick: **no folding**. All parts are flat pieces or solid glued stacks.
- **Beam:** flat bottom strip + two 1 × 1 cm rails; the ball rolls on the rail edges.
- **Post:** solid block of 4 glued layers; the 2 outer layers are taller and form the **ears**.
- **Pivot:** bamboo skewer resting in notches in the ears (fixed) + drinking straw glued under the
  beam (turns on the skewer). The servo only **moves** the beam via a pin in a slot (§6); it never
  carries the beam.
- **Sensor (1D):** ultrasonic distance sensor at one end of the beam, read by the Arduino Uno (ESP8266 as fallback, 2026-12-20).

## 2. Cutting list (all 1 cm thick)

| ID     | Piece             | Qty | Size (cm)                  | Notes                                                                    |
| ------ | ----------------- | --- | -------------------------- | ------------------------------------------------------------------------ |
| 1      | Base              | 1   | 30 × 15                    | Single layer is stiff enough                                             |
| 2a     | Post ear layer    | 2   | 4 × 14                     | V-notch at top center: 6 mm wide, 5 mm deep                              |
| 2b     | Post inner layer  | 2   | 4 × 12                     |                                                                          |
| 3      | Tower layer       | 3   | 4 × 10                     | Glued into a 3 × 4 × 10 cm block (servo holder)                          |
| A (4)  | Beam bottom strip | 1   | 30 × 4.5                   |                                                                          |
| B (5)  | Rails             | 2   | 30 × 1                     | 1 × 1 cm cross-section                                                   |
| F (6)  | Saddle            | 2   | 3 × 1.8                    | One for the pivot straw; rod tab replaced by §6                           |
| C (7)  | Sensor plate      | 1   | 6 × 5                      |                                                                          |
| D (8)  | Far end cap       | 1   | 4.5 × 3                    |                                                                          |
| E (9)  | Ball stopper      | 1   | 2.5 × 1.8                  |                                                                          |
| G (10) | Gussets           | 8   | right triangles, 3 cm legs | Cut from 4 squares 3 × 3 cm; 4 for post, 2 for tower, 2 for sensor plate |

Layout: sheet 1 = base + beam bottom + rails; sheet 2 = post, tower and small parts; sheets 3–4 spare.

**Non-cardboard parts:** bamboo skewer (~7 cm), drinking straw (1.8 cm piece), small rigid plastic
tab ~1.5 × 1.5 cm with a 2 mm hole, paperclip (linkage pin; the plastic
tab is no longer used), flat top of a bottle cap Ø 2.8–2.9 cm (slot plate), zip tie, tape, 200–300 g weight (coins).

## 3. Base

1. One piece 30 × 15 cm, must lie flat.
2. Marks on top: a **center line** along the length (7.5 cm from the long edge) = beam line;
   a **4 × 4 cm square** centered on the line, its center **13 cm from the sensor-end edge** = post.
   Tower area: on the line, **~11–12 cm from the post** (§6; 8 cm in the push-rod design).
3. **Weight:** 200–300 g of coins taped in a corner, away from the beam, so the light cardboard
   model doesn't slide or shake when the servo moves. Optional felt pads under the corners.

## 4. Pivot post

1. Glue the 4 layers face to face in order **ear – inner – inner – ear**, bottoms flush.
   Result: a 4 × 4 × 12 cm block with two ears sticking up 2 cm, **2 cm gap between the ears**.
2. Check: a skewer laid across the two ear notches lies level (notches aligned). **Do not glue the
   skewer yet** — it goes in when the beam is fitted.
3. Glue the block onto the base square with the **layers parallel to the beam line**, so the skewer
   (across both ears) runs **perpendicular** to the beam. Stand it vertical; optional 4 gussets.
4. Skewer axis height ≈ **13.5–13.7 cm** above the base top (notch bottom + skewer radius).

## 5. Beam

Coordinate words: the **sensor end** ("S") and the **far end**.

### V-channel as built (2026-12-22, current)

- **Channel:** V-shaped; the ball touches both walls. Opening angle **≈ 93°**. Total length ~30 cm, the sensor takes
  ~2 cm. Ball: **solid rubber, 27–28 mm**: its centre rides ≈ 19 mm above the bottom of the V. Rolling on two
  walls lowers its acceleration factor k_b: ≈ 0.44 hollow / 0.57 solid (flat surface: 0.60 / 0.71).
  The beam sim, twin and calibration use
  0.57 (`beam.sim.ball` = `solid_v93`).
- **Sensor:** inside the V at the S end, both cans pointing along the channel, centred, as close as
  possible to the height of the ball's centre, not touching the ball's path.
- **Far barrier:** flat piece glued square across the far end, at least as high as the ball's centre
  (≈ the full ball height is safer). Its inner face is 28 cm from the sensor front. It reads ~280 mm
  with no ball, so the range gate must stay below that (`max_mm` 265).
- **Near stopper:** small and **low** piece in the bottom of the V that stops the ball surface ≥ 3–4 cm
  from the sensor (HC-SR04 minimum ~2 cm) without blocking the sound path.
- Both stops are fitted **before** finding the balance point (step 7): their weight moves it.
- **Pivot saddle:** block with a V-notch traced from the real V end, glued under the balance point; the straw is
  glued across its flat bottom (steps 8–9). The inside of the V is covered with smooth packing tape.

### Original flat beam (steps 1–6 superseded)

1. **Bottom strip A:** mark lines 1 cm from each long edge.
2. **Rails B:** glue one along each long edge, flush with the outer edges and ends; press ~1 h.
   Inner gap **2.5 cm** along the whole length. Channel: 4.5 cm wide, 2 cm tall overall.
3. **End cap D:** glued with its big face against the far end face, bottom flush; sticks up 1 cm
   above the rails (ball stop).
4. **Sensor plate C:** glued with its big face against the S end face, bottom flush, centered
   left–right; one gusset G on each outer corner.
5. **Stopper E:** stood upright between the rails on A, **3 cm from the sensor plate**; top is
   ~0.8 cm above the rails. Stops the ball before it gets closer than the sensor's minimum range
   (~2 cm), while the sensor still sees the upper part of the ball over it.
6. **Sensor:** hot-glued on the **inner face of C**, centered left–right, transducers pointing
   along the beam, center ≈ **1.6 cm above the rail tops** (≈ 3.6 cm above the beam bottom) =
   height of the ball's center. (Ball rides on the rail edges; for a 40 mm ball the center is
   ~1.56 cm above the rail tops and the ball dips ~4.4 mm into the gap.)
   If the sensor isn't available yet: tape a coin of similar weight (8–10 g) there.
7. **Balance point:** balance the finished beam (with sensor/coin) on a round pencil; mark a line
   across the underside. Expected somewhat **closer to the sensor end** than the middle (TBD).
8. **Pivot saddle F:** glued flat under the beam, centered on the mark and on the width
   (3 cm along the beam × 1.8 cm across × 1 cm tall).
9. **Straw:** 1.8 cm piece glued along the saddle bottom, **across the beam**, then taped;
   both ends open. A skewer must slide through freely. The 1.8 cm width fits the 2 cm ear gap.
10. **Rod tab (superseded by §6, 2026-12-24):** second saddle F glued flat under the beam **8 cm from the straw on the side away
    from the sensor**; the plastic tab is glued to the side face of this saddle so it **hangs down**
    with its 2 mm hole below the beam. (Hole sits ~0.9 cm off the centerline because it is on the
    saddle's side face — the servo horn must line up with it.)

### Beam geometry summary (approximate, TBD on the build)

| Quantity                                           | Value                                                 |
| -------------------------------------------------- | ----------------------------------------------------- |
| Clear length, sensor front to far barrier          | **28 cm** (V-channel)                                 |
| V opening angle / channel width                    | ≈ 93° / TBD                                                   |
| Beam bottom above skewer axis                      | TBD (V-notched saddle)                                |
| Beam bottom above base top                         | TBD                                                   |
| Allowed tilt before beam hits ear tops             | ~±10° (ears). The servo linkage limits earlier: ≈ ±4° at ±35° of servo (§6) → controller `tilt_max` **≤ 4°** |
| Ball travel (center), from sensor front            | ~6 cm (at stopper) to ~26.6 cm (28 mm ball at barrier) |
| Ball travel around the pivot (pivot ≈ 13 cm, TBD)  | **≈ −70 … +136 mm — asymmetric**; setpoints stay ≥ 20 mm inside |
| Sensor reading range expected                      | ~4.6–25 cm (distance to ball surface = center − radius) → range gate **30–265 mm** |
| `d_center` (reading with the ball at the pivot)    | ≈ 116 mm (pivot − ball radius; calibrate) |
| Linkage (leg) distance from pivot                  | ~13 cm (far side), arm radius 1.5 cm                  |

## 6. Servo linkage: leg + slot + pin (as built, 2026-12-24)

All on the far side, away from the S end:

- **Mounting block:** 3 glued 1 cm slices, traced V-notch on top, flat bottom; glued under the beam **~13 cm from
  the pivot**.
- **Leg:** 2 glued cardboard layers, 3 cm wide, straight down from the block. Ends ~0.5 cm above the servo shaft
  height with the beam level (length TBD).
- **Slot plate:** flat top of a bottle cap, Ø 2.8–2.9 cm, with a **1.5 cm horizontal slot** through its centre. Its
  top part is glued to the servo-facing side of the leg; the slot sits just below the leg's end, open at the back.
- **Tower + servo:** 3 layers 4 × 10 cm, ~11–12 cm from the post. SG90/MG90 hot-glued and zip-tied to it, **shaft
  horizontal and parallel to the skewer**.
- **Arm:** hole **1.5 cm** from the shaft. At servo 90° (`C`) the arm is level and points away from the pivot.
- **Pin:** ~3 cm of straightened paperclip with an L-bent head, through arm hole and slot, tape stopper on the tip.
  Not glued.

**How it works:** the arm hole moves on a circle around the servo shaft, the slot on a circle around the pivot. The pin
turns in the arm hole and slides in the slot, so the two circles do not lock. With the straw on the skewer, these are
the only moving contacts.

| Servo arm from level | Beam tilt (model) | Pin slide in the slot (model) |
| --- | --- | --- |
| 0° (servo 90°) | 0° | 0 mm (slot centre) |
| ±35° | ≈ ±4° | up to ≈ 5 mm |

- **Linkage ratio** ≈ 1.5 / 13 ≈ **0.115** (0.11–0.12) near neutral, slightly less at larger angles. **TBD: measure.**
- **Servo range:** stay within **±35°** (servo 55–125°). At ±50° the arm alone shifts the pin 5.4 mm, and the swing of
  the leg can add several mm on one side; the slot has only ~7 mm each way. Go further only after a check by hand.
- **`tilt_max`:** ±35° of servo gives ≈ 4° of beam, about 0.4 m/s² of ball acceleration. 8° would need ±70° of servo.
- **Config not changed yet:** `beam.linkage_ratio` is still 0.15 and `beam.pid.tilt_max_deg` 8, which commands
  ±53° of servo. Correct both, and re-check the gains with the smaller tilt, **before the first `E`**.
- **More tilt if needed:** longer arm, or the leg closer to the pivot.

**Fitting the beam:** straw between the ears, skewer through ear notch → straw → other ear notch, skewer glued into the
notches only, tape-ring stoppers beside the straw with a tiny gap.

**Mechanical checks (before any closed loop, no ball):** first `C` and small `A` steps with the pin out, then with the
pin in, out to `A 125` and `A 55`, noting the beam angle at each step; `SWEEP` (±30°) last. Pass: no binding or
buzzing, pin never at a slot end, same level after returning to `C`, no sideways wobble, glued joints do not move,
beam clears the ear tops.

*History:* the plan until 2026-12-24 was a paperclip push rod from the horn to a plastic tab 8 cm from the pivot, with
the tower 8 cm from the post (ratio 0.13–0.19).

## 7. Notes for software / simulation

- **x = ball position from the pivot along the beam, +x toward the far end** (away from the sensor;
  fixed convention, implementation plan §2). Geometrically `x = d + r_ball + x_plate_offset − x_pivot`,
  where `x_pivot` (pivot distance from the plate inner face) is **TBD** after step 7; the firmware uses
  `x = d − d_center`, and `d_center` is calibrated with the ball at the pivot (absorbs all offsets).
- Update the beam simulation (`src/ball_balancing/sim/model.py`, plan Phase 3) parameters: beam travel ≈ −7 … +13.6 cm around the pivot (asymmetric, TBD), linkage ≈ 0.115,
  tilt limit ±10° (ears) with `tilt_max` ≤ 4° (servo range, §6), ultrasonic rate 30–40 Hz, low delay, higher noise with outliers.
- Calibrate the servo **sign** on the build: pushing the leg up raises the far end, so the ball
  rolls toward the sensor (−x). In the plan's frame (+x away from the sensor, +tilt = far end down)
  that is **negative tilt**, so `sign` must make +tilt pull the leg **down**; confirm with the
  open-loop sign check (implementation plan Phase 4 step 2.3).
- **Rail echoes:** the sensor is only ~1.6 cm above the rail tops; the HC-SR04 cone (≈ ±15°) reaches
  the rails at long range and may return short false readings. Check with no ball and with the ball
  at the far end before closing the loop; fixes: tilt the sensor up slightly, raise it, tighter range
  gate, or VL53L0X.
- Possible unmodeled effects: cardboard flex, slight play in the straw/skewer and pin/slot joints, a constant
  imbalance (handled by the PID integral term). A changing imbalance must not happen — the saddle
  joint must be rigid.

## 8. Open questions / TBD

- Measured pivot position (balance point) and resulting x_pivot.
- Measured linkage ratio (beam angle per servo angle), leg length, exact leg distance from the pivot.
- Real ear gap (should be 2 cm) vs saddle width 1.8 cm.
- Clear length, travel and balance point **without the HC-SR04** (2026-12-23).
- ~~Sensor model actually bought~~ HC-SR04 in hand; on the Uno (first choice) it is wired direct, the 1 kΩ/2 kΩ ECHO divider is only for the ESP fallback.
- Ball: 27–28 mm solid rubber in use (2026-12-22). A 36 mm ball was also tried on 2026-12-23. Choice for the camera: open (bright colour matters most).
