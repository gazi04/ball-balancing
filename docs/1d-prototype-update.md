# Ball-on-Plate Project — 1D Prototype Update (design changes & decisions)

> **Purpose:** records the decisions made after `docs/ball-balancing-project.md` (the "spec") was
> written. This file **overrides** the spec wherever they conflict.
> **Scope (2026-12-11): the project is 1D only** — this ball-on-beam is the submitted system; no 2D
> plate will be built (see §8).
> Values marked **TBD** must be measured on the real build — keep them in config, never hard-code.
> **Mechanics:** the folded V-channel / tube design in §1 and §3 is **superseded** by
> `docs/1d-prototype-build-specs.md` (1 cm cardboard, flat parts). Electronics (§4), software (§5)
> and the model (§6) here remain valid.
> How this changes the roadmap is in `docs/implementation-plan.md`.
>
> **Update 2026-12-23 — sensing changed again:** the HC-SR04 failed on the round ball
> (`docs/sensor-test.md` §8). The **laptop webcam** now measures the ball and sends the position to the
> **Uno**, which keeps filter, PID, servo and watchdog (implementation plan **D8**). Everything below
> about the ultrasonic sensor (§1, §2, §4.1, §5, §6 delay note) is history; the servo wiring and power
> rules (§4.3) and the firmware safety rules still apply.

---

## 1. Summary of what changed

| Topic | Old plan (spec) | **New plan for 1D** |
|---|---|---|
| Ball position sensing | Laptop webcam + Python/OpenCV → USB serial → ESP | **Ultrasonic distance sensor on the beam, read directly by the ESP8266** |
| Where control runs | ESP, fed positions by the laptop | **ESP8266 does everything** (sense → filter → PID → servo). Laptop only for logging/tuning over serial (optional) |
| Board (2026-12-20) | ESP8266 NodeMCU | **Arduino Uno first** (5 V logic, no ECHO divider; §4.2b, §5.1b). The ESP8266 firmware stays as the fallback |
| Build material | Wood base 35×35 cm, wooden post, cut/drilled parts | **Cardboard prototype** (shoebox base, paper-towel tube post, folded cardboard V-channel) |
| Size | 44 cm aluminium U-channel, large base | **~30 cm beam**, base the size of a shoebox |
| Pivot | Fidget-spinner 608 bearing in wooden post, later full gimbal with lock pin | **Bamboo skewer (fixed) + drinking straw (glued to beam), on a cardboard tube** |
| Beam ↔ servo | Paperclip push rod to a tab (unchanged idea) | Same: **paperclip push rod + plastic tab**; servo does **not** carry the beam. *Replaced 2026-12-24 by leg + slot + pin, build spec §6* |
| Gimbal / 2D-ready pivot | Built now, axle B locked by a pin in 1D | **Dropped** (too complex); later the whole 2D stage was dropped (§2.11) |

---

## 2. Decision log (chronological, with reasons)

1. **Project kept.** A simulation-only project was considered because of cost and the fear that
   balancing might fail. Decision: **keep the ball-balancing project**; risk is handled by the
   success levels (sim → 1D → 2D). Hardware cost is ~€15–25.
2. *(Course reuse idea — dropped 2026-12-19.)*
3. **Project title/description sent to the professor** (EN + Albanian). Title:
   *"Vision-Based Ball-on-Plate Balancing System Using an ESP8266 Microcontroller"*. The description
   mentions webcam/OpenCV, ESP8266, two servos, modeling, simulation with measured delay, PID vs. LQR
   vs. AI tuning, staged 1D → 2D development, and metrics. "Gimbal pivot" was removed on request.
   Note: with the 1D-only scope and ultrasonic sensing, the final system is neither vision-based nor
   a plate. **The professor OK'd the 1D-only scope with ultrasonic sensing (2026-12-19).**
4. **Wooden 1D design (superseded):** 35×35 cm base, 4×4×12 cm post with the 608 bearing glued into a
   22 mm through-hole, yoke (cheeks + bridge), M8 axle with aluminium-tube spacers clamping only the
   inner ring, beam screwed to the bridge, optional gimbal (axle B + lock pin) for 2D.
   **Rejected:** too many custom-cut parts, too big, too much mechanical skill needed.
5. **Servo-as-pivot (beam glued straight on the horn): rejected.** Torque is not the problem
   (SG90 ≈ 1.8 kg·cm vs. ~0.04 kg·cm for a ping-pong ball on a balanced beam), but the beam's weight
   and every bump would load the servo's plastic gears, and gear play would show up as beam wobble.
   **Rule kept: the beam has its own pivot; the servo only pushes via a rod.**
6. **Ready-made alternatives were researched** (3D-printable ball-and-beam designs on MakerWorld /
   Printables that use a distance sensor; metal construction kits; SG90 pan-tilt bracket as a
   ready 2-axis gimbal for 2D). Not chosen for now; the cardboard route was chosen instead.
7. **Sensor: ultrasonic instead of camera for 1D.** Reasons: no laptop/OpenCV in the loop, lower
   total delay, immune to lighting, faster path to a first working loop.
   (Camera was to stay for 2D; 2D was later dropped, §2.11.)
8. **Cardboard prototype chosen**, with reinforced stress points (pivot, servo mount, rod tab).
9. **Pivot detail clarified:** straw–skewer sleeve joint, tube rim cut down with two "ears", tape
   rings as side stoppers.
10. **Beam–straw joint issue:** the V-channel bottom is a sharp edge, so a straw glued directly to it
    could slip/rock and the pivot point would shift. **Fix: flat cardboard saddle** under the V,
    straw glued along its full length to the saddle, then wrapped with tape.
    Beam + saddle + straw become one rigid piece.
11. **1D only (2026-12-11).** The 2D plate is dropped; the 1D cardboard beam with the ultrasonic
    sensor is the project that gets submitted. The camera work already done (camera loop delay
    114.5 ms) is kept as the comparison that motivates the sensor choice.
12. **Digital twin (2026-12-11).** The calibrated beam simulation is used as a digital twin: offline
    for gain optimization and controller comparison, online for monitoring (twin stepped by the
    serial telemetry, prediction vs measurement → fault warning). Design: implementation plan D6, §3.1.

---

## 3. 1D mechanical design (thin cardboard) — superseded

> **Superseded** by `docs/1d-prototype-build-specs.md`. Kept as design history; build from the build spec.

### 3.1 Parts
| Part | Spec | Notes |
|---|---|---|
| Base | Shoebox (or glued cardboard stack) | **Weighted inside** (coins / bag of sand) so it doesn't slide |
| Post | Paper-towel tube (or folded square cardboard tube) | Rim cut down 1.5–2 cm **except two "ears"** on opposite sides; a notch in the top of each ear |
| Pivot axle | Bamboo skewer (or pencil) | **Fixed**: glued into the two ear notches; does not rotate |
| Pivot sleeve | Drinking straw, slightly wider than the skewer | Glued to the beam; turns around the skewer with low friction |
| Side stoppers | Two tape rings on the skewer | One each side of the straw, tiny gap so they don't rub |
| Beam | Corrugated cardboard folded into a **V-channel**, ~30 cm, 2–3 glued layers | Corrugation of layers in different directions for stiffness; optional smooth paper layer inside the V |
| Saddle | Cardboard ~4 × 3 cm, 2–3 layers (optionally with a V-notch) | Glued under the beam's **balance point**; gives the straw a flat glue surface |
| End stops | Small cardboard/foam blocks at both beam ends | Sensor end: the sensor itself acts as the stop or sits just behind one |
| Servo mount | Cardboard block with a snug cutout | Servo **hot-glued + zip-tied** |
| Rod tab | Small piece of rigid plastic (packaging, bottle cap) with a hole | Glued under the beam above the servo horn — cardboard alone would tear |
| Push rod | Straightened paperclip, small loop at each end | Loops snug but free; **not glued** |
| Ball | Ping-pong (40 mm) or larger light plastic ball (50–60 mm) | Larger ball → steadier ultrasonic readings |
| Servo | SG90 / MG90 (already owned) | One servo for 1D |

### 3.2 Geometry (approximate — TBD on the build)
- Beam length ≈ 30 cm. The pivot sits at the balance point, closer to the sensor end, so travel is
  **asymmetric: ≈ −70 … +150 mm** around the pivot (1 cm build: `docs/1d-prototype-build-specs.md` §5).
- Rod tab **8 cm** from the pivot on the far side; horn hole radius ≈ 1–1.5 cm.
  → **linkage ratio r/L ≈ 0.13–0.19 (TBD; measure: move servo 10°, measure beam tilt)**.
- Tilt limited to ≈ ±10° by the ear tops → controller `tilt_max` ≤ 8°.
- At neutral: horn horizontal, rod vertical.
- Beam must clear the tube rim at full tilt (rim cut down, only ears hold the skewer).

### 3.3 Assembly order
1. Weight the shoebox and close it; glue the tube on top (vertical).
2. Cut the tube rim down except two ears; notch the ears; glue the skewer into the notches.
3. Fold/laminate the V-channel; **find its balance point on a pencil** (with the sensor attached at
   its end) and mark it.
4. Glue the saddle at the balance point; glue the straw along the saddle (straw perpendicular to the
   beam); wrap with tape.
5. Slide the straw onto the skewer; add tape-ring stoppers.
6. Mount the sensor at one beam end, on the beam, pointing along the channel; add the end stop(s).
7. Center the servo electronically (send `C` → 90°) **before** fitting the horn; fit horn horizontal.
8. Mount the servo in its cardboard block (glue + zip tie); glue the plastic tab under the beam
   above the horn hole; fit the paperclip rod.
9. Checks: beam tips with one finger and settles back; no sideways wobble; straw–saddle joint does
   not move; rod loops have no play; ball rolls straight along the V.

### 3.4 Balance note (for the controller)
A small **constant** imbalance is acceptable — the PID integral term removes it. What must not
happen is an imbalance that **changes during motion** (hence the rigid saddle joint).

---

## 4. Electronics (1D)

### 4.1 Sensor options (in order of preference)
| Sensor | Supply | Interface | Notes |
|---|---|---|---|
| **HC-SR04P / RCWL-1601** | 3.3 V OK | TRIG/ECHO | 3.3 V variant → **no voltage divider needed** |
| **VL53L0X** (laser ToF, ~€3) | 3.3 V | I2C | More precise, less affected by the round ball |
| Sharp GP2Y0A21 (IR) | 5 V | analog | Common in ball-and-beam projects; nonlinear output; ESP8266 has only one ADC (A0, max ~1 V on bare chip / 3.3 V on NodeMCU via divider) |
| **HC-SR04** (standard) | 5 V | TRIG/ECHO | **ECHO outputs 5 V → must use a divider** (1 kΩ + 2 kΩ) before the ESP pin |

### 4.2 Pin map (ESP8266 NodeMCU / Wemos D1 mini) — configurable
| Signal | Pin | GPIO |
|---|---|---|
| Servo (beam) signal | D1 | GPIO5 |
| Ultrasonic TRIG | D5 | GPIO14 |
| Ultrasonic ECHO | D6 | GPIO12 (via 1 kΩ/2 kΩ divider if standard HC-SR04) |
| (VL53L0X alternative) SDA / SCL | Default ESP8266 I2C: **SDA = D2 (GPIO4), SCL = D1 (GPIO5)**. If using the VL53L0X, the servo moves to **D5 (GPIO14)** (no TRIG/ECHO needed then) |
| Serial to laptop (logging only) | USB | UART0 |

Avoid boot-strapping pins GPIO0 (D3), GPIO2 (D4), GPIO15 (D8).

> **Note:** with the VL53L0X either move the servo to D5 (as above) or keep it on D1 and remap I2C
> with `Wire.begin(sda, scl)` (e.g. D6/D7). Decide when the sensor is bought.

### 4.2b Pin map (Arduino Uno) — first choice since 2026-12-20
The Uno runs at 5 V, so the HC-SR04 connects **directly, no divider**.

| Signal | Uno pin | Why |
|---|---|---|
| Servo (beam) signal | D9 | `Servo` library uses Timer1 (D9/D10 lose `analogWrite`, not needed) |
| Ultrasonic TRIG | D4 | any free digital pin |
| Ultrasonic ECHO | **D2** (INT0) | the echo is timed by an interrupt; on the Uno `attachInterrupt` works only on D2/D3 |
| Serial to laptop | USB | UART on D0/D1 → **keep D0/D1 free** |

Serial device: `/dev/ttyACM0` on a genuine Uno (ATmega16U2), `/dev/ttyUSB0` on CH340 clones — **the
Uno in use is a CH340 clone on `/dev/ttyUSB0`** (smoke test 2026-12-20: 33.3 Hz) →
set `serial_port` in `config.json`. Opening the port resets the Uno as on the ESP (the `READY`
handshake covers it; the bootloader adds ~0.5–1.5 s, within the 4 s `ready_timeout`).

### 4.3 Power and wiring rules (unchanged from the spec)
- Servo (and 5 V HC-SR04 if used) powered from a **separate 5 V ≥2 A phone charger**.
- **Common ground:** charger GND ↔ servo GND ↔ sensor GND ↔ ESP GND.
- **470–1000 µF capacitor** across the 5 V rail near the servo.
- ESP powered from laptop USB only; **never** connect charger 5 V to ESP VIN/3V3.
- **Uno:** same rules. Board powered from laptop USB; servo and HC-SR04 on the charger 5 V;
  charger GND ↔ Uno GND. **Never** connect the charger 5 V to the Uno's 5V/VIN pin (it would
  back-feed the laptop USB).

---

## 5. Software implications

### 5.1 New 1D firmware (ESP8266, standalone)
- Read distance at **~30–40 Hz** max (period ≥ 25–30 ms so echoes die out; use a pulse timeout,
  e.g. ~25 ms, never block longer).
- **Filtering:** median of 3–5 readings, reject out-of-range/jump outliers, then low-pass;
  estimate velocity from the filtered signal (filtered derivative) or a small Kalman filter.
- Convert distance → ball position relative to the pivot: `x = d - d_center` (d_center TBD,
  calibrated with the ball at the pivot).
- PID per spec §7.2 (derivative on measurement, anti-windup, tilt clamp), output plate
  tilt → servo angle via linkage ratio + neutral offset (both in config / settable over serial).
- Safety: if readings invalid for >~200 ms → level the beam (neutral angle).
- Keep non-blocking and watchdog-safe (`yield()`); WiFi off.
- **Serial protocol (laptop optional):** keep the command style from the spec, adapted:
  - Laptop → ESP: `T <x_mm>` setpoint, `G <kp> <ki> <kd>` gains, `N <deg>` neutral angle,
    `E`/`S` enable/stop, `C` center servo, `SWEEP` mechanical test.
  - ESP → laptop: `D <t_ms> <dist_mm> <x_mm> <v_mm_s> <u_deg>` telemetry every loop, `OK`/`ERR` acks.
  - Full command list as planned: implementation plan §4.
- Python side for 1D: a small logger/plotter that reads telemetry to CSV and can send gains/setpoint.

### 5.1b Arduino Uno port (written 2026-12-20)
A **separate sketch** `firmware/ball_balancing_uno/` (FQBN `arduino:avr:uno`); the ESP8266 sketch
stays untouched as the fallback. **Same protocol, same commands, same replies, same
`FW_VERSION`**, so `link.py`, `bb-beam`, `FakeESP` and the bench test `tests/hw` work on both
boards. The filter + PID logic is copied unchanged; only board code differs:
- Pins per §4.2b (numeric pins, not `D1`/`D5`/`D6`); echo ISR on D2 with `attachInterrupt`.
- Remove `ESP8266WiFi.h`, `WiFi.*`, `IRAM_ATTR`, `yield()` (no WiFi, no watchdog to feed).
- AVR has no `Serial.printf` and its `printf` has no `%f` → format with `dtostrf` + `Serial.print`.
  Reply text must stay **byte-identical** to the ESP firmware (same decimals).
- RAM is 2 KB: string literals via `F()`, keep `lineBuf`/`out` sizes, check the compile report.
- AVR `float` = `double` = 32 bit, as in the ESP firmware → parity with `BeamLoop` unchanged.
- `micros()` resolution 4 µs (16 MHz) → 0.7 mm, fine.
- The AVR `Servo` library is interrupt-driven, so `write` does not block (the ESP's 20 ms
  frame block is gone). Its Timer1 ISR can delay the echo ISR by a few µs (~1 mm) → visible in
  the noise test; acceptable.
- 16 MHz without FPU: a loop step (median + PID) is well under 1 ms at 30–40 Hz.

**Fallback rule:** if the Uno sensor test is bad for board reasons (loop rate, noise from ISR
jitter, resets), go back to the ESP8266 + 1 kΩ/2 kΩ divider (§4.2). Bad readings caused by the
sensor/mechanics (rail echoes, round ball) are not fixed by changing boards.

### 5.2 Existing files — status
(The original report used pre-repo file names; mapped to the actual repo here.)

| File | Status for 1D |
|---|---|
| `run.py`, `vision.py`, `camera.py`, `calibrate.py` (camera tracker) | **Removed** 2026-12-11 (in git history); measured camera latency kept in `config.json` / `logs/` |
| `src/ball_balancing/latency.py` | Reduced to serial RTT; camera loop numbers kept in config for the report comparison; the beam loop delay is measured anew (sensor period + servo) |
| `src/ball_balancing/sim/model.py`, `sim/study.py` | **Done 2026-12-19** (`simulate_beam`, `bb-sim --beam`, estimated parameters; re-run with measured values). Changes made: sensor rate 30–40 Hz (was 30 fps camera), **smaller loop delay** (no camera/USB chain; mostly sensor timing + servo lag), **larger measurement noise** (ultrasonic on a round ball: a few mm plus occasional cm outliers — model outliers + median filter), beam travel ≈ −70 … +150 mm (asymmetric), linkage ratio 0.13–0.19, ping-pong or larger ball |
| `src/ball_balancing/controllers.py` | Unchanged; the reference for the C++ PID port (parity test) |
| `firmware/ball_balancing/ball_balancing.ino` | **v1.1** (v1.0 + camera input `I`/`M`, 2026-12-23, not flashed) standalone beam controller (2026-12-11), bench-tested on the NodeMCU 2026-12-19; keeps the servo/mechanics commands `C`, `A`, `SWEEP` (`S1` from the old test sketch is now `A`). ESP fallback since 2026-12-20 |
| `firmware/ball_balancing_uno/ball_balancing_uno.ino` | **Written and compiled** (2026-12-20), v1.0 ran on the Uno 2026-12-23, v1.1 since 2026-12-24 (`tests/hw` still open): Uno port, same protocol (§5.1b) |
| `docs/ball-balancing-project.md` | Still valid for modeling, PID, metrics, risk plan; plate/camera/2D parts are history |

### 5.3 Simulation tools (researched)
- **Wokwi** does **not** support the ESP8266; simulate an **ESP32** instead (control code shared,
  servo library differs). Mechanics are **not** simulated by Wokwi — the ball/beam would be a
  user-written **Custom Chip** (C, beta API) that reads the servo PWM and outputs the ball position.
  Wokwi for VS Code (RFC2217 serial bridge to Python) is paid (Hobby+).
- Python digital twin (existing sim, extend as needed) remains the main tuning tool.
- Other options noted: Microsoft `moab-rl` (Python ball-on-plate sim, MIT), MATLAB Simscape
  ball-on-plate model (needs license), Webots/PyBullet/MuJoCo.

---

## 6. Mathematical model notes for 1D
- Ball on beam: `x¨ = k_b · g · sin θ`, k_b = 3/5 (hollow ping-pong) or 5/7 (solid ball).
- θ = beam tilt ≈ (r_arm / L_leg_to_pivot) · θ_servo ≈ (1.5 / 13) · θ_servo (build spec §6).
- Delay now ≈ sensor period (25–30 ms) + servo response; noticeably lower than the camera chain
  (measured: **114.5 ms** median end-to-end, `latency_ms.servo`) → expect easier stabilization;
  noise is the bigger concern.
- Cardboard beam: possible flex — keep it short and laminated; treat residual flex as unmodeled.

## 7. Success levels (1D only)
1. Model + simulation with measured delay and sensor noise; camera-vs-ultrasonic loop analysis
2. **1D cardboard beam balancing** (main goal; camera sensing since 2026-12-23)
3. Setpoint tracking (steps, sine) with feed-forward
4. LQR / Kalman / AI-tuned PID comparison, tuned on the digital twin
5. Digital twin monitoring / fault detection (optional)

## 8. 2D stage — dropped
Decided 2026-12-11: no 2D plate. The options that had been discussed (wooden gimbal / ball-joint
plate, SG90 pan-tilt bracket, 3D-printed design) are not pursued.

## 9. Open questions / TBD
- **Sensing: webcam (plan D8, 2026-12-23)**; the sensor items below are history.
- ~~Which ultrasonic variant~~ → **HC-SR04** with the 1 kΩ/2 kΩ divider (decided 2026-12-11; VL53L0X fallback).
- ~~Which board~~ → **Arduino Uno first** (2026-12-20): 5 V logic, so no divider that could fail
  and put 5 V on an ESP pin; WiFi not needed. ESP8266 + divider is the fallback (§5.1b).
- Measured linkage ratio (servo SG90, arm 1.5 cm, leg ~13 cm from the pivot; expected ≈ 0.115).
- d_center calibration (expected ≈ 100–110 mm), usable range, real noise level, rail echoes and
  achievable update rate.
- Ball choice (40 mm ping-pong vs 50–60 mm plastic ball).
- ~~Professor's OK for the 1D-only scope with ultrasonic sensing~~ → confirmed 2026-12-19.
- Pin choice if the VL53L0X is used (§4.2).
