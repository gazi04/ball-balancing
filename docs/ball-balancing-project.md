# Ball-on-Plate Balancer — Project Report & Implementation Spec

> **Purpose of this document:** complete context for implementing the project with Claude Code.
> It records every design decision made during planning, the reasoning behind it, the open
> questions, and the recommended build order. Values marked **TBD** must be measured on the
> real hardware — do not hard-code guesses; make them configurable constants.
>
> **Scope changed (2026-12-11): the project is now the 1D ball-on-beam only; no 2D plate is built.**
> `docs/1d-prototype-update.md` governs the design (cardboard beam, ultrasonic sensor read by the
> ESP, control fully on the ESP, no webcam in the loop) and `docs/implementation-plan.md` the
> roadmap and success levels. Still valid from this spec: ball model (§5.1, §5.2, §5.4), PID and
> filtering (§7.2–7.4), metrics (§10), risk strategy (§11.1–11.2), wiring rules (§4.3).
> The plate, camera, vision, 2D protocol and 2D timeline sections are kept as history only.

---

## 1. Project overview

| Item            | Value                                                                                               |
| --------------- | --------------------------------------------------------------------------------------------------- |
| Course          | Mechatronics (Master's program: Control Systems and AI)                                             |
| Project         | Ball-on-plate balancer: a plate tilted by two servos keeps a ball at a target position              |
| Main goal       | Balance the ball at the plate center (0, 0)                                                         |
| Extended goals  | Follow paths (circle, figure-eight, path drawn on a phone), compare PID vs. LQR vs. AI-based tuning |
| Budget          | As close to zero as possible — salvaged / already-owned parts                                       |
| Microcontroller | **ESP8266** (NodeMCU / Wemos D1 mini class board, already owned)                                    |
| Vision          | **Built-in laptop webcam** (laptop runs Linux)                                                      |
| Languages       | Python (laptop: vision, logging, analysis), C++/Arduino (ESP8266: control + servos)                 |

### 1.1 Why this project was chosen

Compared against a closed-loop 2D pen plotter, the ball-on-plate was chosen because it has:

- less hardware (2 servos, no motor drivers, no encoders), almost no wiring risk,
- the strongest link between control theory and AI (vision in the loop, PID/LQR/AI comparison),
- low cost (~€5–15) and an estimated **8–11 weeks** of work vs. 12–16 for the plotter,
- risks that are mostly software (fixable by iteration) instead of hardware.

---

## 2. System architecture

```
 Laptop webcam ──► Python on laptop (OpenCV) ──USB serial──► ESP8266 ──PWM──► 2 servos ──► plate tilt ──► ball moves
      ▲                     │                                     │
      └──── camera sees ball ┘      logs CSV / dashboards         └── telemetry back to laptop
```

**Division of work (important design decision):**

- **Laptop** = "eyes" and heavy computation: capture frames, detect the ball, convert pixels → plate
  coordinates (mm), filter, send position to the ESP, log all data, run analysis/AI experiments.
- **ESP8266** = real-time controller: receives ball position, runs one controller per axis,
  converts the controller output (plate tilt) into servo commands, drives the servos.

Rationale: a normal ESP8266 cannot connect to a camera and is too weak for vision. Vision on the
laptop + real-time control on the embedded device mirrors real industrial architectures and is a
good point to explain in the report.

**Link:** USB serial (the same cable used to flash the board), 115200 baud. Chosen over WiFi because
WiFi adds unpredictable latency (jitter) and the ESP8266 is single-core (WiFi traffic can disturb
the control loop). WiFi is reserved for an optional phone dashboard later.

---

## 3. Mechanical design

### 3.1 Layout

- **Base:** wooden board / thick cardboard.
- **Center pivot:** holds the plate up in the middle and lets it tilt in **any** direction
  (a ball joint). Free options: a marble sitting in a bottle cap glued under the plate, the ball
  from an empty roll-on deodorant, or a short stiff spring.
- **Plate:** light and flat (cardboard / thin plastic / hardboard), **dark color** (black or dark
  blue) so an orange ball has strong contrast. Optionally covered in **felt/cloth** (see 3.3).
- **Two servos at 90° to each other** around the pivot (seen from above):
  - **Servo 1 (X)** under the middle of the **right edge** → tilts the plate around the
    north–south line → ball rolls left/right.
  - **Servo 2 (Y)** under the middle of the **front edge** → tilts around the east–west line →
    ball rolls forward/back.
  - The opposite edges (left, back) are free; they move opposite because the plate swings
    around the pivot.
  - Any diagonal tilt is a mix of X and Y tilt → two servos are enough.
- **Corner markers:** four small colored stickers (e.g., white or green) at the plate corners,
  used by the vision code to recompute the perspective transform every frame.

### 3.2 Push rods (servo arm → plate)

- Made from straightened **paperclips** with a **small loop bent at both ends**.
- Bottom loop hooks through a hole in the servo's plastic arm; top loop hooks through a small tab
  (plastic/cardboard with a hole) glued under the plate edge, directly above the servo.
- Loops act like chain links / an elbow joint so the rod can swivel. **Do not glue rods rigidly**:
  because the plate tilts in two directions and the servo arm moves in an arc, rigid rods bend and
  the two servos fight each other (jerky motion, binding).
- Loops tight enough not to slip off, loose enough to rotate freely.

### 3.3 Ball choice and surface

- **Ping-pong ball (orange):** easy to detect, but very light → sensitive to drafts and plate
  unevenness.
- **Heavier ball (marble, wooden ball):** often easier to control. Test both.
- **Felt/cloth surface:** adds rolling friction, slows the ball → much easier to tune. Strategy:
  tune on felt first, then switch to a smoother surface to show better performance.

### 3.4 Camera mounting (laptop webcam)

A laptop webcam looks forward, not down. Chosen solution:

- **Laptop raised on books/box**, higher than the plate, **lid partly closed / tilted forward** so
  the webcam looks down at the plate at an angle. The plate appears as a trapezoid → corrected in
  software with a perspective transform.
- Alternative: a small mirror at 45° in front of the webcam for a true top-down view (image is
  mirrored → flip in code; needs a stable mount).
- Bonus: the laptop is right next to the rig, so the USB cable to the ESP is short.

---

## 4. Electronics & wiring

### 4.1 Components

| Part                          | Notes                                                          |
| ----------------------------- | -------------------------------------------------------------- |
| ESP8266 board                 | Powered by USB from the laptop                                 |
| 2× hobby servo (SG90 or MG90) | ~€2–3 each if not owned                                        |
| 5 V power supply for servos   | Old phone charger (free) or 4×AA                               |
| Capacitor 470–1000 µF         | Across servo power, near servos (salvage from old electronics) |
| Wires, breadboard             | —                                                              |

### 4.2 The 3.3 V question (resolved)

- ESP8266 GPIO is **3.3 V and NOT 5 V tolerant** — never feed a 5 V signal into an ESP pin.
- For this project it is **not a problem**: the only devices connected are the servos and the
  laptop (USB).
- **Servo signal:** SG90/MG90 read >~2 V as high → 3.3 V PWM works directly.
- **Servo power:** 5 V from the separate charger, so servo strength is unaffected.
- **Backup only if a servo jitters/ignores signal:** a BSS138 level-shifter module or a single
  transistor to raise the signal to 5 V. Do not build upfront.

### 4.3 Wiring rules

1. Servos powered from the **5 V charger** — never from the ESP's 3V3 pin, and not from the
   NodeMCU VIN/5V pin (limited USB current → resets).
2. **Common ground:** charger GND ↔ servo GND ↔ ESP GND. Without it the servos jitter.
3. Capacitor across servo 5 V / GND close to the servos (absorbs current spikes, prevents resets).
4. Avoid ESP8266 boot-strapping pins **GPIO0 (D3), GPIO2 (D4), GPIO15 (D8)** for servos.

### 4.4 Proposed pin map (configurable)

| Signal             | NodeMCU pin | GPIO           |
| ------------------ | ----------- | -------------- |
| Servo 1 (X) signal | D1          | GPIO5          |
| Servo 2 (Y) signal | D2          | GPIO4          |
| Serial to laptop   | USB         | (UART0, TX/RX) |

Servo wire colors: brown = GND, red = +5 V, orange/yellow = signal.

---

## 5. Mathematical model

### 5.1 Ball dynamics (per axis, axes treated as independent)

For a ball rolling without slipping on a plate tilted by angle θ:

```
x¨ = ( m r² / (m r² + J) ) · g · sin θ
```

- Hollow thin sphere (ping-pong), J = (2/3) m r² → `x¨ = (3/5) g sin θ`
- Solid sphere (marble), J = (2/5) m r² → `x¨ = (5/7) g sin θ`

Linearized (small angles, sin θ ≈ θ): a **double integrator**

```
G(s) = X(s)/Θ(s) = k_b / s²,   k_b = (3/5) g   (ping-pong)
```

Key insight: **tilt sets acceleration, not position**. Tilting toward the target makes the ball
accelerate and overshoot unless the controller tilts back early → the controller must use
**position AND velocity** (derivative action / state feedback).

### 5.2 Actuator chain

1. **Plate tilt ← servo angle (linkage geometry):** `θ_plate ≈ (r_arm / L_pivot) · θ_servo`
   (r_arm = servo arm radius, L_pivot = horizontal distance pivot → push rod). Measure in practice:
   move the servo 10°, measure plate tilt. **TBD.**
2. **Servo dynamics:** approx. first-order lag (+ dead band).
3. **Servo angle → PWM pulse width:** handled by the Servo library (~500–2500 µs).
4. **Neutral offset:** the servo angle at which the plate is level is rarely exactly 90°. **TBD per servo.**

### 5.3 Loop delay

Total delay = camera exposure/capture + processing + serial transfer + servo response.
Expected roughly **50–100 ms**. Model as a pure delay `e^(-sT)`. Delay is the main thing that can
make the system impossible to stabilize → **measure it early** (week 1) and include it in simulation.

### 5.4 State-space (for LQR, per axis)

```
state   z = [x, v]ᵀ
z˙ = [[0, 1], [0, 0]] z + [[0], [k_b]] θ
```

Discretize at the loop rate (~30 Hz, camera-limited) for digital design.

### 5.5 Vision geometry

Pixel → plate coordinates via a **perspective transform (homography)** computed from the four
plate corners (OpenCV `getPerspectiveTransform` / `findHomography`). Optional lens-distortion
correction with OpenCV checkerboard calibration (laptop webcams bend lines near edges).

---

## 6. Software design

### 6.1 Laptop side (Python)

Dependencies: `opencv-python`, `numpy`, `pyserial` (later: `matplotlib`, `pandas`, `scipy`,
`python-control` for analysis/LQR).

**Vision pipeline (every frame):**

1. Capture frame from webcam (index 0). Use low resolution (e.g., 320×240 or 640×480) for speed.
2. Convert BGR → **HSV** (separates color from brightness → robust to lighting).
3. Threshold the **orange** range → binary mask; light morphological open/close to remove noise.
4. Find the largest contour → centroid via image moments = ball position in pixels.
   Reject detections that are too small/large (no ball / false positive).
5. Detect the **four corner markers** each frame (their own color threshold) → recompute the
   perspective transform, because the corners move slightly when the plate tilts ±15°.
   Fallback: a fixed transform from a startup calibration.
6. Map ball pixels → **plate coordinates in mm**, origin (0, 0) at the plate center,
   +X right, +Y forward (document and keep consistent with servo directions).
7. Send position to the ESP over serial.
8. **Log** every loop to CSV (timestamp, raw px, filtered mm, target, telemetry from ESP).

**Camera settings (Linux):** webcams auto-adjust exposure and white balance, which shifts the
ball's color over time. Disable auto-exposure / auto-white-balance via OpenCV properties or
`v4l2-ctl` (e.g., `v4l2-ctl -d /dev/video0 --list-ctrls`). Use steady, even lighting; avoid shadows.

**Linux serial notes:** port is usually `/dev/ttyUSB0` (CH340/CP2102 chip). The user may need to be
in the `dialout` group. Only one program can hold the port — close the Arduino Serial Monitor
before running Python. Opening the port resets the ESP → wait ~2 s before sending.

**Calibration tool (needed):** a small script/mode to (a) pick HSV ranges for ball and markers
with trackbars, (b) record plate corners, (c) save everything to a config file (JSON/YAML).

### 6.2 Serial protocol (proposed — line-based ASCII, `\n` terminated)

Laptop → ESP:

| Message                       | Meaning                                                             |
| ----------------------------- | ------------------------------------------------------------------- |
| `P <x_mm> <y_mm>`             | Ball position measurement (sent every frame)                        |
| `L`                           | Ball lost (no detection) → ESP holds plate level / last safe output |
| `T <x_mm> <y_mm>`             | Set target position (default 0 0)                                   |
| `G <axis> <kp> <ki> <kd>`     | Set PID gains at runtime (axis = X or Y)                            |
| `N <servo1_deg> <servo2_deg>` | Set neutral (level) servo angles                                    |
| `E` / `S`                     | Enable / stop (stop = plate level, controller off)                  |

ESP → laptop (telemetry, for logging):

| Message                      | Meaning                                                |
| ---------------------------- | ------------------------------------------------------ |
| `D <t_ms> <x> <y> <ux> <uy>` | Time, measured position, controller outputs (tilt deg) |
| `OK ...` / `ERR ...`         | Command acknowledgements                               |

At 115200 baud (~11,000 chars/s) sending ~30 messages/s of ~20 chars is trivial.

Minimal working example discussed (starting point, to be replaced by the protocol above):

```cpp
void setup() { Serial.begin(115200); }
void loop() {
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    int comma = line.indexOf(',');
    if (comma > 0) {
      int x = line.substring(0, comma).toInt();
      int y = line.substring(comma + 1).toInt();
      Serial.printf("got x=%d y=%d\n", x, y);
    }
  }
}
```

```python
import serial, time
esp = serial.Serial("/dev/ttyUSB0", 115200, timeout=1)
time.sleep(2)  # ESP resets when the port opens
esp.write(b"120,-45\n")
print(esp.readline().decode().strip())
```

### 6.3 ESP8266 side (Arduino / C++)

- Parse serial lines without blocking (avoid long `readStringUntil` timeouts; set a short
  `Serial.setTimeout` or build lines char-by-char).
- **Two independent controllers** (X and Y) run **simultaneously** each time a new position arrives.
- Controller output = **plate tilt in degrees** → linkage ratio → servo angle → add neutral offset
  → clamp → `servo.write()` / `writeMicroseconds()`.
- **Watchdog:** never block for long; call `yield()`/`delay(0)` in any long loop or the ESP8266 resets.
- **Safety:** clamp tilt to ±15° (TBD by mechanics); if no position for >~200 ms → level the plate.
- Keep WiFi **off** during control runs (single core, avoids jitter) unless the dashboard is in use.

---

## 7. Control algorithms

### 7.1 Rejected naive approach (and why)

Initial idea: move the ball from (4,4) to (4,0) with servo X, then to (0,0) with servo Y, by
"translating coordinates into servo degrees". Problems:

1. Tilt causes **acceleration**, so the ball does not stop at the intended point — it overshoots.
   Mapping position directly to an angle is a pure P-controller on a double integrator → endless
   oscillation.
2. Sequential axes are unnecessary and slow — axes are independent, so control both at once;
   the ball goes diagonally straight to the target.

### 7.2 Baseline: PID per axis

```python
# per axis, every loop (dt ≈ 1/30 s)
error     = target_x - ball_x
velocity  = filtered derivative of ball_x            # see 7.3
integral  = clamp(integral + error*dt, -I_MAX, I_MAX)  # anti-windup
tilt      = Kp*error - Kd*velocity + Ki*integral     # derivative on measurement (no kick on target change)
tilt      = clamp(tilt, -TILT_MAX, TILT_MAX)
servo_deg = neutral + tilt / linkage_ratio
```

- **Kp:** tilt more the farther the ball is from the target.
- **Kd:** the "brake" — essential; without it the ball swings around the center forever.
- **Ki:** removes small steady errors (plate not perfectly level); keep small, with anti-windup.
- Use **derivative on measurement** (not on error) so target changes don't cause output spikes.
- Check **signs per axis** first (wrong sign → ball runs away immediately).

### 7.3 Velocity estimation / filtering

Velocity from differencing noisy camera positions is jumpy. Options, in order:

1. Moving average or first-order low-pass filter on the derivative.
2. **Kalman filter** (constant-velocity or constant-acceleration model) → smooth position and
   velocity; can also partially compensate for latency by predicting ahead by the measured delay.

### 7.4 Advanced controllers (comparison for the report)

- **LQR** on the state-space model (5.4), optionally with delay compensation (predictor).
- **Auto-tuning of PID gains** (e.g., optimization over simulated or logged responses).
- **Reinforcement learning** policy trained in simulation (stretch goal).
- **Fuzzy controller** (optional alternative).

### 7.5 Path following

Make the target time-varying (circle, figure-eight, square, or a path drawn on a phone).
The same controller tracks a moving target.

---

## 8. AI component (runs on the laptop)

- **Computer vision** ball detection (core). Stretch: replace color thresholding with a small
  trained detector and compare robustness.
- **Kalman filter** state estimation.
- **Controller comparison:** PID vs. LQR vs. AI-tuned PID / RL.
- All AI runs on the laptop; the ESP only executes the control law.

## 9. IoT component (optional bonus)

- Phone dashboard via WiFi: set target point, draw a path for the ball, view live position,
  adjust gains. Can be served from the laptop (simplest) or the ESP8266.
- Only after the core balancing works; keep it from disturbing the control loop timing.

---

## 10. Evaluation metrics (log everything, report numbers)

| Metric                | Description                                       |
| --------------------- | ------------------------------------------------- |
| Settling time         | Time to reach and stay within ±N mm of the target |
| Overshoot             | Max distance past the target                      |
| Steady-state error    | Mean distance from target once settled            |
| Disturbance rejection | Recovery time after a finger push                 |
| Path tracking error   | Mean/max deviation when following a circle        |
| Loop delay            | Measured total latency (ms)                       |
| Loop rate             | Achieved frames/commands per second               |

Compare all controllers under identical conditions (same start positions, same disturbances).

---

## 11. Risk management — "everything works but it won't balance"

The user's main concern (from experience on an earlier project where problems appeared in the
last week). **Strategy: test the hardest/most uncertain part — the closed loop — first.**

### 11.1 Known failure causes and fixes

| Cause                      | Symptom                                | Fix                                                                  |
| -------------------------- | -------------------------------------- | -------------------------------------------------------------------- |
| Too much delay             | Oscillation grows, never settles       | Lower resolution, faster processing, measure delay, predictor/Kalman |
| Sign error                 | Ball runs away immediately             | Flip that axis' sign                                                 |
| Axes swapped               | X correction moves ball in Y           | Swap servo assignment                                                |
| Missing/noisy D term       | Overshoot, endless swinging            | Increase Kd, filter velocity                                         |
| Ball too fast              | Too quick to correct                   | Lower max tilt, felt surface, heavier ball                           |
| Mechanical play            | Dead movements, wandering              | Tighten pivot/rod loops                                              |
| Integral windup            | Big overshoot after sitting off-center | Clamp integral                                                       |
| Plate not level at neutral | Constant drift to one side             | Calibrate neutral angles                                             |
| Lighting / auto-exposure   | Detection flickers or lost             | Fix camera settings, even lighting                                   |

### 11.2 Go/no-go checkpoint

**Build a 1D ball-on-beam first** (one servo, a ruler/U-channel, same webcam + serial + code).
*(Changed: the 1D beam is now cardboard with an ultrasonic sensor and on-ESP control, and it is
the whole project — see `docs/1d-prototype-update.md`. Success levels: implementation plan §12.)*
If one axis balances, the plate is two copies of it. If not, the problem is found in week ~2,
not in the final week. The 1D rig also serves as a fallback deliverable.

### 11.3 Success levels (agree on them with the professor early)

| Level | Achievement                                                          |
| ----- | -------------------------------------------------------------------- |
| 1     | Model, simulation, measured delay, vision working (analysis project) |
| 2     | 1D ball-on-beam balancing                                            |
| 3     | 2D ball balanced at the center (**main goal**)                       |
| 4     | Path following                                                       |
| 5     | LQR / AI comparison                                                  |

---

## 12. Build plan & timeline (~8–10 h/week, total ~8–11 weeks)

| Phase                              | Duration     | Deliverable                                                                                |
| ---------------------------------- | ------------ | ------------------------------------------------------------------------------------------ |
| 1. Vision + serial                 | ~1 week      | Python detects ball in mm; ESP echoes positions; CSV logging                               |
| 2. Delay measurement + simulation  | ~1 week      | Measured latency; Python simulation (double integrator + delay + PID) with candidate gains |
| 3. 1D ball-on-beam (go/no-go)      | ~1–1.5 weeks | One axis balancing on hardware                                                             |
| 4. Mechanical build of plate       | ~1–1.5 weeks | Plate, pivot, servos at 90°, paperclip rods, corner markers                                |
| 5. 2D PID balancing                | ~1.5–2 weeks | Ball held at center; metrics logged                                                        |
| 6. Filtering + advanced control/AI | ~1–2 weeks   | Kalman, LQR, auto-tuning/RL comparison                                                     |
| 7. Path following + optional IoT   | ~0.5–1 week  | Circle tracking, phone target/path                                                         |
| 8. Testing, measurements, report   | ~1 week      | Plots, tables, video, final report                                                         |

---

## 13. Suggested repository structure

```
ball-on-plate/
├── BALL_ON_PLATE_PROJECT.md      # this file
├── firmware/                     # ESP8266 (PlatformIO or Arduino IDE)
│   └── src/main.cpp              # serial protocol, PID x2, servo output, safety
├── laptop/
│   ├── config.json               # HSV ranges, corners, gains, neutrals, port, camera settings
│   ├── calibrate.py              # HSV trackbars, corner capture, save config
│   ├── vision.py                 # detection + perspective transform + filtering
│   ├── link.py                   # serial protocol (send/receive/telemetry)
│   ├── run.py                    # main loop: vision → serial → logging
│   ├── sim/                      # plant model + delay + controllers (PID, LQR, RL)
│   └── analysis/                 # notebooks/scripts: plots, metrics
├── logs/                         # CSV runs
└── docs/                         # report figures, wiring diagram, photos
```

Use **Git** from day one so a working version can always be restored.

---

## 14. Implementation guidance for Claude Code

1. Start with **Phase 1** (vision + serial + logging) and **Phase 2** (simulation) — these need no
   finished mechanics.
2. Every hardware-dependent value (HSV ranges, corner positions, neutral angles, linkage ratio,
   tilt limits, gains, serial port, camera index/resolution) goes into **config**, never hard-coded.
3. Keep the ESP firmware non-blocking and watchdog-safe; implement the safety behaviors
   (tilt clamp, ball-lost → level plate, stop command).
4. Write the simulation so the **same controller code/parameters** can be tested in sim and on
   hardware.
5. Log every run to timestamped CSV; provide a plotting script for position/target/output vs. time.
6. Target platform for the laptop: **Linux**.

## 15. Open questions / TBD

- Exact ESP8266 board model (NodeMCU vs. Wemos D1 mini) and servo model (SG90 vs. MG90).
- Plate size, pivot height, servo arm length, rod attachment distance → linkage ratio.
- Neutral servo angles, max safe tilt.
- Measured loop delay and achievable frame rate of the webcam.
- Ball choice (ping-pong vs. marble) and surface (felt vs. smooth).
- Project deadline and the professor's expectations / approval of the success levels.
