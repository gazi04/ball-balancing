# Ball-on-Beam Balancer (1D) — Implementation Plan / Roadmap

**Scope (decided 2026-12-11): the project is the 1D ball-on-beam only.** No 2D plate will be built; the 1D system is the deliverable submitted for the course.

Sources:
- **D8 below (2026-12-23) — governs the sensing**: the laptop webcam measures the ball, the Uno runs filter → PID → servo. It overrides every "ultrasonic" statement in the older documents.
- `docs/1d-prototype-update.md` (the "1D update") — governs the rest of the design (electronics, firmware rules, decision history). Its §3 mechanics are superseded by the build spec.
- `docs/1d-prototype-build-specs.md` (the "build spec") — **governs the mechanics**: the 1 cm cardboard build and its geometry.
- `docs/ball-balancing-project.md` (the "spec"; § numbers below refer to it) — the original ball-on-plate spec. Still the reference for the ball model (§5), PID design (§7.2–7.4), metrics (§10) and the risk strategy (§11). Its plate, camera and 2D parts are history.

**Guiding principles**

1. **Close the loop as early as possible.** The biggest risk is "everything works but it won't balance" (spec §11). Every phase is ordered to expose that risk sooner.
2. **Measure before tuning.** Sensor noise, update rate, linkage ratio, neutral angle and loop delay are measured, written to config, and used in the simulation. Nothing is guessed in code.
3. **One controller definition, tested in sim and on hardware** (D3: the firmware PID is a port of `controllers.py`, checked by a parity test).
4. **Every phase ends with a gate** (a "done when" check) and a report artifact: a figure, a table or a paragraph. That way the report grows each week instead of being written in the final week.

---

## 0. Current state (2026-12-23)

| Item | Status | Notes |
| --- | --- | --- |
| **Ball sensing: webcam (D8)** | **decided 2026-12-23; camera placement tool ready, rest not built yet** | Waiting on: camera view check (`bb-cam`, `docs/camera-setup.md`), professor's OK. Firmware `M` command on the Uno since 2026-12-24, not tried there yet. Ball tracker `bb-track` written, not tried on the real camera. To do: connect both (step 5), gains for the camera delay (§10) |
| HC-SR04 on the beam | **tested 2026-12-23, failed** | Board, wiring and loop fine (33.3 Hz); the round ball is not measured reliably (`docs/sensor-test.md` §8) |
| Phase 0 (housekeeping) | done | firmware in `firmware/ball_balancing/`, `config.json` at repo root + `config.example.json`, package split, pytest |
| Phase 1 (camera pipeline, logging, link, latency) | done — camera part removed 2026-12-11, **to be brought back for the beam (D8)** | Built when the plan was camera-based. Still useful: `runlog.py`, `link.py` + `FakeESP`, firmware **v0.2** bench commands (`?`, `LED`, `A`, `C`, `SWEEP`, `READY`, µs output), and the **measured camera loop delay** (serial RTT 4.6 ms, camera 81.2 ms, full camera loop 114.5 ms median) — now the delay the beam controller must be designed for |
| Phase 2 (sim + gain study) | done for the **camera loop** (30 fps, 114.5 ms) | `sim/model.py`, `sim/study.py`, `docs/figures/sim_*`. Same plant equation as the beam; must be re-run with beam parameters (Phase 3) |
| Design | decided; scope OK'd by the professor (2026-12-19) | 1D update §3–§5; D1–D6 below; mechanics in `docs/1d-prototype-build-specs.md` (1 cm cardboard) |
| Beam hardware | **put together 2026-12-24** (leg + slot + pin linkage, build spec §6); the servo moves the beam, small adjustments left, beam angles not measured | **Arduino Uno** (D7), SG90, laptop webcam (D8); NodeMCU as fallback board |
| Sensor test report | **done (2026-12-20)**, tested on synthetic runs only | `bb-sensor-report` (`sensor_report.py`): finds the `docs/sensor-test.md` runs by `--note`, grades every check from raw readings, fills the results sheet, suggests `d_center_mm`, range gate and `beam.sim` noise; `--save` writes only those keys |
| Uno firmware port | **runs on the Uno (2026-12-23)**: telemetry 33.3 Hz, 0 % late in most runs, command → reply 3.8 ms median / 7.6 ms max (35 samples). `tests/hw` not run on it yet. Flash 44 %, RAM 746 B (36 %) | `firmware/ball_balancing_uno/`, same protocol as v1.0 (1D update §5.1b); replies via `dtostrf` (byte-identity checked by `tests/hw` `test_replies` on the board). |
| Firmware 1.1 (`I`, `M`) | **written 2026-12-23, on the Uno since 2026-12-24** (`bb-beam` config push all `OK`, servo moves on `A` / `C`; `I 1` / `M` not tried on the board) | Both sketches compile (Uno: flash 46 %, RAM 757 B = 36 %). Both also run on the laptop against `FakeESP` line by line (`tests/test_firmware_host.py`). Open: run `tests/hw` on the Uno |
| Phase 3 (beam sim, `beam` config section) | **done with estimated parameters (2026-12-19); gate PASS** — re-run after Phase 4 measurements | `bb-sim --beam`: Kp 0.0742, Ki 0.01, Kd 0.0413 (in local `config.json` `beam.pid`; **for the ultrasonic delay — not usable with the camera**, D8), settles 0.81 s from +80 mm, delay margin 115 ms, push 200 mm/s → 47 mm / 0.92 s; figures `docs/figures/beam_*`. Config: `beam` section + `beam.sim` estimates |
| Firmware v1.0 | **flashed and bench-tested on the NodeMCU (2026-12-19), no sensor/servo wired**: `tests/hw/test_firmware.py` 23 passed, 1 skipped (enabled loop rate needs the sensor). Loop 30.0 ms, 0 % late; parity `R` vs `BeamLoop` worst 0.00004°; watchdog OK. Finding: a servo write blocks up to one 20 ms PWM frame (ESP8266 core), so SWEEP skips every other sample (stopped only; the control loop should fit — confirm with the sensor) | `firmware/ball_balancing/`: HC-SR04 (interrupt echo timing), range + median + jump gate, PID port, watchdog, all §4 commands. Python twins: `filters.BeamFilter`, `controllers.BeamLoop`, `FakeESP`; replay parity checked against `FakeESP` in tests |
| `bb-beam` logger | **done (2026-12-19)**, tested against FakeESP only | `beam.py`: config push with `OK` check, `telemetry.csv` / `events.csv` / `summary.json` (loop rate, sensor quality) / `plot.png`, live plot, terminal commands; `FakeESP(sensor=...)` sends telemetry. **Calibration helpers done (2026-12-20)**, tested on a simulated ball (`--port fake --plant`) only: `:center`, `:neutral`, `:drift`, `:step`, `:ratio`, `:show`, `:save` (step 2 below) |
| Digital twin | **in progress** (`docs/digital-twin-plan.md`, T1–T16); M1 + M2 (T1–T8) and T9 done 2026-12-20 | M1: golden test; plant split (`ServoChain`, `ball_accel`); `DelayLine` + `FakeESP(clock=...)` + fake ball on the sim physics; `twin.synth_session` (bb-beam-format runs with a known truth). M2 so far: `twin.servo_commands` rebuilds the servo command from flags + events (exact up to `u_deg` rounding); `twin.Twin` / `run_twin` KF on [x, v, b] — on synthetic runs NIS 0.92–0.95, open-loop error `e_H` 2.5–2.8 mm at 0.5 s, ratio +20 % → 2.4–2.9×, 94–96 % of outliers gated; Q tuned by `twin.tune_q` (q_v 0.5, q_b 10). `bb-twin replay <run>` / `bb-twin synth` (twin.csv, twin_summary.json, twin.png). `bb-twin identify <runs> [--save]` fits ratio, neutral, total servo lag, friction (synthetic: ratio ≤ 1.7 %, neutral ≤ 0.22°, lag ≤ 9 ms). Next: T10/T11 on the real beam (needs hardware) |
| Calendar | re-baselined | §5, proposed 2026-12-11. Software for the Dec 20 gate is ready (`bb-beam`); the gate now waits on the camera input (D8) + the build |

---

## 1. Target repository layout

```
ball-balancing/
├── pyproject.toml              # scripts: bb-beam, bb-sim, bb-latency (serial RTT)
├── config.example.json         # committed template; config.json is gitignored
├── firmware/
│   ├── ball_balancing/         # arduino-cli sketch (name must match .ino): v1 = standalone 1D beam controller (ESP8266, fallback)
│   │   ├── ball_balancing.ino
│   │   └── sketch.yaml
│   └── ball_balancing_uno/     # Arduino Uno port of v1, same protocol (first choice since 2026-12-20)
│       ├── ball_balancing_uno.ino
│       └── sketch.yaml
├── src/ball_balancing/
│   ├── config.py               # load / save, defaults (beam section)
│   ├── link.py                 # protocol, reader thread, FakeESP (mirrors firmware)
│   ├── filters.py              # Python twin of the firmware filters: median-of-N, outlier gate, LPF; later Kalman
│   ├── controllers.py          # PID, LQR — pure, no I/O; reference for the firmware port
│   ├── runlog.py               # run folder: CSV + config snapshot + meta
│   ├── beam.py                 # bb-beam: telemetry → CSV, send T/G/N/K/E/S, `:` calibration commands, live plot
│   ├── calib.py                # calibration math (d_center, neutral, sign, linkage ratio) — pure
│   ├── sensor_report.py        # bb-sensor-report: grades the sensor-only test, suggests config
│   ├── twin.py                 # digital twin: synthetic sessions, replay observer, identification (done); thresholds, live monitor (§3.1, planned)
│   ├── latency.py              # serial RTT to the ESP
│   ├── sim/                    # beam model + gain study
│   └── analysis/               # metrics.py, plotting, comparison tables
├── tests/                      # pytest: controllers, filters, protocol, sim (+ golden), metrics, beam, calib, sensor report; hw/ = bench test on the board
├── logs/                       # gitignored; one folder per run
└── docs/                       # spec, 1D update, this plan, report figures, wiring diagram
```

---

## 2. Conventions (fix these once, never change them)

| Quantity | Convention |
| --- | --- |
| Beam frame | 1 axis along the beam. Origin = **pivot** (`x = d − d_center`), **+x = away from the S end** (where the HC-SR04 sat) |
| Units | positions in mm, velocity in mm/s, tilt in **beam degrees**, time in s on the laptop and ms on the ESP |
| Tilt sign | positive tilt = the +x end **down** → ball accelerates toward +x. A `sign` value in config maps this to the servo direction |
| Controller output | beam tilt in degrees, never servo degrees. Servo angle = `neutral + sign · tilt / linkage_ratio`, computed only in the actuator layer |
| Gains | `Kp` deg/mm, `Kd` deg/(mm/s), `Ki` deg/(mm·s) |

---

## 3. Key design decisions

**D1 — Sensing and control run on the ESP (1D update §1, §2.7).** *Sensing part superseded by D8 (2026-12-23); control stays on the board.* An ultrasonic sensor on the beam is read by the ESP; filtering, PID and servo output all run there. The laptop is optional: logging, setpoint and gains over serial. Once configured, the rig balances without the laptop (ESP powered from any USB source).

**D2 — Fixed-rate loop on the ESP.** The loop runs at the sensor rate (30–40 Hz, period ≥ 25 ms so echoes die out), scheduled with `micros()`, no `delay()`. `dt` is the measured sample interval. The echo wait has a timeout (≈ 25 ms) and never blocks longer than one period. A **200 ms watchdog** on **valid sensor readings** levels the beam. WiFi off.

**D3 — `controllers.py` stays the reference; the C++ PID is a line-by-line port.** Same structure (derivative on measurement, first-order velocity filter `d_cutoff_hz`, `i_zone`, `i_max`, tilt clamp), so the sim gains transfer. Firmware filters (median-of-N, outlier gate, low-pass) get a Python twin in `filters.py` that the sim also uses. **Parity test:** replay a logged distance sequence through the firmware (`R` command while stopped) and through `filters.py` + `PID`; tolerance 0.01°.

**D4 — One sketch.** `firmware/ball_balancing/` evolves from the v0.2 bench firmware into the v1 beam controller. The bench commands `A`, `C`, `SWEEP` stay, allowed only while stopped; `?` stays. The camera-era `LED` command and the 2D `P`/`L` echo are removed. Done in v1.0 (2026-12-11). `FakeESP` in `link.py` is updated with it (CLAUDE.md sync rule).

**D5 — Firmware toolchain:** arduino-cli, FQBN `esp8266:esp8266:nodemcuv2`.
`arduino-cli compile firmware/ball_balancing` / `arduino-cli upload -p /dev/ttyUSB0 firmware/ball_balancing`.
Uno (2026-12-20): FQBN `arduino:avr:uno` (`arduino-cli core install arduino:avr`),
`arduino-cli compile firmware/ball_balancing_uno` / `arduino-cli upload -p /dev/ttyUSB0 firmware/ball_balancing_uno` (the Uno in use is a CH340 clone on `/dev/ttyUSB0`; a genuine Uno is `/dev/ttyACM0`).

**D7 — Arduino Uno first, ESP8266 as fallback (2026-12-20).** The HC-SR04 is a 5 V part; on the Uno it connects directly, with no divider that could fail and put 5 V on an ESP pin. WiFi is not used anyway. The Uno port is a **second sketch with the same protocol** (1D update §5.1b), so the laptop side does not change. The ESP sketch stays as it is. **Sync rule:** a change to the protocol, filter or PID goes into both sketches and `FakeESP` together. If the Uno results are bad for board reasons (loop rate, ISR jitter in the noise, resets), switch back to the ESP + divider.

**D6 — Digital twin for optimization and monitoring.** The beam model (`sim/model.py`: ball, servo lag/rate/deadband, delay, sensor noise), once calibrated with measured data (Phase 4), is the system's digital twin. Used **offline** to optimise gains and compare controllers (Phase 6), and **online** to monitor the real beam: the laptop steps the twin with the ESP's telemetry and compares prediction with measurement (Phase 6b). It runs on the laptop only; the ESP control loop does not depend on it.

**D8 — The laptop webcam measures the ball; the Uno keeps the control (2026-12-23).**

*Why:* the HC-SR04 does not measure the round ball reliably, with 28 mm and 36 mm balls, with and without rails (`docs/sensor-test.md` §8). The webcam needs no purchase, its tracking code is in git history, and its delay is already measured.

```
webcam (30 fps) → laptop: find ball, pixel → mm → "M <pos_mm>" ──USB──► Uno: filter → PID → servo
                                                 ◄── "D ..." telemetry ──
```

- **Split:** the camera replaces only the sensor. Filter, PID, tilt clamp, `E`/`S` and watchdog stay in the firmware; D3 (parity) and D7 (Uno first, sketches in sync) still hold. The laptop is now **required** for balancing.
- **Command (firmware 1.1, written 2026-12-23): `M <pos_mm>`** = ball centre along the channel, measured from the S end; −1 = ball not found. It takes the place of the echo reading, so `x = pos − d_center`, range gate, `D` telemetry, calibration helpers and logs keep their meaning. One control step per `M`, answered by its `D` line; `dt` from the Uno's `micros()`. **`I <0|1>`** chooses the source (0 = HC-SR04, at boot; 1 = camera, no trigger), only while stopped; `bb-beam` sends it from `beam.source`. Without an `M` for 75 ms the board takes a −1 sample itself (flag 32 = silent; one lost frame is 66 ms and does not count). No frame time in `M`: in simulation the arrival time was as good up to 10 ms of jitter (October webcam: 2 ms).
- **Fixed with it:** after a ball loss the median still held old positions, so a ball put back 15 mm off centre gave a 7.6° kick (position alone: 0.55°). The watchdog now clears filter, PID and time counter (0.6°), for both sources.
- **Before switching `beam.source` to `camera`:** the camera gives the ball *centre*, the HC-SR04 gave its surface: raise `filter.max_mm` above ~270 and set `d_center_mm` to the pivot position (~130).
- **Safety:** no accepted position for 200 ms → level (checked on every loop pass, ~201 ms in the laptop build). The Uno only sees when a message arrives, not how old the image is, so the laptop must send each frame once, always the newest, and never repeat an old position.
- **Serial load:** an `M` line takes < 1 ms at 115200 baud, the `D` reply ≈ 4 ms, per 33 ms frame.
- **Gains:** design for ≈ 120 ms loop delay (114.5 ms measured in October with the ESP + processing; **re-measure with the Uno**). Simulation of the beam (solid ball in the V, 30 Hz, noise 1 mm, 2 % lost frames, median 3, +50 mm start, 8 seeds; settling time):

  | Loop delay | Camera gains (`pid`: 0.0367 / 0.01 / 0.029) | Ultrasonic gains (`beam.pid`: 0.0742 / 0.01 / 0.0413) |
  | --- | --- | --- |
  | 120 ms | 0.98 s | 4.1 s, large swings |
  | 150 ms | 0.97 s | unstable (1 of 8 settles) |
  | 180 ms | 0.97 s | unstable |
  | 210 ms | 3.6 s | unstable |

  The camera gains also settle at 120–150 ms with the linkage ratio ±30 % off. **`beam.pid` must be replaced before the first `E` with the camera.** Without the median filter the margin is larger (1.00 s at 210 ms): prefer median 1 if the tracker has no outliers.
- **Conditions still open:** the ball is visible along the whole channel (the V walls may hide it: look down into the channel), the ball stands out in colour, the professor agrees.
- **Fallback:** Sharp GP2Y0A41SK0F (infrared, 4–30 cm, analog pin), then VL53L4CD / VL53L0X.

### 3.1 Digital twin — data path and design

> With the camera (D8) the "sensor" in the diagram is the laptop's `M` line. `t_ms` is then the time the position **arrived**, not when the image was taken: the measurement is ≈ 80 ms old, and the twin must include that (`docs/digital-twin-plan.md` §1).

Implementation plan, design decisions and task tracker: **`docs/digital-twin-plan.md`**.

```
ESP loop (30–40 Hz)                      Laptop (Python)
 sensor → filter → PID → servo
        │
        └─ "D t_ms dist x v u flags" ──USB serial──► link.py reader thread
                                                        │
                                                        ▼
                                  twin.py: step model with u over dt = Δt_ms
                                           predict x̂  →  residual r = x − x̂
                                           correct x̂ toward x (observer)
                                                        │
                                       ┌────────────────┼──────────────────┐
                                       ▼                ▼                  ▼
                                  live plot      run CSV (x, x̂, r)   warning if residual
                                  x vs x̂                              over threshold
```

- **Transport:** the existing USB serial link and the `D` telemetry line (§4), one line per control loop. No extra firmware work. Serial one-way ≈ 2 ms (RTT 4.6 ms measured), small next to the 25–30 ms loop period; 40 Hz × ~40 chars ≈ 15 % of 115200 baud. **No WiFi** (jitter, disturbs the single-core ESP).
- **Time base:** the ESP's `t_ms` is the true sample time; `dt` = difference of consecutive `t_ms`. Laptop arrival times (USB jitter) are logged but not used for the model. A gap in `t_ms` (dropped line) is integrated over its real length.
- **Input:** the twin is driven by the ESP's **actual command `u_deg`**, not by its own copy of the controller, so it models the plant only (beam, servo, delay) and controller bugs can't hide plant faults.
- **Sync:** each step the twin predicts one sample ahead, then corrects its state toward the measurement (fixed-gain observer or Kalman update, `filters.py`). Without this, small model errors accumulate and the twin drifts away. Residual = **one-step prediction error before the correction**. Optional second view: open-loop windows (reset every N s) for a longer-horizon residual that shows slow drift better.
- **Monitoring:** sliding-window RMS of the residual vs a threshold learned from healthy runs (e.g. mean + 3σ). Optionally estimate a slowly varying tilt offset / linkage gain online (RLS): a moving offset means the neutral drifted or the cardboard sagged. Output: live plot, residual and estimates in the run CSV, a console warning. Diagnostic only; it never commands the beam.
- **Replay:** the same `twin.py` runs on a logged CSV, so monitoring is developed and tested without hardware, including **fault injection** (e.g. change the linkage ratio or add an offset in simulated data and check the detector fires).
- **Optimization:** gains are tuned on the calibrated twin (auto-tuned PID, LQR weights) and validated on the hardware; logged runs can re-identify the twin's parameters when the hardware changes.
- **Validity:** the twin is only as good as its calibration. The Phase 4 sim-vs-real overlay is its validation; report the residual on healthy runs as the twin's accuracy.

---

## 4. Serial protocol v1 (1D beam) — implemented in firmware v1.0, camera input in v1.1

ASCII, `\n`-terminated, 115200 baud. The `.ino` header is the authoritative command list; `FakeESP` in `link.py` mirrors it. Firmware boots **stopped** with compiled-in defaults (gains 0.028/0/0.028, tilt_max 5°, ratio 0.15, sign +1, neutral 90°, d_center 150 mm, median 3, jump 50 mm, range 20–400 mm, period 30 ms); `bb-beam` sends `S`, then `I`, `N`, `K`, `F`, `G`, `T` from the `beam` config on connect (`link.beam_commands`, every reply must be `OK`), so config stays the single source of truth (no EEPROM). These defaults are generic fallbacks, **not** the build's values: `d_center` 150 mm and the 20–400 mm range gate do not match the 1 cm cardboard beam (expected d_center ≈ 100–110 mm, readings ≈ 40–260 mm); the `beam` config values of Phase 3 step 1 replace them. Balancing needs `E` (decided 2026-12-11: no autostart).

| Laptop → ESP | Meaning |
| --- | --- |
| `T <x_mm>` | setpoint (default 0 = pivot) |
| `G <kp> <ki> <kd> [<d_cutoff_hz> <i_max_deg> <i_zone_mm>]` | gains (+ optional PID filter / anti-windup settings) |
| `N <deg>` | neutral servo angle (servo moves there if stopped) |
| `K <ratio> <sign> <tilt_max> <d_center_mm>` | actuator + sensor geometry |
| `F <median_n> <jump_mm> <min_mm> <max_mm> <period_ms>` | filter settings and loop period (median 1–7, period 25–100 ms); resets the filter |
| `E` / `S` | enable / stop (stop = neutral, filter + PID reset) |
| `A <deg>` | raw servo angle — only when stopped |
| `C` | servo to 90° (horn fitting) — only when stopped |
| `SWEEP` | neutral ±30° and back, non-blocking, `OK SWEEP` when done — only when stopped |
| `R <dist_mm> [<dt_ms>]` | replay one sample through a **separate** filter + PID instance → `RD` — only when stopped (parity test) |
| `M <pos_mm>` | ball position from the camera, mm from the S end, −1 = not found; one control step, answered by `D` (firmware 1.1) |
| `I <source>` | 0 = HC-SR04 (at boot), 1 = camera (`M`); resets filter + PID — only when stopped (firmware 1.1) |
| `?` | ping → `PONG <t_ms> <ver>` |

| ESP → laptop | Meaning |
| --- | --- |
| `READY <fw_version>` | at boot; the laptop waits for it and warns on a version mismatch |
| `D <t_ms> <dist_mm> <x_mm> <v_mm_s> <u_deg> <flags>` | every sample, also while stopped (sensor characterisation). `dist_mm` raw (−1 = no echo); `x`, `v`, `u` = last accepted values |
| `RD <dist_mm> <x_mm> <v_mm_s> <u_deg> <flags>` | reply to `R` |
| `OK <cmd> …` | acknowledgement, echoing the applied values |
| `ERR busy: <cmd>` / `ERR bad: <line>` / `ERR unknown: <line>` / `ERR source: M` | calibration command or `I` while enabled / bad arguments / unknown command / `M` while the source is the HC-SR04 (also after an unexpected board reset) |

`flags` bits: 1 invalid reading, 2 outlier rejected, 4 tilt clamped, 8 watchdog (no accepted reading for 200 ms → neutral), 16 enabled (`u` is applied to the servo only when this bit is set; while stopped it is computed for the log but not applied), 32 silent (camera source: no `M` arrived). The watchdog also clears filter + PID.

Implementation notes: echo timed by a pin-change interrupt (no `pulseIn`), 25 ms echo timeout, sample scheduled with `micros()`; telemetry is dropped rather than blocking when the TX buffer is full; WiFi off at boot. dt for the PID accumulates over rejected readings (same in `BeamLoop`).

---

## 5. Phases and calendar

Hours assume ~8–10 h/week. Critical path (D8): **camera sees the whole channel → `M` input + tracker → calibration → Phase 4 closed loop → Phase 7 final runs**. Phases 5–6b are scope that can shrink (6b first).

**Calendar (proposed 2026-12-11; deadline 2027-01-26).** The original Oct calendar (1D gate Nov 22, 2D gate Dec 13) is void after the redesign and the 1D-only decision.

| Dates | Work | Gate |
| --- | --- | --- |
| Dec 11 – Dec 20 | Buy sensor; build the cardboard beam. Phase 3 beam sim. Phase 4 step 1 (sensor firmware + `bb-beam`); characterise the sensor | **sensor characterised, beam built (Dec 20)** |
| Dec 21 – Jan 3 | Holidays, reduced capacity. Sensor test failed Dec 23 → camera (D8): view check, `M` command, tracker, delay re-measured, gains. Phase 4: calibration, close the loop, tune | **1D balancing (Jan 3)** — tag `v1-balancing` |
| Jan 4 – Jan 10 | Phase 5 setpoint tracking; sim-vs-real overlay; Kalman | tracking logged |
| Jan 11 – Jan 17 | Phase 6 comparison (LQR, auto-tuned PID on the twin); Phase 6b twin monitoring if time; Phase 7 final runs, video, figures | config frozen |
| Jan 18 – Jan 25 | Report polish only | **submit Jan 26** |

If the camera input or the build is late, work against `FakeESP` and the sim first; the 1D gate then slips into Jan 4–10 and Phase 6 runs in sim only.

### Phase 0 — Housekeeping (done)
Repo layout, config at repo root, pytest, first commits.

### Phase 1 — Camera pipeline, logging, link, latency (done; camera part removed, returns with D8)
Camera lock + newest-frame capture, `runlog.py`, `link.py` + `FakeESP`, firmware v0.2, `bb-latency`. Results kept for the report: **camera loop 114.5 ms median** (camera 81.2 ms, serial RTT 4.6 ms) vs the ultrasonic loop (sensor period + servo onset, measured in Phase 4). This comparison was the reason for trying the ultrasonic sensor. The camera code (`camera.py`, `vision.py`, `run.py`, `calibrate.py`, camera modes of `bb-latency`) and opencv were removed on 2026-12-11 (commit `0e476ca`; last version: `git show 0e476ca^:src/ball_balancing/vision.py`); they remain in git history, the results remain in `config.json` (`latency_ms`), `logs/` and `docs/figures/`.

### Phase 2 — Simulation and gain design for the camera loop (done)
Plant `ẍ = k_b·g·sin θ`, servo lag/rate/deadband/resolution, pure delay, noise, vectorised gain study, figures `docs/figures/sim_*`. The loop-shaping table (PD on `k_b/s²`, ω_c ≈ 3 rad/s → Kp ≈ Kd ≈ 0.028) and the delay-margin study carry over to the beam with new parameters.

### Phase 3 — Beam simulation (1D update §5.2, §6)
> Results below are for the **ultrasonic** loop. With the camera (D8) re-run with ≈ 120 ms delay, 30 Hz and camera noise; first numbers in D8.

**Status (2026-12-19): done with estimates, gate PASS.** `sim.model.simulate_beam` runs the firmware twin `controllers.BeamLoop` (array-capable `BeamFilter` + PID, same class as the parity tests) on the shared plant: 33 Hz sampling, 5 ms delay estimate + 20 ms servo PWM frame (measured), noise 2 mm, 3 % outliers (uniform 0–400 mm), 2 % dropouts, travel −70 … +150 mm, ±10° ear limit. Results (`bb-sim --beam`, `logs/*_sim-beam/summary.json`): robust gains Kp 0.0742 / Ki 0.01 / Kd 0.0413, settle 0.81 s, robust with +30 ms and linkage ±30 %, the chosen gains stay stable up to 120 ms of delay (115 ms margin over the 5 ms estimate). Camera comparison (`beam_delay_margin.png`): the camera loop already spends 120 ms on delay; its slower gains tolerate 250 ms (130 ms margin). The beam's gain is speed: 0.81 s settling vs 1.10 s for the camera gains, and the best any gains can do is ≈ 0.6 s at the beam's delay vs ≈ 0.85 s at the camera's. Median 3 vs 1: 25/25 vs 19/25 noise×outlier cases settle (σ 0–8 mm × 0–20 %); σ 8 mm is the limit. **Risk for Phase 4:** at σ 2 mm the tilt jitters 1.0° RMS (≈ 7° servo) — watch for servo chatter; levers: lower `d_cutoff_hz`, smaller Kd, Kalman (Phase 6). Re-run with measured σ / outlier rate / τ / ratio before tuning on hardware.

1. Config: a `beam` section (**done 2026-12-19**; `DEFAULT_CONFIG["beam"]`, pushed by `link.beam_commands`; beam sim parameters are added with step 2) — sensor rate, `d_center_mm`, travel, linkage ratio, ball, noise model, filter settings, and the beam `pid` block. The camera-era `sim`/`pid`/`latency_ms` values stay as they are (report comparison). Starting values from `docs/1d-prototype-build-specs.md` §5–§6 (all TBD until measured):

   | Key | Start value | Reason |
   | --- | --- | --- |
   | travel | **−70 … +136 mm** (asymmetric; +150 before 2026-12-22) | ball centre 6–26.6 cm from the sensor front, pivot ≈ 13 cm from it (balance point, TBD) |
   | `d_center_mm` | ≈ 116 mm | distance to the ball surface with the ball at the pivot ≈ 130 mm − ball radius; calibrated in Phase 4 |
   | filter range gate | **30–265 mm** | expected readings ≈ 46–252 mm, far barrier ≈ 280 mm must be rejected; tighter than the firmware fallback 20–400 mm so more bad echoes are rejected |
   | `tilt_max_deg` | **≤ 8°** | beam hits the ear tops at ≈ ±10°; leave margin. **Linkage as built (2026-12-24): ≤ 4°**, ±35° of servo (the camera-era `pid.tilt_max_deg` = 10 is not used for the beam) |
   | `linkage_ratio` | ≈ 0.115 (was 0.13–0.19) | arm 1.5 cm / leg **~13 cm** from the pivot (build spec §6, 2026-12-24); measure. Config still has 0.15 |
   | `sign` | from the sign check | the leg is on the far (+x) side: leg up → far end up = **negative** tilt (Phase 4 step 2.3) |
2. `sim/model.py`: sampling at 30–40 Hz; loop delay ≈ sensor period + servo onset (first estimate 30–50 ms, replaced by the Phase 4 step test); **noise = Gaussian few mm + outlier spikes / dropouts** at a configurable rate; end stops at the (asymmetric) travel limits.
3. `filters.py`: median-of-N, jump/range gate, low-pass. The sim passes samples through these before the PID, as the firmware does (D3).
4. Gain study for the beam: gain map, delay margin, **noise/outlier sensitivity** (noise is the main 1D risk, not delay). Plot camera loop vs ultrasonic loop stability margins side by side.
- **Done when:** beam gains in config; figures `docs/figures/beam_*`; stable with delay + 30 ms margin at the assumed outlier rate.

### Phase 4 — Build, firmware, closed loop (go/no-go, main goal)
> **Changed by D8:** step 1 was done with the HC-SR04 on 2026-12-23 and **failed**; it is replaced by step 1b. From step 2 on the plan holds, with "sensor reading" = camera position. Wiring: servo D9 only; D2/D4 stay free for the HC-SR04.

**Hardware (build spec, 1D update §4):** sensor **HC-SR04** (chosen; ECHO direct on the Uno, 1 kΩ/2 kΩ divider only on the ESP; fallback sensor: VL53L0X); build per the build spec §3–§6, horn set with `C` before fitting; mechanical checks of build spec §6 before any closed loop. Wiring (**Uno, first choice, D7**): servo D9, TRIG D4, ECHO D2, HC-SR04 direct (no divider); ESP fallback: servo D1, TRIG D5, ECHO D6 with the divider. Servo on a separate 5 V ≥ 2 A, common GND, 470–1000 µF near the servo. Sensor-only test (step 1): HC-SR04 on the Uno's own 5V, nothing else (`docs/sensor-test.md`).

1. **Firmware step 1 — sensor only** (servo stopped): non-blocking read, median, outlier/range gate, `D` telemetry. `bb-beam` logs to a run folder. **Procedure: `docs/sensor-test.md`** (Uno + HC-SR04 only, wiring, marks, runs, pass/fail, what goes into config).
   - **Sensor characterisation:** ball still at 3–5 positions → noise σ, outlier rate, usable range, real update rate. Ball choice (40 mm vs 50–60 mm) is decided here. Numbers go into config and the Phase 3 sim.
   - **Rail-echo check:** the sensor sits only ~1.6 cm above the rail tops, and the HC-SR04 cone (≈ ±15°) reaches the rails at long range. Log with **no ball** (must read the far end cap or no echo, never a short rail distance) and with the ball at the far end (~260 mm). If the rails echo: tilt the sensor up slightly, raise it, narrow the gate, or switch to the VL53L0X.
   **1b. Camera input (D8):**
   - **View check** with `bb-cam` (`docs/camera-setup.md`): ball visible along the whole channel, colour stands out. The camera must not move relative to the base (`bb-cam --check` before each session).
   - Ball detection and pixel → mm with `bb-track`: straight line through ≥ 3 measured ball places, largest error ≤ 3 mm; check at the P1–P6 marks, error ≤ 5 mm. The beam tilts, so check the error at both tilt limits too: a fixed map is off by ≈ 0.6 mm per degree (≈ 5 mm at 8°, geometry model); not corrected, because it disappears when the beam is level and does not change settling at 120 ms delay (simulation; `docs/ball-tracking.md` §5).
   - `M` command in both sketches + `FakeESP`; unit tests, then `tests/hw` on the Uno.
   - Measure: noise σ and lost frames with the ball still at the marks; real frame rate; loop delay (camera → servo) again with the Uno.
   - New gains from the beam sim with those numbers → `beam.pid`.
2. **Calibration sequence**, always in this order (saved to config, pushed with `N`/`K`). In `bb-beam`, firmware stopped: `:center` (1) → `:step 5` + `:step -5` (3 + 4: sign and ratio from the ball's acceleration; the pair also gives a neutral estimate) → `:neutral <deg>` / `:drift` until the drift is tiny (2) → `:center` again if neutral moved a lot → `:save`. `:ratio <servo> <beam>` takes an inclinometer reading instead. Practise with `uv run bb-beam --port fake --plant` (`:place 0` resets the fake ball):
   1. `d_center_mm` (ball resting at the pivot, beam held level)
   2. neutral angle (`A` while stopped; the ball at the centre doesn't roll)
   3. sign check (open loop: tilt +2°, `x` must increase). Geometry check: the leg is ~13 cm out on the far (+x) side, so +tilt (far end down) must **pull the leg down**; if the servo raises the leg for +tilt, set `sign = −1`
   4. linkage ratio (servo ±10°, beam angle with a phone inclinometer, or from the ball's acceleration `a = k_b·g·θ`)
   5. servo step test (onset + τ → loop delay ≈ sensor period + onset), timed from the sensor reading of a ball held against the far end stop, or reuse the Oct servo τ.
3. **Firmware step 2 — control (v1):** PID port (D3), tilt → servo, clamp, watchdog, `E`/`S`/`T`/`G`/`N`/`K`/`R`. **Parity test** before closing the loop.
4. Close the loop with the camera gains (step 1b, not the Phase 3 ultrasonic ones); start at 50 % Kp/Kd and raise.
5. **Calibrate the digital twin (D6):** update the model with the measured τ, ratio, noise and outliers; check the **sim-vs-real overlay** for the same setpoint step. If they disagree, fix the model before tuning further. The overlay is the twin's validation for the report.
6. **Report artifact:** step response real vs sim, disturbance recovery, sensor noise histogram, loop-timing histogram.
- **Done when:** ball held within ±10 mm of the target for ≥ 30 s, and recovers from a finger push in < 3 s, three runs in a row. Tag `v1-balancing`.
- **No-go plan:**
  - (a) noise: longer median, stronger velocity filter, larger/heavier ball, Sharp GP2Y0A41SK0F instead of the camera (D8 fallback)
  - (b) small Kalman filter on the ESP (pull forward from Phase 6)
  - (c) slow the plant: heavier ball, smaller tilt_max
  - (d) mechanics: pin/slot play, straw–saddle joint, beam flex (laminate more / shorten).
  If it still fails, the result is "model + simulation + partial 1D", reported honestly with the stability boundaries from Phases 2–3.

### Phase 5 — Setpoint tracking (replaces 2D path following)
- Travel is asymmetric (≈ −70 … +136 mm, to be re-measured without the HC-SR04), so targets must stay ≥ 20 mm inside the measured limits: setpoint steps to −40 and +40 … +100 mm, and trajectories: sine (amplitude ≤ 40 mm around the pivot, or larger around a +x offset; period 4–10 s), square/staircase. Generated on the laptop (`T` stream) or in firmware.
- **Feed-forward** from the trajectory's acceleration (`θ_ff = a_target / (k_b·g)`), with and without, to show the tracking-lag reduction.
- **Done when:** tracking error (mean/max) logged with and without feed-forward.

### Phase 6 — Estimation and controller comparison (Level 4)
- `filters.py`: constant-velocity Kalman filter (Q, R from the logged noise); port to firmware if it helps.
- `controllers.LQR` on spec §5.4 discretised at the sensor rate. Pick Q/R so ω_c matches the tuned PID, for a fair comparison.
- **Auto-tuned PID:** optimise (Kp, Ki, Kd) against ITAE on the calibrated digital twin (D6); validate on hardware. RL is a stretch goal.
- **Benchmark protocol:** the same 4 start positions inside the measured travel (e.g. −40, +40, +80, +120 mm; travel is asymmetric), 5 repetitions each, the same disturbance (ball released from a fixed point / tap at a marked spot), the same ball and config snapshot.
- Controllers in firmware: each needs a firmware port + parity test; if time is short, the comparison runs in sim with the identified model and only PID / PID+Kalman on hardware.
- **Done when:** comparison table (§6 metrics, mean ± std).

### Phase 6b — Digital twin monitoring (Level 5, optional; §3.1)
1. `twin.py` in **replay** mode on logged runs: one-step residual, threshold from healthy runs.
2. Fault injection in replay/sim (linkage ratio −20 %, tilt offset +1°, extra delay): detector must fire, false-alarm rate on healthy runs ≈ 0.
3. **Live** mode in `bb-beam`: twin stepped per `D` line, live plot of x vs x̂ and residual, warning on threshold.
4. Real fault test: e.g. shift the neutral angle by a few degrees or add weight at one beam end while balancing; record detection time.
- **Done when:** residual statistics on healthy runs and detection times for the injected/real faults are logged.

### Phase 7 — Final measurements and report
- Re-run the benchmark from a frozen config and tagged commit. Video, wiring diagram, photos of the build.
- The report is assembled from the per-phase artifacts; the final week is for polish, not first drafts.

---

## 6. Metric definitions (implemented in `analysis/metrics.py`)

All thresholds live in config. The defaults are:

| Metric | Definition |
| --- | --- |
| Settling time | first t after which \|e\| stays < **10 mm** for the rest of the window |
| Overshoot | max position past the target along the step direction (mm) |
| Steady-state error | mean \|e\| over the final 10 s after settling |
| Disturbance recovery | time from the push (peak \|e\|) back inside the 10 mm band |
| Tracking error | mean and max \|e\| over 3 full periods, after the first period |
| Loop delay | camera → servo onset, measured with the Uno (D8); ultrasonic loop (sensor period + servo onset) for comparison |
| Loop rate | achieved Hz and the fraction of periods > 1.5 × nominal (from `D` timestamps) |
| Sensor quality | noise σ, outlier rate, invalid-reading rate |
| Control effort | RMS tilt and the fraction of time spent at the clamp |
| Twin accuracy | RMS of the one-step residual `x − x̂` on healthy runs (mm) |
| Fault detection | time from fault onset to warning; false alarms per minute on healthy runs |

---

## 7. Testing strategy

- **Unit tests (pytest):** PID properties (anti-windup, no derivative kick), filters (median, outlier gate, LPF; Kalman on synthetic data), protocol encode/decode against `FakeESP`, metrics on synthetic signals, sim sanity.
- **Integration without hardware:** `bb-beam` against `FakeESP` (which can feed simulated distances).
- **Firmware tests:** a scripted serial session (`tests/hw/test_firmware.py`, run manually): every command's `OK`/`ERR`, watchdog levelling after 200 ms of invalid readings, `A`/`C`/`SWEEP`/`R` rejected while enabled.
- **Parity test:** Python filters + PID vs firmware on a recorded sequence (D3).
- **Twin tests:** replay of simulated data with known parameters gives a near-zero residual; injected faults (ratio, offset, delay) raise it above the threshold.

---

## 8. Cross-cutting rules

- **No hard-coded hardware values.** Port, pins, neutral, linkage ratio, sign, tilt_max, `d_center`, filter settings, gains, setpoints and metric thresholds go in `config.json` (pushed to the ESP over serial; firmware defaults only as a fallback).
- **Controller logic stays pure** (`update(measurement, dt) -> tilt`), no I/O.
- **Firmware safety is always on:** tilt clamp, watchdog (no valid reading for 200 ms → level), `S` → level and disabled, calibration commands only while stopped, no `delay()` in the control path, `yield()` in loops.
- **Every run is reproducible:** CSV + config snapshot + git hash + notes. Never tune without logging.
- **Git:** commit small; tag working states (`p4-sensor`, `v1-balancing`, …).

---

## 9. Risks and mitigations

| Risk | Early signal | Mitigation |
| --- | --- | --- |
| Camera can't see the ball along the whole channel (V walls hide it) | view check fails | Camera higher, looking down into the channel; USB webcam or phone above; Sharp sensor (D8) |
| Camera delay larger than designed for | delay re-measurement > 150 ms; slow growing swings | Fixed exposure, newest frame only, median 1, gains from the measured delay |
| Light changes or ball colour close to cardboard | lost frames in the still-ball log | Bright ball, plain channel lining, fixed exposure / white balance, constant lighting |
| Camera or base moved after calibration | constant position error | Fix both, re-check two marks before each session |
| Laptop stalls or the link drops while balancing | gaps in `t_ms`, watchdog flag | 200 ms watchdog levels the beam |
| Ultrasonic noise / outliers on a round ball — **happened 2026-12-23** | ball lost beyond 10–15 cm, distances 45–90 mm too long | Switched to the camera (D8) |
| Echoes off the rails (sensor ~1.6 cm above the rail tops) | short readings with no ball / ball far away | Rail-echo check in Phase 4 step 1; tilt or raise the sensor, tighter range gate, VL53L0X |
| Ultrasonic blocks the loop | period jitter in `D` timestamps | Echo timeout ≈ 25 ms or interrupt-driven timing; never wait longer than one period |
| Won't balance late | — | 1D gate Jan 3 with the predefined no-go plan (Phase 4) |
| Sim doesn't match reality | overlay mismatch | Identify τ, ratio, noise from logs before tuning |
| Cardboard flex / wear / humidity | step response changes between days; beam sags | Laminate 2–3 layers, short beam, plastic slot plate, re-calibrate each session |
| Pivot shifts (straw–saddle) | offset that changes during motion | Saddle glued + taped (1D update §2.10); check before each run |
| Mechanical play | dead zone in the step test | Pin snug in arm hole and slot, firm servo mount |
| Servo quantisation limit cycle | small steady oscillation | `writeMicroseconds`, model quantisation in the sim |
| Sign error | ball runs away immediately | Mandatory open-loop sign check |
| 5 V HC-SR04 ECHO into an ESP pin | — (damage) | Uno first (D7, 5 V native); on the ESP: HC-SR04P, or 1 kΩ/2 kΩ divider on ECHO |
| Uno and ESP sketches drift apart | replay parity or bench test fails on one board | D7 sync rule; run `tests/hw` on the board in use after each firmware change |
| Uno too tight (2 KB RAM) or ISR jitter | compile RAM warning; extra mm noise vs the ESP | `F()` strings, fixed buffers; fall back to the ESP (D7) |
| ESP resets under servo load | `READY` mid-run | Separate 5 V, cap, common GND, avoid GPIO0/2/15 |
| Sensor delivery over the holidays | not arrived by ~Dec 18 | Order now; firmware vs `FakeESP` + sim first; VL53L0X / HC-SR04 as alternatives |
| Twin false alarms | warnings on healthy runs | Threshold from healthy-run statistics; re-calibrate the twin after hardware changes; residual is advisory only |
| Time overrun | gates slip > 3 days | Drop Phase 6b, cut Phase 6 to sim-only, then Phase 5 to steps only |

---

## 10. Next actions (as of 2026-12-23, camera — D8)

1. **Camera position:** tool `bb-cam` and guide `docs/camera-setup.md` written 2026-12-23, tested on synthetic pictures only. **NOT DONE:** placing the laptop, drawing the marks and getting a `bb-cam` PASS on the finished build (checklist at the top of the guide).
2. **Professor's OK** for camera sensing, with the control still on the Arduino.
3. Mechanics: take the HC-SR04 off, near stopper at that end, re-measure clear length and travel, find the balance point again. Linkage built 2026-12-24: finish the small adjustments, measure beam angle vs servo angle (`A 55` … `A 125`), then set `linkage_ratio`, `neutral_deg`, `sign` and `tilt_max_deg` (≤ 4°) and re-check the gains.
4. Firmware 1.1 (`I`, `M`): written and tested on the laptop 2026-12-23, flashed on the Uno 2026-12-24 (`bb-beam` refuses firmware 1.0 now). **NOT DONE:** the board tests, step 6.
5. Tracker `bb-track` (`docs/ball-tracking.md`): written 2026-12-23, tested on synthetic pictures only. **NOT DONE:** calibrate it on the real camera (needs the `bb-cam` PASS of item 1). Then: laptop sends `M` to the Uno (servo off first).
6. Run `BB_PORT=/dev/ttyUSB0 uv run pytest tests/hw -v -s` on the Uno with the linkage pin out (replay parity, servo, watchdog, 300 camera positions at 30 Hz).
7. Measure camera noise, frame rate and loop delay with the Uno → beam sim → new `beam.pid`.
8. Calibration sequence (Phase 4 step 2), then close the loop at 50 % gains.

### Earlier list (2026-12-20, ultrasonic — superseded)

Done 2026-12-19: firmware v1.0 bench test (board only), `beam` config section, `bb-beam`.

**Software (no hardware needed)**
1. ~~Phase 3 beam sim~~ done 2026-12-19 (estimates; gate PASS). After sensor characterisation: put measured σ / outlier / dropout rates into `config.json` `beam.sim` and re-run `uv run bb-sim --beam --save`.
2. ~~Uno port (D7)~~ written and compiled 2026-12-20 (RAM 36 %); needs `arduino-cli core install arduino:avr` + `arduino-cli lib install Servo`.

**Hardware**
3. Finish the prototype build (build spec); wire the HC-SR04 **directly to the Uno** (TRIG D4, ECHO D2) and the servo on D9 (rod unhooked). Fallback: ESP with ECHO through the divider.
4. Run `BB_PORT=/dev/ttyUSB0 uv run pytest tests/hw -v -s` on the Uno: replay parity, servo moves on `A`/`C`/`SWEEP`, sensor report, enabled loop rate with servo writes.
5. First real `bb-beam` run: `uv run bb-beam --no-plot --seconds 10` (all `OK`, ~33 Hz).
6. Sensor characterisation (Phase 4 step 1) per **`docs/sensor-test.md`**, graded by `uv run bb-sensor-report` (written 2026-12-20, tested on synthetic runs): Uno + HC-SR04 only (no servo), ball still at 6 marks, empty-beam rail-echo check, slow roll. Measured σ / outlier rate replace the sim's estimates.

## 11. Open items

- [x] Professor's OK for the **1D-only scope** and the ultrasonic sensor (confirmed 2026-12-19)
- [ ] **Professor's OK for the change to camera sensing (D8)**
- [ ] **Camera sees the ball along the whole channel**: laptop webcam, placed per `docs/camera-setup.md`; waiting for a `bb-cam` PASS
- [ ] Ball for the camera: size, colour, hollow or solid (28 mm solid rubber and a 36 mm ball in hand); `beam.sim.ball` to match
- [ ] Loop delay camera → servo with the Uno (114.5 ms measured with the ESP)
- [x] Board: **Arduino Uno** first, NodeMCU as fallback (2026-12-20, D7); servo SG90 (pulse range 500–2400 µs, check with `SWEEP`)
- [x] ~~Sensor: HC-SR04~~ failed on the ball 2026-12-23 → camera (D8). Old wiring notes: Uno: ECHO direct, VCC from the Uno 5V for the sensor-only test, external 5 V once the servo is wired; ESP fallback: ECHO through a 1 kΩ/2 kΩ divider
- [x] Which beam end carries the sensor vs the servo: sensor at one end, servo leg ~13 cm from the pivot on the far side (build spec §6) → servo `sign` still set by the sign check (Phase 4 step 2.3)
- [ ] Measured linkage ratio (arm 1.5 cm, leg ~13 cm from the pivot; expected ≈ 0.115) and usable servo range (≈ ±35°)
- [ ] Balance point → pivot position, real travel (expected −70 … +136 mm)
- [ ] `d_center_mm` = pivot position in the camera's coordinate (mm from the S end; the 116 mm estimate was for the ultrasonic reading), camera noise σ, lost-frame rate, frame rate
- [ ] Ball: 27–28 mm in use (2026-12-22), solid rubber, k_b ≈ 0.57 in the ≈ 93° V (`beam.sim.ball` = `solid_v93`)
- [ ] Neutral angle, max safe tilt
- [x] Camera loop delay measured in October with the ESP: 114.5 ms, 30 fps
- [x] Deadline: **2027-01-26**

## 12. Decision log

| Date | Decision | Reason |
| --- | --- | --- |
| (spec) | ESP8266 + laptop webcam, USB serial 115200 | zero budget, low jitter vs WiFi |
| (spec) | 1D beam before plate | go/no-go on the main risk |
| 2026-10-25 | Mode A (laptop control) for tuning, Mode B (embedded PID) + parity test | sim/firmware code-sharing conflict (camera era; superseded by D1/D3) |
| 2026-10-25 | arduino-cli, not PlatformIO | already installed and configured |
| 2026-10-25 | Latency measured in week 1 | gates the gain design; camera loop = 114.5 ms |
| ≤ 2026-12-11 | Project kept (not sim-only) | risk handled by success levels; hardware ≈ €15–25 |
| ≤ 2026-12-11 | Title sent to professor: "Vision-Based Ball-on-Plate Balancing System Using an ESP8266 Microcontroller" | — (superseded by the 2026-12-19 scope OK) |
| ≤ 2026-12-11 | Wooden 1D rig (608 bearing, yoke, gimbal) rejected | too many cut parts, too big, too much mechanical skill |
| ≤ 2026-12-11 | Servo-as-pivot rejected; beam has its own pivot, servo pushes via rod | gear load and play → beam wobble |
| ≤ 2026-12-11 | Ultrasonic sensor on the beam, read by the ESP | no laptop/OpenCV in loop, lower delay, lighting-immune |
| ≤ 2026-12-11 | Cardboard build (shoebox, tube post, skewer + straw pivot, V-channel ~30 cm, saddle) | cheap, fast, no tools (superseded by the 1 cm cardboard build spec) |
| ≤ 2026-12-19 | 1 cm cardboard build (`docs/1d-prototype-build-specs.md`): flat base, solid 4-layer post with ears, flat beam with 1 × 1 cm rails, skewer + straw pivot, tab 8 cm from the pivot | thick board can't be folded; flat glued parts are stiffer |
| 2026-12-11 | **1D only; no 2D plate.** The 1D beam is the submitted project | time to deadline, simpler mechanics |
| 2026-12-11 | D1–D4: control fully on the ESP in one evolved sketch; C++ PID ports `controllers.py`; parity test; calendar re-baselined | sim gains transfer; single firmware to maintain |
| 2026-12-11 | Board NodeMCU, servo SG90, sensor HC-SR04 with divider; firmware boots stopped (needs `E`); telemetry every sample; servo sign default +1 | user choices; safe start; logger + twin need continuous data |
| 2026-12-11 | Firmware v1.0: interrupt echo timing, `F` (filter/period) and optional `G` extras added, `R` replay on a separate instance with `RD` reply, `LED` removed | keeps all tunables in config; parity test can't disturb the live loop |
| 2026-12-11 | D6: digital twin (calibrated sim) for gain optimization and live monitoring, fed by the existing serial telemetry; ESP time base; driven by the real `u`; observer-corrected; residual monitor | reuses existing sim + link; no firmware change; adds fault detection to the report |
| 2026-12-19 | Professor OK'd the 1D-only scope with ultrasonic sensing | open item closed |
| 2026-12-19 | Beam start values from the 1 cm cardboard build spec: asymmetric travel −70 … +150 mm, range gate 30–300 mm, tilt_max ≤ 8°, d_center ≈ 100–110 mm, lever 8 cm; firmware defaults stay generic fallbacks | ears limit tilt to ±10°; pivot off-centre; rails close to the sensor cone |
| 2026-12-20 | D7: **Arduino Uno first**, ESP8266 + divider as fallback; Uno port as a second sketch (`firmware/ball_balancing_uno/`) with the same protocol and `FW_VERSION`; ESP sketch kept unchanged; first test = sensor on the beam | 5 V logic, no divider that could fail and damage the ESP; WiFi not needed; laptop side unchanged |
| 2026-12-22 | Beam as built is a **V-channel**, sensor inside it, 28 cm clear to a far barrier: travel −70 … +136 mm, range gate 30–265 mm, d_center ≈ 116 mm; sensor-test marks now from the sensor front (P4–P6 = 17 / 21.5 / 26.6 cm). Phase 3 results above used the old travel; re-run with measured values | real build; the barrier's own echo (~280 mm) must not pass as the ball |
| 2026-12-23 | HC-SR04 **rejected** after tests on the beam: flat card fine, 28 mm and 36 mm balls read 45–90 mm too long and are lost beyond 10–15 cm (`docs/sensor-test.md` §8) | weak echo from a small round ball, aim too high for small near targets; not fixable by calibration |
| 2026-12-23 | D8: **laptop webcam measures the ball, the Uno keeps filter, PID, servo and watchdog**; new `M` command planned; gains for ≈ 120 ms delay; Sharp GP2Y0A41SK0F as fallback. Pending: view check, professor's OK | available today, no purchase, code and delay known; simulated stable with the camera gains up to 180 ms; Uno link 3.8 ms |
| 2026-12-23 | Firmware 1.1: `I` source switch + `M` position, silence after 75 ms, watchdog clears filter + PID; no timestamp and no checksum in `M` | sources never mix; one lost frame is normal; no kick when the ball comes back; arrival time is good enough and `D` repeats the position |
| 2026-12-23 | Ball tracker: colour without brightness, ball-sized blob in the channel band, straight-line fit from measured ball places; no tilt correction | works at 60 % light on synthetic pictures; 1–4 ms per picture; ruler errors outweigh lens curves; tilt error vanishes at level |
| 2026-12-24 | Servo linkage as built: **leg + slot + pin**, ~13 cm from the pivot, arm 1.5 cm (was push rod + tab at 8 cm). Expected ratio ≈ 0.115, servo ±35°, `tilt_max` ≤ 4°; config still to be changed | the slot lets the pin slide, so arm and beam can move on different circles; beyond ±35° the pin may reach the slot end |

### Success levels (replaces spec §11.3)

| Level | Achievement |
| --- | --- |
| 1 | Model, simulation with measured delay and sensor noise; camera-vs-ultrasonic loop analysis |
| 2 | **1D ball balanced at the pivot** (main goal) |
| 3 | Setpoint tracking (steps, sine) with feed-forward |
| 4 | Controller comparison: PID vs PID+Kalman vs LQR vs auto-tuned PID (tuned on the digital twin) |
| 5 | Digital twin monitoring: live prediction vs measurement, fault detection (optional) |
