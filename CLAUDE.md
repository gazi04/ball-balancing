# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project

**1D ball-on-beam balancer (the whole project — no 2D plate will be built).** Cardboard V-channel beam, one servo. **Sensing (plan D8, decided 2026-12-23, NOT implemented yet): the laptop webcam measures the ball and sends its position over USB serial; filtering → PID → servo → watchdog stay on the board** ("the ESP" in code/docs means whichever board runs the firmware). The HC-SR04 on the beam was tested and failed on the round ball (`docs/sensor-test.md` §8); **the code and firmware (v1.0) still read the HC-SR04** until the planned `M <pos_mm>` command exists. **Board: Arduino Uno first, ESP8266 NodeMCU as fallback** (plan D7, 2026-12-20). The laptop is required once the camera input is in. Python 3.13, managed with `uv`. Firmware is an arduino-cli sketch.

The repo started as a camera-based ball-on-plate project. The camera code was removed (2026-12-11, commit `0e476ca`; use `0e476ca^` to get `camera.py`, `vision.py`, `calibrate.py`, `run.py` back for D8). Its measured results — `latency_ms` (led 81.2, servo 114.5 ms) in `config.json`, `logs/*_latency-*`, `docs/figures/sim_*` — are kept for the report's camera-vs-ultrasonic loop-delay comparison and as the design delay for D8. `beam.pid` holds ultrasonic gains that are unstable with the camera delay: replace them before closing the loop.

- `docs/1d-prototype-update.md` — design history and electronics (its ultrasonic sensing is superseded by plan D8): sensor options, pin map, firmware requirements, decision history. Its §3 mechanics (folded V-channel, tube post) are superseded; the V-channel as built is in the build spec §5.
- `docs/1d-prototype-build-specs.md` — **governs the mechanics**: the actual cardboard build (base, post, **V-channel beam**; 28 cm clear with the HC-SR04 inside, to be re-measured without it, planned servo/tower), beam geometry and its numbers (travel, tilt limit, sensor range).
- `docs/implementation-plan.md` — **governs the sensing (D8)**; roadmap, conventions, protocol v1 (§4), metrics, success levels, decision log. Read it before adding features; its "Current state" and phase gates say what is done and what comes next.
- `docs/digital-twin-plan.md` — digital twin design decisions (TW-D1…D9) and task tracker (T1–T16); tick tasks there as they are done.
- `docs/sensor-test.md` — HC-SR04 sensor-only test: procedure and the 2026-12-23 results (failed, sensor not used).
- `docs/ball-balancing-project.md` — original plate spec; still the reference for the ball model, PID design, metrics and risk strategy (§ numbers in code point here).

## Commands

```bash
uv sync                                   # install deps (+ dev group: pytest)
uv run pytest                             # all tests (no hardware needed)
uv run pytest tests/test_sim.py::test_name   # single test
BB_PORT=/dev/ttyUSB0 uv run pytest tests/hw -v -s   # firmware bench test on the real ESP (skipped without BB_PORT)

uv run bb-sim [--save]                    # Phase 2 gain study (camera loop); figures -> docs/figures/sim_*, --save writes pid gains to config.json
uv run bb-sim --beam [--save]             # Phase 3 beam study; figures -> docs/figures/beam_*, --save writes beam.pid (only if the gate passes)
uv run bb-latency [--n 1000] [--port fake] [--save]   # serial RTT to the ESP; --save writes latency_ms.serial_rtt
uv run bb-beam [--port fake] [--seconds N] [--no-plot] [--note "..."]   # push beam config, record D telemetry, live plot
uv run bb-twin replay <run|name|latest> [--param ratio=0.18] [--no-plot]   # digital twin replay -> twin.csv, twin_summary.json, twin.png in the run folder
uv run bb-twin synth [--truth k=v] [--script excitation] [--replay]       # synthetic run with a known truth -> logs/*_synth-beam
uv run bb-twin identify <runs> [--save] [--fit-delay]                     # fit ratio, neutral, servo lag, friction to runs with excitation; --save -> config.json
uv run bb-sensor-report [--since YYYYmmdd-HHMM] [--save]   # grade the sensor-only test (docs/sensor-test.md) from bb-beam runs by --note; --save writes d_center/gate/beam.sim keys

arduino-cli compile firmware/ball_balancing
arduino-cli upload -p /dev/ttyUSB0 firmware/ball_balancing   # FQBN esp8266:esp8266:nodemcuv2 (sketch.yaml)
arduino-cli compile firmware/ball_balancing_uno              # Uno port, FQBN arduino:avr:uno (needs core arduino:avr + lib Servo)
arduino-cli upload -p /dev/ttyUSB0 firmware/ball_balancing_uno   # the Uno in use is a CH340 clone (genuine Uno: /dev/ttyACM0)
```

`bb-latency` and `bb-beam` need the ESP (or `--port fake`; for `bb-beam` that is a FakeESP with a demo sensor). `bb-sim` and tests are pure software. `bb-beam --port fake --plant` = FakeESP driving a simulated ball (`beam.ball_plant`: true neutral 93 / ratio 0.17 / sign −1; same physics as the sim — servo writes → `DelayLine` → `ServoChain` → `ball_accel` — with `beam.sim` noise, outliers and dropouts) to practise calibration.

**`bb-beam` (`beam.py`):** sends `S` then `link.beam_commands` and stops on any non-`OK` reply (`push_config`). Never sends `E` itself; lines typed in the terminal go to the ESP as is (`q` quits); always sends `S` on exit. `Recorder.poll()` streams `D` lines to `telemetry.csv` (laptop `t_s` + ESP fields) and everything else, plus every command sent, to `events.csv`; at the end `summary.json` (`analysis.metrics.loop_stats` / `sensor_stats`) and `plot.png`. Live plot = TkAgg `FuncAnimation` calling `poll()`. Lines starting with `:` are calibration helpers (`beam.Calibrator`, math in `calib.py`, pure): `:center`, `:neutral`, `:drift`, `:step ±deg` (open-loop `A` step, ball acceleration fit → sign + linkage ratio; a ± pair cancels the neutral offset), `:ratio` (inclinometer), `:show`, `:save` (writes only those `beam.*` keys via `config.update_config_keys`). Each result is pushed at once with `N`/`K`, logged as `cal` in `events.csv`; refused while enabled.

## Architecture

**Config is the single source of truth for hardware values.** `config.py` defines `DEFAULT_CONFIG`; `load_config()` deep-copies defaults and overlays `config.json` at the repo root (`REPO_ROOT` is derived from the package path, not cwd). `config.json` is gitignored local calibration; `config.example.json` is the committed template. Tools write measured results back (`bb-latency --save` → `latency_ms.serial_rtt`, `bb-sim --save` → `pid`). Never hard-code port, pins, neutral, linkage ratio, sign, tilt limit, `d_center`, filter settings, gains, etc. Beam values live in the `beam` section (`neutral_deg`, `linkage_ratio`, `sign`, `d_center_mm`, `travel_mm`, `target_mm`, `filter{}` = `F` args, `pid{}` = `G` args + `tilt_max_deg`); `link.beam_commands(beam)` turns it into the `N K F G T` lines pushed to the ESP, `BeamLoop.from_config(beam)` builds the Python twin. `load_config` deep-merges, so config.json may hold a partial section. The camera-era `sim`/`pid`/`latency_ms`/`plate_width_mm` stay untouched for the comparison.

**Controllers (`controllers.py`) are pure:** no I/O, no clock, caller passes `dt`. They operate on floats or numpy arrays (one independent controller per element), so `sim/` runs many gain sets vectorised with the exact same class the hardware loop uses. Output is **tilt in degrees**, never servo degrees; tilt→servo conversion (`neutral + sign·tilt/linkage_ratio`) belongs only in the actuator layer (firmware). The firmware's C++ PID is a line-by-line port of `controllers.PID` (which exposes `u_raw`, the pre-clamp output, for the clamp flag).

**Simulation (`sim/model.py`, `sim/study.py`):** one axis at 2 ms steps; a shared plant (`_run`: pure loop delay, servo dead band/resolution, optional PWM-frame latch `servo_frame_s`, lag/rate, linkage-ratio error, tilt limit, ball `x'' = k·g·sin(tilt)`, travel limits → `fell`); everything after the delay is in reusable parts — `ServoChain` (latch → dead band/resolution → lag/rate → linkage → tilt limit; relative or absolute servo degrees, array parameters), `ball_accel`, `travel_clamp` (twin plan TW-D1) with two front ends: `simulate` (camera, Phase 2: 30 Hz + Gaussian noise, `SimParams.from_config` from `sim`/`latency_ms`) and `simulate_beam` (Phase 3: ultrasonic `d = x + d_center` + noise/outliers/dropouts → the firmware twin `BeamLoop`, `SimParams.from_beam_config` from `beam`/`beam.sim`). `BeamFilter`/`BeamLoop` take arrays (one column per run) via a separate array path; the scalar path stays firmware-identical and `tests/test_filters.py` checks array == scalar per column. Study functions take a runner (`camera_runner`, `beam_runner`). Don't run plain `bb-sim` casually: it overwrites the committed `sim_*` figures (the camera numbers must stay reproducible — `simulate` is unchanged). `--save` writes the whole merged config to `config.json`, so defaults later changed in `config.py` (e.g. `beam.sim`) are then shadowed by `config.json`. `tests/test_sim_golden.py` pins `simulate`/`simulate_beam` bit-for-bit against `tests/data/sim_golden.npz` (cases in `tests/golden_cases.py`): a failure means the sim changed — never regenerate it (`tests/data/make_golden.py`) in the same change as a sim refactor. All inputs vectorised. `analysis/metrics.py` computes step metrics (settle, overshoot, residual, SSE) on `(frames,)` or `(frames, N)` arrays.

**Digital twin (in progress, plan D6/§3.1, tracker `docs/digital-twin-plan.md`; M1, M2 (T1–T8) and T9 done; open: T10/T11 on the real beam, M4 monitoring):** `twin.synth_session(script, truth, cfg, out_dir)` runs a scripted `bb-beam` session in simulated time (FakeESP with a simulated clock + `ball_plant`, files written by the real `Recorder`, so the format is identical; `!push`/`!place` lines act on the ball, not logged; truth in `meta.json`) — test data with a known truth, folders `logs/*_synth-beam` (plus `synthetic_servo.csv` / `synthetic_sensor.csv` truth files). `twin.load_run(dir)` → rows, events, cfg (merged over defaults); `twin.servo_commands` rebuilds the servo command per row from flags + `OK`-answered commands on the board time base (`board_times`); `twin.Twin` / `run_twin(rows, events, cfg, params)` = KF on [x, v, b] (raw `dist`, 4σ gate, re-init after 0.5 s or 5 gated in a row) with open-loop horizon error `e_H` (copies start only on a settled filter); settings in `beam.twin` (`q_v`/`q_b` from `twin.tune_q`, T7 — re-run it if the noise model or the plant changes). `twin.replay` / `bb-twin replay` writes `twin.csv`, `twin_summary.json`, `twin.png`; `twin.identify` / `bb-twin identify` fits ratio, neutral, total servo lag d + τ (delay and τ are not separable), friction. Planned (M4): thresholds from healthy runs, fault-injection test, live twin in `bb-beam` (`--twin`). Laptop-side and diagnostic only — the ESP loop never depends on it. Same code runs live and on logged CSVs (replay, fault injection).

**Serial link (`link.py`):** line-based ASCII at 115200. Background reader thread queues `(perf_counter, text)`; `expect(prefix)` waits for a line by first word, stashing others in `.other`. Opening the port resets the ESP, so the handshake waits for `READY <ver>` (falls back to `?`→`PONG`) and warns if version ≠ `FW_VERSION`. `Link("fake")` uses in-process `FakeESP`, which mirrors the firmware's replies — **keep `FakeESP`, `FW_VERSION`, `firmware/ball_balancing/ball_balancing.ino` and the Uno port `firmware/ball_balancing_uno/ball_balancing_uno.ino` in sync** when changing the protocol, filter or PID (both sketches: same commands, byte-identical replies, same `FW_VERSION`; only board code differs, 1D update §5.1b). Firmware v1.0 is the standalone beam controller; its commands are listed in the `.ino` header (protocol: plan §4). `FakeESP` runs the same filter + PID through `filters.BeamFilter` and `controllers.BeamLoop` (Python twins of the firmware's `BeamFilter`/`BeamLoop`, checked by the `R` → `RD` replay parity test) — change both sides together. `FakeESP(clock=...)` takes a simulated clock (offline sessions; nothing else reads real time) and reports every servo change to `servo_listener(t_s, deg)`; due ticks run before each command. `FakeESP(sensor=f)` (opt-in, `Link("fake", fake=...)`) also sends `D` telemetry every period, mirroring the firmware's `processSample` (watchdog 200 ms after the last accepted reading, timer restarted by `E`); plain `Link("fake")` sends none, which the reply tests rely on.

**Sensor test report (`sensor_report.py`, `bb-sensor-report`):** picks the `docs/sensor-test.md` runs from `logs/*_beam` by `--note` (`empty beam`, `still P<n> <pos>mm`, `slow roll`, `remove/replace`; latest wins, `smoke` ignored), grades from RAW `dist_mm` (not the firmware gate), writes `logs/*_sensor-report/`.

**Run logging (`runlog.py`):** `new_run(tag, cfg)` creates `logs/<YYYYmmdd-HHMMSS>_<tag>/` with a config snapshot and `meta.json` (git commit + dirty flag). Every measurement/sim tool logs this way; `logs/` is gitignored.

## Conventions (plan §2 — do not change)

- Beam frame: origin = pivot (`x = d − d_center`), +x = away from the S end (where the HC-SR04 sat).
- Units: mm, mm/s, beam degrees, seconds on laptop / ms on ESP. Gains: `kp` deg/mm, `kd` deg/(mm/s), `ki` deg/(mm·s).
- Positive tilt = +x end down → ball accelerates toward +x.
- ESP loop: fixed rate at the sensor period (30–40 Hz, `micros()`-scheduled), echo timeout ≈ 25 ms, WiFi off.
- Firmware safety rules (plan §8): tilt clamp, no valid reading for 200 ms → level, `S` → level, calibration commands only while stopped, no `delay()` in the control path.
- Hardware: SG90, HC-SR04 (5 V). Servo and sensor on the external 5 V, common GND; board on laptop USB only (never charger 5 V into the board's 5V/VIN/3V3).
  - **Uno (first):** servo D9, TRIG D4, ECHO D2 (INT0, direct, no divider). Keep D0/D1 free (USB serial).
  - **NodeMCU (fallback):** servo D1 (GPIO5), TRIG D5 (GPIO14), ECHO D6 (GPIO12) **through a 1 kΩ/2 kΩ divider**. Avoid GPIO0/2/15.
- Firmware boots stopped; `E` enables. Calibration commands (`A`, `C`, `SWEEP`, `R`) only while stopped.
