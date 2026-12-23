# Digital twin — implementation plan and progress tracker

Design source: `docs/implementation-plan.md` D6, §3.1, Phase 6 / 6b. This file turns it into
tasks and tracks them. Status: `[ ]` open, `[~]` in progress, `[x]` done, 🔒 = needs real data
from the beam (Phase 4).

## 1. Goal

`twin.py`: the beam model of `sim/model.py`, driven by the servo command the board actually gave,
predicting the ball and comparing with the measurement. Same code live (in `bb-beam`) and on logged
runs (replay).

> **Camera sensing (plan D8, 2026-12-23), not implemented in the twin yet:** the measurement will come
> from the laptop webcam. Three things change: (1) `t_ms` is the arrival time and the position is ≈ 80 ms
> old (camera 81.2 ms, measured in October), so the observer must compare it with the state at that
> earlier time; (2) R, dropout rate and sample period (33 ms) come from the camera, and `q_v`/`q_b` must
> be re-tuned (`twin.tune_q`); (3) "sensor" wording below means the `M` position. T10/T11 wait for this.

Uses, in priority order:
1. **Model validation**: sim-vs-real overlay, prediction error (Phase 4 step 5).
2. **Identification**: fit delay, servo lag, linkage ratio, neutral offset, friction from logs.
   This also replaces the separate servo step test (plan Phase 4 step 2.5).
3. **Gain tuning** on the calibrated model (Phase 6). No task here: Phase 6 uses `simulate_beam`
   with the config the identification wrote (TW-D8).
4. **Fault monitoring**, live and in replay (Phase 6b, optional, Level 5).

Non-goals: the twin never sends commands; the board's loop never depends on it; no firmware change for the twin.

## 2. Design decisions

**TW-D1 — Plant split out of the sim, unchanged results.** `sim/model.py` `_run` does
everything in one loop. Split out what comes **after** the delay:
- `ServoChain.step(cmd, t, dt)`: PWM-frame latch, dead band + resolution, first-order lag, rate
  limit, linkage `tilt = (servo − ref)·gain + offset`, tilt limit → tilt. The sim uses `ref = 0`
  (servo relative to neutral), `gain = ratio·gain_error`, `offset = level_offset_deg`; the twin uses
  absolute servo degrees with `ref = neutral_true`, `gain = sign_true·ratio_true` (TW-D2).
  In code `ratio` and `gain_error` stay two factors (`(servo − ref)·ratio·gain_error`):
  `servo·(ratio·gain_error)` rounds differently and would break bit-identity. `frame_s` is a
  scalar (one PWM clock); all other parameters may be (n,) arrays.
- `ball_accel(tilt, v)` = `k·g·sin(tilt) − friction·v`, and the travel-limit clamp.
- The **delay stays outside**: `_run` keeps its own frame-index delay (`k/fps + delay ≤ t`)
  untouched; the twin uses a new time-stamped `DelayLine` (commands at arbitrary times, gaps).
  Merging the two would risk float edge cases changing the camera numbers.
Everything stays vectorised (N columns), because identification (T9) evaluates many parameter
sets at once. `simulate` and `simulate_beam` must give **bit-identical** results (CLAUDE.md: the
camera numbers must stay reproducible), checked by a golden test (T1).

**TW-D2 — Absolute servo degrees.** The firmware turns tilt into servo with its configured
`neutral`/`sign`/`ratio`; the beam turns servo into tilt with the true ones. The twin models the
servo in absolute degrees, so `A`/`N`/`C` while stopped and calibration errors are the same model.
True values = the config values (`beam.neutral_deg`, `sign`, `linkage_ratio`) unless identification
overrides them for a run.

**TW-D3 — Servo command reconstruction.** `u_deg` in telemetry is the last PID output, not always
what the servo does. From the firmware's `processSample` / commands:
| Board state (from flags and `events.csv`) | Servo command |
|---|---|
| enabled (flag 16), reading accepted | `neutral + sign·u/ratio` (firmware values) |
| enabled, reading rejected (flag 1 or 2) | unchanged |
| watchdog (flag 8) | neutral |
| stopped | neutral, or the last `A <deg>` / `C` (90) / `N <deg>` sent |
| `SWEEP` until `OK SWEEP` | not modelled: rows marked `model_valid = 0`, no residual |
Firmware `neutral`/`ratio`/`sign` = the run's `config.json`, then every `N`/`K` in `events.csv`.
A command takes effect at its laptop send time mapped to `t_ms` (TW-D6) + 2 ms (serial
one-way); the board acts on receipt, not at the next sample.

**TW-D4 — Observer: Kalman filter on [x, v, b] with known input.** Between samples, integrate
at 2 ms: `ServoChain` gives tilt, `a = ball_accel(tilt, v) + b`. State `b` is a slow acceleration
bias (neutral offset, sag, rolling resistance); its estimate is itself a monitor signal
(`b` ↔ tilt offset `asin(b/(k·g))`). Measurement `z = dist − d_center` from the **raw** reading
(not the firmware's median, which lags one sample). Linear KF: the input is known, so only x, v, b
are estimated; covariance propagated with the per-sample transition matrix.
- R = `beam.sim.noise_mm²`. Q (`q_v`, `q_b`) tuned on synthetic data so the mean NIS ≈ 1.
- Outliers: innovation gate `|r| > gate·√S` (default 4) → no update, counted.
- Init / re-init: first valid reading, or after > 0.5 s without one (ball lifted off), or after
  5 gated readings in a row (ball put down / pushed elsewhere; 5 random outliers in a row ≈ 1e-8):
  x = z, v = 0, b kept, large P.
- Travel limits: predicted x clamped, v = 0 (ball resting at the stopper / end cap). A reading more
  than 10 mm outside the travel is not the ball (end cap, hand, wrong d_center): out of gate.
- b̂ limited to ± k·g·sin(tilt limit): a larger constant bias is not physical.

**TW-D5 — Accuracy and residuals.**
- `r` = one-step innovation `z − x̂⁻`, and `nis = r²/S`. Mostly sensor noise when healthy.
- **Open-loop horizon error** `e_H`: every 0.5 s start a copy of the state, run it open loop
  for H = 0.5 s on the recorded commands, compare with z. This is the twin's real accuracy number
  (report) and the cost function of identification.
- A copy starts only when the filter has settled: its start uncertainty carried to H,
  √(F_H P F_Hᵀ)₀₀, < 3 mm (otherwise an unconverged v̂/b̂ after a (re-)init counts as model error).
- Monitor: sliding RMS of `r` and of `e_H` over `window_s`, gate-reject rate, `b̂` drift. Alarm when
  above thresholds learned from healthy runs (mean + 3σ).

**TW-D6 — Time base.** All model time = board `t_ms`. Gaps (dropped `D` lines) are integrated
over their real length with the command held. Events (laptop `t_s`) are mapped to `t_ms` by
linear interpolation of the telemetry's (`t_s`, `t_ms`) pairs.

**TW-D7 — Offline board simulation for test data.** `FakeESP` gets an injectable clock, and
`beam.ball_plant` is rebuilt on `DelayLine` + `ServoChain` + `ball_accel`, with the sensor noise,
outliers and dropouts of `beam.sim`. A script (list of `(t, line)`) is run in simulated time by
calling the FakeESP directly (its `write` and tick generation, no `Link`, no threads, no
sleeping: a 60 s session takes well under a second) and writes `telemetry.csv`, `events.csv`,
`config.json`, `meta.json` exactly like `bb-beam` (laptop `t_s` = board time + 2 ms + jitter).
So replay is tested on data with a **known truth**, produced by the same firmware mirror the
protocol tests use. Faults (ratio −20 %, offset +1°, extra delay) = a different truth.

**TW-D8 — Files and config.** Replay writes `twin.csv` (t_ms, z, x̂⁻, x̂, v̂, b̂, r, nis, gated,
e_H, servo_cmd, model_valid) and `twin_summary.json` into the run folder. `model_valid = 0`
before the first valid reading, during re-init, while no ball is seen and during `SWEEP`: no
residual there, so stopped runs and an empty beam never count as faults; `telemetry.csv` is never
changed. Config `beam.twin`: `q_v`, `q_b`, `gate`, `horizon_s`, `window_s`, `thresholds{}`, `live`
(bool). Identified plant values go into the **existing** keys with `update_config_keys`
(`beam.sim.delay_ms`, `servo_tau_s`, `friction_per_s`; `beam.linkage_ratio`, `neutral_deg`), one source of truth.

**TW-D9 — Live safety.** In `bb-beam` the twin runs inside `Recorder.poll` on the rows already
parsed; any exception disables the twin with one message, recording continues. Cost budget
< 1 ms per sample.

## 3. Tasks

### M1 — Plant split and test data (no hardware) · ~1 day

- [x] **T1 Golden test of the sim.** *(done 2026-12-20: 3 cases in `tests/golden_cases.py`, 22 arrays, 5 tests; detects a 1e-11 change of g.)* `tests/test_sim_golden.py`: run `simulate` and
  `simulate_beam` (few runs, 3 s, fixed seeds, incl. delay array, PWM latch, push) and store the
  arrays in `tests/data/sim_golden.npz` (written by a small script, `tests/data/make_golden.py`);
  the test compares with `np.array_equal`. Never regenerate the file in the same change as T2
  (a numpy upgrade may need a deliberate regeneration). *Done when:* passes on the current code.
- [x] **T2 `ServoChain` + `ball_accel` (TW-D1).** *(done 2026-12-20: `ServoChain`, `ball_accel`, `travel_clamp` in `sim/model.py`, `_run` uses them; golden test unchanged (file not regenerated), `bb-sim --beam` stdout, `summary.json` and the 4 figures byte-equal old vs new; 10 tests in `tests/test_servo_chain.py`, incl. absolute twin form = relative sim form and array params = scalar runs.)* In `sim/model.py`; `_run` uses them.
  *Depends:* T1. *Done when:* T1 and all tests pass unchanged; `bb-sim --beam` numbers equal.
- [x] **T3 `DelayLine`, FakeESP clock, plant-backed ball (TW-D1, TW-D7).** *(done 2026-12-20: `sim.model.DelayLine` (per-column delay, pruning); `FakeESP(clock=...)`, `servo_listener(t_s, deg)` on every servo change, due ticks run before a command, `tick_due()` public; `beam.ball_plant` = DelayLine → absolute `ServoChain` → `ball_accel` in 2 ms steps with `beam.sim` noise/outliers/dropouts, `**sim` overrides, `offset_deg`, `truth`; 10 tests in `tests/test_fake_plant.py`. The realistic noise exposed two `calib.py` weaknesses, fixed: unflagged raw spikes bent `fit_accel` (now running-median + residual rejection) and one spike near a travel end cut `motion_window` (now 2 readings in a row). `test_calib` runs at full `beam.sim` noise with the default 2 s `:drift`; 10/10 runs pass.)* Time-stamped
  `DelayLine`; `FakeESP(clock=...)` (default `time.monotonic`); `ball_plant` on `DelayLine` +
  `ServoChain` with `beam.sim` noise/outliers/dropouts. *Depends:* T2. *Done when:* existing
  link/beam/calib tests pass; a test shows the tilt following a servo step with the configured
  delay and lag; `bb-beam --port fake --plant` still works.
- [x] **T4 Synthetic session generator (TW-D7).** *(done 2026-12-20: `twin.synth_session(script, truth, cfg, out_dir, seed, duration, plot)` in the new `twin.py`; the real `beam.Recorder` writes the files through a stub link, so the format is identical by construction; config push first (logged at t_s 0), `S` on exit + 0.1 s, D lines during the push not recorded, like `bb-beam`; command → board +2 ms, board → laptop +2 ms + 0–1 ms jitter; `!push` / `!place` script lines act on the ball and are not logged; default truth = the config calibration (stable loop), faults = other truth incl. any `beam.sim` key; truth + script in `meta.json` `synthetic`; folders `logs/*_synth-beam` (not picked up by `bb-sensor-report`). 60 s session ≈ 0.7 s CPU after two speed-ups that keep the sim bit-identical (`DelayLine.at` caches until the next command is due; `ServoChain` uses `np.minimum`/`np.maximum`). 11 tests in `tests/test_twin_synth.py`.)* `twin.synth_session(script, truth, cfg, out_dir)`
  → bb-beam-format run folder. Default script: 2 s stopped, `A` ±5° steps, `E`, setpoint steps
  `T -30 / +40 / 0`, a push, `S`. *Depends:* T3. *Done when:* the columns and number formats equal
  what `beam.Recorder` writes (test against a short Recorder run on FakeESP; not against `logs/`,
  which is gitignored); same seed → same files; a 60 s session is generated in < 1 s.

### M2 — Twin core and replay (no hardware) · ~1.5 days

- [x] **T5 Command reconstruction (TW-D3, TW-D6).** *(done 2026-12-20: `twin.load_run`, `twin.board_times` (rolling-max offset removes arrival jitter, interpolation follows drift; rx = 1000 t_s + off, tx = rx + 2 link), `twin.servo_commands` → per row servo / valid / neutral / ratio / sign + change list; only `OK`-answered commands count, replies paired by command word (late `OK SWEEP`); synthetic runs also write `synthetic_servo.csv` (truth). 14 tests in `tests/test_twin_servo.py`: every table row, refused commands, N/K while enabled, SWEEP, reply pairing, drift; end to end max error 0.0033° = `u_deg` rounding / ratio, command times within 1.1 ms. Runs on the real Uno smoke logs.)* `twin.servo_commands(rows, events, cfg)`.
  *Depends:* — (unit tests); T4 for the end-to-end test. *Done when:* one unit test per table row, and the
  reconstructed servo equals the FakeESP's `servo_deg` on a synthetic session.
- [x] **T6 `Twin` observer (TW-D4, TW-D5).** *(done 2026-12-20: `twin.Twin` (`command(t_ms, deg)`, `step(row, servo_cmd, valid)`), `twin.run_twin(rows, events, cfg, params)` + `twin_summary`; the tilt is computed once per 2 ms step and drives the KF mean and the horizon copies; covariance via the exact Euler transition matrix (cached powers); `beam.twin` defaults in config (`q_v` = `q_b` = 2 as a first choice, gate 4, horizon 0.5 s). Synthetic runs also write `synthetic_sensor.csv` (true x + reading kind). Results on two seeds (σ 2 mm, 3 % outliers, 2 % dropouts, setpoint step every 1.5 s, no push): NIS 0.95 / 0.92, `e_H` RMS 2.53 / 2.54 mm, ratio +20 % → 2.2× / 2.4×, outliers gated 96 % / 94 %, x̂ error 0.65 / 0.62 mm RMS, 0.4–0.45 ms per sample. `load_run` deep-merges the run config over the defaults (older runs lack `beam.sim`); runs on all 5 real smoke logs. 10 tests in `tests/test_twin_observer.py`.)* `Twin(cfg).step(row, servo_cmd)` → dict. *Depends:*
  T2, T5. *Done when:* on synthetic sessions (σ 2 mm, 3 % outliers, 2 % dropouts) with the
  true parameters: mean NIS 0.7–1.3; `e_H` RMS (H = 0.5 s) < 5 mm; ≥ 90 % of injected outliers gated;
  with a wrong ratio (+20 %) `e_H` RMS at least 2× larger; < 1 ms per sample.
- [x] **T7 Q/R tuning.** *(done 2026-12-20: `twin.tune_q(cfg, seeds, grid)` + `twin.choose_q`, `twin.excitation_script`; result **q_v = 0.5, q_b = 10** in `DEFAULT_CONFIG["beam"]["twin"]` (R stays `beam.sim.noise_mm²`). NIS ≈ 1 alone cannot choose Q: healthy NIS is 0.94–0.97 for every Q (R dominates). Rule, on 6 synthetic seeds with the excitation script: healthy NIS 0.8–1.2; still consistent (worst NIS ≤ 1.3) when the twin's calibration is a little off (ratio ±10 %, τ ×1.5, delay +10 ms, neutral +0.5°); a ratio +20 % fault still ≥ 2× `e_H` in every seed; among those the most robust (lowest worst NIS). The goals pull apart — a model error raises NIS and `e_H` alike — and only one grid pair passes:

  | q_v | q_b | NIS | e_H mm | worst NIS, calibration off | fault ×, min | accepted |
  |---|---|---|---|---|---|---|
  | 0.5 | 0.5 | 0.97 | 2.40 | 1.52 | 2.32 | no |
  | 0.5 | 2 | 0.97 | 2.47 | 1.38 | 2.32 | no |
  | 0.5 | 10 | 0.97 | 2.71 | 1.21 | 2.04 | **yes** |
  | 0.5 | 50 | 0.96 | 2.95 | 1.11 | 1.61 | no |
  | 2 | 0.5 | 0.97 | 2.52 | 1.30 | 1.92 | no |
  | 2 | 2 | 0.97 | 2.58 | 1.25 | 1.94 | no |
  | 2 | 10 | 0.96 | 2.76 | 1.18 | 1.92 | no |
  | 2 | 50 | 0.96 | 2.90 | 1.10 | 1.74 | no |
  | 10 | 0.5 | 0.96 | 2.45 | 1.12 | 1.83 | no |
  | 10 | 2 | 0.96 | 2.49 | 1.11 | 1.85 | no |
  | 10 | 10 | 0.96 | 2.64 | 1.10 | 1.86 | no |
  | 10 | 50 | 0.95 | 2.78 | 1.08 | 1.65 | no |
  | 50 | 0.5 | 0.94 | 2.83 | 1.04 | 1.38 | no |
  | 50 | 2 | 0.94 | 3.03 | 1.04 | 1.39 | no |
  | 50 | 10 | 0.94 | — | 1.04 | 0.00 | no |
  | 50 | 50 | 0.94 | — | 1.04 | 0.00 | no |

  Found on the way: `e_H` copies started right after a (re-)init counted the filter's unconverged v̂/b̂ as model error (single samples of 15–25 mm on some seeds); a copy now starts only when its start uncertainty carried to the horizon, √(F_H P F_Hᵀ)₀₀, is < 3 mm (settled ≈ 1.9 mm). Over 11 seeds healthy `e_H` is then 2.5 mm median, 3.1 mm max. T6 numbers with these defaults (seeds 0 / 1): NIS 0.95 / 0.92, `e_H` 2.80 / 2.53 mm, ratio +20 % → 2.4× / 2.9×, outliers gated 96 % / 94 %, x̂ error 0.68 / 0.66 mm, 0.41 ms per sample. 3 tests in `tests/test_twin_tune.py` (rule on a table, mismatch helper, defaults meet the rule on fresh seed 7). `tune_q` takes ≈ 4 min for 6 seeds × 16 pairs.)* Choose `q_v`, `q_b` defaults from synthetic sessions (NIS ≈ 1) and put
  them in `DEFAULT_CONFIG["beam"]["twin"]`. *Depends:* T6.
- [x] **T8 `bb-twin replay <run>` CLI.** *(done 2026-12-20: `bb-twin replay <runs…>` (path, name / prefix in `logs/`, or `latest`; `--param key=value` overrides the plant, `--no-plot`) → `twin.csv` (t_ms, z_mm, x_prior_mm, x_mm, v_mm_s, b_mm_s2, r_mm, nis, gated, e_H_mm, servo_cmd_deg, model_valid; empty = not computed), `twin_summary.json` (+ Q, params, synthetic truth), `twin.png` (z / x̂ / gated / servo, r, e_H, b̂); `bb-twin synth [--truth k=v] [--script default|excitation] [--replay]`; `twin.replay()` for code. Example: true ratio 0.18, config 0.15 → NIS 1.88, `e_H` 8.4 mm; with `--param ratio=0.18` → 0.95, 2.8 mm. On the real smoke runs (copies; no crash): empty beam stopped → 0 % model valid; two "empty beam" runs with in-range readings (hand / rail echo?) exposed two gaps, fixed: a reading > 10 mm outside the travel is not the ball (treated as out of gate), and b̂ is limited to k·g·sin(tilt limit) (it ran up to 5886 mm/s² with x̂ held at the end stop). 8 tests in `tests/test_twin_replay.py`.)* `twin.csv`, `twin_summary.json`, plot (x, x̂ and
  servo; r; `e_H`; b̂); script registered in `pyproject.toml`. *Depends:* T6. *Done when:* works on a synthetic and on the existing real
  smoke runs (no crash; stopped, no ball → model_valid / gated handled).

### M3 — Identification · ~1 day + data

- [x] **T9 Parameter fit.** *(done 2026-12-20: `twin.identify(runs, cfg)` + `bb-twin identify <runs> [--save] [--fit-delay] [--window 2]`; result in `logs/*_twin-identify/result.json`; `--save` writes `beam.linkage_ratio`, `beam.neutral_deg`, `beam.sim.servo_tau_s`, `beam.sim.friction_per_s` (+ `delay_ms` only with `--fit-delay`) with `update_config_keys`, refused if a fit ends on the edge of its first (wide) grid. **Cost:** per candidate one open-loop simulation of the whole run from rest (all N candidates as columns of `DelayLine` + `ServoChain`), then per 2 s window (every 1 s) the start position and speed fitted in closed form — the ball response is linear in them — and the residual summed. This is the `e_H` idea without the KF: no bias state (the "b frozen at 0" of the plan) and no dependence on the nominal model's v̂. Readings: those the nominal twin accepted; windows touching a travel end skipped. Stages (ratio, neutral) 13×13 → lag → friction, 3 rounds narrowing to ±2 grid steps; ≈ 5 s per 25 s run. **Findings:** (1) delay and τ are not separable from ball data — the ball position is the tilt integrated twice, so both mostly shift the response by d + τ, and the 20 ms PWM frame quantises d (a cost map shows a ridge along d + τ = const and identical costs for d = 5 / 10 ms). So the delay stays at its configured value and τ carries the total lag; the done-criterion "delay ±5 ms, τ ±10 ms" became **"d + τ ±10 ms"**. (2) Closed-loop data biases the lag low (the PID reacts to the measurement noise, so commands correlate with earlier noise in a window): 1 s windows up to −24 ms, 2 s windows ≤ −9 ms, 3 s too few windows. **Result**, 4 truths × 2 seeds (excitation script, σ 2 mm, 3 % outliers): ratio ≤ 1.7 %, neutral ≤ 0.22°, lag ≤ 8.5 ms (always a little low), friction 0.47–0.50 of 0.5. 7 tests in `tests/test_twin_identify.py`.)* `bb-twin identify <runs>`: minimise the `e_H` cost over windows
  with the vectorised `ServoChain` (N parameter sets per pass): stage 1 (ratio, neutral offset)
  grid, stage 2 (delay, tau) grid, stage 3 friction; two rounds of narrowing. Needs runs with
  excitation (`:step` runs, setpoint steps), not plain balancing. The KF bias is frozen at
  b = 0 during the fit (q_b = 0), otherwise b̂ absorbs the neutral offset and hides it.
  `--save` writes TW-D8 keys.
  *Depends:* T8. *Done when:* recovers the truth of synthetic sessions within ratio ±3 %, offset
  ±0.3 servo deg, ~~delay ±5 ms, tau ±10 ms~~ total lag d + τ ±10 ms (not separable, see above).
- [ ] **T10 🔒 Identify the real beam.** First from open-loop `:step 5` / `:step -5` runs right
  after calibration (servo connected, loop not closed yet): ratio, offset, delay, tau, in time to
  check the Phase 3 gains before the first closed loop. Later refine with setpoint-step runs once
  balancing works. Report the fitted values and `e_H` before/after.
- [ ] **T11 🔒 Sim-vs-real overlay** (plan Phase 4 step 5): same setpoint step on hardware and in
  `simulate_beam` with the identified config; figure for the report.

### M4 — Monitoring (Phase 6b, optional) · ~1.5 days

- [ ] **T12 Thresholds.** `bb-twin threshold <healthy runs>` → `beam.twin.thresholds`
  (mean + 3σ of the windowed r RMS, e_H RMS, reject rate, |b̂|). *Depends:* T8.
- [ ] **T13 Fault injection test.** Synthetic healthy vs faulty sessions (ratio −20 %, offset +1°,
  delay +30 ms, extra noise): detector fires on every fault, detection time logged, no alarm on
  healthy sessions. *Depends:* T12. *Done when:* test + table.
- [ ] **T14 Live twin in `bb-beam` (TW-D9).** `--twin` flag: step per row, `x̂` on the x plot, a
  residual panel, status line with r RMS / alarm, `twin.csv` written live. *Depends:* T6, T12.
- [ ] **T15 🔒 Real fault test**: shift neutral by a few degrees / add weight at one end while
  balancing; detection times.

### M5 — Report · ~0.5 day

- [ ] **T16 Figures and numbers.** Overlay (T11), r histogram, `e_H` vs horizon, identified vs
  calibrated values, detection-time table (T13/T15). Save to `docs/figures/twin_*`.

## 4. Working rules

- One task = code + tests + docs. When a task is done: tick it here (with the date), update
  CLAUDE.md (architecture / commands) and the plan's "Current state" if it changes what exists.
- `uv run pytest` passes after every task; T1 is never edited to make T2 pass.
- Real-data tasks (🔒) record their run folders and numbers under the task.

## 5. Schedule (deadline 2027-01-26; balancing gate Jan 3)

| When | Tasks | Why then |
|---|---|---|
| now – Dec 23 | M1, M2 (T1–T8) | no hardware; ready before the loop is closed |
| after calibration (late Dec) | T9, T10 (`:step` runs) | delay + ratio before the first closed loop (replaces the step test) |
| after first balancing | T10 refinement, T11 | needs setpoint steps |
| after the Jan 3 gate | M4 | optional Level 5 |
| Jan | T16 | report |

## 6. Risks

| Risk | Mitigation |
|---|---|
| Refactor changes the camera / beam sim numbers | T1 golden test before T2 |
| Model too poor before calibration | develop on synthetic sessions only; real-data tasks 🔒 |
| Closed-loop data too poor to identify parameters | `:step` and setpoint-step runs (T10) |
| Real PWM frame phase unknown | model the latch; delay fit absorbs the mean |
| Uno clock 0.5 % off | absorbed by the ratio fit; negligible per step |
| Twin slows or crashes `bb-beam` | TW-D9 |

## 7. Revision log

- v13 (2026-12-20, T9 done): identification by per-window least squares on the start state (no KF); only the total lag d + τ is identifiable, criterion changed accordingly; 2 s windows against the closed-loop bias. Open question for T10: a quick open-loop `A`-step test (ball put back every 1.6 s, 1 s windows) overestimated the lag (+11…+19 ms) — design the T10 step runs with ≥ 2 s per step.
- v12 (2026-12-20, T8 done, M2 complete): `bb-twin`; physical limits on readings beyond the travel and on b̂.
- v11 (2026-12-20, T7 done): Q from a robustness rule, not NIS alone; `e_H` copies start only on a settled filter.
- v10 (2026-12-20, T6 done): re-init also after 5 gated readings in a row; Q small (2 / 2): the model is exact on synthetic data, a large Q made `v̂` noisy and hid a wrong ratio in `e_H` (1.1× instead of 2×). Pushes are not in the `e_H` acceptance session (unmodelled by design; they show as gated readings).
- v9 (2026-12-20, T5 done): TW-D6 mapping made exact — the D-row offset already contains one link delay.
- v8 (2026-12-20, T4 done): synthetic sessions written by the real `Recorder`; `t_s` counts from the Recorder start, `t_ms` from the board start (constant offset, as in real runs).
- v7 (2026-12-20, T3 done): servo changes reach the plant through `FakeESP.servo_listener`; robust calibration fit.
- v6 (2026-12-20, T2 done): TW-D1 notes the two-factor linkage (bit-identity) and scalar `frame_s`.
- v5: tests never read `logs/`; identification first from open-loop `:step` runs (before the loop
  is closed); `model_valid` covers no ball / init / SWEEP; golden-file rule; working rules
  (tracker + docs per task); Phase 6 tuning ownership; script registration.
- v4: delay kept out of the shared code (`DelayLine` for the twin, `_run`'s index delay untouched)
  so bit-identity is guaranteed; one linkage formula for relative and absolute servo; command
  timing = send time + 2 ms; bias frozen during identification; offline generator calls FakeESP
  directly; measurable done-when criteria.
- v3: plant split into servo chain + ball (the KF owns x, v); synthetic data from FakeESP with a
  simulated clock instead of `simulate_beam`; open-loop horizon error as accuracy and fit cost;
  identification needs excitation runs and replaces the servo step test; identified values into
  existing config keys; live safety; schedule.
- v2: command reconstruction, absolute servo model, KF with bias, golden test, task details.
- v1: outline only.
