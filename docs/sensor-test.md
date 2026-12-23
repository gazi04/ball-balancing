# Sensor-only test (Arduino Uno + HC-SR04 on the beam)

> **Result 2026-12-23: FAIL — the HC-SR04 is not used.** The ball is now measured by the laptop webcam
> (implementation plan D8). Results: §8. The procedure is kept for the report and in case an on-beam
> distance sensor is tried again; `bb-sensor-report` still works for it.

**Goal:** check that the HC-SR04 on the beam sees the ball, reads its position correctly along
the whole travel, and is quiet enough to balance with. Nothing else is connected: no servo, no
charger. This is plan Phase 4 step 1 (sensor characterisation + rail-echo check). The numbers it
produces go into `config.json` (`beam.sim`, `beam.filter`) and the Phase 3 sim.

Time: ~30 min. The firmware stays **stopped** the whole time (never type `E`): telemetry streams
anyway, and with no servo nothing can move.

---

## 1. Wiring (sensor only)

| HC-SR04 | Uno | |
|---|---|---|
| VCC | **5V** | the Uno's own 5 V pin is enough for the sensor alone (~15 mA) |
| GND | GND | |
| TRIG | D4 | |
| ECHO | D2 | direct, **no divider** (the Uno is 5 V) |

Uno → laptop by USB. Nothing on D9 (servo pin; the firmware sends pulses to an empty pin, harmless).
Use short jumper wires and fix them with tape so they don't pull on the glued sensor.

## 2. Flash and connect

```bash
arduino-cli compile firmware/ball_balancing_uno
ls /dev/ttyACM* /dev/ttyUSB*            # find the Uno
arduino-cli upload -p /dev/ttyUSB0 firmware/ball_balancing_uno
```

The Uno in use is a CH340 clone on `/dev/ttyUSB0`, which is already `serial_port` in `config.json`.
If it shows up elsewhere (a genuine Uno is `/dev/ttyACM0`), use that port here and in `config.json`.

**Smoke test** — 10 s, beam empty:

```bash
uv run bb-beam --no-plot --seconds 10 --note "smoke test, empty beam"
```

Pass: all config replies `OK`, then the summary line shows **rate ≈ 33 Hz**, late < 5 %, missing ≈ 0.
If there is no `READY`: wrong port, or the upload failed.

## 3. Marks on the beam

The beam is a **V-channel** with the sensor inside it at one end and a barrier at the other,
**28 cm** from the sensor front to the barrier (build spec §5). Positions are the **ball centre's
distance from the front of the sensor's two metal cans**. Pencil a mark on a channel edge at each:

| Mark | Centre from sensor front | Where |
|---|---|---|
| P1 | 6 cm | ball against the near stopper |
| P2 | 9 cm | |
| P3 | 13 cm | **pivot** (→ `d_center_mm`); if the real balance point is elsewhere, see below |
| P4 | 17 cm | |
| P5 | 21.5 cm | |
| P6 | 26.6 cm | 28 mm ball touching the far barrier (28 cm − ball radius) |

Expected reading ≈ centre − ball radius, so for the 28 mm ball ~46 mm at P1 up to ~252 mm at P6;
the empty beam reads the barrier at ~280 mm. If a mark can't be reached (bigger ball, thicker
barrier), measure the real position and put that number in the note. The report takes the pivot from
the run nearest 130 mm (within 15 mm); with another pivot, set `beam.d_center_mm` with `:center`. The exact offset doesn't matter; it must be
**the same at every mark**.

Keep the beam level and still (prop it, or hold the post) so the ball stays at the mark. Use
blu-tack or a fingertip *behind* the ball (on the far side from the sensor) if it rolls.

## 4. Runs

One run per line; each saves to `logs/<timestamp>_beam/`. The `--note` records what was done.

| # | Run | Command |
|---|---|---|
| 1 | **Empty beam** (rail-echo check) | `uv run bb-beam --no-plot --seconds 10 --note "empty beam"` |
| 2–7 | **Ball still at P1 … P6**, 10 s each | `uv run bb-beam --no-plot --seconds 10 --note "still P3 130mm"` |
| 8 | **Slow roll**: push the ball slowly from P1 to P6 and back, twice | `uv run bb-beam --seconds 20 --note "slow roll"` (live plot on) |
| 9 | **Hand test**: lift the ball off and put it back a few times | `uv run bb-beam --seconds 15 --note "remove/replace"` |

Optional: the 28 mm ball in use is small (weak echo, only ~28 mm between ball-at-barrier and barrier
readings). If you have a bigger one (40 mm ping-pong), repeat runs 4 and 7
(P3, P6) with it; the better one at P6 wins.

After each run the terminal prints `invalid …  outlier …  dist <mean> ± <std> mm`. Write them in
the table in §6 as you go. Raw readings are in `telemetry.csv` (`dist_mm`, −1 = no echo).

## 5. Pass / fail

| Check | Run | Pass | Usable (note it) | Fail → what to do |
|---|---|---|---|---|
| Loop rate | all | ≈ 33 Hz, late < 5 % | — | board problem → fall back to ESP (plan D7) |
| Empty beam | 1 | `-1` (no echo) or ≈ far barrier (~280 mm) | rare short readings < 5 % | short readings (< 230 mm) = **channel-wall or stopper echo** → tilt the sensor up slightly, raise it, or narrow `max_mm` |
| Noise (still) | 2–7 | std ≤ 3 mm | ≤ 8 mm (sim limit) | > 8 mm → bigger/smoother ball, re-aim sensor, VL53L0X |
| Dropouts / outliers (still) | 2–7 | invalid + outlier < 5 % | < 20 % (sim limit) | ≥ 20 % at a mark → that part of the travel is unusable; usually P6 (far, weak echo) |
| Linearity | 2–7 | reading − position offset equal at all marks within ±5 mm | ±10 mm | bigger → sensor sees something else (channel wall, stopper) at some marks |
| Near end | 2 (P1) | valid, ≥ 30 mm | — | < 30 mm is outside the range gate → lower `beam.filter.min_mm` (HC-SR04 min ≈ 20 mm) or move the stopper |
| Roll | 8 | smooth line in `plot.png`, no gaps or jumps along the whole travel | short gaps at the far end | dead zone / jumps → note where; same fixes as rail echo |
| Remove/replace | 9 | reading jumps to the empty-beam value and back cleanly | — | — |

**Overall pass** = loop rate, empty beam, noise, linearity and roll all pass or usable.
Then the sensor is good enough to close the loop.
**Board-related failures** (rate, resets, noise much worse than expected with clean wiring) → switch
to the ESP + divider (plan D7). **Sensor/mechanics failures** (rail echo, far-end dropouts) are not fixed
by changing boards.

## 6. Results sheet

**Automatic:** `uv run bb-sensor-report` finds the runs by their `--note` (keep the notes as in
§4: `empty beam`, `still P<n> <pos>mm`, `slow roll`, `remove/replace`; the latest run of each
wins, `smoke` runs are ignored), fills this sheet, grades every check of §5 and suggests the §7
config values. Output in `logs/<timestamp>_sensor-report/` (`report.md`, `summary.json`,
`plot.png`). `--since 20261220-1500` limits it to runs from then on; `--save` writes the
suggestions to `config.json` (only those keys, and only if the overall result is not `fail`).
All stats use the raw readings, not the firmware range gate.

By hand, if needed:

| Run | Position (cm) | Mean (mm) | Std (mm) | Invalid % | Outlier % | Offset = pos·10 − mean (mm) |
|---|---|---|---|---|---|---|
| empty | — | | | | | — |
| P1 | 6 | | | | | |
| P2 | 9 | | | | | |
| P3 | 13 | | | | | |
| P4 | 17 | | | | | |
| P5 | 21.5 | | | | | |
| P6 | 26.6 | | | | | |

## 7. What goes into config afterwards

(`uv run bb-sensor-report --save` does this.)

- `beam.d_center_mm` = mean reading at **P3** (ball at the pivot). Re-check later with the beam
  balanced on its real pivot (calibration step 2.1).
- `beam.filter.min_mm` / `max_mm`: ~10 mm below the P1 reading / ~10 mm above the P6 reading
  (and below any rail-echo distance seen in run 1).
- `beam.sim`: `noise_mm` = typical std of runs 2–7; `outlier_rate` and `dropout_rate`
  (invalid fraction) from the same runs.
  Then re-run `uv run bb-sim --beam --save` (plan §10).
- Ball choice, and the result line per mark, into the plan's decision log / open items.

## 8. Results (2026-12-23): fail

Smoke runs with the Uno (`logs/20261223-*_beam`), raw `dist_mm`; the nine official runs were not done.
"Expected" = distance of the target's front face from the sensor front + the 8–9 mm offset seen on flat
targets. Positions were set by hand.

| Target | Position | Expected (mm) | Raw reading (mm) |
|---|---|---|---|
| Empty beam (barrier) | 280 mm | 288 | 288.2 ± 1.6, no dropouts |
| Large card | 130 mm | 139 | 139.4 ± 0.3 |
| Small card 3 × 3 cm | 100 mm | 109 | **153.2 ± 1.5** |
| Small card 3 × 3 cm | 200 mm | 209 | 221.3 ± 0.4 |
| 28 mm ball in the V | 60 mm | 55 | 101.7 ± 7.0 |
| 28 mm ball in the V | 90 mm | 85 | 120.7 ± 2.9 |
| 28 mm ball in the V | 130 / 180 mm | 125 / 175 | ~310 / ~300: not the ball |
| 28 mm ball in the V | 230 mm and at the barrier | 225 / 261 | mostly or only no echo |
| 28 mm ball on rails | 60 / 130 / 215 mm | 55 / 125 / 210 | mostly 300–345, ~515 or no echo |
| 36 mm ball | 30 mm | 21 | 67.8 ± 2.1 |
| 36 mm ball | 60 mm | 51 | 114.4 ± 1.3 |
| 36 mm ball | 100 mm (2 runs) | 91 | 144.2, 153.9 |
| 36 mm ball | 150 mm (4 runs) | 141 | not seen twice, then 229.7, 222.2 |
| 36 mm ball | 200 mm (3 runs) | 191 | not seen reliably |

**Reading it**
- Board, wiring and loop are fine: 33.3 Hz, flat targets read steadily.
- The ball gives a weak echo. With the 28 mm ball at 60 mm the readings jump in ~4 mm steps, one
  ultrasound period: the module triggers some periods late.
- The small near card is also read 44 mm too long, so the sensor very probably sat too high for small
  near targets. At 200 mm that card is seen and the ball is not, which points to the ball's shape.
  Aim and shape were not fully separated: an aligned repeat was proposed but not done.
- Not fixable by calibration: the error grows with distance, repeats differ by up to 10 mm, and the far
  half of the travel is blind.
