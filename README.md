# Ball-on-beam balancer (1D)

A ball rolls in a cardboard V-channel tilted by one SG90 servo. The laptop webcam measures the ball and
sends its position over USB; an Arduino Uno (ESP8266 NodeMCU as fallback) runs filtering → PID → servo.

> **Status 2026-12-23:** the camera can be placed and checked (`bb-cam`), the ball tracked in mm
> (`bb-track`), and firmware 1.1 accepts positions over USB (`I 1`, `M <mm>`), but nothing connects tracker and
> board yet (`docs/implementation-plan.md`, D8). By default the board still reads the HC-SR04, which failed on the round ball (`docs/sensor-test.md` §8).
> `bb-beam` needs firmware 1.1: flash the board after updating.

## Quick start

```bash
uv sync
uv run pytest                                  # tests, no hardware needed
arduino-cli compile firmware/ball_balancing_uno            # Arduino Uno (first choice)
arduino-cli upload -p /dev/ttyUSB0 firmware/ball_balancing_uno
# ESP8266 fallback: same with firmware/ball_balancing
uv run bb-beam                                 # push config, record telemetry, live plot
uv run bb-beam --port fake                     # same, without hardware
uv run bb-beam --port fake --plant             # simulated ball, to practise calibration
uv run bb-cam                                  # place the webcam, check its view (docs/camera-setup.md)
uv run bb-cam --check                          # before a session: did the camera or base move?
uv run bb-track                                # calibrate and show the ball position (docs/ball-tracking.md)
uv run bb-sensor-report                        # grade the sensor-only test (docs/sensor-test.md)
uv run bb-twin replay latest                   # digital twin on the last run: twin.csv, twin_summary.json, twin.png
uv run bb-twin synth --replay                  # synthetic run with a known truth, then replay it
```

The Uno in use is a CH340 clone on `/dev/ttyUSB0` (a genuine Uno shows up as `/dev/ttyACM0`);
set `serial_port` in `config.json` to match.

In `bb-beam`, type `E` to start balancing, `S` to stop, `T <mm>` for a setpoint, `q` to quit.
Lines starting with `:` are calibration helpers (firmware stopped): `:center`, `:step 5` /
`:step -5`, `:neutral <deg>`, `:drift`, `:ratio`, `:show`, `:save` — `:help` lists them.
Runs are saved to `logs/<timestamp>_beam/`.

Settings live in `config.json` (copy `config.example.json`), never in code.

## Docs

- `docs/implementation-plan.md` — roadmap, current state, protocol, next actions
- `docs/1d-prototype-build-specs.md` — how the beam is built
- `docs/1d-prototype-update.md` — design decisions, electronics, wiring
- `docs/camera-setup.md` — where the webcam goes, and how to check it
- `docs/ball-tracking.md` — how the ball is found, and how to calibrate it
- `docs/sensor-test.md` — HC-SR04 test: steps and results (failed 2026-12-23)
- `docs/ball-balancing-project.md` — original spec: ball model, PID design, metrics
