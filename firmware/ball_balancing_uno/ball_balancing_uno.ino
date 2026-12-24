/*
  Ball-on-beam (1D) — standalone controller, Arduino Uno port of v1.1.

  Same protocol, commands, replies and FW_VERSION as the ESP8266 sketch
  (firmware/ball_balancing/ball_balancing.ino, the fallback board), so the laptop
  side (link.py, bb-beam, tests/hw) works with either board. Filter + PID are
  copied unchanged; only board code differs (docs/1d-prototype-update.md §5.1b):
    - pins below; echo ISR on D2 (INT0, attachInterrupt works only on D2/D3)
    - no WiFi / IRAM_ATTR / yield()
    - AVR printf has no %f -> replies built with dtostrf (Out), byte-identical
      to the ESP's printf output
    - multi-byte ISR variables read with interrupts off (8-bit CPU)
    - AVR Servo is interrupt-driven: writeMicroseconds() does not block

  Wiring (Uno is 5 V: HC-SR04 connects DIRECTLY, no divider):
    Servo signal  -> D9    SG90: red +5 V (charger), brown GND
    HC-SR04 TRIG  -> D4    VCC +5 V (charger), GND common
    HC-SR04 ECHO  -> D2
    Charger GND <-> Uno GND (common ground), 470-1000 uF across charger 5 V.
    Uno powered from laptop USB. Never feed the charger 5 V into the Uno's 5V / VIN.
    Keep D0/D1 free (USB serial).

  Beam frame: x = d - d_center (origin at the pivot, +x away from the sensor).
  Positive tilt = +x end down. Servo deg = neutral + sign * tilt / ratio.

  Boots STOPPED. Commands (115200 baud, one per line):
    ?                       -> PONG <t_ms> <ver>
    E / S                   enable / stop (stop: servo to neutral, state reset)
    T <x_mm>                setpoint
    G <kp> <ki> <kd> [<d_cutoff_hz> <i_max_deg> <i_zone_mm>]
    N <deg>                 neutral servo angle (servo moves there if stopped)
    K <ratio> <sign> <tilt_max_deg> <d_center_mm>
    F <median_n> <jump_mm> <min_mm> <max_mm> <period_ms>
    M <pos_mm>              ball position from the laptop camera (source 1): one control
                            step, answered by its D line; -1 = ball not found.
                            "ERR source: M" while the source is the HC-SR04
    -- only while stopped (else "ERR busy: <cmd>"):
    I <source>              0 = HC-SR04 (at boot), 1 = camera (M lines, no trigger);
                            resets filter + PID
    A <deg>                 raw servo angle
    C                       servo to 90 (fit the horn)
    SWEEP                   neutral +-30 deg and back, non-blocking -> OK SWEEP
    R <dist_mm> [<dt_ms>]   replay one sample through a separate filter + PID
                            -> RD <dist> <x> <v> <u> <flags>   (parity test)
  Replies: OK <cmd> ... / ERR bad: <line> / ERR unknown: <line>.
  At boot: READY <ver>.

  Telemetry every sample (also while stopped):
    D <t_ms> <dist_mm> <x_mm> <v_mm_s> <u_deg> <flags>
    dist = raw reading (-1 = no echo / no ball); x, v, u = last accepted values.
    Source 1: one D per M; without an M for 75 ms the board takes a -1 sample itself.
    flags: 1 invalid reading, 2 outlier rejected, 4 tilt clamped,
           8 watchdog (no accepted reading for 200 ms -> level),
           16 enabled (u is applied to the servo only when this bit is set),
           32 silent (source 1: no M line came, the laptop is late or gone).
    The watchdog also clears filter + PID, so a ball that comes back somewhere else
    does not look like a fast ball.

  Keep this file, the ESP sketch, FakeESP / FW_VERSION in src/ball_balancing/link.py
  and the filter/PID in filters.py / controllers.py (BeamLoop) in sync (plan D7).
*/
#include <Arduino.h>
#include <Servo.h>
#include <stdlib.h>
#include <math.h>

const char *FW_VERSION = "1.1";

const uint8_t PIN_SERVO = 9;
const uint8_t PIN_TRIG = 4;
const uint8_t PIN_ECHO = 2;  // INT0
const int SERVO_MIN_US = 500; // SG90 pulse range; check with SWEEP
const int SERVO_MAX_US = 2400;

const float US_TO_MM = 0.1715f;          // 343 m/s, there and back: 0.343 / 2 mm/us
const uint32_t ECHO_TIMEOUT_US = 25000;  // no echo by then -> invalid sample
const uint32_t WATCHDOG_MS = 200;
const uint32_t SILENCE_US = 75000;  // source 1: one lost frame at 30 fps (66 ms) is not silence
const int MEDIAN_MAX = 7;
const int MAX_REJECTS = 3;  // jump gate gives up after this many in a row
const int SWEEP_SPAN = 30;  // deg either side of neutral
const uint32_t SWEEP_STEP_MS = 15;

enum : uint8_t {
  F_INVALID = 1, F_OUTLIER = 2, F_CLAMP = 4, F_WATCHDOG = 8, F_ENABLED = 16,
  F_SILENT = 32
};

// ---------------------------------------------------------------- output
// Line builder replacing the ESP's Serial.printf: AVR printf has no %f.
// f(v, p) prints like printf("%.<p>f") (dtostrf rounds the same way; inf/nan
// spelled as newlib/glibc do). Sized for the longest reply, "ERR unknown: " + a
// 95-char echoed line.
struct Out {
  char buf[120];
  uint8_t n = 0;

  Out &s(const char *t) {
    while (*t && n < sizeof(buf) - 1) buf[n++] = *t++;
    buf[n] = '\0';
    return *this;
  }
  Out &f(float v, uint8_t prec) {
    if (isnan(v)) return s("nan");
    if (isinf(v)) return s(v < 0 ? "-inf" : "inf");
    char t[48];  // max float: 39 digits + sign + point + decimals
    dtostrf(v, 0, prec, t);
    return s(t);
  }
  Out &u(unsigned long v) {
    char t[12];
    ultoa(v, t, 10);
    return s(t);
  }
  Out &i(long v) {
    char t[12];
    ltoa(v, t, 10);
    return s(t);
  }
  void send() {
    s("\n");
    Serial.write(buf, n);
  }
};

// ---------------------------------------------------------------- PID
// Line-by-line port of controllers.PID (derivative on measurement with a
// first-order velocity low-pass, integral zone + clamp, output clamp).
struct Pid {
  float kp = 0.028f, ki = 0.0f, kd = 0.028f;
  float tiltMax = 5.0f, dCutoffHz = 5.0f, iMax = 2.0f, iZone = 20.0f;
  bool havePrev = false;
  float xPrev = 0, v = 0, iTerm = 0;

  void reset() { havePrev = false; v = 0; iTerm = 0; }

  float update(float x, float target, float dt, bool &clamped) {
    if (!havePrev) { xPrev = x; havePrev = true; }
    float vRaw = (x - xPrev) / dt;
    xPrev = x;
    float alpha = dt / (dt + 1.0f / (2.0f * PI * dCutoffHz));
    v = v + alpha * (vRaw - v);
    float e = target - x;
    if (fabsf(e) < iZone) iTerm += ki * e * dt;
    iTerm = constrain(iTerm, -iMax, iMax);
    float u = kp * e - kd * v + iTerm;
    clamped = fabsf(u) > tiltMax;
    return constrain(u, -tiltMax, tiltMax);
  }
};

// ---------------------------------------------------------------- filter
// Mirror: filters.BeamFilter. Range check -> median of the last N accepted-range
// readings -> jump gate (reject a median that jumps > jump_mm from the last
// accepted value, at most MAX_REJECTS times in a row).
struct BeamFilter {
  int medianN = 3;
  float jumpMm = 50, minMm = 20, maxMm = 400;
  float buf[MEDIAN_MAX];
  int count = 0, idx = 0, rejects = 0;
  bool haveLast = false;
  float last = 0;

  void reset() { count = 0; idx = 0; rejects = 0; haveLast = false; }

  float median() {
    float s[MEDIAN_MAX];
    for (int i = 0; i < count; i++) s[i] = buf[i];
    for (int i = 1; i < count; i++) {  // insertion sort, n <= 7
      float k = s[i];
      int j = i - 1;
      while (j >= 0 && s[j] > k) { s[j + 1] = s[j]; j--; }
      s[j + 1] = k;
    }
    return (count % 2) ? s[count / 2] : 0.5f * (s[count / 2 - 1] + s[count / 2]);
  }

  // Returns 0 = accepted (out = filtered distance), else F_INVALID / F_OUTLIER.
  uint8_t update(float d, float &out) {
    if (!(d >= minMm && d <= maxMm)) return F_INVALID;  // also catches no echo (-1)
    buf[idx] = d;
    idx = (idx + 1) % medianN;
    if (count < medianN) count++;
    float m = median();
    if (haveLast && fabsf(m - last) > jumpMm && rejects < MAX_REJECTS) {
      rejects++;
      return F_OUTLIER;
    }
    rejects = 0;
    last = m;
    haveLast = true;
    out = m;
    return 0;
  }
};

// ---------------------------------------------------------------- one loop
// Mirror: controllers.BeamLoop. Filter + PID; dt accumulates over rejected
// samples so the PID always sees the time since its last update.
struct BeamLoop {
  BeamFilter filt;
  Pid pid;
  float dCenter = 150, target = 0;
  float x = 0, u = 0;
  float dtAcc = 0;

  void reset() { filt.reset(); pid.reset(); x = 0; u = 0; dtAcc = 0; }

  uint8_t step(float dist, float dt) {
    dtAcc += dt;
    float d;
    uint8_t flags = filt.update(dist, d);
    if (flags) return flags;
    x = d - dCenter;
    bool clamped;
    u = pid.update(x, target, dtAcc, clamped);
    dtAcc = 0;
    return clamped ? F_CLAMP : 0;
  }
};

// ---------------------------------------------------------------- state
Servo servo;
BeamLoop live, replay;
BeamLoop *const BOTH[] = {&live, &replay};  // no std::initializer_list on AVR
float neutralDeg = 90, ratio = 0.15f;
int servoSign = 1;
uint32_t periodUs = 30000;

bool enabled = false;
bool watchdogTripped = false;
uint32_t lastAcceptedMs = 0;

bool sweeping = false;
int sweepDeg = 0, sweepDir = 1, sweepLeg = 0;
uint32_t sweepNextMs = 0;

// echo timing, written by the ISR (32-bit on an 8-bit CPU: read with interrupts off)
volatile uint32_t echoRiseUs = 0, echoFallUs = 0;
volatile bool echoDone = false;
bool waiting = false;
uint32_t trigUs = 0, prevSampleUs = 0, nextTickUs = 0;
bool haveSample = false;
bool cameraSource = false;  // I 1: samples come from M lines, not from the echo

char lineBuf[96];
uint8_t lineLen = 0;

void echoIsr() {
  uint32_t t = micros();
  if (digitalRead(PIN_ECHO)) {
    echoRiseUs = t;
  } else if (echoRiseUs) {
    echoFallUs = t;
    echoDone = true;
  }
}

int degToUs(float deg) {
  deg = constrain(deg, 0.0f, 180.0f);
  return SERVO_MIN_US + (int)lroundf((SERVO_MAX_US - SERVO_MIN_US) * deg / 180.0f);
}

// AVR Servo: Timer1 ISR generates the pulses; writeMicroseconds() only stores the
// width and returns at once. That ISR can delay the echo ISR by a few us (~1 mm).
void setServo(float deg) { servo.writeMicroseconds(degToUs(deg)); }

void applyTilt(float tilt) { setServo(neutralDeg + servoSign * tilt / ratio); }

void resetAll() {
  live.reset();
  replay.reset();
  watchdogTripped = false;
}

// ---------------------------------------------------------------- sampling
void trigger() {
  noInterrupts();
  echoRiseUs = 0;
  echoDone = false;
  interrupts();
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);  // 10 us pulse, the only busy-wait in the loop
  digitalWrite(PIN_TRIG, LOW);
  trigUs = micros();
  waiting = true;
}

void sendTelemetry(float dist, uint8_t flags) {
  Out o;
  o.s("D ").u(millis()).s(" ").f(dist, 1).s(" ").f(live.x, 2).s(" ").f(live.pid.v, 2)
   .s(" ").f(live.u, 3).s(" ").u(flags).s("\n");
  if (Serial.availableForWrite() >= o.n) Serial.write(o.buf, o.n);  // else drop
}

void processSample(float dist, uint32_t sampleUs, uint8_t extraFlags) {
  float dt = haveSample ? (sampleUs - prevSampleUs) * 1e-6f : periodUs * 1e-6f;
  if (dt < 0.001f) dt = 0.001f;  // two M lines read in one go
  prevSampleUs = sampleUs;
  haveSample = true;

  uint8_t flags = live.step(dist, dt) | extraFlags;
  uint32_t ms = millis();
  if (!(flags & (F_INVALID | F_OUTLIER))) lastAcceptedMs = ms;

  if (enabled) {
    flags |= F_ENABLED;
    if (ms - lastAcceptedMs > WATCHDOG_MS) {
      if (!watchdogTripped) {
        setServo(neutralDeg);
        watchdogTripped = true;
      }
      live.filt.reset();  // old positions would give a false speed when the ball is back
      live.pid.reset();
      live.dtAcc = 0;
      flags |= F_WATCHDOG;
    } else if (!(flags & (F_INVALID | F_OUTLIER))) {
      watchdogTripped = false;
      applyTilt(live.u);
    }
  }
  sendTelemetry(dist, flags);
}

// Source 1: samples come from M lines (handleLine). Here only what must happen without
// them: a -1 sample when the laptop is silent, and the watchdog exactly on time.
void serviceCamera() {
  uint32_t now = micros();
  bool silent = now - prevSampleUs > SILENCE_US;
  bool overdue = enabled && !watchdogTripped && millis() - lastAcceptedMs > WATCHDOG_MS;
  if (silent || overdue) processSample(-1, now, silent ? F_SILENT : 0);
}

void setSource(bool camera) {
  cameraSource = camera;
  resetAll();
  waiting = false;
  haveSample = false;
  prevSampleUs = micros();
  nextTickUs = prevSampleUs + periodUs;
}

void serviceSensor() {
  uint32_t now = micros();
  if (waiting) {
    noInterrupts();
    bool done = echoDone;
    uint32_t rise = echoRiseUs, fall = echoFallUs;
    interrupts();
    if (done) {
      waiting = false;
      processSample((fall - rise) * US_TO_MM, trigUs, 0);
    } else if (now - trigUs > ECHO_TIMEOUT_US) {
      waiting = false;
      processSample(-1, trigUs, 0);  // no echo
    }
  }
  if ((int32_t)(now - nextTickUs) >= 0) {
    nextTickUs += periodUs;
    if ((int32_t)(now - nextTickUs) >= 0) nextTickUs = now + periodUs;  // fell behind
    if (!waiting) trigger();
  }
}

// ---------------------------------------------------------------- sweep
void serviceSweep() {
  if (!sweeping || (int32_t)(millis() - sweepNextMs) < 0) return;
  sweepNextMs += SWEEP_STEP_MS;
  sweepDeg += sweepDir;
  setServo(neutralDeg + sweepDeg);
  if (sweepLeg == 0 && sweepDeg <= -SWEEP_SPAN) { sweepDir = 1; sweepLeg = 1; }
  else if (sweepLeg == 1 && sweepDeg >= SWEEP_SPAN) { sweepDir = -1; sweepLeg = 2; }
  else if (sweepLeg == 2 && sweepDeg <= 0) {
    sweeping = false;
    setServo(neutralDeg);
    Serial.println(F("OK SWEEP"));
  }
}

// ---------------------------------------------------------------- commands
// Parses up to `maxN` numbers after the command word; returns the count, or -1
// if anything is not a number or there are too many. (strtod: float == double on AVR.)
int parseNums(char *args, float *out, int maxN) {
  int n = 0;
  for (char *tok = strtok(args, " "); tok; tok = strtok(nullptr, " ")) {
    char *end;
    float v = strtod(tok, &end);
    if (*end != '\0' || n >= maxN) return -1;
    out[n++] = v;
  }
  return n;
}

void replyLine(const char *prefix, const char *text) {
  Out o;
  o.s(prefix).s(text).send();
}

void handleLine(char *line) {
  if (lineLen == 0) return;
  char copy[sizeof(lineBuf)];
  strcpy(copy, line);
  char *cmd = strtok(copy, " ");
  char *rest = strtok(nullptr, "");
  char empty[] = "";
  float a[6];
  int n = parseNums(rest ? rest : empty, a, 6);
  bool busy = enabled || sweeping;
  Out o;

  if (n < 0) {
    replyLine("ERR bad: ", line);
  } else if (!strcmp(cmd, "?") && n == 0) {
    o.s("PONG ").u(millis()).s(" ").s(FW_VERSION).send();
  } else if (!strcmp(cmd, "E") && n == 0) {
    if (sweeping) { Serial.println(F("ERR busy: E")); return; }
    live.pid.reset();
    watchdogTripped = false;
    lastAcceptedMs = millis();
    enabled = true;
    Serial.println(F("OK E"));
  } else if (!strcmp(cmd, "S") && n == 0) {
    enabled = false;
    sweeping = false;
    resetAll();
    setServo(neutralDeg);
    Serial.println(F("OK S"));
  } else if (!strcmp(cmd, "M") && n == 1) {
    if (cameraSource) processSample(a[0], micros(), 0);
    else Serial.println(F("ERR source: M"));
  } else if (!strcmp(cmd, "T") && n == 1) {
    live.target = replay.target = a[0];
    o.s("OK T ").f(a[0], 1).send();
  } else if (!strcmp(cmd, "G") && (n == 3 || n == 6)) {
    if (n == 6 && (a[3] <= 0 || a[4] < 0 || a[5] < 0)) { replyLine("ERR bad: ", line); return; }
    for (BeamLoop *b : BOTH) {
      b->pid.kp = a[0]; b->pid.ki = a[1]; b->pid.kd = a[2];
      if (n == 6) { b->pid.dCutoffHz = a[3]; b->pid.iMax = a[4]; b->pid.iZone = a[5]; }
    }
    o.s("OK G ").f(live.pid.kp, 4).s(" ").f(live.pid.ki, 4).s(" ").f(live.pid.kd, 4).s(" ")
     .f(live.pid.dCutoffHz, 2).s(" ").f(live.pid.iMax, 2).s(" ").f(live.pid.iZone, 1).send();
  } else if (!strcmp(cmd, "N") && n == 1 && a[0] >= 0 && a[0] <= 180) {
    neutralDeg = a[0];
    if (!busy) setServo(neutralDeg);
    o.s("OK N ").f(neutralDeg, 1).send();
  } else if (!strcmp(cmd, "K") && n == 4 && a[0] > 0 && (a[1] == 1 || a[1] == -1) && a[2] > 0) {
    ratio = a[0];
    servoSign = (int)a[1];
    live.pid.tiltMax = replay.pid.tiltMax = a[2];
    live.dCenter = replay.dCenter = a[3];
    o.s("OK K ").f(ratio, 4).s(" ").i(servoSign).s(" ").f(a[2], 2).s(" ").f(a[3], 1).send();
  } else if (!strcmp(cmd, "F") && n == 5 && a[0] >= 1 && a[0] <= MEDIAN_MAX &&
             a[0] == (int)a[0] && a[1] > 0 && a[2] < a[3] && a[4] >= 25 && a[4] <= 100) {
    for (BeamLoop *b : BOTH) {
      b->filt.medianN = (int)a[0]; b->filt.jumpMm = a[1];
      b->filt.minMm = a[2]; b->filt.maxMm = a[3];
      b->filt.reset();
    }
    periodUs = (uint32_t)(a[4] * 1000);
    o.s("OK F ").i((int)a[0]).s(" ").f(a[1], 1).s(" ").f(a[2], 1).s(" ").f(a[3], 1).s(" ")
     .f(a[4], 0).send();
  } else if (!strcmp(cmd, "A") || !strcmp(cmd, "C") || !strcmp(cmd, "SWEEP") || !strcmp(cmd, "R") ||
             !strcmp(cmd, "I")) {
    if (busy) { replyLine("ERR busy: ", cmd); return; }
    if (!strcmp(cmd, "A") && n == 1) {
      float d = constrain(a[0], 0.0f, 180.0f);
      setServo(d);
      o.s("OK A ").f(d, 1).send();
    } else if (!strcmp(cmd, "C") && n == 0) {
      setServo(90);
      Serial.println(F("OK C"));
    } else if (!strcmp(cmd, "SWEEP") && n == 0) {
      sweeping = true;
      sweepDeg = 0; sweepDir = -1; sweepLeg = 0;
      sweepNextMs = millis();
    } else if (!strcmp(cmd, "I") && n == 1 && (a[0] == 0 || a[0] == 1)) {
      setSource(a[0] == 1);
      o.s("OK I ").i(cameraSource).send();
    } else if (!strcmp(cmd, "R") && (n == 1 || (n == 2 && a[1] > 0))) {
      float dt = (n == 2 ? a[1] : periodUs / 1000.0f) * 1e-3f;
      uint8_t f = replay.step(a[0], dt);
      o.s("RD ").f(a[0], 1).s(" ").f(replay.x, 3).s(" ").f(replay.pid.v, 3).s(" ")
       .f(replay.u, 4).s(" ").u(f).send();
    } else {
      replyLine("ERR bad: ", line);
    }
  } else if (!strcmp(cmd, "?") || !strcmp(cmd, "E") || !strcmp(cmd, "S") || !strcmp(cmd, "T") ||
             !strcmp(cmd, "G") || !strcmp(cmd, "N") || !strcmp(cmd, "K") || !strcmp(cmd, "F") ||
             !strcmp(cmd, "M")) {
    replyLine("ERR bad: ", line);
  } else {
    replyLine("ERR unknown: ", line);
  }
}

// ---------------------------------------------------------------- main
void setup() {
  Serial.begin(115200);
  pinMode(PIN_TRIG, OUTPUT);
  digitalWrite(PIN_TRIG, LOW);
  pinMode(PIN_ECHO, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_ECHO), echoIsr, CHANGE);
  servo.attach(PIN_SERVO, SERVO_MIN_US, SERVO_MAX_US);
  setServo(neutralDeg);
  nextTickUs = micros() + periodUs;
  Out o;
  o.s("\nREADY ").s(FW_VERSION).send();
}

void loop() {
  // Non-blocking line reader: never waits, so the loop and the watchdog keep running.
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      lineBuf[lineLen] = '\0';
      handleLine(lineBuf);
      lineLen = 0;
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = c;
    }
  }
  if (cameraSource) serviceCamera();
  else serviceSensor();
  serviceSweep();
}
