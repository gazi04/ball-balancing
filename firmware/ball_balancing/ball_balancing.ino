/*
  Ball-on-plate — Phase 1 test firmware for the ESP8266 (NodeMCU / Wemos D1
  mini), v0.2.

  Purpose: prove that (1) the laptop can talk to the ESP over USB serial,
  (2) both servos move correctly, and (3) measure the loop delay
  (bb-latency), BEFORE any control code is written.

  Wiring:
    Servo X signal -> D1 (GPIO5)      Servo Y signal -> D2 (GPIO4)
    Servo red      -> +5 V from phone charger (NOT the ESP 3V3 / VIN pin)
    Servo brown    -> charger GND, and charger GND -> ESP GND (common ground!)
    470-1000 uF capacitor across charger +5 V / GND, close to the servos

  Serial commands (115200 baud, one per line):
    ?                   ping            -> "PONG <t_ms> <version>"
    LED <0|1>           onboard LED     -> "OK LED <0|1>"   (latency test)
    A <deg_x> <deg_y>   servo angles    -> "OK A <x> <y>"   (0-180, decimals ok)
    C                   center servos   -> "OK C"
    SWEEP               60..120 deg sweep, blocks ~2 s (mechanical check only)
    P <x_mm> <y_mm>     ball position   -> "D <t_ms> <x> <y>"
    L                   ball lost       -> "D <t_ms> lost"
  At boot: "READY <version>". Unknown lines -> "ERR unknown: <line>".
*/
#include <Arduino.h>
#include <Servo.h>

const char *FW_VERSION = "0.2";

const uint8_t PIN_SERVO_X = D1;
const uint8_t PIN_SERVO_Y = D2;
const int SERVO_MIN_US = 500; // pulse range; SG90 is usually ~500-2400 us
const int SERVO_MAX_US = 2400;

Servo servoX, servoY;
char lineBuf[64];
uint8_t lineLen = 0;

// Microsecond output: ~0.1 deg resolution instead of the 1 deg of
// Servo.write(int).
int degToUs(float deg) {
  deg = constrain(deg, 0.0f, 180.0f);
  return SERVO_MIN_US + (int)lroundf((SERVO_MAX_US - SERVO_MIN_US) * deg / 180.0f);
}

void setServos(float degX, float degY) {
  servoX.writeMicroseconds(degToUs(degX));
  servoY.writeMicroseconds(degToUs(degY));
}

// The onboard LED (GPIO2) is active LOW.
void setLed(bool on) { digitalWrite(LED_BUILTIN, on ? LOW : HIGH); }

void handleLine(char *line) {
  float a, b;
  int v;
  if (strcmp(line, "?") == 0) {
    Serial.printf("PONG %lu %s\n", millis(), FW_VERSION);
  } else if (sscanf(line, "LED %d", &v) == 1 && (v == 0 || v == 1)) {
    setLed(v); // act first, reply after: the reply must not delay the event
    Serial.printf("OK LED %d\n", v);
  } else if (sscanf(line, "A %f %f", &a, &b) == 2) {
    a = constrain(a, 0.0f, 180.0f);
    b = constrain(b, 0.0f, 180.0f);
    setServos(a, b);
    Serial.printf("OK A %.1f %.1f\n", a, b);
  } else if (sscanf(line, "P %f %f", &a, &b) == 2) {
    Serial.printf("D %lu %.1f %.1f\n", millis(), a, b);
  } else if (strcmp(line, "L") == 0) {
    Serial.printf("D %lu lost\n", millis());
  } else if (strcmp(line, "C") == 0) {
    setServos(90, 90);
    Serial.println("OK C");
  } else if (strcmp(line, "SWEEP") == 0) {
    for (int d = 60; d <= 120; d++) {
      setServos(d, d);
      delay(15);
    }
    for (int d = 120; d >= 60; d--) {
      setServos(d, d);
      delay(15);
    }
    setServos(90, 90);
    Serial.println("OK SWEEP");
  } else if (lineLen > 0) {
    Serial.printf("ERR unknown: %s\n", line);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);
  setLed(false);
  servoX.attach(PIN_SERVO_X, SERVO_MIN_US, SERVO_MAX_US);
  servoY.attach(PIN_SERVO_Y, SERVO_MIN_US, SERVO_MAX_US);
  setServos(90, 90);
  Serial.printf("\nREADY %s\n", FW_VERSION);
}

void loop() {
  // Non-blocking line reader: never waits for a timeout, so the watchdog stays
  // happy.
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r')
      continue;
    if (c == '\n') {
      lineBuf[lineLen] = '\0';
      handleLine(lineBuf);
      lineLen = 0;
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = c;
    }
  }
  yield();
}
