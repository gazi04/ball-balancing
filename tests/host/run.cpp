// Runs a sketch (-DSKETCH="...") in simulated time. stdin: "<t_us> <line>" in time order;
// the line reaches the board at t_us. "=dist <mm>" sets the simulated echo (-1 = none),
// "=end" stops. stdout: "<t_us> <line>" per line sent, "<t_us> SERVO <us>" per servo write.
#include "Arduino.h"
#include SKETCH

uint64_t simUs = 0;
SerialPort Serial;

static void (*isr)() = nullptr;
static float echoMm = -1;
static uint64_t riseAt = 0, fallAt = 0;
static int trigLevel = LOW, echoLevel = LOW;

void attachInterrupt(int, void (*f)(), int) { isr = f; }
int digitalRead(int) { return echoLevel; }
void digitalWrite(int, int level) {
  if (trigLevel == HIGH && level == LOW && echoMm >= 0) {
    riseAt = simUs + 450;
    fallAt = riseAt + (uint64_t)lroundf(echoMm / US_TO_MM);
  }
  trigLevel = level;
}

static void edge(uint64_t &at, int level) {
  uint64_t now = simUs;
  simUs = at;
  at = 0;
  echoLevel = level;
  isr();
  simUs = now;
}

static void advance(uint64_t to) {
  while (simUs < to) {
    simUs = simUs + 100 < to ? simUs + 100 : to;  // one loop() pass per 0.1 ms
    if (riseAt && riseAt <= simUs) edge(riseAt, HIGH);
    if (fallAt && fallAt <= simUs) edge(fallAt, LOW);
    loop();
  }
}

int main() {
  char line[256];
  setup();
  while (fgets(line, sizeof(line), stdin)) {
    char *rest;
    advance(strtoull(line, &rest, 10));
    rest++;
    if (!strncmp(rest, "=end", 4)) break;
    if (!strncmp(rest, "=dist ", 6)) { echoMm = strtof(rest + 6, nullptr); continue; }
    for (char *c = rest; *c; c++) Serial.rx.push_back(*c);
    loop();
  }
}
