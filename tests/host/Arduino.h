// Stand-in for the Arduino core, just enough to run either sketch on the laptop in simulated
// time (tests/test_firmware_host.py). The clock only moves when run.cpp advances it.
#pragma once
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <string>

#define PI 3.1415926535897932384626433832795
#define constrain(v, lo, hi) ((v) < (lo) ? (lo) : ((v) > (hi) ? (hi) : (v)))
#define F(text) text
#define IRAM_ATTR
enum { LOW, HIGH, INPUT, OUTPUT, CHANGE };
enum { D1 = 5, D5 = 14, D6 = 12 };  // NodeMCU names

extern uint64_t simUs;
inline uint32_t micros() { return (uint32_t)simUs; }
inline uint32_t millis() { return (uint32_t)(simUs / 1000); }
inline void delayMicroseconds(unsigned) {}
inline void yield() {}
inline void noInterrupts() {}
inline void interrupts() {}
inline void pinMode(int, int) {}
inline int digitalPinToInterrupt(int pin) { return pin; }
void attachInterrupt(int, void (*isr)(), int);
void digitalWrite(int pin, int level);  // the falling trigger edge starts a simulated echo
int digitalRead(int pin);

inline char *dtostrf(double v, signed char width, unsigned char prec, char *out) {
  sprintf(out, "%*.*f", width, prec, v);
  return out;
}
inline char *ultoa(unsigned long v, char *out, int) { sprintf(out, "%lu", v); return out; }
inline char *ltoa(long v, char *out, int) { sprintf(out, "%ld", v); return out; }

struct SerialPort {
  std::deque<char> rx;
  std::string tx;  // the unfinished line
  void begin(long) {}
  int available() { return (int)rx.size(); }
  int read() { char c = rx.front(); rx.pop_front(); return c; }
  int availableForWrite() { return 63; }  // Uno: 64-byte buffer, empty
  size_t write(const char *b, size_t n) {
    for (size_t i = 0; i < n; i++) {
      if (b[i] != '\n') { if (b[i] != '\r') tx += b[i]; continue; }
      if (!tx.empty()) ::printf("%llu %s\n", (unsigned long long)simUs, tx.c_str());
      tx.clear();
    }
    return n;
  }
  void println(const char *s) { write(s, strlen(s)); write("\n", 1); }
  int printf(const char *fmt, ...) {
    char b[256];
    va_list a;
    va_start(a, fmt);
    int n = vsnprintf(b, sizeof(b), fmt, a);
    va_end(a);
    write(b, strlen(b));
    return n;
  }
};
extern SerialPort Serial;
