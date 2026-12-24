#pragma once
enum { WIFI_OFF };
struct WiFiStub {
  void mode(int) {}
  void forceSleepBegin() {}
};
static WiFiStub WiFi;
