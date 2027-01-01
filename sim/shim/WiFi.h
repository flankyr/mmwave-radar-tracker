#pragma once
#include "Arduino.h"
#define WIFI_STA 1
#define WIFI_IF_STA 0
#define WIFI_SECOND_CHAN_NONE 0
struct WiFiClass {
    void mode(int) {}
    void disconnect() {}
    String macAddress() { return "8C:94:DF:4E:F1:00"; }
};
static WiFiClass WiFi;
