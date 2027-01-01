// What the shims call when the firmware touches hardware.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace sim {
extern uint32_t nowMs;
extern uint32_t battMilliVolts;
extern bool     touchDown;
extern int      touchX, touchY;              // screen pixels
void pin(int pin, int v);                    // digitalWrite
void ledc(int ch, uint32_t duty);            // PWM: LEDs, backlight, speaker
void tone(int ch, uint32_t hz);
void spi(uint8_t b);                         // one byte to the display controller
int  serialAvailable(int port);
int  serialRead(int port);
void log(const char* s, size_t n);           // Serial output of the unit now running
bool radio(const uint8_t* data, int len);    // ESP-NOW send; true = acknowledged
}
