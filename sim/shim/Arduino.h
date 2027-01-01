// Minimal Arduino core for running the firmware off the board.
// Time is virtual: millis() only moves when delay() is called or the host steps.
#pragma once
#include <math.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <algorithm>
#include <string>
#include "sim.h"

using std::max;
using std::min;
typedef bool boolean;
typedef uint8_t byte;

#define HIGH 1
#define LOW 0
#define INPUT 1
#define OUTPUT 3
#define PI 3.1415926535897932384626433832795
#define DEG_TO_RAD 0.017453292519943295769236907684886
#define RAD_TO_DEG 57.295779513082320876798154814105
#define PROGMEM
#define PSTR(s) (s)
#define F(s) (s)
#define pgm_read_byte(p) (*(const uint8_t*)(p))
#define pgm_read_word(p) (*(const uint16_t*)(p))
#define pgm_read_dword(p) (*(const uint32_t*)(p))
#define constrain(v, lo, hi) ((v) < (lo) ? (lo) : ((v) > (hi) ? (hi) : (v)))
#define bitRead(v, b) (((v) >> (b)) & 1)
#define ADC_11db 3
#define SERIAL_8N1 0

inline long map(long x, long a, long b, long c, long d) { return (x - a) * (d - c) / (b - a) + c; }
inline uint32_t millis() { return sim::nowMs; }
inline uint32_t micros() { return sim::nowMs * 1000u; }
inline void delay(uint32_t ms) { sim::nowMs += ms; }
inline void delayMicroseconds(uint32_t) {}
inline void yield() {}
inline void pinMode(int, int) {}
inline void digitalWrite(int pin, int v) { sim::pin(pin, v); }
#define digitalPinToBitMask(p) (1u << (p))
inline long random(long a, long b) { return a + rand() % (b > a ? b - a : 1); }
inline long random(long n) { return random(0L, n); }
inline int digitalRead(int) { return 1; }
inline uint32_t analogReadMilliVolts(int) { return sim::battMilliVolts / 2; }   // board has a 1:2 divider
inline void analogSetPinAttenuation(int, int) {}

inline void ledcSetup(int, double, int) {}
inline void ledcAttachPin(int, int) {}
inline void ledcWrite(int ch, uint32_t duty) { sim::ledc(ch, duty); }
inline void ledcWriteTone(int ch, double hz) { sim::tone(ch, (uint32_t)hz); }

typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(m) (void)(m)
#define portEXIT_CRITICAL(m) (void)(m)
#define portENTER_CRITICAL_ISR(m) (void)(m)
#define portEXIT_CRITICAL_ISR(m) (void)(m)

class String {
public:
    String(const char* s = "") : s_(s ? s : "") {}
    String(const std::string& s) : s_(s) {}
    const char* c_str() const { return s_.c_str(); }
    unsigned length() const { return (unsigned)s_.size(); }
    void toCharArray(char* b, unsigned n) const { snprintf(b, n, "%s", s_.c_str()); }
    char charAt(unsigned i) const { return i < s_.size() ? s_[i] : 0; }
    String operator+(const char* t) const { return String(s_ + t); }
    bool operator==(const char* t) const { return s_ == t; }
    bool operator!=(const char* t) const { return s_ != t; }
private:
    std::string s_;
};
inline char* ltoa(long v, char* b, int base) { snprintf(b, 34, base == 16 ? "%lx" : "%ld", v); return b; }

class Print {
public:
    virtual ~Print() {}
    virtual size_t write(uint8_t) { return 1; }
    size_t print(const char* s) { size_t n = 0; while (*s) n += write((uint8_t)*s++); return n; }
    size_t print(const String& s) { return print(s.c_str()); }
};

class HardwareSerial {
public:
    explicit HardwareSerial(int port) : port_(port) {}
    void begin(uint32_t, int = 0, int = 0, int = 0) {}
    void setRxBufferSize(size_t) {}
    int available() { return sim::serialAvailable(port_); }
    int read() { return sim::serialRead(port_); }
    void print(const char* s) { sim::log(s, strlen(s)); }
    void println(const char* s = "") { print(s); print("\n"); }
    void printf(const char* f, ...) __attribute__((format(printf, 2, 3))) {
        char b[512];
        va_list a;
        va_start(a, f);
        vsnprintf(b, sizeof b, f, a);
        va_end(a);
        print(b);
    }
private:
    int port_;
};
static HardwareSerial Serial(0), Serial2(2);

struct EspClass { uint32_t getFreeHeap() { return 180 * 1024; } };
static EspClass ESP;
