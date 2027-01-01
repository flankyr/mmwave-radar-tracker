// Settings are not kept between visits, so every run starts from the defaults.
#pragma once
#include <stddef.h>
#include <stdint.h>
struct Preferences {
    void begin(const char*, bool) {}
    bool getBool(const char*, bool d) { return d; }
    uint8_t getUChar(const char*, uint8_t d) { return d; }
    int32_t getInt(const char*, int32_t d) { return d; }
    size_t getBytes(const char*, void*, size_t) { return 0; }
    void putBool(const char*, bool) {}
    void putUChar(const char*, uint8_t) {}
    void putInt(const char*, int32_t) {}
    void putBytes(const char*, const void*, size_t) {}
};
