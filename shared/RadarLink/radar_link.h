#pragma once
// =========================================================================
// RadarLink — the ESP-NOW packet shared by BOTH units.
//   radar-unit  (ESP32-WROOM-32E dev board)  sends one packet per LD2450 frame
//   cyd-display (CYD)                         receives and draws them
//
// Both PlatformIO projects pull this one file in through
//   lib_deps = symlink://../shared/RadarLink
// so the struct can never drift out of sync. If you change the layout,
// bump PROTOCOL_VERSION: the CYD rejects packets with a different version.
// =========================================================================
#include <stdint.h>

namespace radarlink {

// v1: targets packed at the front, `count` field
// v2: targets stay in the LD2450's tracking slots, `mask` field (2026-10-30)
constexpr uint8_t  PROTOCOL_VERSION = 2;
constexpr uint8_t  MAX_TARGETS      = 3;
constexpr uint8_t  WIFI_CHANNEL     = 1;     // both radios must use the same channel
constexpr uint32_t LINK_TIMEOUT_MS  = 500;   // CYD clears targets after this much silence

// Display unit (CYD) Wi-Fi station MAC — measured 2026-10-30.
constexpr uint8_t DISPLAY_MAC[6] = {0x8C, 0x94, 0xDF, 0x4E, 0xF1, 0x00};

// `packed` = no padding bytes, so the byte layout is exactly what you read.
struct __attribute__((packed)) Target {
    int16_t x_mm;       // + = right of the radar face
    int16_t y_mm;       // distance straight out from the face
    int16_t speed_cms;  // + = moving away, - = approaching (measured in Phase 3)
};

struct __attribute__((packed)) Packet {
    uint8_t  version;               // must equal PROTOCOL_VERSION
    uint8_t  mask;                  // bit i set = slot i holds a target
    uint16_t seq;                   // +1 every packet, wraps at 65535
    Target   t[MAX_TARGETS];        // t[i] = LD2450 tracking slot i
};

inline bool slotValid(const Packet& p, uint8_t i) { return (p.mask >> i) & 1u; }

static_assert(sizeof(Target) == 6,  "Target must be 6 bytes");
static_assert(sizeof(Packet) == 22, "Packet must be 22 bytes");   // ESP-NOW max is 250

}  // namespace radarlink
