#pragma once
// =========================================================================
// HLK-LD2450 frame parser  (radar unit — ESP32-WROOM-32E)
//
// Frame (30 bytes, little-endian):
//   [0..3]   header  AA FF 03 00
//   [4..27]  3 target slots x 8 bytes:
//              X (2B sign-mag, mm) | Y (2B sign-mag, mm)
//              Speed (2B sign-mag, cm/s) | Resolution (2B unsigned, mm)
//   [28..29] footer  55 CC
//
// Sign-magnitude: bit15 = 1 -> positive (value = raw - 0x8000)
//                 bit15 = 0 -> negative (value = -raw)
// Empty slot: resolution == 0 (matches your LD2450-security parser).
//
// The parser is a byte-at-a-time state machine, so it re-synchronises by
// itself if bytes are lost or the ESP32 starts listening mid-frame.
// =========================================================================
#include <stdint.h>
#include <stddef.h>

namespace ld2450 {

constexpr size_t  FRAME_LEN   = 30;
constexpr size_t  MAX_TARGETS = 3;
constexpr uint8_t HEADER[4]   = {0xAA, 0xFF, 0x03, 0x00};
constexpr uint8_t FOOTER[2]   = {0x55, 0xCC};

// Sanity bounds — same as LD2450-security. Anything outside is noise.
constexpr int16_t X_MIN = -6500, X_MAX = 6500;   // mm, lateral
constexpr int16_t Y_MIN =     0, Y_MAX = 8500;   // mm, forward
constexpr int16_t V_MIN = -1000, V_MAX = 1000;   // cm/s

struct Target {
    int16_t  x_mm;       // + = right of the radar (looking out of its face)
    int16_t  y_mm;       // distance straight out from the face
    int16_t  speed_cms;  // sign as reported by the module (see notes in main.cpp)
    uint16_t res_mm;     // distance resolution
};

// Targets stay in the LD2450's own tracking slots (slot i = the module's
// target i). The module keeps a person in the same slot while it tracks
// them, so keeping slots lets the display give each person a stable dot.
struct Frame {
    uint8_t count;                 // number of valid slots (0..3)
    bool    valid[MAX_TARGETS];    // valid[i]: slot i holds a real target
    Target  t[MAX_TARGETS];        // indexed by slot; zeros where !valid
};

inline int16_t decodeSignMag(uint16_t raw) {
    return (raw & 0x8000) ? (int16_t)(raw - 0x8000) : (int16_t)(-(int32_t)raw);
}

class Parser {
public:
    // Feed one byte from the UART. Returns true when `out` holds a new frame.
    bool feed(uint8_t b, Frame& out) {
        if (pos_ < 4) {                         // --- hunting for header
            if (b == HEADER[pos_]) {
                buf_[pos_++] = b;
            } else {
                pos_ = (b == HEADER[0]) ? 1 : 0;  // AA could start a new header
                if (pos_) buf_[0] = b;
            }
            return false;
        }
        buf_[pos_++] = b;                       // --- collecting body
        if (pos_ < FRAME_LEN) return false;

        pos_ = 0;                               // full frame received
        if (buf_[28] != FOOTER[0] || buf_[29] != FOOTER[1]) {
            badFrames++;
            return false;
        }
        decode(out);
        goodFrames++;
        return true;
    }

    // Copy of the last raw 30 bytes (for the hex-dump debug mode).
    const uint8_t* raw() const { return buf_; }

    uint32_t goodFrames = 0;
    uint32_t badFrames  = 0;

private:
    void decode(Frame& out) {
        out.count = 0;
        for (size_t i = 0; i < MAX_TARGETS; i++) {
            const uint8_t* p = buf_ + 4 + i * 8;
            uint16_t rx  = p[0] | (p[1] << 8);
            uint16_t ry  = p[2] | (p[3] << 8);
            uint16_t rv  = p[4] | (p[5] << 8);
            uint16_t res = p[6] | (p[7] << 8);
            int16_t x = decodeSignMag(rx);
            int16_t y = decodeSignMag(ry);
            int16_t v = decodeSignMag(rv);
            bool ok = res != 0 &&
                      x >= X_MIN && x <= X_MAX &&
                      y >= Y_MIN && y <= Y_MAX &&
                      v >= V_MIN && v <= V_MAX;
            out.valid[i] = ok;
            out.t[i] = ok ? Target{x, y, v, res} : Target{0, 0, 0, 0};
            if (ok) out.count++;
        }
    }

    uint8_t buf_[FRAME_LEN] = {0};
    size_t  pos_ = 0;
};

}  // namespace ld2450
