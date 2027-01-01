// Returns raw controller readings, using the calibration measured on the board.
#pragma once
#include <stdint.h>
#include "SPI.h"
struct TS_Point { int16_t x, y, z; };
class XPT2046_Touchscreen {
public:
    XPT2046_Touchscreen(int, int) {}
    void begin(SPIClass&) {}
    void setRotation(int) {}
    bool touched() { return sim::touchDown; }
    TS_Point getPoint() {
        return { (int16_t)(312 + (3705 - 312) * (sim::touchX + 0.5f) / 320),
                 (int16_t)(571 + (3649 - 571) * (sim::touchY + 0.5f) / 240), 1000 };
    }
};
