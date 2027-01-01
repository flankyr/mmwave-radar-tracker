#pragma once
#include "sim.h"
#define VSPI 3
#define HSPI 2
#define MSBFIRST 1
#define SPI_MODE0 0
#define SPI_MODE3 3
struct SPISettings { SPISettings(uint32_t = 0, int = 0, int = 0) {} };
class SPIClass {
public:
    SPIClass(int = 0) {}
    void begin(int = 0, int = 0, int = 0, int = 0) {}
    void end() {}
    void setFrequency(uint32_t) {}
    void beginTransaction(SPISettings) {}
    void endTransaction() {}
    uint8_t transfer(uint8_t b) { sim::spi(b); return 0; }
    uint16_t transfer16(uint16_t v) { sim::spi(v >> 8); sim::spi(v & 0xFF); return 0; }
    void transfer(void* p, uint32_t n) { for (uint32_t i = 0; i < n; i++) sim::spi(((uint8_t*)p)[i]); }
};
extern SPIClass SPI;
