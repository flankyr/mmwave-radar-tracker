// Joins the two firmware images and plays the parts of the hardware between them:
//   LD2450 UART bytes -> radar node -> ESP-NOW packet -> handheld -> ILI9341 pixels
// Exported functions are called from docs/radar.js (browser) and sim/test (Node).
#include <stdint.h>
#include <string.h>
#include <deque>
#include "shim/SPI.h"
#include "shim/esp_now.h"
#include "shim/sim.h"

void radar_setup();
void radar_loop();
void display_setup();
void display_loop();
uint32_t sim_goodFrames();
uint32_t sim_badFrames();
uint32_t sim_lostPackets();
void sim_readTracks(float*);

SPIClass SPI;

enum { RADAR = 0, DISPLAY_UNIT = 1 };
static int unit = RADAR;                     // whose code is running now

// ---- ILI9341: the three commands that draw pixels --------------------------
static constexpr int W = 320, H = 240;
static uint32_t fb[W * H];
static bool     isData = false, hiByte = true;
static uint8_t  cmd = 0, arg[4], nArg = 0, hi = 0;
static int      winX0 = 0, winX1 = 0, winY0 = 0, winY1 = 0, px = 0, py = 0;

static void pixel(uint16_t c) {
    if (px < W && py < H) {
        uint32_t r = (c >> 11) & 31, g = (c >> 5) & 63, b = c & 31;
        fb[py * W + px] = 0xFF000000u | ((b * 255 / 31) << 16) | ((g * 255 / 63) << 8) | (r * 255 / 31);
    }
    if (++px > winX1) { px = winX0; if (++py > winY1) py = winY0; }
}

// ---- State shared with the page ----------------------------------------------
static std::deque<uint8_t> uart;             // LD2450 -> radar node
static std::deque<char>    keys[2];          // Serial input of each unit
static char     logBuf[2][8192];
static uint32_t logLen[2] = {0, 0};
static uint32_t duty[16], toneHz = 0;
static int      ampPin = 1;
static uint8_t  lastPkt[64], uartIn[256];
static uint32_t pktCount = 0;
static bool     radarOn = true, dropNext = false;
static float    tracksOut[24];
static esp_now_recv_cb_t onRecvCb = nullptr;
static esp_now_send_cb_t onSendCb = nullptr;

namespace sim {
uint32_t nowMs = 0, battMilliVolts = 3960;
bool touchDown = false;
int  touchX = 0, touchY = 0;

void pin(int p, int v) {
    if (p == 2) isData = v;                  // display data/command line
    if (p == 4 && unit == DISPLAY_UNIT) ampPin = v;
}
void ledc(int ch, uint32_t d) { duty[ch & 15] = d; if (ch == 4 && d == 0) toneHz = 0; }
void tone(int ch, uint32_t hz) { if (ch == 4) toneHz = hz; }

void spi(uint8_t b) {
    if (!isData) { cmd = b; nArg = 0; hiByte = true; return; }
    if (cmd == 0x2A || cmd == 0x2B) {        // column / row window
        if (nArg < 4) arg[nArg++] = b;
        if (nArg == 4) {
            int a = arg[0] << 8 | arg[1], z = arg[2] << 8 | arg[3];
            if (cmd == 0x2A) { winX0 = px = a; winX1 = z; } else { winY0 = py = a; winY1 = z; }
        }
    } else if (cmd == 0x2C) {                // pixel data, RGB565 high byte first
        if (hiByte) hi = b; else pixel((uint16_t)(hi << 8 | b));
        hiByte = !hiByte;
    }
}
int serialAvailable(int port) { return port == 2 ? (int)uart.size() : (int)keys[unit].size(); }
int serialRead(int port) {
    if (port == 2) { if (uart.empty()) return -1; int b = uart.front(); uart.pop_front(); return b; }
    if (keys[unit].empty()) return -1;
    char c = keys[unit].front(); keys[unit].pop_front(); return c;
}
void log(const char* s, size_t n) {
    char* b = logBuf[unit];
    uint32_t& len = logLen[unit];
    if (len + n > sizeof logBuf[0]) len = 0;
    if (n > sizeof logBuf[0]) return;
    memcpy(b + len, s, n);
    len += n;
}
}  // namespace sim

int esp_now_init() { return 0; }
int esp_now_register_recv_cb(esp_now_recv_cb_t f) { onRecvCb = f; return 0; }
int esp_now_register_send_cb(esp_now_send_cb_t f) { onSendCb = f; return 0; }
int esp_now_add_peer(const esp_now_peer_info_t*) { return 0; }
int esp_now_send(const uint8_t* mac, const uint8_t* data, size_t len) {
    bool ok = !dropNext;
    dropNext = false;
    memcpy(lastPkt, data, len < sizeof lastPkt ? len : sizeof lastPkt);
    pktCount++;
    if (ok && onRecvCb) onRecvCb(mac, data, (int)len);
    if (onSendCb) onSendCb(mac, ok ? ESP_NOW_SEND_SUCCESS : ESP_NOW_SEND_FAIL);
    return 0;
}

#define EXPORT extern "C" __attribute__((visibility("default"), used))

EXPORT void sim_boot() {
    unit = DISPLAY_UNIT; display_setup();
    unit = RADAR;        radar_setup();
}
EXPORT uint8_t* sim_uartBuffer() { return uartIn; }
EXPORT void sim_uartWrite(int n) { for (int i = 0; i < n && i < 256; i++) uart.push_back(uartIn[i]); }
EXPORT void sim_step(uint32_t ms) {
    uint32_t end = sim::nowMs + ms;
    while ((int32_t)(end - sim::nowMs) > 0) {
        unit = RADAR;
        if (radarOn) radar_loop(); else uart.clear();
        unit = DISPLAY_UNIT;
        display_loop();                      // ends with delay(1), which moves the clock
    }
}
EXPORT uint32_t* sim_pixels() { return fb; }
EXPORT void sim_touch(int down, int x, int y) { sim::touchDown = down; sim::touchX = x; sim::touchY = y; }
EXPORT void sim_key(int u, int c) { keys[u & 1].push_back((char)c); }
EXPORT void sim_radarPower(int on) { radarOn = on; }
EXPORT void sim_dropNextPacket() { dropNext = true; }
EXPORT uint8_t* sim_packet() { return lastPkt; }
EXPORT uint32_t sim_packetCount() { return pktCount; }
EXPORT char* sim_log(int u) { return logBuf[u & 1]; }
EXPORT uint32_t sim_logTake(int u) { uint32_t n = logLen[u & 1]; logLen[u & 1] = 0; return n; }
EXPORT uint32_t sim_toneHz() { return ampPin == 0 ? toneHz : 0; }
EXPORT uint32_t sim_led() { return (255 - duty[8]) << 16 | (255 - duty[9]) << 8 | (255 - duty[10]); }
EXPORT float* sim_tracks() { sim_readTracks(tracksOut); return tracksOut; }
EXPORT uint32_t sim_framesGood() { return sim_goodFrames(); }
EXPORT uint32_t sim_framesBad() { return sim_badFrames(); }
EXPORT uint32_t sim_lost() { return sim_lostPackets(); }
