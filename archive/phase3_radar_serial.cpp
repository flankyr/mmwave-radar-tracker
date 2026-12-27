// =========================================================================
// RADAR UNIT — Phase 3: LD2450 -> USB serial
// Board: ESP32-WROOM-32E dev board (PlatformIO env: radar)
//
// What it does
//   * Reads the HLK-LD2450 on UART2 (256000 baud, RX=GPIO16, TX=GPIO17)
//   * Prints up to 3 targets 10x per second: x, y, distance, angle, speed
//   * Prints link health once per second: frames/s and bad frames
//   * Prints this board's Wi-Fi MAC at boot (needed for ESP-NOW in Phase 4)
//
// Serial monitor commands (type the letter, press Enter):
//   r  toggle raw hex dump of every frame
//   p  pause / resume target printing
//   m  print the MAC address again
//
// Pass criteria for Phase 3
//   1. "frames/s" reads about 10 and "bad" stays at or near 0
//   2. Walk toward the radar: y (distance) falls; step left/right: x changes sign
//   3. Stand still for a few seconds: the target disappears (moving-only sensor)
// =========================================================================
#include <Arduino.h>
#include <WiFi.h>
#include <math.h>
#include "ld2450.h"

// ---- Pins / settings -----------------------------------------------------
static constexpr int      RADAR_RX_PIN = 16;   // ESP32 receives on 16  <- LD2450 TX
static constexpr int      RADAR_TX_PIN = 17;   // ESP32 transmits on 17 -> LD2450 RX
static constexpr uint32_t RADAR_BAUD   = 256000;
static constexpr uint32_t PRINT_MS     = 100;   // target print interval
static constexpr uint32_t STATS_MS     = 1000;  // health print interval
static constexpr uint32_t NO_DATA_MS   = 1500;  // warn if silent this long

// ---- State ---------------------------------------------------------------
static ld2450::Parser parser;
static ld2450::Frame  latest{};
static uint32_t lastFrameMs = 0;
static uint32_t lastPrintMs = 0;
static uint32_t lastStatsMs = 0;
static uint32_t framesAtLastStats = 0;
static uint32_t badAtLastStats    = 0;
static bool     rawDump  = false;
static bool     paused   = false;

static void printMac() {
    // ESP-NOW addresses the station-interface MAC, so report that one.
    Serial.printf("[radar] Wi-Fi STA MAC: %s   <-- copy this for Phase 4\n",
                  WiFi.macAddress().c_str());
}

static void printTargets(const ld2450::Frame& f) {
    if (f.count == 0) {
        Serial.println("targets: none");
        return;
    }
    Serial.printf("targets: %u ", f.count);
    for (uint8_t i = 0; i < f.count; i++) {
        const auto& t = f.t[i];
        float dist_m  = sqrtf((float)t.x_mm * t.x_mm + (float)t.y_mm * t.y_mm) / 1000.0f;
        float angle   = atan2f((float)t.x_mm, (float)t.y_mm) * 180.0f / (float)M_PI;
        Serial.printf("| T%u x=%+5d y=%5d mm  d=%4.2f m  ang=%+5.1f deg  v=%+4d cm/s ",
                      i + 1, t.x_mm, t.y_mm, dist_m, angle, t.speed_cms);
    }
    Serial.println();
}

static void printRaw(const uint8_t* b) {
    for (size_t i = 0; i < ld2450::FRAME_LEN; i++) Serial.printf("%02X ", b[i]);
    Serial.println();
}

static void handleSerialCommands() {
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == 'r') { rawDump = !rawDump; Serial.printf("[radar] raw dump %s\n", rawDump ? "ON" : "OFF"); }
        if (c == 'p') { paused  = !paused;  Serial.printf("[radar] printing %s\n", paused ? "PAUSED" : "RESUMED"); }
        if (c == 'm') printMac();
    }
}

void setup() {
    Serial.begin(115200);
    delay(300);
    Serial.println();
    Serial.println("=== Radar unit: Phase 3 (LD2450 serial reader) ===");

    // Wi-Fi radio only needs to be in station mode to report the right MAC.
    // We do not connect to any network.
    WiFi.mode(WIFI_STA);
    printMac();

    // UART2. 256000 baud = ~25.6 kB/s; a bigger RX buffer guards against
    // losing bytes while Serial (USB) printing blocks for a moment.
    Serial2.setRxBufferSize(1024);
    Serial2.begin(RADAR_BAUD, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);
    Serial.printf("[radar] UART2 @ %lu baud, RX=GPIO%d TX=GPIO%d\n",
                  (unsigned long)RADAR_BAUD, RADAR_RX_PIN, RADAR_TX_PIN);
    Serial.println("[radar] commands: r=raw hex  p=pause  m=MAC");
    lastFrameMs = millis();
}

void loop() {
    // 1) Drain the UART into the parser as fast as bytes arrive.
    while (Serial2.available()) {
        ld2450::Frame f;
        if (parser.feed((uint8_t)Serial2.read(), f)) {
            latest      = f;
            lastFrameMs = millis();
            if (rawDump) printRaw(parser.raw());
        }
    }

    handleSerialCommands();
    uint32_t now = millis();

    // 2) Targets, 10x per second.
    if (!paused && !rawDump && now - lastPrintMs >= PRINT_MS) {
        lastPrintMs = now;
        if (now - lastFrameMs < NO_DATA_MS) printTargets(latest);
    }

    // 3) Health, once per second.
    if (now - lastStatsMs >= STATS_MS) {
        uint32_t fps = parser.goodFrames - framesAtLastStats;
        uint32_t bad = parser.badFrames  - badAtLastStats;
        framesAtLastStats = parser.goodFrames;
        badAtLastStats    = parser.badFrames;
        lastStatsMs       = now;

        if (now - lastFrameMs >= NO_DATA_MS) {
            Serial.println("[radar] NO DATA from LD2450 - check: LD2450 TX -> GPIO16, "
                           "5V + GND, and that the module's LED/power is on");
        } else if (!paused) {
            Serial.printf("[radar] frames/s=%lu  bad=%lu  total=%lu\n",
                          (unsigned long)fps, (unsigned long)bad,
                          (unsigned long)parser.goodFrames);
        }
    }
}
