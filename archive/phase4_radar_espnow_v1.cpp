// =========================================================================
// RADAR UNIT — Phase 4: LD2450 -> ESP-NOW -> CYD
// Board: ESP32-WROOM-32E dev board (PlatformIO env: radar)
//
// What it does
//   * Reads the HLK-LD2450 on UART2 (256000 baud, RX=GPIO16, TX=GPIO17)
//   * Sends one RadarLink packet to the CYD for EVERY radar frame (~11/s),
//     including frames with 0 targets — so the CYD can tell "nothing there"
//     apart from "link dead"
//   * Prints link health once per second: frames/s, packets sent, ACKed, failed
//   * Prints targets twice per second (toggle with p)
//
// Serial monitor keys:  r = raw hex dump   p = pause target lines   m = MAC
//
// Pass criteria for Phase 4
//   1. "ack" ≈ "sent" ≈ frames/s and "fail" stays 0 while the CYD is on
//   2. Switch the CYD off: "fail" rises to match "sent" (no ACKs come back)
// =========================================================================
#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <math.h>
#include "ld2450.h"
#include <radar_link.h>

// ---- Pins / settings -----------------------------------------------------
static constexpr int      RADAR_RX_PIN = 16;   // ESP32 receives on 16  <- LD2450 TX
static constexpr int      RADAR_TX_PIN = 17;   // ESP32 transmits on 17 -> LD2450 RX
static constexpr uint32_t RADAR_BAUD   = 256000;
static constexpr uint32_t PRINT_MS     = 500;   // target print interval
static constexpr uint32_t STATS_MS     = 1000;  // health print interval
static constexpr uint32_t NO_DATA_MS   = 1500;  // warn if radar silent this long

// ---- Radar state ---------------------------------------------------------
static ld2450::Parser parser;
static ld2450::Frame  latest{};
static uint32_t lastFrameMs = 0, lastPrintMs = 0, lastStatsMs = 0;
static uint32_t framesAtLastStats = 0, badAtLastStats = 0;
static bool rawDump = false, paused = false;

// ---- Link state ----------------------------------------------------------
// The send callback runs in the Wi-Fi task, so its counters are volatile.
static volatile uint32_t txAcked = 0, txFailed = 0;
static uint32_t txQueued = 0, txQueueErr = 0;
static uint32_t ackedAtLast = 0, failedAtLast = 0, queuedAtLast = 0;
static uint16_t seq = 0;
static bool     linkReady = false;

static void onSent(const uint8_t* mac, esp_now_send_status_t status) {
    (void)mac;
    if (status == ESP_NOW_SEND_SUCCESS) txAcked++;    // CYD radio confirmed receipt
    else                                txFailed++;   // no ACK after retries
}

static bool setupEspNow() {
    WiFi.mode(WIFI_STA);          // radio on, station mode (we never join a network)
    WiFi.disconnect();
    esp_wifi_set_channel(radarlink::WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);

    if (esp_now_init() != ESP_OK) {
        Serial.println("[link] esp_now_init FAILED");
        return false;
    }
    esp_now_register_send_cb(onSent);

    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, radarlink::DISPLAY_MAC, 6);
    peer.channel = radarlink::WIFI_CHANNEL;
    peer.ifidx   = WIFI_IF_STA;
    peer.encrypt = false;
    if (esp_now_add_peer(&peer) != ESP_OK) {
        Serial.println("[link] esp_now_add_peer FAILED");
        return false;
    }
    Serial.printf("[link] ESP-NOW ready, channel %u, sending to %02X:%02X:%02X:%02X:%02X:%02X\n",
                  radarlink::WIFI_CHANNEL,
                  radarlink::DISPLAY_MAC[0], radarlink::DISPLAY_MAC[1], radarlink::DISPLAY_MAC[2],
                  radarlink::DISPLAY_MAC[3], radarlink::DISPLAY_MAC[4], radarlink::DISPLAY_MAC[5]);
    return true;
}

static void sendFrame(const ld2450::Frame& f) {
    if (!linkReady) return;
    radarlink::Packet p = {};
    p.version = radarlink::PROTOCOL_VERSION;
    p.count   = f.count;
    p.seq     = seq++;
    for (uint8_t i = 0; i < f.count && i < radarlink::MAX_TARGETS; i++) {
        p.t[i].x_mm      = f.t[i].x_mm;
        p.t[i].y_mm      = f.t[i].y_mm;
        p.t[i].speed_cms = f.t[i].speed_cms;
    }
    if (esp_now_send(radarlink::DISPLAY_MAC, reinterpret_cast<const uint8_t*>(&p), sizeof p) == ESP_OK)
        txQueued++;
    else
        txQueueErr++;
}

static void printMac() {
    Serial.printf("[radar] Wi-Fi STA MAC: %s\n", WiFi.macAddress().c_str());
}

static void printTargets(const ld2450::Frame& f) {
    if (f.count == 0) { Serial.println("targets: none"); return; }
    Serial.printf("targets: %u ", f.count);
    for (uint8_t i = 0; i < f.count; i++) {
        const auto& t = f.t[i];
        float d   = sqrtf((float)t.x_mm * t.x_mm + (float)t.y_mm * t.y_mm) / 1000.0f;
        float ang = atan2f((float)t.x_mm, (float)t.y_mm) * 180.0f / (float)M_PI;
        Serial.printf("| T%u d=%4.2f m ang=%+5.1f v=%+4d ", i + 1, d, ang, t.speed_cms);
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
        if (c == 'p') { paused  = !paused;  Serial.printf("[radar] target lines %s\n", paused ? "PAUSED" : "ON"); }
        if (c == 'm') printMac();
    }
}

void setup() {
    Serial.begin(115200);
    delay(300);
    Serial.println();
    Serial.println("=== Radar unit: Phase 4 (LD2450 -> ESP-NOW) ===");

    linkReady = setupEspNow();
    printMac();

    Serial2.setRxBufferSize(1024);
    Serial2.begin(RADAR_BAUD, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);
    Serial.println("[radar] keys: r=raw hex  p=pause targets  m=MAC");
    lastFrameMs = millis();
}

void loop() {
    // 1) Drain UART -> parser -> one ESP-NOW packet per complete frame.
    while (Serial2.available()) {
        ld2450::Frame f;
        if (parser.feed((uint8_t)Serial2.read(), f)) {
            latest      = f;
            lastFrameMs = millis();
            sendFrame(f);
            if (rawDump) printRaw(parser.raw());
        }
    }

    handleSerialCommands();
    uint32_t now = millis();

    // 2) Target lines.
    if (!paused && !rawDump && now - lastPrintMs >= PRINT_MS) {
        lastPrintMs = now;
        if (now - lastFrameMs < NO_DATA_MS) printTargets(latest);
    }

    // 3) Health line, once per second.
    if (now - lastStatsMs >= STATS_MS) {
        lastStatsMs = now;
        uint32_t fps    = parser.goodFrames - framesAtLastStats;
        uint32_t bad    = parser.badFrames  - badAtLastStats;
        uint32_t acked  = txAcked  - ackedAtLast;
        uint32_t failed = txFailed - failedAtLast;
        uint32_t queued = txQueued - queuedAtLast;
        framesAtLastStats = parser.goodFrames;  badAtLastStats = parser.badFrames;
        ackedAtLast = txAcked;  failedAtLast = txFailed;  queuedAtLast = txQueued;

        if (now - lastFrameMs >= NO_DATA_MS)
            Serial.println("[radar] NO DATA from LD2450 - check TX->GPIO16, 5V, GND");
        Serial.printf("[radar] frames/s=%lu bad=%lu | link sent=%lu ack=%lu fail=%lu%s\n",
                      (unsigned long)fps, (unsigned long)bad,
                      (unsigned long)queued, (unsigned long)acked, (unsigned long)failed,
                      linkReady ? "" : "  (ESP-NOW NOT READY)");
    }
}
