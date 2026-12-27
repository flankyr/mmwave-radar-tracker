// =========================================================================
// DISPLAY UNIT — Phase 4: ESP-NOW receiver + link status screen
// Board: ESP32-2432S028R CYD, USB-C batch (PlatformIO env: cyd_ili9341_slow)
//
// What it does
//   * Listens for RadarLink packets from the radar unit over ESP-NOW
//   * Rejects anything with the wrong size or protocol version
//   * Counts lost packets from gaps in the sequence number
//   * Declares the link LOST and clears targets after 500 ms of silence
//   * Shows link state, sender MAC, packets/s, losses and up to 3 targets
//
// Display config confirmed in Phase 2: ILI9341 std init, 20 MHz, rotation 1,
// no inversion, no BGR swap. NEVER call tft.readcommand8() on this panel.
//
// Pass criteria for Phase 4
//   1. "LINK OK" in green, ~11 pkts/s, lost stays ~0
//   2. Target lines match what the radar unit prints
//   3. Unplug the radar unit: "NO LINK" in red within half a second,
//      targets cleared; plug it back in: recovers by itself
// =========================================================================
#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <TFT_eSPI.h>
#include <math.h>
#include <radar_link.h>

static constexpr int LED_R = 4, LED_G = 16, LED_B = 17;   // active LOW
static constexpr int SPEAKER = 26;
static constexpr uint32_t SCREEN_MS = 200;                // redraw 5x per second
static constexpr uint32_t STATS_MS  = 1000;

TFT_eSPI tft;

// ---- Data shared with the ESP-NOW receive callback (runs in Wi-Fi task) --
static portMUX_TYPE      rxMux = portMUX_INITIALIZER_UNLOCKED;
static radarlink::Packet rxPkt;
static uint8_t           rxMac[6];
static volatile bool     rxNew     = false;
static volatile uint32_t rxCount   = 0;
static volatile uint32_t rxRejects = 0;
static volatile uint32_t lastRxMs  = 0;

// ---- Main-loop state ------------------------------------------------------
static radarlink::Packet cur = {};       // latest accepted packet
static uint8_t  senderMac[6] = {0};
static bool     haveSender = false;
static bool     haveSeq = false;
static uint16_t lastSeq = 0;
static uint32_t lostTotal = 0;
static uint32_t pktsPerSec = 0, countAtLast = 0;
static uint32_t lastScreenMs = 0, lastStatsMs = 0;
static bool     linkWasOk = false;

static void onRecv(const uint8_t* mac, const uint8_t* data, int len) {
    if (len != (int)sizeof(radarlink::Packet) || data[0] != radarlink::PROTOCOL_VERSION) {
        rxRejects++;
        return;
    }
    portENTER_CRITICAL_ISR(&rxMux);
    memcpy(&rxPkt, data, sizeof rxPkt);
    memcpy(rxMac, mac, 6);
    rxNew    = true;
    rxCount++;
    lastRxMs = millis();
    portEXIT_CRITICAL_ISR(&rxMux);
}

static bool setupEspNow() {
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    esp_wifi_set_channel(radarlink::WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
    if (esp_now_init() != ESP_OK) return false;
    esp_now_register_recv_cb(onRecv);
    return true;
}

static void macToStr(const uint8_t* m, char* out, size_t n) {
    snprintf(out, n, "%02X:%02X:%02X:%02X:%02X:%02X", m[0], m[1], m[2], m[3], m[4], m[5]);
}

// ---- Screen ---------------------------------------------------------------
// Static parts are drawn once; dynamic lines are redrawn with text padding,
// which paints the background behind the text, so nothing flickers.
static constexpr int Y_LINK = 34, Y_FROM = 70, Y_STATS = 92, Y_T0 = 124, T_STEP = 26;

static void drawStatic(const char* myMac) {
    tft.fillScreen(TFT_BLACK);
    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.drawString("Phase 4 - ESP-NOW link test", 6, 4, 2);
    tft.setTextColor(TFT_DARKGREY, TFT_BLACK);
    char buf[48];
    snprintf(buf, sizeof buf, "this CYD %s  ch %u", myMac, radarlink::WIFI_CHANNEL);
    tft.drawString(buf, 6, 20, 1);
    tft.drawFastHLine(0, 112, 320, TFT_DARKGREY);
    tft.drawString("d = distance, ang = + right, v = + moving away", 6, 228, 1);
}

static void drawLine(int y, int font, uint16_t color, const char* text) {
    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(color, TFT_BLACK);
    tft.setTextPadding(308);
    tft.drawString(text, 6, y, font);
    tft.setTextPadding(0);
}

static void drawDynamic(bool linkOk) {
    char buf[64];
    drawLine(Y_LINK, 4, linkOk ? TFT_GREEN : TFT_RED, linkOk ? "LINK OK" : "NO LINK");

    if (haveSender) {
        char m[20]; macToStr(senderMac, m, sizeof m);
        snprintf(buf, sizeof buf, "from radar %s", m);
    } else {
        snprintf(buf, sizeof buf, "waiting for first packet...");
    }
    drawLine(Y_FROM, 2, TFT_LIGHTGREY, buf);

    snprintf(buf, sizeof buf, "pkts/s %lu   lost %lu   rejected %lu   seq %u",
             (unsigned long)pktsPerSec, (unsigned long)lostTotal,
             (unsigned long)rxRejects, cur.seq);
    drawLine(Y_STATS, 1, TFT_LIGHTGREY, buf);

    uint8_t n = linkOk ? cur.count : 0;
    for (uint8_t i = 0; i < radarlink::MAX_TARGETS; i++) {
        int y = Y_T0 + i * T_STEP;
        if (i < n) {
            const auto& t = cur.t[i];
            float d   = sqrtf((float)t.x_mm * t.x_mm + (float)t.y_mm * t.y_mm) / 1000.0f;
            float ang = atan2f((float)t.x_mm, (float)t.y_mm) * 180.0f / (float)M_PI;
            snprintf(buf, sizeof buf, "T%u  %4.2f m   %+5.1f deg   %+4d cm/s", i + 1, d, ang, t.speed_cms);
            drawLine(y, 2, TFT_YELLOW, buf);
        } else if (i == 0) {
            drawLine(y, 2, TFT_DARKGREY, linkOk ? "no moving targets" : "-");
        } else {
            drawLine(y, 2, TFT_DARKGREY, "");
        }
    }
}

void setup() {
    Serial.begin(115200);
    delay(300);
    Serial.println();
    Serial.println("=== Display unit: Phase 4 (ESP-NOW receiver) ===");

    pinMode(LED_R, OUTPUT); digitalWrite(LED_R, HIGH);
    pinMode(LED_G, OUTPUT); digitalWrite(LED_G, HIGH);
    pinMode(LED_B, OUTPUT); digitalWrite(LED_B, HIGH);
    pinMode(SPEAKER, OUTPUT); digitalWrite(SPEAKER, LOW);

    tft.init();
    tft.setRotation(1);
    tft.invertDisplay(false);

    bool ok = setupEspNow();
    String my = WiFi.macAddress();
    Serial.printf("[cyd] Wi-Fi STA MAC: %s  ESP-NOW %s, channel %u\n",
                  my.c_str(), ok ? "ready" : "INIT FAILED", radarlink::WIFI_CHANNEL);

    drawStatic(my.c_str());
    drawDynamic(false);
}

void loop() {
    uint32_t now = millis();

    // 1) Take the newest packet from the callback (copy under the lock).
    bool got = false;
    radarlink::Packet p;
    uint8_t mac[6];
    portENTER_CRITICAL(&rxMux);
    if (rxNew) {
        p = rxPkt;
        memcpy(mac, rxMac, 6);
        rxNew = false;
        got = true;
    }
    portEXIT_CRITICAL(&rxMux);

    if (got) {
        if (haveSeq) {
            uint16_t gap = (uint16_t)(p.seq - lastSeq - 1);   // wraps correctly
            if (gap > 0 && gap < 1000) lostTotal += gap;         // ignore radar reboots
        }
        lastSeq = p.seq;
        haveSeq = true;
        cur = p;
        if (cur.count > radarlink::MAX_TARGETS) cur.count = radarlink::MAX_TARGETS;
        memcpy(senderMac, mac, 6);
        haveSender = true;
    }

    // Signed difference: the callback may stamp lastRxMs a hair after `now`.
    uint32_t lastRx = lastRxMs;
    bool linkOk = rxCount > 0 && (int32_t)(now - lastRx) < (int32_t)radarlink::LINK_TIMEOUT_MS;
    if (!linkOk) cur.count = 0;                 // stale targets are cleared
    if (linkOk != linkWasOk) {
        Serial.printf("[cyd] link %s\n", linkOk ? "UP" : "LOST");
        linkWasOk = linkOk;
        lastScreenMs = 0;                       // redraw immediately
    }

    // 2) Once-per-second stats (serial + packets/s figure).
    if (now - lastStatsMs >= STATS_MS) {
        lastStatsMs = now;
        pktsPerSec  = rxCount - countAtLast;
        countAtLast = rxCount;
        Serial.printf("[cyd] link %s pkts/s=%lu lost=%lu rejected=%lu targets=%u",
                      linkOk ? "OK" : "LOST", (unsigned long)pktsPerSec,
                      (unsigned long)lostTotal, (unsigned long)rxRejects, cur.count);
        for (uint8_t i = 0; i < cur.count; i++)
            Serial.printf(" | T%u x=%d y=%d v=%d", i + 1, cur.t[i].x_mm, cur.t[i].y_mm, cur.t[i].speed_cms);
        Serial.println();
    }

    // 3) Screen, 5x per second.
    if (now - lastScreenMs >= SCREEN_MS) {
        lastScreenMs = now;
        drawDynamic(linkOk);
    }
    delay(2);
}
