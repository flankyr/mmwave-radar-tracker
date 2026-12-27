// =========================================================================
// DISPLAY UNIT — Phase 6c: radar screen + pings + range control + trails
// Board: LCDwiki-style "2.8inch ESP32-32E" (E32R28T, sold by ELEGOO) — NOT the
//        classic ESP32-2432S028R.
//        PlatformIO env: cyd_ili9341_slow (20 MHz, confirmed) or
//                        cyd_ili9341_std  (same setup at 40 MHz, under test)
//        Board pins that differ from the classic CYD:
//          IO4  = speaker amplifier ENABLE (active LOW)   (classic CYD: red LED)
//          IO22 = red LED (active LOW)
//          IO34 = battery voltage / 2 (ADC)                (classic CYD: LDR)
//        BAT socket: 1.25 mm 2-pin, onboard TP4054 charger (<=500 mA).
//
// Screen (landscape 320x240, USB-C on the right):
//   * Wide ±60° fan, radar at the bottom-centre
//   * Range 2 / 3 / 4 / 6 m (RANGE button). Rings every 0.5 m at 2-3 m,
//     every 1 m at 4-6 m. Targets beyond the range are not drawn and don't
//     ping; the top-right count says how many are "beyond".
//   * Up to 3 target dots; the closest gets a white ring
//   * Trails (TRAILS button): each dot leaves fading points for 5 s. A lost
//     target's trail stays and fades, so you see where it was last.
//   * Top-left:     closest target distance, angle, speed;  TRAILS button
//   * Top-right:    target count, link status, battery
//   * Bottom-left:  SOUND / MUTED button     Bottom-right: RANGE button
//   * All three settings are remembered across power cycles (NVS "radar").
//
// Serial keys (115200): r = next range   t = trails   s = sound   ? = help
// The stats line shows draw=avg/max µs per frame: compare 20 vs 40 MHz.
//
// Smoothness: the radar sends ~11 updates/s. The screen redraws at ~30 fps
// and each dot glides toward its newest position (exponential smoothing).
//
// Rendering: the fan/rings/labels live in a 4-bit background sprite
// (38 KB). Each frame, every patch that changed (dots, ping ring, trail
// points) is composed OFF-SCREEN in a small 16-bit sprite: background, then
// trails, ring, halo and dots. The finished patch is pushed in one go, so
// nothing on screen ever blanks out — dots stay solid.
//
// Display config confirmed in Phase 2: ILI9341 std init, rotation 1,
// no inversion, no BGR swap. NEVER call tft.readcommand8() on this panel.
//
// Sonar pings — driven by the CLOSEST on-screen target:
//   * Rate:  0.75 ping/s at 6 m -> 6 pings/s at 0.5 m and closer (linear)
//   * Pitch: 600 Hz at 6 m    ->  1500 Hz at 0.5 m and closer
//   * Visual ring on every ping (always); beep only when SOUND is on
//
// Pass criteria for Phase 6c
//   1. Tap RANGE: 6 -> 2 -> 3 -> 4 -> 6 m. Rings and labels redraw; a person
//      at 3 m sits on the "3m" ring at every range. At 2 m range, a person
//      at 3 m disappears and the top-right says "1 beyond".
//   2. Tap TRAILS (ON): walking leaves a fading dotted path; OFF erases it.
//   3. Reset the board: range and trails come back as you left them.
//   4. Dots stay solid with trails on; fps stays ~30.
//   5. 40 MHz test (env cyd_ili9341_std): picture identical, no speckles or
//      colour noise, and a lower draw=... number than at 20 MHz.
// =========================================================================
#include <Arduino.h>
#include <SPI.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <Preferences.h>
#include <TFT_eSPI.h>
#include <XPT2046_Touchscreen.h>
#include <math.h>
#include <radar_link.h>

#ifndef CYD_DRIVER_NAME
#define CYD_DRIVER_NAME "ILI9341"
#endif

// ---- Pins -----------------------------------------------------------------
static constexpr int TOUCH_CLK = 25, TOUCH_MOSI = 32, TOUCH_MISO = 39, TOUCH_CS = 33, TOUCH_IRQ = 36;
static constexpr int LED_R = 22, LED_G = 16, LED_B = 17;  // active LOW
static constexpr int SPEAKER = 26;     // PWM tone -> amplifier input
static constexpr int AMP_EN  = 4;      // amplifier enable, ACTIVE LOW
static constexpr int BATT_ADC = 34;    // battery voltage through a 1/2 divider

// ---- Battery gauge ----------------------------------------------------------
// The board halves the battery voltage before the ADC, so V_bat = 2 x V_pin.
// BATT_CAL fine-tunes the reading: measure the battery with the multimeter,
// then set BATT_CAL = meter_volts / screen_volts (e.g. 4.02 / 3.96 = 1.015).
static constexpr float    BATT_DIVIDER = 2.0f;
static constexpr float    BATT_CAL     = 1.00f;
static constexpr float    BATT_LOW_V   = 3.50f;   // turns the gauge red
static constexpr uint32_t BATT_MS      = 1000;    // read once per second

// ---- Touch calibration (measured in Phase 2) -------------------------------
static constexpr int RAW_X_MIN = 312, RAW_X_MAX = 3705;
static constexpr int RAW_Y_MIN = 571, RAW_Y_MAX = 3649;

// ---- Radar view geometry ----------------------------------------------------
static constexpr int   W = 320, H = 240;
static constexpr int   CX = 160, CY = 238;        // fan apex = radar position
static constexpr int   R_PX = 182;                // fan radius; ±60° just fits 320 px
static constexpr int   HALF_FOV = 60;             // degrees
static constexpr bool  kMirrorX = false;          // flip if left/right is reversed

// ---- Range control ----------------------------------------------------------
// The RANGE button steps through these. Add or change values here (mm);
// the LD2450 is rated to about 6 m.
static constexpr int32_t kRanges[] = {2000, 3000, 4000, 6000};
static constexpr int     N_RANGES  = sizeof(kRanges) / sizeof(kRanges[0]);
static int32_t rangeMm     = 6000;
static int     beyondCount = 0;                   // tracked targets past the shown range

static int32_t ringStepMm() { return rangeMm <= 3000 ? 500 : 1000; }

// ---- Timing -------------------------------------------------------------------
static constexpr uint32_t FRAME_MS   = 33;        // ~30 fps
static constexpr uint32_t OVERLAY_MS = 200;       // text overlays 5x/s
static constexpr uint32_t STATS_MS   = 1000;
static constexpr float    SMOOTH     = 0.35f;     // per-frame glide factor
static constexpr float    SNAP_MM    = 800.0f;    // jump bigger than this = snap

// ---- Background sprite palette (4-bit, 16 colours) ----------------------------
enum : uint8_t { P_BLACK = 0, P_FAN, P_GRID, P_RING, P_EDGE, P_LABEL };
static const uint16_t kPalette[16] = {
    0x0000,  // P_BLACK
    0x00E0,  // P_FAN    very dark green
    0x0280,  // P_GRID   dim green
    0x03E0,  // P_RING   mid green
    0x07E0,  // P_EDGE   bright green
    0x7BEF,  // P_LABEL  grey
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0
};

// ---- Dots -----------------------------------------------------------------------
static constexpr uint16_t kDotColor[radarlink::MAX_TARGETS] = { TFT_YELLOW, TFT_CYAN, TFT_MAGENTA };
static constexpr int DOT_R = 5, HALO_R = 9, ERASE = HALO_R + 1;

struct Dot {
    bool    active = false;
    float   x = 0, y = 0;          // displayed position (mm), glides
    float   tx = 0, ty = 0;        // newest position from the radar (mm)
    int16_t v = 0;                 // speed cm/s
    bool    drawn = false;         // something is on screen at (sx, sy)
    int     sx = 0, sy = 0;
};
static Dot dots[radarlink::MAX_TARGETS];
static int closest = -1;           // index of the closest active dot

// ---- Trails -----------------------------------------------------------------------
// Every target leaves a point behind whenever it has moved a few pixels.
// Points fade in TRAIL_LEVELS steps and vanish after TRAIL_LIFE_MS. They are
// stored in millimetres, so a range change redraws them at the new scale.
// Points are recorded even while trails are OFF, so switching ON shows the
// last few seconds straight away.
static constexpr int      TRAIL_N       = 24;     // points kept per target
static constexpr uint32_t TRAIL_LIFE_MS = 5000;   // fade-out time
static constexpr uint32_t TRAIL_MIN_MS  = 120;    // at most ~8 new points/s per target
static constexpr int      TRAIL_STEP_PX = 4;      // min screen movement between points
static constexpr int      TRAIL_LEVELS  = 4;      // brightness steps (4 = newest)
static constexpr int      TRAIL_R       = 2;      // point radius, px
static constexpr int      TRAIL_ERASE   = TRAIL_R + 1;

struct TrailPt {
    int16_t  xmm = 0, ymm = 0;     // where the target was (mm)
    uint32_t t = 0;                // when (ms)
    bool     valid = false;
    bool     drawn = false;        // on screen at (sx, sy) with brightness `level`
    int16_t  sx = 0, sy = 0;
    uint8_t  level = 0;
};
struct Trail {
    TrailPt  pts[TRAIL_N];         // ring buffer
    int      head = 0;             // next entry to overwrite
    uint32_t lastAddMs = 0;
    int      lastSx = -1000, lastSy = -1000;
};
static Trail    trails[radarlink::MAX_TARGETS];
static bool     trailsOn = false;
static uint16_t trailColor[radarlink::MAX_TARGETS][TRAIL_LEVELS + 1];

// ---- Objects --------------------------------------------------------------------
TFT_eSPI     tft;
TFT_eSprite  bg(&tft);
TFT_eSprite  comp(&tft);           // 16-bit off-screen patch for flicker-free updates
static constexpr int COMP_MAX = 96; // largest patch composed in one go (18 KB)
SPIClass     touchSpi(VSPI);
XPT2046_Touchscreen ts(TOUCH_CS, TOUCH_IRQ);
Preferences  prefs;

// ---- ESP-NOW receive (Wi-Fi task) ----------------------------------------------
static portMUX_TYPE      rxMux = portMUX_INITIALIZER_UNLOCKED;
static radarlink::Packet rxPkt;
static volatile bool     rxNew = false;
static volatile uint32_t rxCount = 0, rxRejects = 0, lastRxMs = 0;

static void onRecv(const uint8_t* mac, const uint8_t* data, int len) {
    (void)mac;
    if (len != (int)sizeof(radarlink::Packet) || data[0] != radarlink::PROTOCOL_VERSION) {
        rxRejects++;
        return;
    }
    portENTER_CRITICAL_ISR(&rxMux);
    memcpy(&rxPkt, data, sizeof rxPkt);
    rxNew = true;
    rxCount++;
    lastRxMs = millis();
    portEXIT_CRITICAL_ISR(&rxMux);
}

// ---- App state -------------------------------------------------------------------
static bool     muted = false;
static bool     linkOk = false, linkWasOk = false;
static bool     haveSeq = false;
static uint16_t lastSeq = 0;
static uint32_t lostTotal = 0, pktsPerSec = 0, countAtLast = 0;
static uint32_t frames = 0, fps = 0, framesAtLast = 0;
static float    battV = 0.0f;           // smoothed battery voltage
static uint32_t lastBattMs = 0;
static uint32_t drawUsSum = 0, drawUsMax = 0, drawCalls = 0;   // render timing per stats period

// ---- Sonar pings -------------------------------------------------------------
static constexpr uint8_t  PING_LEDC_CH   = 4;       // LEDC channel for the tone
static constexpr float    PING_NEAR_M    = 0.5f;    // at/inside this: fastest, highest
static constexpr float    PING_FAR_M     = 6.0f;    // at/beyond this: slowest, lowest
static constexpr uint32_t PING_NEAR_MS   = 167;     // 6 pings per second
static constexpr uint32_t PING_FAR_MS    = 1333;    // 0.75 pings per second
static constexpr uint32_t PITCH_NEAR_HZ  = 1500;
static constexpr uint32_t PITCH_FAR_HZ   = 600;
static constexpr uint32_t BEEP_MAX_MS    = 40;      // beep length (shorter if pings are fast)
static constexpr uint32_t BLIP_MS        = 280;     // visual ring lifetime
static constexpr int      BLIP_R0 = HALO_R + 2, BLIP_R1 = 26;
static constexpr int      BLIP_ERASE = BLIP_R1 + 2;

static uint32_t lastPingMs = 0, beepOffMs = 0, pingsTotal = 0, pingsAtLast = 0, pingRate = 0;
static bool     beeping = false;
static bool     hadTarget = false;

struct Blip {
    bool     active = false;
    uint32_t startMs = 0;
    int      slot = -1;          // which dot it rides on
    bool     drawn = false;
    int      cx = 0, cy = 0;     // where it was last drawn (for erasing)
};
static Blip blip;
static uint32_t lastFrameMs = 0, lastOverlayMs = 0, lastStatsMs = 0;

// =========================================================================
// Geometry helpers
// =========================================================================
static void polar(float rPx, float deg, int& x, int& y) {
    float a = deg * DEG_TO_RAD;
    x = CX + (int)lroundf(rPx * sinf(a));
    y = CY - (int)lroundf(rPx * cosf(a));
}

static void mmToScreen(float xmm, float ymm, int& sx, int& sy) {
    float s = (float)R_PX / (float)rangeMm;
    float x = kMirrorX ? -xmm : xmm;
    sx = constrain(CX + (int)lroundf(x * s), 0, W - 1);
    sy = constrain(CY - (int)lroundf(ymm * s), 0, H - 1);
}

static bool inRange(float xmm, float ymm) {
    return xmm * xmm + ymm * ymm <= (float)rangeMm * (float)rangeMm;
}

// =========================================================================
// Background (drawn into the 4-bit sprite, pushed to the screen when needed)
// =========================================================================
static void drawArc(float rPx, uint8_t color) {
    int x0, y0, x1, y1;
    polar(rPx, -HALF_FOV, x0, y0);
    for (int d = -HALF_FOV + 2; d <= HALF_FOV; d += 2) {
        polar(rPx, d, x1, y1);
        bg.drawLine(x0, y0, x1, y1, color);
        x0 = x1; y0 = y1;
    }
}

static void drawBackground() {
    bg.fillSprite(P_BLACK);

    // Filled sector: a full disc, then mask everything outside ±60°.
    bg.fillCircle(CX, CY, R_PX, P_FAN);
    int fx, fy;
    polar(420, -HALF_FOV, fx, fy);
    bg.fillTriangle(CX, CY, fx, fy, CX - 420, CY + 20, P_BLACK);   // left of -60°
    polar(420, HALF_FOV, fx, fy);
    bg.fillTriangle(CX, CY, fx, fy, CX + 420, CY + 20, P_BLACK);   // right of +60°

    // Bearing lines.
    for (int d = -30; d <= 30; d += 30) {
        polar(R_PX, d, fx, fy);
        bg.drawLine(CX, CY, fx, fy, P_GRID);
    }
    polar(R_PX, -HALF_FOV, fx, fy); bg.drawLine(CX, CY, fx, fy, P_EDGE);
    polar(R_PX,  HALF_FOV, fx, fy); bg.drawLine(CX, CY, fx, fy, P_EDGE);

    // Range rings (0.5 m or 1 m apart), labelled along the centre line.
    bg.setTextFont(1);
    bg.setTextDatum(BL_DATUM);
    int32_t step  = ringStepMm();
    int     rings = rangeMm / step;
    for (int k = 1; k <= rings; k++) {
        int32_t mm = k * step;
        float r = (float)R_PX * (float)mm / (float)rangeMm;
        drawArc(r, k == rings ? P_EDGE : P_RING);
        char lbl[16];
        if (mm % 1000 == 0) snprintf(lbl, sizeof lbl, "%ldm", (long)(mm / 1000));
        else                snprintf(lbl, sizeof lbl, "%ld.%ldm", (long)(mm / 1000), (long)((mm % 1000) / 100));
        bg.setTextColor(P_LABEL);
        bg.drawString(lbl, CX + 3, CY - (int)r - 1);
    }

    // Apex marker = the radar.
    bg.fillTriangle(CX - 5, CY + 1, CX + 5, CY + 1, CX, CY - 6, P_EDGE);
}

// =========================================================================
// Buttons and overlays (drawn straight to the screen, outside the fan)
// =========================================================================
struct Button { int x, y, w, h; };
static constexpr Button BTN_SOUND = {4,       202, 72, 34};   // bottom-left
static constexpr Button BTN_RANGE = {W - 76,  202, 72, 34};   // bottom-right
static constexpr Button BTN_TRAIL = {4,        46, 64, 30};   // left, under the readout

static bool hit(const Button& b, int x, int y) {
    const int m = 12;                      // resistive touch is imprecise: generous margin
    return x >= b.x - m && x < b.x + b.w + m && y >= b.y - m && y < b.y + b.h + m;
}

// `small` (optional) is a tiny caption above the main label.
static void drawButton(const Button& b, const char* small, const char* label, uint16_t c) {
    tft.fillRoundRect(b.x, b.y, b.w, b.h, 6, TFT_BLACK);
    tft.drawRoundRect(b.x, b.y, b.w, b.h, 6, c);
    tft.drawRoundRect(b.x + 1, b.y + 1, b.w - 2, b.h - 2, 5, c);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(c, TFT_BLACK);
    if (small) {
        tft.drawString(small, b.x + b.w / 2, b.y + 9, 1);
        tft.drawString(label, b.x + b.w / 2, b.y + b.h - 10, 2);
    } else {
        tft.drawString(label, b.x + b.w / 2, b.y + b.h / 2 + 1, 2);
    }
}

static void drawSoundButton() {
    drawButton(BTN_SOUND, nullptr, muted ? "MUTED" : "SOUND", muted ? TFT_RED : TFT_GREEN);
}

static void drawRangeButton() {
    char s[16];
    snprintf(s, sizeof s, "%ld m", (long)(rangeMm / 1000));
    drawButton(BTN_RANGE, "RANGE", s, TFT_GREEN);
}

static void drawTrailButton() {
    drawButton(BTN_TRAIL, "TRAILS", trailsOn ? "ON" : "OFF", trailsOn ? TFT_GREEN : TFT_DARKGREY);
}

static void drawButtons() {
    drawSoundButton();
    drawRangeButton();
    drawTrailButton();
}

// Speaker amplifier on only while sound is ON (saves power, no idle hiss).
static void setAmp(bool on) {
    digitalWrite(AMP_EN, on ? LOW : HIGH);
}

// Average 16 ADC samples (calibrated millivolts) and smooth over time.
static void updateBattery() {
    uint32_t mv = 0;
    for (int i = 0; i < 16; i++) mv += analogReadMilliVolts(BATT_ADC);
    float v = (mv / 16.0f) / 1000.0f * BATT_DIVIDER * BATT_CAL;
    battV = (battV <= 0.0f) ? v : battV + (v - battV) * 0.2f;
}

// Rough single-cell LiPo state of charge from resting voltage.
static int battPercent(float v) {
    static const float V[] = {3.40f, 3.50f, 3.60f, 3.70f, 3.80f, 3.90f, 4.00f, 4.10f, 4.20f};
    static const int   P[] = {   0,     4,    12,    28,    45,    63,    78,    90,   100};
    if (v <= V[0]) return 0;
    for (int i = 1; i < 9; i++)
        if (v <= V[i]) return P[i - 1] + (int)((P[i] - P[i - 1]) * (v - V[i - 1]) / (V[i] - V[i - 1]));
    return 100;
}

static void drawText(const char* s, int x, int y, uint8_t datum, int font, uint16_t fg, int pad) {
    tft.setTextDatum(datum);
    tft.setTextColor(fg, TFT_BLACK);
    tft.setTextPadding(pad);
    tft.drawString(s, x, y, font);
    tft.setTextPadding(0);
}

static void drawOverlays() {
    char a[32], b[40];

    // Top-left: closest target.
    if (closest >= 0) {
        const Dot& d = dots[closest];
        float dist = sqrtf(d.tx * d.tx + d.ty * d.ty) / 1000.0f;
        float ang  = atan2f(kMirrorX ? -d.tx : d.tx, d.ty) * RAD_TO_DEG;
        snprintf(a, sizeof a, "%.2f m", dist);
        const char* mv = d.v < 0 ? "closing" : (d.v > 0 ? "moving away" : "still");
        snprintf(b, sizeof b, "%+.0f deg  %s %d cm/s", ang, mv, abs(d.v));
        drawText(a, 4, 2, TL_DATUM, 4, TFT_WHITE, 120);
        drawText(b, 4, 30, TL_DATUM, 1, TFT_LIGHTGREY, 175);
    } else {
        drawText("--.-- m", 4, 2, TL_DATUM, 4, TFT_DARKGREY, 120);
        drawText(linkOk ? (beyondCount ? "targets beyond range" : "no moving targets") : "",
                 4, 30, TL_DATUM, 1, TFT_DARKGREY, 175);
    }

    // Top-right line 1: target count (+ how many are past the shown range).
    int n = 0;
    for (auto& d : dots) n += d.active;
    if (beyondCount > 0) snprintf(a, sizeof a, "%d tgt, %d beyond", n, beyondCount);
    else                 snprintf(a, sizeof a, "%d target%s", n, n == 1 ? "" : "s");
    drawText(a, W - 4, 2, TR_DATUM, 2, beyondCount ? TFT_YELLOW : TFT_LIGHTGREY, 130);

    // Line 2: link.
    if (linkOk) snprintf(b, sizeof b, "LINK %lu/s", (unsigned long)pktsPerSec);
    else        snprintf(b, sizeof b, "NO LINK");
    drawText(b, W - 4, 20, TR_DATUM, 2, linkOk ? TFT_GREEN : TFT_RED, 100);

    // Line 3: battery gauge.
    snprintf(b, sizeof b, "BAT %.2fV %d%%", battV, battPercent(battV));
    uint16_t bc = battV < BATT_LOW_V ? TFT_RED : (battPercent(battV) < 30 ? TFT_YELLOW : TFT_GREEN);
    drawText(b, W - 4, 38, TR_DATUM, 2, bc, 110);
}

static void showNoLinkBanner() {
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(TFT_RED, (uint16_t)kPalette[P_FAN]);
    tft.drawString("NO LINK", CX, CY - R_PX / 2, 4);
}

// Repaint the whole screen from the background sprite (range change, link
// change). Everything else is marked "not on screen" and redraws next frame.
static uint32_t repaintAll() {
    uint32_t t0 = millis();
    bg.pushSprite(0, 0);
    for (auto& d : dots) d.drawn = false;
    blip.drawn = false;
    for (auto& tr : trails)
        for (auto& p : tr.pts) p.drawn = false;
    drawButtons();
    if (!linkOk) showNoLinkBanner();
    lastOverlayMs = 0;
    return millis() - t0;
}

// =========================================================================
// Dots
// =========================================================================
// Dot i always follows LD2450 tracking slot i (protocol v2), so a person
// keeps their own dot instead of dots swapping between targets.
static void applyPacket(const radarlink::Packet& p) {
    bool seen[radarlink::MAX_TARGETS] = {false, false, false};
    beyondCount = 0;
    for (uint8_t i = 0; i < radarlink::MAX_TARGETS; i++) {
        if (!radarlink::slotValid(p, i)) continue;
        const auto& t = p.t[i];
        if (!inRange(t.x_mm, t.y_mm)) { beyondCount++; continue; }   // past the shown range
        Dot& d = dots[i];
        float jump = hypotf(t.x_mm - d.tx, t.y_mm - d.ty);
        if (!d.active || jump > SNAP_MM) { d.x = t.x_mm; d.y = t.y_mm; }   // new / jumped: snap
        d.tx = t.x_mm; d.ty = t.y_mm; d.v = t.speed_cms;
        d.active = true;
        seen[i] = true;
    }
    for (uint8_t i = 0; i < radarlink::MAX_TARGETS; i++)
        if (!seen[i]) dots[i].active = false;
}

static void updateClosest() {
    closest = -1;
    float best = 1e9f;
    for (int i = 0; i < radarlink::MAX_TARGETS; i++) {
        if (!dots[i].active) continue;
        float d2 = dots[i].tx * dots[i].tx + dots[i].ty * dots[i].ty;
        if (d2 < best) { best = d2; closest = i; }
    }
}

// ---- Flicker-free compositing ---------------------------------------------
struct Rect { int x0, y0, x1, y1; };

static bool makeRect(int cx, int cy, int half, Rect& r) {
    r.x0 = max(0, cx - half);      r.y0 = max(0, cy - half);
    r.x1 = min(W - 1, cx + half);  r.y1 = min(H - 1, cy + half);
    return r.x1 >= r.x0 && r.y1 >= r.y0;
}

// Ping ring for this frame (set in renderDots, drawn by drawVisuals).
static bool     ringOn = false;
static int      ringX = 0, ringY = 0, ringR = 0;
static uint16_t ringColor = 0;
static bool     lastHalo[radarlink::MAX_TARGETS] = {false, false, false};

// Everything that sits on top of the background, drawn into the compose
// sprite with the patch's top-left corner (ox, oy) as the origin.
// Order = layering: trails at the bottom, then ping ring, halo, dots on top.
static void drawVisuals(int ox, int oy, int w, int h) {
    for (int i = 0; i < radarlink::MAX_TARGETS; i++) {
        for (const auto& p : trails[i].pts) {
            if (!p.drawn) continue;
            if (p.sx + TRAIL_R < ox || p.sx - TRAIL_R >= ox + w ||
                p.sy + TRAIL_R < oy || p.sy - TRAIL_R >= oy + h) continue;    // not in this patch
            comp.fillCircle(p.sx - ox, p.sy - oy, TRAIL_R, trailColor[i][p.level]);
        }
    }
    if (ringOn) {
        comp.drawCircle(ringX - ox, ringY - oy, ringR,     ringColor);
        comp.drawCircle(ringX - ox, ringY - oy, ringR - 1, ringColor);
    }
    for (int i = 0; i < radarlink::MAX_TARGETS; i++) {
        const Dot& d = dots[i];
        if (!d.active) continue;
        if (i == closest) comp.drawCircle(d.sx - ox, d.sy - oy, HALO_R, TFT_WHITE);
        comp.fillCircle(d.sx - ox, d.sy - oy, DOT_R, kDotColor[i]);
    }
}

// Build one screen patch off-screen (background + visuals) and push it once.
static void composeAndPush(const Rect& r) {
    int w = r.x1 - r.x0 + 1, h = r.y1 - r.y0 + 1;
    for (int y = 0; y < h; y++)
        for (int x = 0; x < w; x++)
            comp.drawPixel(x, y, bg.readPixel(r.x0 + x, r.y0 + y));
    drawVisuals(r.x0, r.y0, w, h);
    comp.pushSprite(r.x0, r.y0, 0, 0, w, h);
}

// List of screen patches that changed this frame.
static constexpr int DIRTY_MAX = 2 * radarlink::MAX_TARGETS + 2 + radarlink::MAX_TARGETS * (TRAIL_N * 2 + 1);
static Rect dirty[DIRTY_MAX];
static int  nDirty = 0;

static void pushDirty(const Rect& r) {
    if (nDirty < DIRTY_MAX) dirty[nDirty++] = r;
}

// Queue the area an element covered last frame (a) and covers now (b).
// Nearby areas are merged into one patch so they are written in one go.
static void addDirty(const Rect& a, bool aOk, const Rect& b, bool bOk) {
    if (aOk && bOk) {
        Rect u = { min(a.x0, b.x0), min(a.y0, b.y0), max(a.x1, b.x1), max(a.y1, b.y1) };
        if (u.x1 - u.x0 + 1 <= COMP_MAX && u.y1 - u.y0 + 1 <= COMP_MAX) { pushDirty(u); return; }
    }
    if (aOk) pushDirty(a);
    if (bOk) pushDirty(b);
}

static void eraseTrailPt(TrailPt& p) {
    Rect r;
    if (p.drawn && makeRect(p.sx, p.sy, TRAIL_ERASE, r)) pushDirty(r);
    p.drawn = false;
}

// Record a new trail point for each moving dot.
static void sampleTrails(uint32_t now) {
    for (int i = 0; i < radarlink::MAX_TARGETS; i++) {
        const Dot& d = dots[i];
        Trail& tr = trails[i];
        if (!d.active) { tr.lastSx = -1000; continue; }       // next sighting starts fresh
        if (now - tr.lastAddMs < TRAIL_MIN_MS) continue;
        if (abs(d.sx - tr.lastSx) + abs(d.sy - tr.lastSy) < TRAIL_STEP_PX) continue;
        TrailPt& p = tr.pts[tr.head];                         // overwrite the oldest
        eraseTrailPt(p);
        p.xmm = (int16_t)d.x; p.ymm = (int16_t)d.y;
        p.t = now; p.valid = true;
        tr.head = (tr.head + 1) % TRAIL_N;
        tr.lastAddMs = now; tr.lastSx = d.sx; tr.lastSy = d.sy;
    }
}

// Decide what every trail point should look like now; queue the changes.
static void updateTrailPoints(uint32_t now) {
    for (int i = 0; i < radarlink::MAX_TARGETS; i++) {
        for (auto& p : trails[i].pts) {
            bool want = false;
            int sx = 0, sy = 0;
            uint8_t lvl = 0;
            if (p.valid) {
                uint32_t age = now - p.t;
                if (age >= TRAIL_LIFE_MS) {
                    p.valid = false;
                } else if (trailsOn && inRange(p.xmm, p.ymm)) {
                    want = true;
                    lvl  = (uint8_t)(TRAIL_LEVELS - (age * TRAIL_LEVELS) / TRAIL_LIFE_MS);  // 4 = newest
                    mmToScreen(p.xmm, p.ymm, sx, sy);
                }
            }
            if (!want) { eraseTrailPt(p); continue; }
            if (p.drawn && p.sx == sx && p.sy == sy && p.level == lvl) continue;   // unchanged
            Rect a, b;
            bool aOk = p.drawn && makeRect(p.sx, p.sy, TRAIL_ERASE, a);
            bool bOk = makeRect(sx, sy, TRAIL_ERASE, b);
            addDirty(a, aOk, b, bOk);
            p.drawn = true; p.sx = sx; p.sy = sy; p.level = lvl;
        }
    }
}

static void renderDots() {
    uint32_t now = millis();
    nDirty = 0;

    // 1) Remember where everything was drawn last frame.
    Rect oldDot[radarlink::MAX_TARGETS];
    bool oldDotOk[radarlink::MAX_TARGETS];
    int  oldX[radarlink::MAX_TARGETS], oldY[radarlink::MAX_TARGETS];
    for (int i = 0; i < radarlink::MAX_TARGETS; i++) {
        oldX[i] = dots[i].sx; oldY[i] = dots[i].sy;
        oldDotOk[i] = dots[i].drawn && makeRect(dots[i].sx, dots[i].sy, ERASE, oldDot[i]);
    }
    Rect oldRing;
    bool oldRingOk = blip.drawn && makeRect(blip.cx, blip.cy, BLIP_ERASE, oldRing);

    // 2) Glide every dot to its new screen position.
    for (auto& d : dots) {
        if (!d.active) continue;
        d.x += (d.tx - d.x) * SMOOTH;
        d.y += (d.ty - d.y) * SMOOTH;
        mmToScreen(d.x, d.y, d.sx, d.sy);
    }

    // 2b) Trails: add new points, then fade / expire / erase old ones.
    sampleTrails(now);
    updateTrailPoints(now);

    // 3) Ping ring: grows and fades around the pinged dot.
    ringOn = false;
    if (blip.active) {
        uint32_t age = now - blip.startMs;
        if (age >= BLIP_MS || blip.slot < 0 || !dots[blip.slot].active) {
            blip.active = false;
        } else {
            const Dot& d = dots[blip.slot];
            ringX = d.sx; ringY = d.sy;
            ringR = BLIP_R0 + (int)((BLIP_R1 - BLIP_R0) * age / BLIP_MS);
            uint8_t alpha = (uint8_t)(255 - 255 * age / BLIP_MS);     // fade out
            ringColor = tft.alphaBlend(alpha, kDotColor[blip.slot], kPalette[P_FAN]);
            ringOn = true;
        }
    }

    // 4) Dot patches that changed.
    for (int i = 0; i < radarlink::MAX_TARGETS; i++) {
        Dot& d = dots[i];
        Rect nr;
        bool nOk  = d.active && makeRect(d.sx, d.sy, ERASE, nr);
        bool halo = d.active && i == closest;
        bool unchanged = oldDotOk[i] && nOk && oldX[i] == d.sx && oldY[i] == d.sy && halo == lastHalo[i];
        if (!unchanged) addDirty(oldDot[i], oldDotOk[i], nr, nOk);
        d.drawn     = nOk;
        lastHalo[i] = halo;
    }
    Rect nRing;
    bool nRingOk = ringOn && makeRect(ringX, ringY, BLIP_ERASE, nRing);
    addDirty(oldRing, oldRingOk, nRing, nRingOk);
    blip.drawn = nRingOk;
    blip.cx = ringX; blip.cy = ringY;

    // 5) Compose each patch off-screen and push it in one go.
    for (int k = 0; k < nDirty; k++) composeAndPush(dirty[k]);
}

// =========================================================================
// Settings: range, trails, sound
// =========================================================================
static int rangeIndex() {
    for (int i = 0; i < N_RANGES; i++) if (kRanges[i] == rangeMm) return i;
    return N_RANGES - 1;
}

static void setRange(int32_t mm) {
    rangeMm = mm;
    // Drop dots that are now outside the fan; the next packet recounts "beyond".
    for (auto& d : dots)
        if (d.active && !inRange(d.tx, d.ty)) { d.active = false; beyondCount++; }
    updateClosest();
    drawBackground();
    uint32_t ms = repaintAll();
    prefs.putInt("range", (int)rangeMm);
    Serial.printf("[cyd] range %ld m (full repaint %lu ms)\n", (long)(rangeMm / 1000), (unsigned long)ms);
}

static void nextRange() {
    setRange(kRanges[(rangeIndex() + 1) % N_RANGES]);
}

static void toggleTrails() {
    trailsOn = !trailsOn;              // renderDots draws or erases the points
    prefs.putBool("trails", trailsOn);
    drawTrailButton();
    Serial.printf("[cyd] trails %s\n", trailsOn ? "ON" : "OFF");
}

static void toggleSound() {
    muted = !muted;
    if (muted && beeping) {
        ledcWrite(PING_LEDC_CH, 0);
        beeping = false;
    }
    prefs.putBool("muted", muted);
    setAmp(!muted);
    drawSoundButton();
    Serial.printf("[cyd] sound %s\n", muted ? "MUTED" : "ON");
}

// =========================================================================
// Sonar pings
// =========================================================================
static float lerpClamped(float d, float dNear, float dFar, float vNear, float vFar) {
    float t = (d - dNear) / (dFar - dNear);
    t = constrain(t, 0.0f, 1.0f);
    return vNear + (vFar - vNear) * t;
}

static void beepOn(uint32_t hz) {
    ledcWriteTone(PING_LEDC_CH, hz);       // 50% square wave at hz
    beeping = true;
}

static void beepOff() {
    ledcWrite(PING_LEDC_CH, 0);            // hold the pin low = silence
    beeping = false;
}

static void updatePings(uint32_t now) {
    // End the current beep on time.
    if (beeping && (int32_t)(now - beepOffMs) >= 0) beepOff();

    if (closest < 0) {                     // nothing tracked on screen: stay quiet
        hadTarget = false;
        if (beeping) beepOff();
        return;
    }
    const Dot& d = dots[closest];
    float distM = sqrtf(d.tx * d.tx + d.ty * d.ty) / 1000.0f;
    uint32_t intervalMs = (uint32_t)lerpClamped(distM, PING_NEAR_M, PING_FAR_M, PING_NEAR_MS, PING_FAR_MS);

    // Ping at once when a target first appears, then every intervalMs.
    if (!hadTarget || now - lastPingMs >= intervalMs) {
        hadTarget  = true;
        lastPingMs = now;
        pingsTotal++;

        blip.active  = true;               // visual ping (always)
        blip.startMs = now;
        blip.slot    = closest;

        if (!muted) {                      // audible ping
            uint32_t hz = (uint32_t)lerpClamped(distM, PING_NEAR_M, PING_FAR_M, PITCH_NEAR_HZ, PITCH_FAR_HZ);
            uint32_t len = min(BEEP_MAX_MS, intervalMs / 3);
            beepOn(hz);
            beepOffMs = now + len;
        }
    }
}

// =========================================================================
// Input: touch and serial
// =========================================================================
static void handleTouch() {
    static bool     wasDown = false;
    static uint32_t lastTapMs = 0;
    bool down = ts.touched();
    if (down && !wasDown && millis() - lastTapMs > 250) {
        TS_Point p = ts.getPoint();
        int x = constrain(map(p.x, RAW_X_MIN, RAW_X_MAX, 0, W - 1), 0, W - 1);
        int y = constrain(map(p.y, RAW_Y_MIN, RAW_Y_MAX, 0, H - 1), 0, H - 1);
        lastTapMs = millis();
        if      (hit(BTN_SOUND, x, y)) toggleSound();
        else if (hit(BTN_RANGE, x, y)) nextRange();
        else if (hit(BTN_TRAIL, x, y)) toggleTrails();
    }
    wasDown = down;
}

static void printHelp() {
    Serial.println("[cyd] keys: r = next range   t = trails on/off   s = sound on/off   ? = help");
}

static void handleSerial() {
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == 'r') nextRange();
        if (c == 't') toggleTrails();
        if (c == 's') toggleSound();
        if (c == '?') printHelp();
    }
}

// =========================================================================
// Setup / loop
// =========================================================================
static bool setupEspNow() {
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    esp_wifi_set_channel(radarlink::WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
    if (esp_now_init() != ESP_OK) return false;
    esp_now_register_recv_cb(onRecv);
    return true;
}

void setup() {
    Serial.begin(115200);
    delay(300);
    Serial.println();
    Serial.println("=== Display unit: Phase 6c (radar screen + pings + range + trails) ===");
    Serial.printf("[cyd] driver %s, SPI %d MHz\n", CYD_DRIVER_NAME, (int)(SPI_FREQUENCY / 1000000));

    pinMode(LED_R, OUTPUT); digitalWrite(LED_R, HIGH);
    pinMode(LED_G, OUTPUT); digitalWrite(LED_G, HIGH);
    pinMode(LED_B, OUTPUT); digitalWrite(LED_B, HIGH);
    // Speaker: LEDC PWM on GPIO26 -> onboard amp. Duty 0 = silent.
    ledcSetup(PING_LEDC_CH, 1000, 8);
    ledcAttachPin(SPEAKER, PING_LEDC_CH);
    ledcWrite(PING_LEDC_CH, 0);

    // Saved settings.
    prefs.begin("radar", false);
    muted    = prefs.getBool("muted", false);
    trailsOn = prefs.getBool("trails", false);
    rangeMm  = prefs.getInt("range", 6000);
    bool knownRange = false;
    for (int i = 0; i < N_RANGES; i++) knownRange |= (kRanges[i] == rangeMm);
    if (!knownRange) rangeMm = 6000;

    pinMode(AMP_EN, OUTPUT);
    setAmp(!muted);
    analogSetPinAttenuation(BATT_ADC, ADC_11db);   // pin sees up to ~2.1 V
    updateBattery();

    tft.init();
    tft.setRotation(1);
    tft.invertDisplay(false);
    tft.fillScreen(TFT_BLACK);

    bg.setColorDepth(4);
    if (!bg.createSprite(W, H)) {
        Serial.println("[cyd] FATAL: could not allocate background sprite");
        tft.drawString("sprite alloc failed", 10, 10, 2);
        while (true) delay(1000);
    }
    bg.createPalette(kPalette);
    drawBackground();

    comp.setColorDepth(16);
    if (!comp.createSprite(COMP_MAX, COMP_MAX)) {
        Serial.println("[cyd] FATAL: could not allocate compose sprite");
        tft.drawString("compose alloc failed", 10, 10, 2);
        while (true) delay(1000);
    }

    // Trail colours: each target's colour blended into the fan, 4 = brightest.
    for (int i = 0; i < radarlink::MAX_TARGETS; i++)
        for (int l = 1; l <= TRAIL_LEVELS; l++)
            trailColor[i][l] = tft.alphaBlend((uint8_t)(40 + 170 * l / TRAIL_LEVELS), kDotColor[i], kPalette[P_FAN]);

    touchSpi.begin(TOUCH_CLK, TOUCH_MISO, TOUCH_MOSI, TOUCH_CS);
    ts.begin(touchSpi);
    ts.setRotation(1);

    bool ok = setupEspNow();
    Serial.printf("[cyd] MAC %s  ESP-NOW %s  free heap %u  sound %s  range %ld m  trails %s\n",
                  WiFi.macAddress().c_str(), ok ? "ready" : "INIT FAILED",
                  (unsigned)ESP.getFreeHeap(), muted ? "MUTED" : "ON",
                  (long)(rangeMm / 1000), trailsOn ? "ON" : "OFF");
    printHelp();

    uint32_t ms = repaintAll();            // background, buttons, NO LINK banner
    Serial.printf("[cyd] full repaint %lu ms\n", (unsigned long)ms);
    drawOverlays();
}

void loop() {
    uint32_t now = millis();

    // 1) Newest packet from the callback.
    bool got = false;
    radarlink::Packet p;
    portENTER_CRITICAL(&rxMux);
    if (rxNew) { p = rxPkt; rxNew = false; got = true; }
    portEXIT_CRITICAL(&rxMux);
    if (got) {
        if (haveSeq) {
            uint16_t gap = (uint16_t)(p.seq - lastSeq - 1);
            if (gap > 0 && gap < 1000) lostTotal += gap;
        }
        lastSeq = p.seq; haveSeq = true;
        applyPacket(p);
        updateClosest();
    }

    // 2) Link state.
    uint32_t lastRx = lastRxMs;
    linkOk = rxCount > 0 && (int32_t)(now - lastRx) < (int32_t)radarlink::LINK_TIMEOUT_MS;
    if (!linkOk) {
        for (auto& d : dots) d.active = false;
        closest = -1;
        beyondCount = 0;
    }
    if (linkOk != linkWasOk) {
        linkWasOk = linkOk;
        Serial.printf("[cyd] link %s\n", linkOk ? "UP" : "LOST");
        repaintAll();                           // clean slate (adds/removes banner)
    }

    // 3) Touch and serial keys.
    handleTouch();
    handleSerial();

    // 3b) Sonar pings (sound + visual blip), driven by the closest target.
    updatePings(now);

    // 4) Dots and trails at ~30 fps (timed, to compare SPI speeds).
    if (now - lastFrameMs >= FRAME_MS) {
        lastFrameMs = now;
        uint32_t t0 = micros();
        renderDots();
        uint32_t us = micros() - t0;
        drawUsSum += us; drawCalls++;
        if (us > drawUsMax) drawUsMax = us;
        frames++;
    }

    // 5) Text overlays 5x/s.
    if (now - lastOverlayMs >= OVERLAY_MS) {
        lastOverlayMs = now;
        drawOverlays();
    }

    // 5b) Battery gauge once per second.
    if (now - lastBattMs >= BATT_MS) {
        lastBattMs = now;
        updateBattery();
    }

    // 6) Stats once per second.
    if (now - lastStatsMs >= STATS_MS) {
        lastStatsMs = now;
        pktsPerSec = rxCount - countAtLast;  countAtLast = rxCount;
        fps = frames - framesAtLast;         framesAtLast = frames;
        pingRate = pingsTotal - pingsAtLast; pingsAtLast = pingsTotal;
        uint32_t drawAvg = drawCalls ? drawUsSum / drawCalls : 0;
        Serial.printf("[cyd] link %s pkts/s=%lu lost=%lu fps=%lu draw=%lu/%luus pings/s=%lu sound=%s",
                      linkOk ? "OK" : "LOST", (unsigned long)pktsPerSec,
                      (unsigned long)lostTotal, (unsigned long)fps,
                      (unsigned long)drawAvg, (unsigned long)drawUsMax,
                      (unsigned long)pingRate, muted ? "MUTED" : "ON");
        drawUsSum = 0; drawUsMax = 0; drawCalls = 0;
        Serial.printf(" range=%ldm trails=%s bat=%.2fV(%d%%)",
                      (long)(rangeMm / 1000), trailsOn ? "ON" : "OFF", battV, battPercent(battV));
        if (beyondCount) Serial.printf(" beyond=%d", beyondCount);
        if (closest >= 0) {
            const Dot& d = dots[closest];
            Serial.printf(" closest=%.2fm x=%.0f y=%.0f v=%d",
                          sqrtf(d.tx * d.tx + d.ty * d.ty) / 1000.0f, d.tx, d.ty, d.v);
        }
        Serial.println();
    }
    delay(1);
}
