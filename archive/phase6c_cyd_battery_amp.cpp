// =========================================================================
// DISPLAY UNIT — Phase 6: radar screen + sonar pings
// Board: LCDwiki-style "2.8inch ESP32-32E" (E32R28T, sold by ELEGOO) — NOT the
//        classic ESP32-2432S028R. PlatformIO env: cyd_ili9341_slow
//        Board pins that differ from the classic CYD:
//          IO4  = speaker amplifier ENABLE (active LOW)   (classic CYD: red LED)
//          IO22 = red LED (active LOW)
//          IO34 = battery voltage / 2 (ADC)                (classic CYD: LDR)
//        BAT socket: 1.25 mm 2-pin, onboard TP4054 charger (<=500 mA).
//
// Screen (landscape 320x240, USB-C on the right):
//   * Wide ±60° fan, radar at the bottom-centre, range rings every 1 m (6 m)
//   * Up to 3 target dots; the closest gets a white ring
//   * Top-left:     closest target distance, angle, speed
//   * Top-right:    range and link status
//   * Bottom-left:  SOUND / MUTED touch button (used by the Phase 6 pings,
//                   remembered across power cycles)
//   * Bottom-right: target count
//
// Smoothness: the radar sends ~11 updates/s. The screen redraws at ~30 fps
// and each dot glides toward its newest position (exponential smoothing),
// so motion looks continuous instead of jumping 11 times a second.
//
// Rendering: the fan/rings/labels live in a 4-bit background sprite
// (38 KB). Each frame, every patch that changed (old + new position of each
// dot and of the ping ring) is composed OFF-SCREEN in a small 16-bit sprite:
// background first, then ring, halo and dots. The finished patch is pushed
// to the screen in one go, so a dot's pixels go straight from "dot" to
// "dot" and never blank out — the dots stay solid; only the rings animate.
//
// Display config confirmed in Phase 2: ILI9341 std init, rotation 1,
// no inversion, no BGR swap. NEVER call tft.readcommand8() on this panel.
//
// Sonar pings (Phase 6) — driven by the CLOSEST target:
//   * Rate:  0.75 ping/s at 6 m -> 6 pings/s at 0.5 m and closer (linear)
//   * Pitch: 600 Hz at 6 m    ->  1500 Hz at 0.5 m and closer
//   * Visual: a ring expands out of the closest dot on every ping (always on)
//   * Sound:  a short square-wave beep on GPIO26 -> onboard amp -> SPEAK
//             socket (only when SOUND is on; needs an 8-ohm speaker plugged
//             into SPEAK — never wire a speaker straight to a GPIO)
//   * No targets or no link -> no pings
//
// Pass criteria for Phase 6
//   6. One person: blips repeat about every 1.3 s far away and get
//      faster as they walk in (about 6/s under half a metre)
//   8. The dots stay solid and steady while their rings pulse
//   7. Serial "ping" rate matches; MUTED stops only the sound, not the blips
//   (with a speaker: beeps rise in pitch as the target closes)
//
// Pass criteria for Phase 5
//   1. Fan, rings and labels drawn cleanly; ~30 fps on serial
//   2. Walk toward the radar: your dot moves DOWN toward the apex and the
//      top-left distance falls
//   3. Standing behind the radar facing the same way it faces, step to YOUR
//      right: the dot moves RIGHT (if it goes left, set kMirrorX = true)
//   4. Tap SOUND: it toggles to MUTED (red); still MUTED after a reset
//   5. Unplug the radar: dots vanish and "NO LINK" appears within 0.5 s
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
static int32_t rangeMm = 6000;                    // adjustable later (setRange)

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

// ---- Sonar pings -------------------------------------------------------------
static constexpr uint8_t  PING_LEDC_CH   = 4;       // LEDC channel for the tone
static constexpr float    PING_NEAR_M    = 0.5f;    // at/inside this: fastest, highest
static constexpr float    PING_FAR_M     = 6.0f;    // at/beyond this: slowest, lowest
static constexpr uint32_t PING_NEAR_MS   = 167;     // 6 pings per second    (was 8/s)
static constexpr uint32_t PING_FAR_MS    = 1333;    // 0.75 pings per second (was 1/s)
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

    // Range rings every 1 m, labelled along the centre line.
    bg.setTextFont(1);
    bg.setTextDatum(BL_DATUM);
    int rings = rangeMm / 1000;
    for (int k = 1; k <= rings; k++) {
        float r = (float)R_PX * (k * 1000.0f) / (float)rangeMm;
        drawArc(r, k == rings ? P_EDGE : P_RING);
        char lbl[6];
        snprintf(lbl, sizeof lbl, "%dm", k);
        bg.setTextColor(P_LABEL);
        bg.drawString(lbl, CX + 3, CY - (int)r - 1);
    }

    // Apex marker = the radar.
    bg.fillTriangle(CX - 5, CY + 1, CX + 5, CY + 1, CX, CY - 6, P_EDGE);
}

// Change the displayed range later (e.g. from a touch control).
__attribute__((unused)) static void setRange(int32_t mm) {
    rangeMm = constrain(mm, 1000, 8000);
    drawBackground();
    bg.pushSprite(0, 0);
    for (auto& d : dots) d.drawn = false;
    lastOverlayMs = 0;
}

// =========================================================================
// Overlays (drawn straight to the screen, outside the fan)
// =========================================================================
static constexpr int BTN_X = 4, BTN_Y = 202, BTN_W = 72, BTN_H = 34;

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

static void drawMuteButton() {
    uint16_t c = muted ? TFT_RED : TFT_GREEN;
    tft.fillRoundRect(BTN_X, BTN_Y, BTN_W, BTN_H, 6, TFT_BLACK);
    tft.drawRoundRect(BTN_X, BTN_Y, BTN_W, BTN_H, 6, c);
    tft.drawRoundRect(BTN_X + 1, BTN_Y + 1, BTN_W - 2, BTN_H - 2, 5, c);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(c, TFT_BLACK);
    tft.drawString(muted ? "MUTED" : "SOUND", BTN_X + BTN_W / 2, BTN_Y + BTN_H / 2 + 1, 2);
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
        drawText(linkOk ? "no moving targets" : "", 4, 30, TL_DATUM, 1, TFT_DARKGREY, 175);
    }

    // Top-right: range + link.
    snprintf(a, sizeof a, "range %ld m", (long)(rangeMm / 1000));
    drawText(a, W - 4, 2, TR_DATUM, 2, TFT_LIGHTGREY, 100);
    if (linkOk) snprintf(b, sizeof b, "LINK %lu/s", (unsigned long)pktsPerSec);
    else        snprintf(b, sizeof b, "NO LINK");
    drawText(b, W - 4, 20, TR_DATUM, 2, linkOk ? TFT_GREEN : TFT_RED, 100);

    // Top-right, third line: battery gauge.
    snprintf(b, sizeof b, "BAT %.2fV %d%%", battV, battPercent(battV));
    uint16_t bc = battV < BATT_LOW_V ? TFT_RED : (battPercent(battV) < 30 ? TFT_YELLOW : TFT_GREEN);
    drawText(b, W - 4, 38, TR_DATUM, 2, bc, 110);

    // Bottom-right: target count.
    int n = 0;
    for (auto& d : dots) n += d.active;
    snprintf(a, sizeof a, "%d target%s", n, n == 1 ? "" : "s");
    drawText(a, W - 4, H - 4, BR_DATUM, 2, TFT_LIGHTGREY, 80);
}

static void showNoLinkBanner() {
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(TFT_RED, (uint16_t)kPalette[P_FAN]);
    tft.drawString("NO LINK", CX, CY - R_PX / 2, 4);
}

// =========================================================================
// Dots
// =========================================================================
// Dot i always follows LD2450 tracking slot i (protocol v2), so a person
// keeps their own dot instead of dots swapping between targets.
static void applyPacket(const radarlink::Packet& p) {
    bool seen[radarlink::MAX_TARGETS] = {false, false, false};
    for (uint8_t i = 0; i < radarlink::MAX_TARGETS; i++) {
        if (!radarlink::slotValid(p, i)) continue;
        const auto& t = p.t[i];
        float dist = sqrtf((float)t.x_mm * t.x_mm + (float)t.y_mm * t.y_mm);
        if (dist > (float)rangeMm) continue;            // outside the shown range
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
static void drawVisuals(int ox, int oy) {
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
    drawVisuals(r.x0, r.y0);
    comp.pushSprite(r.x0, r.y0, 0, 0, w, h);
}

// Queue the area an element covered last frame (a) and covers now (b).
// Nearby areas are merged into one patch so they are written in one go.
static void addDirty(Rect* list, int& n, const Rect& a, bool aOk, const Rect& b, bool bOk) {
    if (aOk && bOk) {
        Rect u = { min(a.x0, b.x0), min(a.y0, b.y0), max(a.x1, b.x1), max(a.y1, b.y1) };
        if (u.x1 - u.x0 + 1 <= COMP_MAX && u.y1 - u.y0 + 1 <= COMP_MAX) { list[n++] = u; return; }
    }
    if (aOk) list[n++] = a;
    if (bOk) list[n++] = b;
}

static void renderDots() {
    uint32_t now = millis();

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

    // 4) Work out which patches changed.
    Rect dirty[2 * radarlink::MAX_TARGETS + 2];
    int  n = 0;
    for (int i = 0; i < radarlink::MAX_TARGETS; i++) {
        Dot& d = dots[i];
        Rect nr;
        bool nOk  = d.active && makeRect(d.sx, d.sy, ERASE, nr);
        bool halo = d.active && i == closest;
        bool unchanged = oldDotOk[i] && nOk && oldX[i] == d.sx && oldY[i] == d.sy && halo == lastHalo[i];
        if (!unchanged) addDirty(dirty, n, oldDot[i], oldDotOk[i], nr, nOk);
        d.drawn     = nOk;
        lastHalo[i] = halo;
    }
    Rect nRing;
    bool nRingOk = ringOn && makeRect(ringX, ringY, BLIP_ERASE, nRing);
    addDirty(dirty, n, oldRing, oldRingOk, nRing, nRingOk);
    blip.drawn = nRingOk;
    blip.cx = ringX; blip.cy = ringY;

    // 5) Compose each patch off-screen and push it in one go.
    for (int k = 0; k < n; k++) composeAndPush(dirty[k]);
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

    if (closest < 0) {                     // nothing tracked: stay quiet
        hadTarget = false;
        if (beeping) beepOff();
        return;
    }
    const Dot& d = dots[closest];
    float distM = sqrtf(d.tx * d.tx + d.ty * d.ty) / 1000.0f;
    uint32_t intervalMs = (uint32_t)lerpClamped(distM, PING_NEAR_M, PING_FAR_M, PING_NEAR_MS, PING_FAR_MS);

    // Ping at once when a target first appears, then every intervalMs.
    // The interval is re-evaluated every loop, so pings speed up smoothly
    // as the target approaches instead of waiting out a long old interval.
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
// Touch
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
        // Generous hit box around the button (resistive touch is imprecise).
        if (x < BTN_X + BTN_W + 12 && y > BTN_Y - 12) {
            muted = !muted;
            if (muted && beeping) beepOff();
            prefs.putBool("muted", muted);
            setAmp(!muted);
            drawMuteButton();
            Serial.printf("[cyd] sound %s\n", muted ? "MUTED" : "ON");
        }
    }
    wasDown = down;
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
    Serial.println("=== Display unit: Phase 6 (radar screen + sonar pings) ===");

    pinMode(LED_R, OUTPUT); digitalWrite(LED_R, HIGH);
    pinMode(LED_G, OUTPUT); digitalWrite(LED_G, HIGH);
    pinMode(LED_B, OUTPUT); digitalWrite(LED_B, HIGH);
    // Speaker: LEDC PWM on GPIO26 -> onboard amp. Duty 0 = silent.
    ledcSetup(PING_LEDC_CH, 1000, 8);
    ledcAttachPin(SPEAKER, PING_LEDC_CH);
    ledcWrite(PING_LEDC_CH, 0);

    prefs.begin("radar", false);
    muted = prefs.getBool("muted", false);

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
    bg.pushSprite(0, 0);

    comp.setColorDepth(16);
    if (!comp.createSprite(COMP_MAX, COMP_MAX)) {
        Serial.println("[cyd] FATAL: could not allocate compose sprite");
        tft.drawString("compose alloc failed", 10, 10, 2);
        while (true) delay(1000);
    }

    touchSpi.begin(TOUCH_CLK, TOUCH_MISO, TOUCH_MOSI, TOUCH_CS);
    ts.begin(touchSpi);
    ts.setRotation(1);

    bool ok = setupEspNow();
    Serial.printf("[cyd] MAC %s  ESP-NOW %s  free heap %u  sound %s\n",
                  WiFi.macAddress().c_str(), ok ? "ready" : "INIT FAILED",
                  (unsigned)ESP.getFreeHeap(), muted ? "MUTED" : "ON");

    drawMuteButton();
    showNoLinkBanner();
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
    }
    if (linkOk != linkWasOk) {
        linkWasOk = linkOk;
        Serial.printf("[cyd] link %s\n", linkOk ? "UP" : "LOST");
        bg.pushSprite(0, 0);                    // clean slate (removes banner)
        for (auto& d : dots) d.drawn = false;
        blip.drawn = false;
        drawMuteButton();
        if (!linkOk) showNoLinkBanner();
        lastOverlayMs = 0;
    }

    // 3) Touch.
    handleTouch();

    // 3b) Sonar pings (sound + visual blip), driven by the closest target.
    updatePings(now);

    // 4) Dots at ~30 fps.
    if (now - lastFrameMs >= FRAME_MS) {
        lastFrameMs = now;
        renderDots();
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
        Serial.printf("[cyd] link %s pkts/s=%lu lost=%lu fps=%lu pings/s=%lu sound=%s",
                      linkOk ? "OK" : "LOST", (unsigned long)pktsPerSec,
                      (unsigned long)lostTotal, (unsigned long)fps,
                      (unsigned long)pingRate, muted ? "MUTED" : "ON");
        Serial.printf(" bat=%.2fV(%d%%)", battV, battPercent(battV));
        if (closest >= 0) {
            const Dot& d = dots[closest];
            Serial.printf(" closest=%.2fm x=%.0f y=%.0f v=%d",
                          sqrtf(d.tx * d.tx + d.ty * d.ty) / 1000.0f, d.tx, d.ty, d.v);
        }
        Serial.println();
    }
    delay(1);
}
