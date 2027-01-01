// =========================================================================
// DISPLAY UNIT — Phase 7b: zones, heat map, tracker, lock, radar modes, HUD
//   Styles: TACTICAL (cockpit colour scheme), PHOSPHOR (green CRT sweep),
//           SAR (grayscale like synthetic-aperture radar imagery; sunlight /
//                colour-blind friendly)
// Board: LCDwiki-style "2.8inch ESP32-32E" (E32R28T, sold by ELEGOO) — NOT the
//        classic ESP32-2432S028R.
//        PlatformIO env: cyd_ili9341_std (40 MHz, default)
//                        cyd_ili9341_slow (20 MHz fallback)
//        Board pins that differ from the classic CYD:
//          IO4  = speaker amplifier ENABLE (active LOW)
//          IO22 / IO16 / IO17 = RGB LED red / green / blue (active LOW)
//          IO34 = battery voltage / 2 (ADC)
//
// RADAR MODES (top-right, switch by themselves except STT)
//   SRC   search, nothing tracked: scan animation runs, LED breathes green
//   TWS   track-while-scan: everyone gets symbol + vector + tag, pings follow
//         the nearest person
//   STT   single-target track = LOCKED (tap a target, or LOCK button):
//         - lock box + lock line, lock data panel top-left
//         - other tracks dimmed, no tags (declutter)
//         - pings follow the locked target, scan animation stops
//         - proximity alerts still watch EVERYONE
//         - target hidden: MEMORY (lock rides its ghost) -> REACQUIRED or
//           LOCK BROKEN after 2.5 s
//   Break lock: BRK button, or tap empty space in the fan.
//
// LOCK DATA PANEL
//   RNG range   Vc closure rate (+ = getting closer)   BRG bearing
//   ASP aspect: 0 = walking straight at you, 180 = walking away, R/L = which
//       side of them you see     HDG heading   CPA closest approach + when
//
// TRACKER: Kalman filter per target -> heading vectors (1 s ahead), true
// speed, CPA alert, ghosts for hidden targets, acquisition brackets.
//
// LINK: losing the radar fills the fan with static + SIGNAL LOST; all live
// tracks become ghosts (a lock goes to MEMORY). When it comes back a clean
// ring wipes the static away + LINK RESTORED.
//
// MENU: style (TACTICAL / PHOSPHOR), scan (PULSE / SWEEP / OFF, per style),
// trails (OFF / SHORT 1.5 s / LONG 4 s), CPA alert distance, brightness, LED,
// and ZONES & MAP:
//   GUARD RING  OFF / 1.0 / 1.5 / 2.0 / 3.0 m around the radar
//   DRAW ZONE   up to 3 rectangles: drag a box on the radar, lift to finish
//               (MENU button shows CNCL while drawing)
//   HEAT MAP    shades where people have walked (dotted = rarely, dense =
//               often) and marks x where tracks keep vanishing/appearing
//               (doorways, furniture, blind spots). Builds up while running;
//               CLEAR MAP resets it. Not saved across power-off.
// ZONE BREACH: someone inside a zone -> zone outline flashes red, amber
// ZONE BREACH box (if nothing more urgent), dwell time, amber LED flash,
// one entry beep. Clears 1 s after the zone is empty.
//
// Rendering: the background sprite (4-bit) now holds the fan AND all the
// text and buttons, so moving things composed on top can never wipe a
// button again. Moving things are primitives rebuilt every frame and diffed
// with the last frame; only changed patches are pushed.
//
// Serial keys (115200): r range  l lock/break  s sound  v style  ? help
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

static constexpr uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) {
    return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

// ---- Pins -----------------------------------------------------------------
static constexpr int TOUCH_CLK = 25, TOUCH_MOSI = 32, TOUCH_MISO = 39, TOUCH_CS = 33, TOUCH_IRQ = 36;
static constexpr int LED_R = 22, LED_G = 16, LED_B = 17;  // active LOW
static constexpr int SPEAKER = 26;
static constexpr int AMP_EN  = 4;      // amplifier enable, ACTIVE LOW
static constexpr int BATT_ADC = 34;
static constexpr int BACKLIGHT = 21;

// LEDC channels. 4 = speaker tone; LEDs/backlight on the low-speed group.
static constexpr uint8_t PING_LEDC_CH = 4;
static constexpr uint8_t CH_LED_R = 8, CH_LED_G = 9, CH_LED_B = 10, CH_BL = 11;

// ---- Battery gauge ----------------------------------------------------------
static constexpr float    BATT_DIVIDER = 2.0f;
static constexpr float    BATT_CAL     = 1.00f;   // = meter_volts / screen_volts once calibrated
static constexpr float    BATT_LOW_V   = 3.50f;
static constexpr uint32_t BATT_MS      = 1000;

// ---- Touch calibration (measured in Phase 2) -------------------------------
static constexpr int RAW_X_MIN = 312, RAW_X_MAX = 3705;
static constexpr int RAW_Y_MIN = 571, RAW_Y_MAX = 3649;

// ---- Geometry ---------------------------------------------------------------
static constexpr int   W = 320, H = 240;
static constexpr int   CX = 160, CY = 238;
static constexpr int   R_PX = 182;
static constexpr int   HALF_FOV = 60;
static constexpr int   DOME_R = 11;                   // radome icon radius (px)
static constexpr int   APEX_Y = CY - DOME_R - 2;      // lines leave from the top of the radome
static constexpr bool  kMirrorX = false;

// ---- Range ------------------------------------------------------------------
static constexpr int32_t kRanges[] = {2000, 3000, 4000, 6000};
static constexpr int     N_RANGES  = sizeof(kRanges) / sizeof(kRanges[0]);
static int32_t rangeMm = 6000;
static int32_t ringStepMm() { return rangeMm <= 3000 ? 500 : 1000; }

// ---- Tracker ------------------------------------------------------------------
static constexpr float    KF_MEAS_MM   = 120.0f;
static constexpr float    KF_ACC       = 1500.0f;
static constexpr float    KF_VMAX      = 4000.0f;
static constexpr float    JUMP_MM      = 1200.0f;
static constexpr uint32_t GHOST_MS     = 2500;
static constexpr float    GHOST_TAU_S  = 1.5f;
static constexpr float    RELINK_MM    = 700.0f;
static constexpr float    RELINK_GROW  = 600.0f;
static constexpr uint32_t ACQ_MS       = 700;
static constexpr float    ARROW_MIN    = 200.0f;
static constexpr float    VECTOR_S     = 1.0f;

// ---- CPA alert ------------------------------------------------------------------
static constexpr int32_t  kCpaOpts[]  = {500, 750, 1000, 1500};
static constexpr int      N_CPA       = 4;
static int32_t  cpaMm      = 750;
static constexpr float    CPA_T_MAX   = 3.0f;
static constexpr float    CPA_PATH_T  = 6.0f;
static constexpr float    CPA_VMIN    = 250.0f;
static constexpr uint32_t ALERT_HOLD_MS = 800;

// ---- Lock ---------------------------------------------------------------------
static constexpr uint32_t LOCKING_MS  = 600;      // acquisition animation
static constexpr uint32_t LOCK_MSG_MS = 1500;     // REACQUIRED / LOCK BROKEN banner
static constexpr int      LOCK_TAP_PX = 24;       // how close a tap must be to a target

// ---- Zones and heat map ------------------------------------------------------------
static constexpr int32_t  kGuardOpts[]    = {0, 1000, 1500, 2000, 3000};
static constexpr int      N_GUARD         = 5;
static constexpr int      MAX_ZONES       = 3;
static constexpr uint32_t ZONE_RELEASE_MS = 1000;
static constexpr int      HEAT_CELL_MM    = 250;
static constexpr int      HEAT_COLS       = 48;          // x -6..+6 m
static constexpr int      HEAT_ROWS       = 24;          // y  0..6 m
static constexpr uint32_t HEAT_SAMPLE_MS  = 250;
static constexpr uint32_t HEAT_REDRAW_MS  = 3000;
static constexpr uint8_t  VANISH_MARK     = 3;           // events before a cell gets an x

// ---- Timing -------------------------------------------------------------------
static constexpr uint32_t FRAME_MS   = 33;
static constexpr uint32_t OVERLAY_MS = 100;
static constexpr uint32_t STATS_MS   = 1000;

// ---- Styles and scan ------------------------------------------------------------
enum : uint8_t { STYLE_TACTICAL = 0, STYLE_PHOSPHOR = 1, STYLE_SAR = 2, N_STYLES = 3 };
static const char* const kStyleNames[N_STYLES] = {"TACTICAL", "PHOSPHOR", "SAR"};
static const char* const kScanKeys[N_STYLES]   = {"scanT", "scanP", "scanH"};
enum : uint8_t { SCAN_PULSE = 0, SCAN_SWEEP = 1, SCAN_OFF = 2 };
enum : uint8_t { TRAILS_OFF = 0, TRAILS_SHORT = 1, TRAILS_LONG = 2 };
static uint8_t style = STYLE_TACTICAL;
static uint8_t scanMode[N_STYLES] = {SCAN_PULSE, SCAN_SWEEP, SCAN_PULSE};   // per style
static uint8_t trailMode = TRAILS_SHORT;

// Background palette (4-bit sprite): fan graphics AND all UI text/buttons.
enum : uint8_t {
    P_BLACK = 0, P_FAN, P_GRID, P_RING, P_EDGE, P_LABEL, P_TICK,
    P_TEXT, P_DIM, P_OK, P_WARN, P_ALERT, P_WHITE, P_PANEL, P_LOCK, P_HOT
};

struct Theme {
    uint16_t pal[16];
    uint16_t trk[3];
    uint16_t ghost, memory;
    uint16_t beam[4];
    uint16_t noise[3];
};
// Colour philosophy (TACTICAL / SAR), borrowed from cockpit displays:
//   white = live data and tracks   cyan = scales, labels, controls
//   magenta = the locked target    amber = caution (zones, memory, beyond)
//   red = warning only (proximity alert, breach flash, link lost)
//   green = system OK only (link, battery, REACQUIRED)
static const Theme kThemes[N_STYLES] = {
    {   // TACTICAL: muted cyan HUD, white tracks, magenta lock
        { rgb(3, 6, 10), rgb(6, 18, 26), rgb(28, 58, 72), rgb(40, 80, 98), rgb(110, 190, 215),
          rgb(95, 145, 165), rgb(110, 170, 190),
          rgb(215, 235, 240), rgb(105, 135, 150), rgb(80, 200, 130), rgb(235, 170, 60), rgb(235, 70, 60),
          rgb(255, 255, 255), rgb(8, 24, 32), rgb(225, 105, 215), rgb(72, 14, 14) },
        { rgb(225, 238, 242), rgb(225, 238, 242), rgb(225, 238, 242) },
        rgb(110, 125, 135), rgb(165, 105, 160),
        { rgb(150, 215, 235), rgb(90, 170, 200), rgb(55, 115, 140), rgb(30, 70, 88) },
        { rgb(50, 90, 110), rgb(90, 140, 160), rgb(160, 205, 220) }
    },
    {   // PHOSPHOR: green CRT
        { rgb(0, 0, 0), rgb(0, 22, 4), rgb(5, 60, 10), rgb(9, 105, 18), rgb(25, 230, 45),
          rgb(12, 140, 24), rgb(15, 150, 30),
          rgb(60, 255, 90), rgb(20, 120, 35), rgb(60, 255, 90), rgb(255, 176, 0), rgb(255, 50, 50),
          rgb(220, 255, 220), rgb(0, 14, 2), rgb(200, 255, 120), rgb(70, 0, 0) },
        { rgb(200, 255, 200), rgb(200, 255, 200), rgb(200, 255, 200) },
        rgb(30, 110, 40), rgb(90, 160, 60),
        { rgb(190, 255, 190), rgb(70, 210, 80), rgb(35, 140, 45), rgb(15, 80, 22) },
        { rgb(20, 90, 30), rgb(40, 160, 55), rgb(120, 240, 130) }
    },
    {   // SAR: grayscale, like synthetic-aperture radar imagery.
        // No colour at all: urgency is shown by brightness, inverse video and flashing.
        { rgb(0, 0, 0), rgb(14, 14, 14), rgb(44, 44, 44), rgb(64, 64, 64), rgb(185, 185, 185),
          rgb(125, 125, 125), rgb(155, 155, 155),
          rgb(232, 232, 232), rgb(112, 112, 112), rgb(205, 205, 205), rgb(170, 170, 170), rgb(255, 255, 255),
          rgb(255, 255, 255), rgb(26, 26, 26), rgb(255, 255, 255), rgb(70, 70, 70) },
        { rgb(210, 210, 210), rgb(210, 210, 210), rgb(210, 210, 210) },
        rgb(85, 85, 85), rgb(150, 150, 150),
        { rgb(235, 235, 235), rgb(150, 150, 150), rgb(90, 90, 90), rgb(50, 50, 50) },
        { rgb(60, 60, 60), rgb(110, 110, 110), rgb(195, 195, 195) }
    }
};
static const Theme* TH = &kThemes[0];
static inline uint16_t PC(uint8_t idx) { return TH->pal[idx]; }   // palette colour as RGB565

// ---- Objects --------------------------------------------------------------------
TFT_eSPI     tft;
TFT_eSprite  bg(&tft);
TFT_eSprite  comp(&tft);
static constexpr int COMP_MAX = 96;
SPIClass     touchSpi(VSPI);
XPT2046_Touchscreen ts(TOUCH_CS, TOUCH_IRQ);
Preferences  prefs;
static uint16_t palSw[16];

// ---- ESP-NOW receive ------------------------------------------------------------
static portMUX_TYPE      rxMux = portMUX_INITIALIZER_UNLOCKED;
static radarlink::Packet rxPkt;
static volatile bool     rxNew = false;
static volatile uint32_t rxCount = 0, rxRejects = 0, lastRxMs = 0;

static void onRecv(const uint8_t* mac, const uint8_t* data, int len) {
    (void)mac;
    if (len != (int)sizeof(radarlink::Packet) || data[0] != radarlink::PROTOCOL_VERSION) { rxRejects++; return; }
    portENTER_CRITICAL_ISR(&rxMux);
    memcpy(&rxPkt, data, sizeof rxPkt);
    rxNew = true;
    rxCount++;
    lastRxMs = millis();
    portEXIT_CRITICAL_ISR(&rxMux);
}

// ---- App state -------------------------------------------------------------------
static bool     muted = false, ledOn = true;
static uint8_t  brightPct = 100;
static bool     linkOk = false, linkWasOk = false, everLinked = false;
static uint32_t linkUpAt = 0, linkUps = 0;
static bool     haveSeq = false;
static uint16_t lastSeq = 0;
static uint32_t lostTotal = 0, pktsPerSec = 0, countAtLast = 0;
static uint32_t frames = 0, fps = 0, framesAtLast = 0;
static float    battV = 0.0f;
static uint32_t lastBattMs = 0;
static uint32_t drawUsSum = 0, drawUsMax = 0, drawCalls = 0, patchesSum = 0;
static uint32_t lastFrameMs = 0, lastOverlayMs = 0, lastStatsMs = 0;
static bool     menuOpen = false;
static uint8_t  menuPage = 0;              // 0 = main, 1 = zones & map

// Zones (mm, normalised x0<x1, y0<y1) + guard ring.
struct Zone { int16_t x0, y0, x1, y1; uint8_t used, pad; };
static Zone    zones[MAX_ZONES];
static int32_t guardMm = 0;
struct ZoneState { bool breached; uint32_t since, lastInside; uint8_t who; };
static ZoneState zst[MAX_ZONES + 1];       // [MAX_ZONES] = guard ring
static bool    zoneBreachActive = false, zoneChirp = false;

// Heat map (walk counts) + vanish/appear counts per 25 cm cell.
static bool     heatOn = false;
static uint16_t heat[HEAT_ROWS][HEAT_COLS];
static uint8_t  heatLvl[HEAT_ROWS][HEAT_COLS];
static uint8_t  vanish[HEAT_ROWS][HEAT_COLS];
static bool     vanishShown[HEAT_ROWS][HEAT_COLS];
static uint32_t lastHeatSampleMs = 0, lastHeatDrawMs = 0;

static bool heatCell(float x, float y, int& c, int& r) {
    c = (int)floorf((x + 6000.0f) / HEAT_CELL_MM);
    r = (int)floorf(y / HEAT_CELL_MM);
    return c >= 0 && c < HEAT_COLS && r >= 0 && r < HEAT_ROWS;
}
static void noteVanish(float x, float y) {
    int c, r;
    if (heatCell(x, y, c, r) && vanish[r][c] < 255) vanish[r][c]++;
}

// Draw-zone mode.
static bool     drawMode = false, dragging = false;
static int      dragX0 = 0, dragY0 = 0, dragX1 = 0, dragY1 = 0;
static uint32_t lastTouchMs = 0;

// =========================================================================
// Tracks
// =========================================================================
enum : uint8_t { T_NONE = 0, T_LIVE, T_GHOST };

struct Track {
    uint8_t  state = T_NONE;
    uint8_t  id = 0;
    float    x = 0, y = 0, vx = 0, vy = 0;
    float    Px[3] = {0, 0, 0}, Py[3] = {0, 0, 0};
    uint32_t tMeas = 0;
    uint32_t born = 0, lostAt = 0, reacqAt = 0, flareMs = 0;
    int16_t  vRad = 0;
    bool     shown = false;
    float    dx = 0, dy = 0;
    bool     dInit = false;
    int      sx = 0, sy = 0;
    float    speed = 0, hdg = 0, brg = 0, dist = 0;
    float    vc = 0, aspect = 0;          // closure (mm/s, + = closing), aspect (deg)
    bool     aspRight = false;
    bool     cpaOk = false;
    float    tcpa = 0, dcpa = 0, cpaX = 0, cpaY = 0;
    bool     alert = false;
    uint32_t alertUntil = 0;
};
static Track   tracks[radarlink::MAX_TARGETS];
static uint8_t nextId = 1;
static int     primary = -1;
static bool    alertActive = false;
static int     beyondCount = 0, liveCount = 0;

static void kfPredictAxis(float& p, float& v, float* P, float dt) {
    p += v * dt;
    float q = KF_ACC * KF_ACC, dt2 = dt * dt, dt3 = dt2 * dt, dt4 = dt3 * dt;
    float P00 = P[0] + 2 * dt * P[1] + dt2 * P[2] + q * dt4 / 4;
    float P01 = P[1] + dt * P[2] + q * dt3 / 2;
    float P11 = P[2] + q * dt2;
    P[0] = P00; P[1] = P01; P[2] = P11;
}

static void kfUpdateAxis(float& p, float& v, float* P, float z) {
    float S  = P[0] + KF_MEAS_MM * KF_MEAS_MM;
    float K0 = P[0] / S, K1 = P[1] / S;
    float e  = z - p;
    p += K0 * e;
    v += K1 * e;
    float P00 = (1 - K0) * P[0];
    float P01 = (1 - K0) * P[1];
    float P11 = P[2] - K1 * P[1];
    P[0] = P00; P[1] = P01; P[2] = P11;
}

static void kfInit(Track& t, float x, float y, uint32_t now) {
    t.x = x; t.y = y; t.vx = 0; t.vy = 0;
    float r2 = KF_MEAS_MM * KF_MEAS_MM, v2 = 1000.0f * 1000.0f;
    t.Px[0] = r2; t.Px[1] = 0; t.Px[2] = v2;
    t.Py[0] = r2; t.Py[1] = 0; t.Py[2] = v2;
    t.tMeas = now;
}

static void kfStep(Track& t, float zx, float zy, uint32_t now) {
    float dt = constrain((now - t.tMeas) / 1000.0f, 0.01f, 0.5f);
    kfPredictAxis(t.x, t.vx, t.Px, dt);
    kfPredictAxis(t.y, t.vy, t.Py, dt);
    kfUpdateAxis(t.x, t.vx, t.Px, zx);
    kfUpdateAxis(t.y, t.vy, t.Py, zy);
    float s = hypotf(t.vx, t.vy);
    if (s > KF_VMAX) { t.vx *= KF_VMAX / s; t.vy *= KF_VMAX / s; }
    t.tMeas = now;
}

static void trackPos(const Track& t, uint32_t now, float& x, float& y) {
    float dt = (now - t.tMeas) / 1000.0f;
    if (t.state == T_LIVE) {
        dt = min(dt, 0.15f);
        x = t.x + t.vx * dt; y = t.y + t.vy * dt;
    } else {
        float k = GHOST_TAU_S * (1.0f - expf(-dt / GHOST_TAU_S));
        x = t.x + t.vx * k; y = t.y + t.vy * k;
    }
}

static bool inRange(float xmm, float ymm) {
    return xmm * xmm + ymm * ymm <= (float)rangeMm * (float)rangeMm;
}

static bool lostAtEdge(float x, float y) {
    float d = hypotf(x, y);
    float b = fabsf(atan2f(x, y) * RAD_TO_DEG);
    return b > 50.0f || d > 5400.0f || d < 300.0f;
}

static void moveTrail(int from, int to);

static void newTrackId(Track& t) {
    t.id = nextId;
    nextId = nextId >= 99 ? 1 : nextId + 1;
}

static void applyPacket(const radarlink::Packet& p, uint32_t now) {
    bool seen[radarlink::MAX_TARGETS] = {false, false, false};
    for (uint8_t i = 0; i < radarlink::MAX_TARGETS; i++) {
        if (!radarlink::slotValid(p, i)) continue;
        float zx = p.t[i].x_mm, zy = p.t[i].y_mm;
        seen[i] = true;
        Track& t = tracks[i];
        if (t.state == T_LIVE) {
            float px, py;
            trackPos(t, now, px, py);
            if (hypotf(zx - px, zy - py) > JUMP_MM) {
                kfInit(t, zx, zy, now);
                newTrackId(t);
                t.born = now; t.dInit = false;
            } else {
                kfStep(t, zx, zy, now);
            }
        } else {
            int best = -1;
            float bestD = 1e9f;
            for (int j = 0; j < radarlink::MAX_TARGETS; j++) {
                if (tracks[j].state != T_GHOST) continue;
                if (j != (int)i && radarlink::slotValid(p, j)) continue;
                float gx, gy;
                trackPos(tracks[j], now, gx, gy);
                float lostS = (now - tracks[j].lostAt) / 1000.0f;
                float d = hypotf(zx - gx, zy - gy);
                if (d < RELINK_MM + RELINK_GROW * lostS && d < bestD) { bestD = d; best = j; }
            }
            if (best >= 0) {
                if (best != (int)i) {
                    tracks[i] = tracks[best];
                    tracks[best].state = T_NONE;
                    moveTrail(best, i);
                }
                Track& r = tracks[i];
                float vx = r.vx, vy = r.vy;
                kfInit(r, zx, zy, now);
                r.vx = vx; r.vy = vy;
                r.Px[2] = r.Py[2] = 500.0f * 500.0f;
                r.state = T_LIVE;
                r.reacqAt = now;
            } else {
                if (!lostAtEdge(zx, zy)) noteVanish(zx, zy);   // appeared mid-room
                t = Track();
                kfInit(t, zx, zy, now);
                newTrackId(t);
                t.state = T_LIVE;
                t.born = now;
            }
        }
        tracks[i].vRad = p.t[i].speed_cms;
    }
    for (uint8_t i = 0; i < radarlink::MAX_TARGETS; i++) {
        Track& t = tracks[i];
        if (seen[i] || t.state != T_LIVE) continue;
        float x, y;
        trackPos(t, now, x, y);
        if (lostAtEdge(x, y)) t.state = T_NONE;
        else { t.state = T_GHOST; t.lostAt = now; noteVanish(x, y); }
    }
}

static void updateTracks(uint32_t now) {
    beyondCount = 0;
    liveCount = 0;
    alertActive = false;
    for (auto& t : tracks) {
        if (t.state == T_GHOST && now - t.lostAt > GHOST_MS) t.state = T_NONE;
        if (t.state == T_NONE) { t.shown = false; t.alert = false; t.dInit = false; continue; }
        if (t.state == T_LIVE) liveCount++;

        float x, y;
        trackPos(t, now, x, y);
        if (!t.dInit) { t.dx = x; t.dy = y; t.dInit = true; }
        else          { t.dx += (x - t.dx) * 0.5f; t.dy += (y - t.dy) * 0.5f; }
        t.shown = inRange(t.dx, t.dy);
        if (!t.shown && t.state == T_LIVE) beyondCount++;

        t.dist  = hypotf(t.dx, t.dy);
        t.brg   = atan2f(t.dx, t.dy) * RAD_TO_DEG;
        t.speed = (t.state == T_LIVE) ? hypotf(t.vx, t.vy) : 0;
        float h = atan2f(t.vx, t.vy) * RAD_TO_DEG;
        t.hdg   = h < 0 ? h + 360.0f : h;

        // Closure rate and aspect angle (for the lock panel).
        if (t.dist > 1 && t.speed > 1) {
            t.vc = -(t.dx * t.vx + t.dy * t.vy) / t.dist;
            float c = (-t.dx * t.vx - t.dy * t.vy) / (t.dist * t.speed);
            t.aspect = acosf(constrain(c, -1.0f, 1.0f)) * RAD_TO_DEG;
            t.aspRight = (-t.vy * t.dx + t.vx * t.dy) > 0;
        } else { t.vc = 0; t.aspect = 0; }

        t.cpaOk = false;
        t.tcpa = 0; t.dcpa = t.dist;
        if (t.state == T_LIVE && t.speed > CPA_VMIN) {
            float v2 = t.vx * t.vx + t.vy * t.vy;
            float tc = -(t.dx * t.vx + t.dy * t.vy) / v2;
            if (tc > 0) {
                t.tcpa = tc;
                t.cpaX = t.dx + t.vx * tc;
                t.cpaY = t.dy + t.vy * tc;
                t.dcpa = hypotf(t.cpaX, t.cpaY);
                t.cpaOk = true;
            }
        }
        bool alertNow = t.state == T_LIVE &&
                        (t.dist < cpaMm || (t.cpaOk && t.tcpa < CPA_T_MAX && t.dcpa < cpaMm));
        if (alertNow) t.alertUntil = now + ALERT_HOLD_MS;
        t.alert = t.state == T_LIVE && (int32_t)(t.alertUntil - now) > 0;
        if (t.alert) alertActive = true;
    }

    primary = -1;
    float best = 1e9f;
    for (int i = 0; i < radarlink::MAX_TARGETS; i++) {
        const Track& t = tracks[i];
        if (t.state != T_LIVE || !t.shown) continue;
        float score = t.alert ? (t.cpaOk ? t.tcpa : 0) - 1000.0f : t.dist;
        if (score < best) { best = score; primary = i; }
    }
}

// =========================================================================
// Lock (STT)
// =========================================================================
enum : uint8_t { L_NONE = 0, L_LOCKING, L_LOCKED, L_MEMORY };
enum : uint8_t { MSG_NONE = 0, MSG_REACQ, MSG_BROKEN };
static uint8_t  lockId = 0, lockState = L_NONE;
static int      lockSlot = -1;
static uint32_t lockStart = 0, lockMsgAt = 0;
static uint8_t  lockMsg = MSG_NONE;
static bool     lockChirp = false;

static void startLock(int slot, uint32_t now) {
    lockId = tracks[slot].id;
    lockStart = now;
    lockState = L_LOCKING;
    lockMsg = MSG_NONE;
    Serial.printf("[cyd] locking T%02u\n", (unsigned)lockId);
}

static void breakLock(bool byUser, uint32_t now) {
    if (!lockId) return;
    Serial.printf("[cyd] lock T%02u %s\n", (unsigned)lockId, byUser ? "released" : "BROKEN");
    if (!byUser) { lockMsg = MSG_BROKEN; lockMsgAt = now; }
    lockId = 0; lockState = L_NONE; lockSlot = -1;
}

static void updateLock(uint32_t now) {
    lockSlot = -1;
    if (!lockId) { lockState = L_NONE; return; }
    for (int i = 0; i < radarlink::MAX_TARGETS; i++)
        if (tracks[i].state != T_NONE && tracks[i].id == lockId) lockSlot = i;
    if (lockSlot < 0) { breakLock(false, now); return; }
    const Track& t = tracks[lockSlot];
    uint8_t prev = lockState;
    if (t.state == T_GHOST)                lockState = L_MEMORY;
    else if (now - lockStart < LOCKING_MS) lockState = L_LOCKING;
    else                                   lockState = L_LOCKED;
    if (prev == L_MEMORY && lockState != L_MEMORY) { lockMsg = MSG_REACQ; lockMsgAt = now; }
    if (prev == L_LOCKING && lockState == L_LOCKED) lockChirp = true;
}

static const char* modeName() {
    if (!linkOk) return "----";
    if (lockId)  return "STT";
    return liveCount ? "TWS" : "SRC";
}

// =========================================================================
// Geometry helpers
// =========================================================================
static void polar(float rPx, float deg, int& x, int& y) {
    float a = deg * DEG_TO_RAD;
    x = CX + (int)lroundf(rPx * sinf(a));
    y = CY - (int)lroundf(rPx * cosf(a));
}

static float mmScale() { return (float)R_PX / (float)rangeMm; }

static void mmToScreen(float xmm, float ymm, int& sx, int& sy) {
    float s = mmScale();
    float x = kMirrorX ? -xmm : xmm;
    sx = constrain(CX + (int)lroundf(x * s), 0, W - 1);
    sy = constrain(CY - (int)lroundf(ymm * s), 0, H - 1);
}

// Horizontal extent of the fan on screen row y (false if the row misses it).
static bool fanSpan(int y, int& xl, int& xr) {
    int dy = CY - y;
    if (dy <= 0 || dy >= R_PX) return false;
    float hw = min(sqrtf((float)(R_PX * R_PX - dy * dy)), dy * 1.732f);
    xl = CX - (int)hw; xr = CX + (int)hw;
    return xr > xl;
}

// =========================================================================
// UI regions (live in the background sprite)
// =========================================================================
struct Rect { int x0, y0, x1, y1; };
struct Button { int x, y, w, h; };
static constexpr Button BTN_SOUND = {2,   204, 44, 32};
static constexpr Button BTN_LOCK  = {50,  204, 44, 32};
static constexpr Button BTN_RANGE = {226, 204, 44, 32};
static constexpr Button BTN_MENU  = {274, 204, 44, 32};
static constexpr Rect   UI_TL = {0, 0, 150, 48};       // top-left panel
static constexpr Rect   UI_TR = {190, 0, 319, 48};     // top-right status
static const Rect kUiRects[] = {
    UI_TL, UI_TR,
    {BTN_SOUND.x, BTN_SOUND.y, BTN_SOUND.x + BTN_SOUND.w - 1, BTN_SOUND.y + BTN_SOUND.h - 1},
    {BTN_LOCK.x,  BTN_LOCK.y,  BTN_LOCK.x + BTN_LOCK.w - 1,   BTN_LOCK.y + BTN_LOCK.h - 1},
    {BTN_RANGE.x, BTN_RANGE.y, BTN_RANGE.x + BTN_RANGE.w - 1, BTN_RANGE.y + BTN_RANGE.h - 1},
    {BTN_MENU.x,  BTN_MENU.y,  BTN_MENU.x + BTN_MENU.w - 1,   BTN_MENU.y + BTN_MENU.h - 1},
};
static constexpr int N_UI = sizeof(kUiRects) / sizeof(kUiRects[0]);

// UI areas redrawn in the background since the last frame.
static constexpr int UI_PEND_MAX = 64;
static Rect uiPend[UI_PEND_MAX];
static int  nUiPend = 0;
static void uiDirty(int x0, int y0, int x1, int y1) {
    if (nUiPend < UI_PEND_MAX) uiPend[nUiPend++] = {x0, y0, x1, y1};
    else uiPend[UI_PEND_MAX - 1] = {0, 0, W - 1, H - 1};       // too many: redo everything
}

// =========================================================================
// Background
// =========================================================================
static void applyPalette() {
    for (int i = 0; i < 16; i++) {
        uint16_t c = TH->pal[i];
        bg.setPaletteColor(i, c);
        palSw[i] = (uint16_t)((c >> 8) | (c << 8));
    }
}

static void drawArcBg(float rPx, uint8_t color) {
    int x0, y0, x1, y1;
    polar(rPx, -HALF_FOV, x0, y0);
    for (int d = -HALF_FOV + 2; d <= HALF_FOV; d += 2) {
        polar(rPx, d, x1, y1);
        bg.drawLine(x0, y0, x1, y1, color);
        x0 = x1; y0 = y1;
    }
}

static bool hit(const Button& b, int x, int y, int m = 6) {
    return x >= b.x - m && x < b.x + b.w + m && y >= b.y - m && y < b.y + b.h + m;
}

static void drawButtonBg(const Button& b, const char* label, uint8_t c, bool lit) {
    bg.fillRect(b.x, b.y, b.w, b.h, P_PANEL);
    bg.drawRect(b.x, b.y, b.w, b.h, c);
    if (style != STYLE_PHOSPHOR) bg.fillRect(b.x, b.y, 9, 2, lit ? (uint8_t)P_WHITE : c);
    else                         bg.drawRect(b.x + 2, b.y + 2, b.w - 4, b.h - 4, P_DIM);
    bg.setTextDatum(MC_DATUM);
    bg.setTextColor(c, P_PANEL);
    bg.drawString(label, b.x + b.w / 2, b.y + b.h / 2 + 1, 2);
    uiDirty(b.x, b.y, b.x + b.w - 1, b.y + b.h - 1);
}

static void drawButtons() {
    drawButtonBg(BTN_SOUND, muted ? "MUTE" : "SND", muted ? P_WARN : P_EDGE, !muted);
    if (lockId)            drawButtonBg(BTN_LOCK, "BRK", P_LOCK, true);
    else                   drawButtonBg(BTN_LOCK, "LOCK", liveCount ? P_EDGE : P_DIM, false);
    char s[12];
    snprintf(s, sizeof s, "RNG%ld", (long)(rangeMm / 1000));
    drawButtonBg(BTN_RANGE, s, P_EDGE, true);
    if (drawMode) drawButtonBg(BTN_MENU, "CNCL", P_ALERT, true);
    else          drawButtonBg(BTN_MENU, "MENU", P_EDGE, false);
}

// ---- Zones / guard / heat in the background ----------------------------------------
static bool inFanPx(int x, int y) {
    int xl, xr;
    return fanSpan(y, xl, xr) && x >= xl && x <= xr;
}

static void zoneScreen(const Zone& z, int& sx0, int& sy0, int& sx1, int& sy1) {
    mmToScreen(kMirrorX ? z.x1 : z.x0, z.y1, sx0, sy0);
    mmToScreen(kMirrorX ? z.x0 : z.x1, z.y0, sx1, sy1);
}

static void cellScreen(int c, int r, int& x0, int& y0, int& x1, int& y1) {
    float s = mmScale();
    float xa = c * HEAT_CELL_MM - 6000.0f, xb = xa + HEAT_CELL_MM;
    if (kMirrorX) { float t = -xa; xa = -xb; xb = t; }
    x0 = CX + (int)lroundf(xa * s);       x1 = CX + (int)lroundf(xb * s) - 1;
    y0 = CY - (int)lroundf((r + 1) * HEAT_CELL_MM * s); y1 = CY - (int)lroundf(r * HEAT_CELL_MM * s) - 1;
}

static void drawHeatBg() {
    if (!heatOn) return;
    for (int r = 0; r < HEAT_ROWS; r++)
        for (int c = 0; c < HEAT_COLS; c++) {
            uint8_t lvl = heatLvl[r][c];
            if (!lvl) continue;
            int x0, y0, x1, y1;
            cellScreen(c, r, x0, y0, x1, y1);
            uint8_t col = lvl >= 3 ? P_RING : P_GRID;
            for (int y = max(0, y0); y <= min(H - 1, y1); y++) {
                int xl, xr;
                if (!fanSpan(y, xl, xr)) continue;
                for (int x = max(x0, xl); x <= min(x1, xr); x++) {
                    bool on = lvl == 1 ? ((x + y) & 3) == 0 : ((x + y) & 1) == 0;
                    if (on) bg.drawPixel(x, y, col);
                }
            }
        }
}

static void drawVanishBg() {
    if (!heatOn) return;
    for (int r = 0; r < HEAT_ROWS; r++)
        for (int c = 0; c < HEAT_COLS; c++) {
            if (!vanishShown[r][c]) continue;
            int x0, y0, x1, y1;
            cellScreen(c, r, x0, y0, x1, y1);
            int mx = (x0 + x1) / 2, my = (y0 + y1) / 2;
            for (int d = -2; d <= 2; d++) {
                if (inFanPx(mx + d, my + d)) bg.drawPixel(mx + d, my + d, P_LABEL);
                if (inFanPx(mx + d, my - d)) bg.drawPixel(mx + d, my - d, P_LABEL);
            }
        }
}

static void drawZonesBg() {
    for (int z = 0; z < MAX_ZONES; z++) {
        if (!zones[z].used) continue;
        int x0, y0, x1, y1;
        zoneScreen(zones[z], x0, y0, x1, y1);
        for (int y = max(0, y0); y <= min(H - 1, y1); y++)          // sparse diagonal hatch
            for (int x = max(0, x0); x <= min(W - 1, x1); x++)
                if (((x + y) % 6) == 0 && inFanPx(x, y)) bg.drawPixel(x, y, P_DIM);
        for (int x = x0; x <= x1; x++) {                              // outline, clipped to the fan
            if (inFanPx(x, y0)) bg.drawPixel(x, y0, P_WARN);
            if (inFanPx(x, y1)) bg.drawPixel(x, y1, P_WARN);
        }
        for (int y = y0; y <= y1; y++) {
            if (inFanPx(x0, y)) bg.drawPixel(x0, y, P_WARN);
            if (inFanPx(x1, y)) bg.drawPixel(x1, y, P_WARN);
        }
        if (inFanPx(x0 + 3, y0 + 3) && inFanPx(x0 + 14, y0 + 10)) {
            char l[4] = {'Z', (char)('1' + z), 0, 0};
            bg.setTextDatum(TL_DATUM);
            bg.setTextColor(P_WARN);
            bg.drawString(l, x0 + 3, y0 + 3, 1);
        }
    }
    if (guardMm > 0 && guardMm <= rangeMm) {
        float r = guardMm * mmScale();
        int ax, ay, bx, by;
        for (int d = -HALF_FOV; d < HALF_FOV; d += 4) {               // dashed ring
            polar(r, d, ax, ay);
            polar(r, d + 2, bx, by);
            bg.drawLine(ax, ay, bx, by, P_WARN);
        }
        char l[16];
        snprintf(l, sizeof l, "GUARD %.1f", guardMm / 1000.0f);
        int lx, ly;
        polar(r + 4, 48, lx, ly);
        bg.setTextDatum(BL_DATUM);
        bg.setTextColor(P_WARN);
        bg.drawString(l, lx, ly, 1);
    }
}

// The radar's own position: a half-dome radome on a base plate. The white
// pixel on top marks boresight (straight ahead, 0 deg).
static void drawRadome() {
    int cy = CY - 1;
    for (int dy = 0; dy <= DOME_R; dy++) {                      // filled dome
        int w = (int)sqrtf((float)(DOME_R * DOME_R - dy * dy));
        bg.drawFastHLine(CX - w, cy - dy, 2 * w + 1, P_PANEL);
    }
    bg.drawCircleHelper(CX, cy, DOME_R, 0x1 | 0x2, P_EDGE);      // dome outline (top half)
    int ax, ay, bx, by;                                           // inner panel seam
    ax = CX + (int)lroundf(7 * sinf(-70 * DEG_TO_RAD)); ay = cy - (int)lroundf(7 * cosf(-70 * DEG_TO_RAD));
    for (int a = -64; a <= 70; a += 6) {
        bx = CX + (int)lroundf(7 * sinf(a * DEG_TO_RAD)); by = cy - (int)lroundf(7 * cosf(a * DEG_TO_RAD));
        bg.drawLine(ax, ay, bx, by, P_DIM);
        ax = bx; ay = by;
    }
    bg.drawFastHLine(CX - DOME_R - 2, CY, 2 * DOME_R + 5, P_EDGE);   // base plate
    bg.drawFastHLine(CX - DOME_R - 2, CY + 1, 2 * DOME_R + 5, P_DIM);
    bg.drawPixel(CX, cy - DOME_R, P_WHITE);                       // boresight mark
}

static void drawBackground() {
    applyPalette();
    bg.fillSprite(P_BLACK);
    bg.fillCircle(CX, CY, R_PX, P_FAN);
    int fx, fy;
    polar(420, -HALF_FOV, fx, fy);
    bg.fillTriangle(CX, CY, fx, fy, CX - 420, CY + 20, P_BLACK);
    polar(420, HALF_FOV, fx, fy);
    bg.fillTriangle(CX, CY, fx, fy, CX + 420, CY + 20, P_BLACK);
    drawHeatBg();

    for (int d = -30; d <= 30; d += 30) {
        polar(R_PX, d, fx, fy);
        bg.drawLine(CX, CY, fx, fy, P_GRID);
    }
    polar(R_PX, -HALF_FOV, fx, fy); bg.drawLine(CX, CY, fx, fy, P_EDGE);
    polar(R_PX,  HALF_FOV, fx, fy); bg.drawLine(CX, CY, fx, fy, P_EDGE);

    bg.setTextFont(1);
    int32_t step  = ringStepMm();
    int     rings = rangeMm / step;
    for (int k = 1; k <= rings; k++) {
        int32_t mm = k * step;
        float r = (float)R_PX * (float)mm / (float)rangeMm;
        drawArcBg(r, k == rings ? P_EDGE : P_RING);
        char lbl[16];
        bool whole = mm % 1000 == 0;
        bg.setTextColor(P_LABEL);
        if (style != STYLE_PHOSPHOR) {
            if (whole) snprintf(lbl, sizeof lbl, "%ldm", (long)(mm / 1000));
            else       snprintf(lbl, sizeof lbl, "%ld.%ld", (long)(mm / 1000), (long)((mm % 1000) / 100));
            int lx, ly;
            polar(r - 3, -55, lx, ly);
            bg.setTextDatum(MC_DATUM);
            bg.drawString(lbl, lx + 4, ly);
        } else {
            if (whole) snprintf(lbl, sizeof lbl, "%ldM", (long)(mm / 1000));
            else       snprintf(lbl, sizeof lbl, "%ld.%ldM", (long)(mm / 1000), (long)((mm % 1000) / 100));
            bg.setTextDatum(BL_DATUM);
            bg.drawString(lbl, CX + 3, CY - (int)r - 1);
        }
    }

    if (style != STYLE_PHOSPHOR) {
        for (int d = -HALF_FOV; d <= HALF_FOV; d += 5) {
            int len = d % 30 == 0 ? 7 : (d % 10 == 0 ? 4 : 2);
            int ax, ay, bx, by;
            polar(R_PX + 1, d, ax, ay);
            polar(R_PX + 1 + len, d, bx, by);
            bg.drawLine(ax, ay, bx, by, P_TICK);
        }
        bg.setTextDatum(MC_DATUM);
        bg.setTextColor(P_LABEL);
        for (int d = -30; d <= 30; d += 30) {
            int lx, ly;
            polar(R_PX + 14, d, lx, ly);
            bg.drawString(d == 0 ? "000" : (d < 0 ? "-30" : "+30"), lx, ly);
        }
    } else {
        for (int d = -HALF_FOV; d <= HALF_FOV; d += 10) {
            int len = d % 30 == 0 ? 10 : 6;
            int ax, ay, bx, by;
            polar(R_PX - 1, d, ax, ay);
            polar(R_PX - 1 - len, d, bx, by);
            bg.drawLine(ax, ay, bx, by, P_TICK);
        }
    }
    drawZonesBg();
    drawVanishBg();
    drawRadome();
    drawButtons();
}

// =========================================================================
// Trails: connected, fading lines
// =========================================================================
static constexpr int      TRAIL_N       = 48;
static constexpr uint32_t TRAIL_MIN_MS  = 60;
static constexpr int      TRAIL_STEP_PX = 3;
static constexpr int      TRAIL_LEVELS  = 6;
static uint32_t trailLifeMs() { return trailMode == TRAILS_LONG ? 4000 : 1500; }

struct TrailPt {
    int16_t  xmm = 0, ymm = 0;     // this point
    int16_t  pxmm = 0, pymm = 0;   // the point before it (segment start)
    bool     hasPrev = false;
    uint32_t t = 0;
    bool     valid = false, drawn = false;
    int16_t  sx = 0, sy = 0, psx = 0, psy = 0;
    uint8_t  level = 0;
};
struct Trail {
    TrailPt  pts[TRAIL_N];
    int      head = 0;
    uint32_t lastAddMs = 0;
    int      lastSx = -1000, lastSy = -1000;
    int16_t  lastXmm = 0, lastYmm = 0;
    bool     haveLast = false;
};
static Trail    trails[radarlink::MAX_TARGETS];
static uint16_t trailColor[radarlink::MAX_TARGETS][TRAIL_LEVELS + 1];

static void moveTrail(int from, int to) {
    Trail tmp = trails[to];
    trails[to] = trails[from];
    trails[from] = tmp;
    trails[from].lastSx = -1000;
    trails[from].haveLast = false;
}

static void makeTrailColors() {
    for (int i = 0; i < radarlink::MAX_TARGETS; i++)
        for (int l = 1; l <= TRAIL_LEVELS; l++)
            trailColor[i][l] = tft.alphaBlend((uint8_t)(30 + 200 * l / TRAIL_LEVELS),
                                              style == STYLE_PHOSPHOR ? TH->beam[1] : TH->trk[i],
                                              PC(P_FAN));
}

// =========================================================================
// Primitives
// =========================================================================
enum : uint8_t {
    PR_NONE = 0, PR_PATH, PR_CPAX, PR_GHOSTRING, PR_ARC, PR_ZRECT, PR_NOISE, PR_PINGRING, PR_FLARE,
    PR_BEAM, PR_LOCKLINE, PR_ARROW, PR_SYMBOL, PR_BRACKETS, PR_LOCKBOX, PR_TAG, PR_BANNER,
    PR_LAYERS
};
enum : uint8_t { SYM_BLOB = 0, SYM_DIAMOND, SYM_SQUARE, SYM_HOLLOW };
static constexpr uint8_t FLAG_PRIMARY = 0x80;
enum : uint8_t { LB_LOCKING = 0, LB_LOCKED, LB_MEMORY };

struct Prim {
    uint8_t  type, kind;
    int16_t  x0, y0, x1, y1, r, a;
    uint16_t c, c2;
    char     txt[2][24];
};

enum : int { K_PATH = 0, K_CPAX, K_GHOST, K_PING, K_FLARE, K_ARROW, K_SYM, K_BRK, K_TAG, K_PER_TRACK };
static constexpr int N_NOISE  = 24;
static constexpr int K_BEAM0  = K_PER_TRACK * radarlink::MAX_TARGETS;
static constexpr int K_ARC0   = K_BEAM0 + 4;        // scan pulse (3 rings)
static constexpr int K_WIPE0  = K_ARC0 + 3;         // link-restored wipe (3 rings)
static constexpr int K_NOISE0 = K_WIPE0 + 3;
static constexpr int K_LLINE  = K_NOISE0 + N_NOISE;
static constexpr int K_LBOX   = K_LLINE + 1;
static constexpr int K_BANNER = K_LBOX + 1;
static constexpr int K_MSG    = K_BANNER + 1;
static constexpr int K_ZF0    = K_MSG + 1;          // zone breach flash (3)
static constexpr int K_GF     = K_ZF0 + MAX_ZONES;  // guard ring breach flash
static constexpr int K_BAND0  = K_GF + 1;           // rolling interference band (2)
static constexpr int K_PROMPT = K_BAND0 + 2;        // draw-zone prompt
static constexpr int K_RUBBER = K_PROMPT + 1;       // rubber-band rectangle while drawing
static constexpr int N_KEYS   = K_RUBBER + 1;

static Prim cur[N_KEYS], prv[N_KEYS];
static int  order[N_KEYS], nOrder = 0;
static inline int keyOf(int track, int k) { return track * K_PER_TRACK + k; }

static constexpr int TAG_W = 52, TAG_H = 22;
static constexpr int BAN_W = 176, BAN_H = 42;

// ---- Dirty rectangles -------------------------------------------------------
static constexpr int DIRTY_MAX = 360;
static Rect dirty[DIRTY_MAX];
static int  nDirty = 0;

static void pushDirtyXY(int x0, int y0, int x1, int y1) {
    x0 = max(0, x0); y0 = max(0, y0); x1 = min(W - 1, x1); y1 = min(H - 1, y1);
    if (x1 < x0 || y1 < y0) return;
    if (nDirty < DIRTY_MAX) dirty[nDirty++] = {x0, y0, x1, y1};
    else {
        Rect& r = dirty[DIRTY_MAX - 1];
        r = {min(r.x0, x0), min(r.y0, y0), max(r.x1, x1), max(r.y1, y1)};
    }
}


static void dirtyLine(int x0, int y0, int x1, int y1, int pad) {
    int dx = x1 - x0, dy = y1 - y0;
    int len = max(abs(dx), abs(dy));
    int n = max(1, (len + 23) / 24);
    for (int s = 0; s < n; s++) {
        int ax = x0 + dx * s / n,       ay = y0 + dy * s / n;
        int bx = x0 + dx * (s + 1) / n, by = y0 + dy * (s + 1) / n;
        pushDirtyXY(min(ax, bx) - pad, min(ay, by) - pad, max(ax, bx) + pad, max(ay, by) + pad);
    }
}

static void dirtyArc(int r, int pad) {
    int ax, ay, bx, by;
    for (int d = -HALF_FOV; d < HALF_FOV; d += 10) {
        polar(r, d, ax, ay);
        polar(r, d + 10, bx, by);
        pushDirtyXY(min(ax, bx) - pad, min(ay, by) - pad, max(ax, bx) + pad, max(ay, by) + pad);
    }
}

// Bounding box of a primitive (for tile rejection and simple dirty marking).
static void primBox(const Prim& p, int& x0, int& y0, int& x1, int& y1) {
    switch (p.type) {
        case PR_ARROW: case PR_PATH: case PR_BEAM: case PR_LOCKLINE: case PR_NOISE:
            x0 = min(p.x0, p.x1) - 8; x1 = max(p.x0, p.x1) + 8;
            y0 = min(p.y0, p.y1) - 8; y1 = max(p.y0, p.y1) + 8; break;
        case PR_TAG:
            x0 = min((int)p.x0, (int)p.x1) - 2; x1 = max((int)p.x0, p.x1 + TAG_W) + 2;
            y0 = min((int)p.y0, (int)p.y1) - 2; y1 = max((int)p.y0, p.y1 + TAG_H) + 2; break;
        case PR_CPAX:
            x0 = p.x0 - 6; x1 = p.x0 + 26; y0 = p.y0 - 7; y1 = p.y0 + 7; break;
        case PR_BANNER: {
            int bw = p.a ? p.a : BAN_W;
            x0 = p.x0 - bw / 2 - 1; x1 = p.x0 + bw / 2 + 1;
            y0 = p.y0 - BAN_H / 2 - 1; y1 = p.y0 + BAN_H / 2 + 1; break;
        }
        case PR_ZRECT:
            x0 = p.x0 - 1; x1 = p.x1 + 1; y0 = p.y0 - 1; y1 = p.y1 + 1; break;
        case PR_ARC:
            x0 = CX - (int)(p.r * 0.87f) - 3; x1 = CX + (int)(p.r * 0.87f) + 3;
            y0 = CY - p.r - 3; y1 = CY - (int)(p.r * 0.5f) + 3; break;
        case PR_LOCKBOX: {
            // While locking, the square rotates, so its corners reach r * sqrt(2).
            int m = (p.kind == LB_LOCKING ? (int)ceilf(p.r * 1.4143f) : p.r) + 4;
            x0 = min(p.x0 - m, p.x1 - 2); x1 = max(p.x0 + m, p.x1 + 72);
            y0 = min(p.y0 - m, p.y1 - 2); y1 = max(p.y0 + m, p.y1 + 10); break;
        }
        default: {
            int m = p.r + 6;
            x0 = p.x0 - m; x1 = p.x0 + m; y0 = p.y0 - m; y1 = p.y0 + m;
        }
    }
}

static void dirtyPrim(const Prim& p) {
    switch (p.type) {
        case PR_ARROW:    dirtyLine(p.x0, p.y0, p.x1, p.y1, 8); break;
        case PR_PATH: case PR_BEAM: case PR_LOCKLINE: case PR_NOISE:
                          dirtyLine(p.x0, p.y0, p.x1, p.y1, 2); break;
        case PR_ARC:      dirtyArc(p.r, 3); break;
        case PR_ZRECT:                                     // only the four edges change
            pushDirtyXY(p.x0 - 1, p.y0 - 1, p.x1 + 1, p.y0 + 1);
            pushDirtyXY(p.x0 - 1, p.y1 - 1, p.x1 + 1, p.y1 + 1);
            pushDirtyXY(p.x0 - 1, p.y0, p.x0 + 1, p.y1);
            pushDirtyXY(p.x1 - 1, p.y0, p.x1 + 1, p.y1);
            break;
        case PR_TAG:
            pushDirtyXY(p.x1 - 1, p.y1 - 1, p.x1 + TAG_W + 1, p.y1 + TAG_H + 1);
            dirtyLine(p.x0, p.y0, p.x1 + (p.x1 > p.x0 ? 0 : TAG_W), p.y1 + (p.y1 > p.y0 ? 0 : TAG_H), 2);
            break;
        default: {
            int x0, y0, x1, y1;
            primBox(p, x0, y0, x1, y1);
            pushDirtyXY(x0, y0, x1, y1);
        }
    }
}

static void coalesce() {
    for (int i = 0; i < nDirty; i++) {
        for (int j = i + 1; j < nDirty; j++) {
            Rect& a = dirty[i];
            const Rect& b = dirty[j];
            if (b.x0 > a.x1 + 2 || b.x1 < a.x0 - 2 || b.y0 > a.y1 + 2 || b.y1 < a.y0 - 2) continue;
            Rect u = {min(a.x0, b.x0), min(a.y0, b.y0), max(a.x1, b.x1), max(a.y1, b.y1)};
            int uw = u.x1 - u.x0 + 1, uh = u.y1 - u.y0 + 1;
            if (uw > COMP_MAX || uh > COMP_MAX) continue;
            int areaA = (a.x1 - a.x0 + 1) * (a.y1 - a.y0 + 1);
            int areaB = (b.x1 - b.x0 + 1) * (b.y1 - b.y0 + 1);
            if (uw * uh > areaA + areaB + 64) continue;
            a = u;
            dirty[j] = dirty[--nDirty];
            j = i;
        }
    }
}

// ---- Drawing into the compose sprite ---------------------------------------------
static void dashedLine(int x0, int y0, int x1, int y1, uint16_t c, int on, int off) {
    float len = hypotf((float)(x1 - x0), (float)(y1 - y0));
    if (len < 1) return;
    float ux = (x1 - x0) / len, uy = (y1 - y0) / len;
    for (float s = 0; s < len; s += on + off) {
        float e = min(len, s + on);
        comp.drawLine(x0 + (int)(ux * s), y0 + (int)(uy * s), x0 + (int)(ux * e), y0 + (int)(uy * e), c);
    }
}

static void thickLine(int x0, int y0, int x1, int y1, uint16_t c) {
    comp.drawLine(x0, y0, x1, y1, c);
    if (abs(x1 - x0) > abs(y1 - y0)) comp.drawLine(x0, y0 + 1, x1, y1 + 1, c);
    else                              comp.drawLine(x0 + 1, y0, x1 + 1, y1, c);
}

static void corners(int x, int y, int half, int len, uint16_t c) {
    for (int sx = -1; sx <= 1; sx += 2)
        for (int sy = -1; sy <= 1; sy += 2) {
            int cx = x + sx * half, cy = y + sy * half;
            comp.fillRect(sx < 0 ? cx : cx - len + 1, sy < 0 ? cy : cy - 1, len, 2, c);
            comp.fillRect(sx < 0 ? cx : cx - 1, sy < 0 ? cy : cy - len + 1, 2, len, c);
        }
}

static void drawPrim(const Prim& p, int ox, int oy) {
    int x0 = p.x0 - ox, y0 = p.y0 - oy, x1 = p.x1 - ox, y1 = p.y1 - oy;
    switch (p.type) {
        case PR_SYMBOL: {
            int r = p.r;
            uint8_t k = p.kind & 0x0F;
            if (p.kind & FLAG_PRIMARY) comp.drawCircle(x0, y0, r + 5, PC(P_WHITE));
            if (k == SYM_BLOB) {
                comp.drawCircle(x0, y0, r + 2, tft.alphaBlend(90, p.c2, PC(P_FAN)));
                comp.drawCircle(x0, y0, r + 1, p.c2);
                comp.fillCircle(x0, y0, r, p.c);
            } else if (k == SYM_DIAMOND) {
                for (int d = 0; d < 2; d++) {
                    int q = r + 1 - d;
                    comp.drawLine(x0, y0 - q, x0 + q, y0, p.c); comp.drawLine(x0 + q, y0, x0, y0 + q, p.c);
                    comp.drawLine(x0, y0 + q, x0 - q, y0, p.c); comp.drawLine(x0 - q, y0, x0, y0 - q, p.c);
                }
                comp.fillRect(x0 - 1, y0 - 1, 3, 3, p.c);
            } else if (k == SYM_SQUARE) {
                comp.drawRect(x0 - r, y0 - r, 2 * r + 1, 2 * r + 1, p.c);
                comp.drawRect(x0 - r + 1, y0 - r + 1, 2 * r - 1, 2 * r - 1, p.c);
                comp.fillRect(x0 - 1, y0 - 1, 3, 3, p.c);
            } else {
                comp.drawCircle(x0, y0, r, p.c);
                comp.drawPixel(x0, y0, p.c);
            }
            break;
        }
        case PR_ARROW: {
            thickLine(x0, y0, x1, y1, p.c);
            float a = atan2f((float)(y1 - y0), (float)(x1 - x0));
            for (int s = -1; s <= 1; s += 2) {
                float b = a + s * 0.5f;
                thickLine(x1, y1, x1 - (int)lroundf(6 * cosf(b)), y1 - (int)lroundf(6 * sinf(b)), p.c);
            }
            break;
        }
        case PR_PATH:     dashedLine(x0, y0, x1, y1, p.c, 4, 4); break;
        case PR_BEAM:     comp.drawLine(x0, y0, x1, y1, p.c); break;
        case PR_NOISE:    comp.drawFastHLine(x0, y0, x1 - x0 + 1, p.c); break;
        case PR_LOCKLINE:
            if (p.kind) dashedLine(x0, y0, x1, y1, p.c, 3, 4);
            else        comp.drawLine(x0, y0, x1, y1, p.c);
            break;
        case PR_ARC: {
            int ax, ay, bx, by;
            for (int w = 0; w <= (p.kind ? 1 : 0); w++) {
                polar(p.r - w, -HALF_FOV, ax, ay);
                for (int d = -HALF_FOV + 3; d <= HALF_FOV; d += 3) {
                    polar(p.r - w, d, bx, by);
                    comp.drawLine(ax - ox, ay - oy, bx - ox, by - oy, p.c);
                    ax = bx; ay = by;
                }
            }
            break;
        }
        case PR_CPAX:
            comp.drawLine(x0 - 3, y0 - 3, x0 + 3, y0 + 3, p.c);
            comp.drawLine(x0 - 3, y0 + 3, x0 + 3, y0 - 3, p.c);
            comp.setTextDatum(ML_DATUM);
            comp.setTextColor(p.c);
            comp.drawString("CPA", x0 + 6, y0, 1);
            break;
        case PR_GHOSTRING:
            for (int a = 0; a < 360; a += 10) {
                float ra = a * DEG_TO_RAD;
                comp.fillRect(x0 + (int)lroundf(p.r * cosf(ra)), y0 + (int)lroundf(p.r * sinf(ra)), 2, 2, p.c);
            }
            break;
        case PR_PINGRING:
            comp.drawCircle(x0, y0, p.r, p.c);
            comp.drawCircle(x0, y0, p.r - 1, p.c);
            break;
        case PR_FLARE:
            comp.drawCircle(x0, y0, p.r, p.c);
            comp.drawCircle(x0, y0, p.r + 1, p.c2);
            break;
        case PR_BRACKETS: corners(x0, y0, p.r, 5, p.c); break;
        case PR_LOCKBOX: {
            int h = p.r;
            if (p.kind == LB_LOCKING) {                  // rotating, shrinking square
                float a0 = p.a * DEG_TO_RAD;
                int px[5], py[5];
                for (int k = 0; k < 5; k++) {
                    float a = a0 + (k % 4) * (PI / 2) + PI / 4;
                    px[k] = x0 + (int)lroundf(h * 1.414f * cosf(a));
                    py[k] = y0 + (int)lroundf(h * 1.414f * sinf(a));
                }
                for (int k = 0; k < 4; k++) thickLine(px[k], py[k], px[k + 1], py[k + 1], p.c);
            } else if (p.kind == LB_LOCKED) {
                corners(x0, y0, h, 6, p.c2);
                comp.drawRect(x0 - h + 3, y0 - h + 3, 2 * (h - 3) + 1, 2 * (h - 3) + 1, p.c);
            } else {                                      // memory: dashed
                corners(x0, y0, h, 6, p.c);
                for (int i = -h + 3; i <= h - 3; i += 4) {
                    comp.drawPixel(x0 + i, y0 - h + 3, p.c); comp.drawPixel(x0 + i + 1, y0 - h + 3, p.c);
                    comp.drawPixel(x0 + i, y0 + h - 3, p.c); comp.drawPixel(x0 + i + 1, y0 + h - 3, p.c);
                    comp.drawPixel(x0 - h + 3, y0 + i, p.c); comp.drawPixel(x0 - h + 3, y0 + i + 1, p.c);
                    comp.drawPixel(x0 + h - 3, y0 + i, p.c); comp.drawPixel(x0 + h - 3, y0 + i + 1, p.c);
                }
            }
            comp.setTextDatum(TL_DATUM);
            comp.setTextColor(p.kind == LB_LOCKED ? p.c : p.c2);
            comp.drawString(p.txt[0], x1, y1, 1);
            break;
        }
        case PR_TAG:
            if (p.kind == 0) {
                int lx = p.x1 > p.x0 ? x1 : x1 + TAG_W;
                int ly = p.y1 > p.y0 ? y1 : y1 + TAG_H;
                comp.drawLine(x0, y0, lx, ly, p.c);
                comp.fillRect(x1, y1, TAG_W, TAG_H, p.c2);
                comp.drawRect(x1, y1, TAG_W, TAG_H, p.c);
                comp.setTextDatum(TL_DATUM);
                comp.setTextColor(p.c);
                comp.drawString(p.txt[0], x1 + 3, y1 + 3, 1);
                comp.drawString(p.txt[1], x1 + 3, y1 + 12, 1);
            } else {
                comp.setTextDatum(TL_DATUM);
                comp.setTextColor(p.c);
                comp.drawString(p.txt[0], x1, y1, 1);
            }
            break;
        case PR_ZRECT: {
            // Edge pixels only where they fall inside the fan (and this tile).
            int tx0 = max((int)p.x0, ox), tx1 = min((int)p.x1, ox + COMP_MAX - 1);
            int ty0 = max((int)p.y0, oy), ty1 = min((int)p.y1, oy + COMP_MAX - 1);
            for (int w = 0; w < (p.kind ? 1 : 2); w++) {
                for (int x = tx0; x <= tx1; x++) {
                    if (p.kind && ((x / 3) & 1)) continue;
                    if (inFanPx(x, p.y0 + w)) comp.drawPixel(x - ox, p.y0 + w - oy, p.c);
                    if (inFanPx(x, p.y1 - w)) comp.drawPixel(x - ox, p.y1 - w - oy, p.c);
                }
                for (int y = ty0; y <= ty1; y++) {
                    if (p.kind && ((y / 3) & 1)) continue;
                    if (inFanPx(p.x0 + w, y)) comp.drawPixel(p.x0 + w - ox, y - oy, p.c);
                    if (inFanPx(p.x1 - w, y)) comp.drawPixel(p.x1 - w - ox, y - oy, p.c);
                }
            }
            break;
        }
        case PR_BANNER: {
            int bw = p.a ? p.a : BAN_W;
            int bx = x0 - bw / 2, by = y0 - BAN_H / 2;
            comp.fillRect(bx, by, bw, BAN_H, p.c2);
            comp.drawRect(bx, by, bw, BAN_H, p.c);
            comp.drawRect(bx + 1, by + 1, bw - 2, BAN_H - 2, p.c);
            comp.setTextDatum(MC_DATUM);
            comp.setTextColor(p.c);
            comp.drawString(p.txt[0], x0, y0 - 6, 4);
            comp.drawString(p.txt[1], x0, y0 + 13, 1);
            break;
        }
        default: break;
    }
}

// ---- Compose -----------------------------------------------------------------------
static uint32_t patchCount = 0;

// Copy background pixels (palette decoded) into the compose sprite.
static void decodeBg(int tx, int ty, int x0, int y0, int x1, int y1) {
    const uint8_t* b4 = (const uint8_t*)bg.getPointer();
    uint16_t* c16 = (uint16_t*)comp.getPointer();
    for (int y = y0; y <= y1; y++) {
        const uint8_t* row = b4 + ((y * W) >> 1);
        uint16_t* out = c16 + (y - ty) * COMP_MAX - tx;
        for (int x = x0; x <= x1; x++) {
            uint8_t b = row[x >> 1];
            out[x] = palSw[(x & 1) ? (b & 0x0F) : (b >> 4)];
        }
    }
}

static void composeTile(int tx, int ty, int w, int h) {
    decodeBg(tx, ty, tx, ty, tx + w - 1, ty + h - 1);
    for (int i = 0; i < radarlink::MAX_TARGETS; i++)
        for (const auto& p : trails[i].pts) {
            if (!p.drawn) continue;
            int bx0 = min(p.sx, p.psx), bx1 = max(p.sx, p.psx), by0 = min(p.sy, p.psy), by1 = max(p.sy, p.psy);
            if (bx1 < tx || bx0 >= tx + w || by1 < ty || by0 >= ty + h) continue;
            comp.drawLine(p.psx - tx, p.psy - ty, p.sx - tx, p.sy - ty, trailColor[i][p.level]);
        }
    for (int k = 0; k < nOrder; k++) {
        const Prim& p = cur[order[k]];
        int bx0, by0, bx1, by1;
        primBox(p, bx0, by0, bx1, by1);
        if (bx1 < tx || bx0 >= tx + w || by1 < ty || by0 >= ty + h) continue;
        drawPrim(p, tx, ty);
    }
    // Buttons and text always win: restore any UI area this tile touches.
    for (int u = 0; u < N_UI; u++) {
        const Rect& r = kUiRects[u];
        int x0 = max(r.x0, tx), y0 = max(r.y0, ty), x1 = min(r.x1, tx + w - 1), y1 = min(r.y1, ty + h - 1);
        if (x0 <= x1 && y0 <= y1) decodeBg(tx, ty, x0, y0, x1, y1);
    }
    comp.pushSprite(tx, ty, 0, 0, w, h);
    patchCount++;
}

static void composeRect(const Rect& r) {
    for (int ty = r.y0; ty <= r.y1; ty += COMP_MAX)
        for (int tx = r.x0; tx <= r.x1; tx += COMP_MAX)
            composeTile(tx, ty, min(COMP_MAX, r.x1 - tx + 1), min(COMP_MAX, r.y1 - ty + 1));
}

// =========================================================================
// Build the frame's primitives
// =========================================================================
struct Blip { bool active = false; uint32_t startMs = 0; int slot = -1; };
static Blip blip;
static constexpr uint32_t BLIP_MS = 280;
static constexpr int      BLIP_R0 = 11, BLIP_R1 = 26;
static constexpr uint32_t SWEEP_MS = 2000;
static constexpr uint32_t PULSE_MS = 1500, PULSE_TRAVEL_MS = 1200;
static constexpr uint32_t FLARE_MS = 500;
static constexpr uint32_t WIPE_MS  = 700;
static constexpr uint32_t RESTORED_MS = 1800;
static constexpr uint32_t NOISE_MS = 90;

static float sweepAngle(uint32_t now, int& dir) {
    uint32_t ph = now % (2 * SWEEP_MS);
    if (ph < SWEEP_MS) { dir = 1;  return -HALF_FOV + 2.0f * HALF_FOV * ph / SWEEP_MS; }
    dir = -1;
    return HALF_FOV - 2.0f * HALF_FOV * (ph - SWEEP_MS) / SWEEP_MS;
}

static Prim& P_(int key, uint8_t type) { Prim& p = cur[key]; p.type = type; return p; }

static void clampToFan(int& x, int& y) {
    float dx = x - CX, dy = y - CY;
    float d = hypotf(dx, dy);
    if (d > R_PX - 2) { x = CX + (int)(dx * (R_PX - 2) / d); y = CY + (int)(dy * (R_PX - 2) / d); }
}

static uint32_t rngState = 0x12345678;
static uint32_t rnd() { rngState = rngState * 1664525u + 1013904223u; return rngState >> 8; }

// Static: each streak lives 250-900 ms, drifts sideways and fades in/out
// (sine envelope), so the noise shimmers at the full frame rate instead of
// jumping all at once.
struct Streak { float x; int16_t y, len; float vx; uint32_t born, life; uint8_t ci; bool ok; };
static Streak streaks[N_NOISE];
static bool   noiseInit = false;

static void spawnStreak(Streak& s, uint32_t now, bool stagger) {
    int y = 0, xl = 0, xr = 0;
    s.ok = false;
    for (int tries = 0; tries < 6 && !s.ok; tries++) {
        y = CY - 8 - (int)(rnd() % (R_PX - 10));
        s.ok = fanSpan(y, xl, xr);
    }
    s.y = y;
    s.len = 6 + rnd() % 40;
    s.x = xl + (float)(rnd() % max(1, xr - xl));
    s.vx = (15.0f + rnd() % 55) * ((rnd() & 1) ? 1 : -1);
    s.life = 250 + rnd() % 650;
    s.born = stagger ? now - rnd() % s.life : now;
    s.ci = rnd() % 3;
}

static void updateNoise(uint32_t now) {
    if (!noiseInit) { for (auto& s : streaks) spawnStreak(s, now, true); noiseInit = true; }
    for (auto& s : streaks) if (now - s.born >= s.life) spawnStreak(s, now, false);
}

static void setBannerWidth(Prim& b) {
    int w = max((int)comp.textWidth(b.txt[0], 4), (int)comp.textWidth(b.txt[1], 1)) + 24;
    b.a = (int16_t)constrain(w, 120, 300);
}

static void buildPrims(uint32_t now) {
    memset(cur, 0, sizeof cur);
    bool phos = style == STYLE_PHOSPHOR;
    bool stt  = lockId != 0;
    uint8_t scan = (linkOk && !stt) ? scanMode[style] : (uint8_t)SCAN_OFF;

    int dir = 1;
    float beamA = scan == SCAN_SWEEP ? sweepAngle(now, dir) : 0;
    int pulseR = -100;
    if (scan == SCAN_PULSE) {
        uint32_t ph = now % PULSE_MS;
        if (ph < PULSE_TRAVEL_MS) pulseR = DOME_R + 4 + (R_PX - DOME_R - 6) * ph / PULSE_TRAVEL_MS;
    }

    for (int i = 0; i < radarlink::MAX_TARGETS; i++) {
        Track& t = tracks[i];
        if (t.state == T_NONE || !t.shown) continue;
        mmToScreen(t.dx, t.dy, t.sx, t.sy);
        bool live   = t.state == T_LIVE;
        bool locked = stt && i == lockSlot;
        bool dimmed = stt && !locked && !t.alert;          // STT declutter
        uint16_t col = t.alert ? PC(P_ALERT) : (live ? TH->trk[i] : TH->ghost);
        if (locked && live && !t.alert) col = PC(P_LOCK);
        if (dimmed) col = tft.alphaBlend(110, col, PC(P_FAN));

        if (live && t.cpaOk && t.tcpa < CPA_PATH_T && inRange(t.cpaX, t.cpaY) && (!dimmed || t.alert)) {
            int cx, cy;
            mmToScreen(t.cpaX, t.cpaY, cx, cy);
            Prim& p = P_(keyOf(i, K_PATH), PR_PATH);
            p.x0 = t.sx; p.y0 = t.sy; p.x1 = cx; p.y1 = cy;
            p.c = t.alert ? PC(P_ALERT) : tft.alphaBlend(140, col, PC(P_FAN));
            Prim& x = P_(keyOf(i, K_CPAX), PR_CPAX);
            x.x0 = cx; x.y0 = cy; x.c = p.c;
        }

        if (!live) {
            float lostS = (now - t.lostAt) / 1000.0f;
            Prim& g = P_(keyOf(i, K_GHOST), PR_GHOSTRING);
            g.x0 = t.sx; g.y0 = t.sy;
            g.r = (int16_t)min(46.0f, 8.0f + (150.0f + 600.0f * lostS) * mmScale());
            uint8_t fade = (uint8_t)constrain(255 - 200 * (now - t.lostAt) / GHOST_MS, 40, 255);
            g.c = tft.alphaBlend(fade, locked ? TH->memory : TH->ghost, PC(P_FAN));
        }

        if (blip.active && blip.slot == i) {
            uint32_t age = now - blip.startMs;
            if (age < BLIP_MS) {
                Prim& r = P_(keyOf(i, K_PING), PR_PINGRING);
                r.x0 = t.sx; r.y0 = t.sy;
                r.r = BLIP_R0 + (BLIP_R1 - BLIP_R0) * age / BLIP_MS;
                r.c = tft.alphaBlend((uint8_t)(255 - 255 * age / BLIP_MS), col, PC(P_FAN));
            }
        }

        // Scan flare: the sweep beam or the pulse ring passes over the target.
        if (live) {
            float rpx = t.dist * mmScale();
            if (scan == SCAN_SWEEP && fabsf(beamA - t.brg) < 3.0f) t.flareMs = now;
            if (scan == SCAN_PULSE && fabsf(rpx - pulseR) < 5.0f)  t.flareMs = now;
            uint32_t age = now - t.flareMs;
            if (t.flareMs && age < FLARE_MS && scan != SCAN_OFF) {
                Prim& f = P_(keyOf(i, K_FLARE), PR_FLARE);
                f.x0 = t.sx; f.y0 = t.sy;
                f.r = 8 + 10 * age / FLARE_MS;
                uint8_t a = (uint8_t)(255 - 255 * age / FLARE_MS);
                uint16_t fc = phos ? TH->beam[0] : PC(P_EDGE);
                f.c  = tft.alphaBlend(a, fc, PC(P_FAN));
                f.c2 = tft.alphaBlend(a / 2, fc, PC(P_FAN));
            }
        }

        if (live && t.speed > ARROW_MIN) {
            int ex, ey;
            mmToScreen(t.dx + t.vx * VECTOR_S, t.dy + t.vy * VECTOR_S, ex, ey);
            clampToFan(ex, ey);
            if (abs(ex - t.sx) + abs(ey - t.sy) >= 6) {
                Prim& a = P_(keyOf(i, K_ARROW), PR_ARROW);
                a.x0 = t.sx; a.y0 = t.sy; a.x1 = ex; a.y1 = ey; a.c = col;
            }
        }

        Prim& s = P_(keyOf(i, K_SYM), PR_SYMBOL);
        s.x0 = t.sx; s.y0 = t.sy;
        if (!live)     { s.kind = SYM_HOLLOW; s.r = 5; s.c = col; }
        else if (phos) { s.kind = SYM_BLOB;   s.r = 4;
                         s.c  = t.alert ? PC(P_ALERT) : (dimmed ? col : (locked ? PC(P_LOCK) : TH->trk[i]));
                         s.c2 = t.alert ? PC(P_ALERT) : (dimmed ? col : TH->beam[1]); }
        else           { s.kind = (t.cpaOk || t.vRad < -10) ? SYM_DIAMOND : SYM_SQUARE; s.r = 5; s.c = col; }
        if (i == primary && !phos && !stt) s.kind |= FLAG_PRIMARY;

        uint32_t acqAge = now - t.born;
        if (live && acqAge < ACQ_MS && !dimmed) {
            Prim& b = P_(keyOf(i, K_BRK), PR_BRACKETS);
            b.x0 = t.sx; b.y0 = t.sy;
            b.r = 22 - (int)(12 * acqAge / ACQ_MS);
            b.c = PC(P_WHITE);
        }

        // Tags (none for decluttered tracks, none for the locked one: it has the panel).
        if (!dimmed && !locked) {
            Prim& g = P_(keyOf(i, K_TAG), PR_TAG);
            g.x0 = t.sx; g.y0 = t.sy; g.c = col;
            if (phos) {
                g.kind = 1;
                g.x1 = t.sx + 8; g.y1 = t.sy - 12;
                snprintf(g.txt[0], sizeof g.txt[0], live ? "%02u" : "%02u?", (unsigned)t.id);
            } else {
                g.kind = 0;
                int bx = t.sx + 12, by = t.sy - 12 - TAG_H;
                if (bx + TAG_W > W - 2) bx = t.sx - 12 - TAG_W;
                if (by < 58)            by = t.sy + 12;
                by = constrain(by, 58, 196 - TAG_H);
                g.x1 = bx; g.y1 = by; g.c2 = PC(P_PANEL);
                const char* st = !live ? " LOST" : (acqAge < 1500 ? " ACQ" : ((now - t.reacqAt) < 1500 && t.reacqAt ? " REACQ" : ""));
                snprintf(g.txt[0], sizeof g.txt[0], "T%02u%s", (unsigned)t.id, st);
                if (live) snprintf(g.txt[1], sizeof g.txt[1], "%.1fm %.1f", t.dist / 1000.0f, t.speed / 1000.0f);
                else      snprintf(g.txt[1], sizeof g.txt[1], "%.1fs", (now - t.lostAt) / 1000.0f);
            }
        } else if (dimmed && phos) {
            Prim& g = P_(keyOf(i, K_TAG), PR_TAG);
            g.kind = 1; g.x0 = t.sx; g.y0 = t.sy; g.x1 = t.sx + 8; g.y1 = t.sy - 12; g.c = col;
            snprintf(g.txt[0], sizeof g.txt[0], "%02u", (unsigned)t.id);
        }
    }

    // ---- Lock box + lock line.
    if (stt && lockSlot >= 0 && tracks[lockSlot].shown) {
        const Track& t = tracks[lockSlot];
        Prim& l = P_(K_LLINE, PR_LOCKLINE);
        l.x0 = CX; l.y0 = APEX_Y; l.x1 = t.sx; l.y1 = t.sy;
        Prim& b = P_(K_LBOX, PR_LOCKBOX);
        b.x0 = t.sx; b.y0 = t.sy;
        uint32_t age = now - lockStart;
        if (lockState == L_LOCKING) {
            l.kind = 1; l.c = PC(P_WHITE);
            b.kind = LB_LOCKING; b.c = PC(P_WHITE); b.c2 = PC(P_WHITE);
            b.r = 24 - (int)(11 * age / LOCKING_MS);
            b.a = 45 - (int)(45 * age / LOCKING_MS);
            strcpy(b.txt[0], "LOCKING");
        } else if (lockState == L_LOCKED) {
            l.kind = 0; l.c = t.alert ? PC(P_ALERT) : PC(P_LOCK);
            b.kind = LB_LOCKED; b.r = 13;
            b.c = l.c;
            b.c2 = ((now / 300) % 2) ? (l.c == PC(P_WHITE) ? PC(P_DIM) : PC(P_WHITE)) : l.c;   // flashing corners
            strcpy(b.txt[0], "LOCK");
        } else {
            l.kind = 1; l.c = TH->memory;
            b.kind = LB_MEMORY; b.r = 13; b.c = TH->memory; b.c2 = TH->memory;
            snprintf(b.txt[0], sizeof b.txt[0], "MEMORY %.1fs", (now - t.lostAt) / 1000.0f);
        }
        int tw = 6 * (int)strlen(b.txt[0]);
        b.x1 = t.sx + 17; b.y1 = max(50, t.sy - 22);
        if (b.x1 + tw > W - 2) b.x1 = t.sx - 17 - tw;
    }

    // ---- Scan animation.
    if (scan == SCAN_SWEEP) {
        for (int k = 0; k < 4; k++) {
            float a = beamA - dir * 2.0f * k;
            if (a < -HALF_FOV || a > HALF_FOV) continue;
            Prim& b = P_(K_BEAM0 + k, PR_BEAM);
            int ex, ey;
            polar(R_PX - 1, a, ex, ey);
            b.x0 = CX; b.y0 = APEX_Y; b.x1 = ex; b.y1 = ey;
            b.c = phos ? TH->beam[k] : tft.alphaBlend(255 - 60 * k, TH->beam[k], PC(P_FAN));
        }
    } else if (scan == SCAN_PULSE && pulseR > 0) {
        uint32_t ph = now % PULSE_MS;
        uint8_t fade = (uint8_t)(255 - 180 * ph / PULSE_TRAVEL_MS);
        static const int off[3] = {0, 5, 11};
        for (int k = 0; k < 3; k++) {
            int r = pulseR - off[k];
            if (r < DOME_R + 3) continue;
            Prim& a = P_(K_ARC0 + k, PR_ARC);
            a.r = r; a.kind = k == 0;
            a.c = tft.alphaBlend(fade, phos ? TH->beam[k] : TH->beam[k], PC(P_FAN));
        }
    }

    // ---- Link lost: static + banner. Link restored: wipe + banner.
    uint32_t wipeAge = now - linkUpAt;
    bool wiping = linkOk && everLinked && wipeAge < WIPE_MS;
    int wipeR = wiping ? (int)(R_PX * wipeAge / WIPE_MS) : 0;
    if (!linkOk || wiping) {
        updateNoise(now);
        for (int k = 0; k < N_NOISE; k++) {
            const Streak& s = streaks[k];
            if (!s.ok) continue;
            uint32_t age = now - s.born;
            int x0 = (int)(s.x + s.vx * age / 1000.0f), x1 = x0 + s.len;
            int xl, xr;
            if (!fanSpan(s.y, xl, xr)) continue;
            x0 = max(x0, xl); x1 = min(x1, xr);
            if (x1 <= x0) continue;
            if (wiping && hypotf((float)((x0 + x1) / 2 - CX), (float)(s.y - CY)) < wipeR) continue;
            float e = sinf(PI * age / (float)s.life);
            Prim& n = P_(K_NOISE0 + k, PR_NOISE);
            n.x0 = x0; n.x1 = x1; n.y0 = n.y1 = s.y;
            n.c = tft.alphaBlend((uint8_t)(e * 255), TH->noise[s.ci], PC(P_FAN));
        }
        if (!linkOk) {                                 // rolling interference band
            int by = CY - R_PX + 4 + (int)((now / 16) % (R_PX - 8));
            for (int k = 0; k < 2; k++) {
                int y = by + 3 * k, xl, xr;
                if (!fanSpan(y, xl, xr)) continue;
                Prim& b = P_(K_BAND0 + k, PR_NOISE);
                b.x0 = xl; b.x1 = xr; b.y0 = b.y1 = y;
                b.c = tft.alphaBlend(k ? 60 : 120, TH->noise[1], PC(P_FAN));
            }
        }
    }
    if (wiping) {
        static const uint8_t wc[3] = {P_WHITE, P_EDGE, P_RING};
        static const int off[3] = {0, 4, 9};
        for (int k = 0; k < 3; k++) {
            int r = wipeR - off[k];
            if (r < DOME_R + 3) continue;
            Prim& a = P_(K_WIPE0 + k, PR_ARC);
            a.r = r; a.kind = k == 0; a.c = PC(wc[k]);
        }
    }
    if (!linkOk) {
        Prim& b = P_(K_BANNER, PR_BANNER);
        b.x0 = CX; b.y0 = 124;
        float pulse = 0.5f + 0.5f * sinf(now * (2 * PI / 1200.0f));     // smooth breathe
        b.c = tft.alphaBlend((uint8_t)(90 + 165 * pulse), PC(P_ALERT), PC(P_HOT));
        b.c2 = PC(P_HOT);
        if (everLinked) {
            strcpy(b.txt[0], "SIGNAL LOST");
            snprintf(b.txt[1], sizeof b.txt[1], "LAST CONTACT %.1fs AGO", (now - lastRxMs) / 1000.0f);
        } else {
            strcpy(b.txt[0], "NO SIGNAL");
            strcpy(b.txt[1], "AWAITING RADAR UNIT");
        }
        setBannerWidth(b);
    } else if (now - linkUpAt < RESTORED_MS) {
        Prim& b = P_(K_BANNER, PR_BANNER);
        b.x0 = CX; b.y0 = 92;
        b.c = PC(P_OK); b.c2 = PC(P_PANEL);
        strcpy(b.txt[0], linkUps > 1 ? "LINK RESTORED" : "LINK ONLINE");
        snprintf(b.txt[1], sizeof b.txt[1], "RESYNC %luHz CH%u", (unsigned long)min<uint32_t>(max<uint32_t>(pktsPerSec, 11), 99),
                 (unsigned)radarlink::WIFI_CHANNEL);
        setBannerWidth(b);
    }

    // ---- Lock messages.
    if (lockMsg != MSG_NONE && now - lockMsgAt < LOCK_MSG_MS && linkOk) {
        Prim& m = P_(K_MSG, PR_BANNER);
        m.x0 = CX; m.y0 = 150;
        bool reacq = lockMsg == MSG_REACQ;
        m.c = reacq ? PC(P_OK) : PC(P_WARN);
        m.c2 = PC(P_PANEL);
        strcpy(m.txt[0], reacq ? "REACQUIRED" : "LOCK BROKEN");
        strcpy(m.txt[1], reacq ? "TRACK CONTINUITY OK" : "TARGET LOST - BACK TO TWS");
        setBannerWidth(m);
    }

    // ---- Zone breach flashes (zone edges / guard ring blink red).
    bool zflash = (now / 250) % 2 == 0;
    for (int z = 0; z < MAX_ZONES; z++) {
        if (!zones[z].used || !zst[z].breached || !zflash) continue;
        int x0, y0, x1, y1;
        zoneScreen(zones[z], x0, y0, x1, y1);
        Prim& r = P_(K_ZF0 + z, PR_ZRECT);
        r.x0 = max(0, x0); r.y0 = max(0, y0); r.x1 = min(W - 1, x1); r.y1 = min(H - 1, y1);
        r.c = PC(P_ALERT);
    }
    if (guardMm > 0 && guardMm <= rangeMm && zst[MAX_ZONES].breached && zflash) {
        Prim& a = P_(K_GF, PR_ARC);
        a.r = (int16_t)(guardMm * mmScale()); a.kind = 1; a.c = PC(P_ALERT);
    }

    // ---- Draw-zone mode: prompt + rubber band.
    if (drawMode) {
        int n = 0;
        while (n < MAX_ZONES && zones[n].used) n++;
        Prim& b = P_(K_PROMPT, PR_BANNER);
        b.x0 = CX; b.y0 = 84; b.c = PC(P_WARN); b.c2 = PC(P_PANEL);
        snprintf(b.txt[0], sizeof b.txt[0], "DRAW ZONE Z%d", n + 1);
        strcpy(b.txt[1], dragging ? "lift finger to finish" : "drag a box on the radar");
        setBannerWidth(b);
        if (dragging) {
            Prim& r = P_(K_RUBBER, PR_ZRECT);
            r.kind = 1;
            r.x0 = min(dragX0, dragX1); r.x1 = max(dragX0, dragX1);
            r.y0 = min(dragY0, dragY1); r.y1 = max(dragY0, dragY1);
            r.c = PC(P_WHITE);
        }
    }

    nOrder = 0;
    for (uint8_t layer = 1; layer < PR_LAYERS; layer++)
        for (int k = 0; k < N_KEYS; k++)
            if (cur[k].type == layer) order[nOrder++] = k;
}

// =========================================================================
// Trails
// =========================================================================
static void eraseTrailPt(TrailPt& p) {
    if (p.drawn) pushDirtyXY(min(p.sx, p.psx) - 1, min(p.sy, p.psy) - 1, max(p.sx, p.psx) + 1, max(p.sy, p.psy) + 1);
    p.drawn = false;
}

static void updateTrails(uint32_t now) {
    uint32_t life = trailLifeMs();
    for (int i = 0; i < radarlink::MAX_TARGETS; i++) {
        const Track& t = tracks[i];
        Trail& tr = trails[i];
        if (t.state != T_LIVE || !t.shown) { tr.lastSx = -1000; tr.haveLast = false; }
        else if (now - tr.lastAddMs >= TRAIL_MIN_MS &&
                 abs(t.sx - tr.lastSx) + abs(t.sy - tr.lastSy) >= TRAIL_STEP_PX) {
            TrailPt& p = tr.pts[tr.head];
            eraseTrailPt(p);
            p.xmm = (int16_t)t.dx; p.ymm = (int16_t)t.dy;
            p.hasPrev = tr.haveLast;
            p.pxmm = tr.lastXmm; p.pymm = tr.lastYmm;
            p.t = now; p.valid = true;
            tr.head = (tr.head + 1) % TRAIL_N;
            tr.lastAddMs = now; tr.lastSx = t.sx; tr.lastSy = t.sy;
            tr.lastXmm = p.xmm; tr.lastYmm = p.ymm; tr.haveLast = true;
        }
        for (auto& p : tr.pts) {
            bool want = false;
            int sx = 0, sy = 0, psx = 0, psy = 0;
            uint8_t lvl = 0;
            if (p.valid) {
                uint32_t age = now - p.t;
                if (age >= life) p.valid = false;
                else if (trailMode != TRAILS_OFF && p.hasPrev && inRange(p.xmm, p.ymm) && inRange(p.pxmm, p.pymm)) {
                    want = true;
                    lvl = (uint8_t)(TRAIL_LEVELS - (age * TRAIL_LEVELS) / life);
                    mmToScreen(p.xmm, p.ymm, sx, sy);
                    mmToScreen(p.pxmm, p.pymm, psx, psy);
                }
            }
            if (!want) { eraseTrailPt(p); continue; }
            if (p.drawn && p.sx == sx && p.sy == sy && p.psx == psx && p.psy == psy && p.level == lvl) continue;
            eraseTrailPt(p);
            p.drawn = true; p.sx = sx; p.sy = sy; p.psx = psx; p.psy = psy; p.level = lvl;
            pushDirtyXY(min(sx, psx) - 1, min(sy, psy) - 1, max(sx, psx) + 1, max(sy, psy) + 1);
        }
    }
}

// =========================================================================
// Overlays: drawn INTO the background, only when their content changes
// =========================================================================
static void bgText(const char* s, int x, int y, uint8_t datum, int font, uint8_t fg, uint8_t bgc, int pad) {
    bg.setTextDatum(datum);
    bg.setTextColor(fg, bgc);
    bg.setTextPadding(pad);
    bg.drawString(s, x, y, font);
    bg.setTextPadding(0);
}

static void updateBattery() {
    uint32_t mv = 0;
    for (int i = 0; i < 16; i++) mv += analogReadMilliVolts(BATT_ADC);
    float v = (mv / 16.0f) / 1000.0f * BATT_DIVIDER * BATT_CAL;
    battV = (battV <= 0.0f) ? v : battV + (v - battV) * 0.2f;
}

static int battPercent(float v) {
    static const float V[] = {3.40f, 3.50f, 3.60f, 3.70f, 3.80f, 3.90f, 4.00f, 4.10f, 4.20f};
    static const int   P[] = {   0,     4,    12,    28,    45,    63,    78,    90,   100};
    if (v <= V[0]) return 0;
    for (int i = 1; i < 9; i++)
        if (v <= V[i]) return P[i - 1] + (int)((P[i] - P[i - 1]) * (v - V[i - 1]) / (V[i] - V[i - 1]));
    return 100;
}

static char sigTL[256], sigTR[256];
static bool lastBtnLock = false, lastBtnLive = false;

static void drawOverlays(uint32_t now, bool force) {
    char l[5][40];
    char sig[256];
    memset(l, 0, sizeof l);
    bool phos = style == STYLE_PHOSPHOR;

    // ---- Top-left panel.
    // Modes: 3 = alert box, 4 = lock panel, 5 = lock memory, 1 = track, 0 = idle
    int mode = 0, ti = -1, zi = -1;
    bool lockAlert = lockSlot >= 0 && tracks[lockSlot].alert;
    bool otherAlert = alertActive && !lockAlert;
    if (otherAlert)                                   { mode = 3; ti = primary; }
    else if (lockId && lockState == L_MEMORY)         { mode = 5; ti = lockSlot; }
    else if (lockId && lockSlot >= 0)                 { mode = 4; ti = lockSlot; }
    else if (alertActive)                             { mode = 3; ti = primary; }
    else if (zoneBreachActive) {
        for (int z = 0; z <= MAX_ZONES && zi < 0; z++) if (zst[z].breached) zi = z;
        mode = 6;
        for (int i = 0; i < radarlink::MAX_TARGETS; i++) if (tracks[i].state != T_NONE && tracks[i].id == zst[zi].who) ti = i;
        if (ti < 0) ti = primary;
    }
    else if (primary >= 0)                            { mode = 1; ti = primary; }
    bool flash = (now / 250) % 2 == 0;
    if (ti >= 0) {
        const Track& t = tracks[ti];
        if (mode == 3) {
            strcpy(l[0], "PROXIMITY ALERT");
            if (t.cpaOk && t.dist >= cpaMm) snprintf(l[1], 40, "T%02u CPA %.1fm IN %.1fs", (unsigned)t.id, t.dcpa / 1000.0f, t.tcpa);
            else                            snprintf(l[1], 40, "T%02u INSIDE %.2fm", (unsigned)t.id, cpaMm / 1000.0f);
            snprintf(l[2], 40, "RNG %.2fm BRG %+.0f", t.dist / 1000.0f, t.brg);
        } else if (mode == 4) {
            bool reacq = lockMsg == MSG_REACQ && now - lockMsgAt < LOCK_MSG_MS;
            snprintf(l[0], 40, "STT  T%02u  %s", (unsigned)t.id,
                     lockState == L_LOCKING ? "LOCKING" : (lockAlert ? "ALERT" : (reacq ? "REACQ" : "LOCKED")));
            snprintf(l[1], 40, "RNG %.2fm  Vc %+.2f", t.dist / 1000.0f, t.vc / 1000.0f);
            if (t.speed > ARROW_MIN)
                snprintf(l[2], 40, "BRG %+04.0f  ASP %03.0f%c", t.brg, t.aspect, t.aspRight ? 'R' : 'L');
            else
                snprintf(l[2], 40, "BRG %+04.0f  ASP ---", t.brg);
            if (t.speed > ARROW_MIN) snprintf(l[3], 40, "HDG %03.0f  %.1fm/s", t.hdg, t.speed / 1000.0f);
            else                     snprintf(l[3], 40, "HDG ---  %.1fm/s", t.speed / 1000.0f);
            if (t.cpaOk) snprintf(l[4], 40, "CPA %.1fm  IN %.1fs", t.dcpa / 1000.0f, t.tcpa);
            else         snprintf(l[4], 40, "CPA --  OPENING");
        } else if (mode == 6) {
            strcpy(l[0], "ZONE BREACH");
            char zn[8];
            if (zi == MAX_ZONES) strcpy(zn, "GUARD"); else snprintf(zn, sizeof zn, "Z%d", zi + 1);
            snprintf(l[1], 40, "%s  T%02u  %lus", zn, (unsigned)zst[zi].who, (unsigned long)((now - zst[zi].since) / 1000));
            snprintf(l[2], 40, "RNG %.2fm BRG %+.0f", t.dist / 1000.0f, t.brg);
        } else if (mode == 5) {
            snprintf(l[0], 40, "T%02u  LOCK MEMORY", (unsigned)t.id);
            snprintf(l[1], 40, "coasting %.1fs", (now - t.lostAt) / 1000.0f);
            strcpy(l[2], "tap BRK to drop");
        } else {
            snprintf(l[0], 40, "%.2f m", t.dist / 1000.0f);
            snprintf(l[1], 40, "T%02u", (unsigned)t.id);
            if (t.speed > ARROW_MIN) snprintf(l[2], 40, "BRG %+04.0f  HDG %03.0f", t.brg, t.hdg);
            else                     snprintf(l[2], 40, "BRG %+04.0f  HDG ---", t.brg);
            const char* mv = t.vRad < -10 ? "CLOSING" : (t.vRad > 10 ? "OPENING" : "HOLDING");
            snprintf(l[3], 40, "SPD %.1f m/s  %s", t.speed / 1000.0f, mv);
        }
    } else {
        strcpy(l[0], "--.-- m");
        strcpy(l[1], !linkOk ? "RADAR LINK LOST" : (beyondCount ? "CONTACT BEYOND RANGE" : "SEARCHING..."));
    }
    snprintf(sig, sizeof sig, "%d|%d|%d|%s|%s|%s|%s|%s", mode, (mode == 3 || mode == 6 || (mode == 4 && lockAlert)) ? flash : 0,
             style, l[0], l[1], l[2], l[3], l[4]);
    if (force || strcmp(sig, sigTL) != 0) {
        strcpy(sigTL, sig);
        bg.fillRect(UI_TL.x0, UI_TL.y0, UI_TL.x1 - UI_TL.x0 + 1, UI_TL.y1 - UI_TL.y0 + 1, P_BLACK);
        if (mode == 3) {
            bool inv = style == STYLE_SAR && flash;         // grayscale: inverse video
            uint8_t fill = inv ? P_WHITE : (flash ? P_HOT : P_BLACK);
            uint8_t ink  = inv ? P_BLACK : P_ALERT;
            bg.fillRect(2, 2, 146, 44, fill);
            bg.drawRect(2, 2, 146, 44, P_ALERT);
            bg.drawRect(3, 3, 144, 42, P_ALERT);
            bgText(l[0], 7, 6, TL_DATUM, 2, ink, fill, 0);
            bgText(l[1], 7, 24, TL_DATUM, 1, ink, fill, 0);
            bgText(l[2], 7, 34, TL_DATUM, 1, ink, fill, 0);
        } else if (mode == 4) {
            uint8_t edge = lockAlert ? P_ALERT : P_LOCK;
            uint8_t fill = (lockAlert && flash) ? P_HOT : P_PANEL;
            bg.fillRect(2, 2, 146, 45, fill);
            bg.drawRect(2, 2, 146, 45, edge);
            bgText(l[0], 6, 4, TL_DATUM, 1, edge, fill, 0);
            for (int k = 1; k < 5; k++) bgText(l[k], 6, 4 + 8 * k, TL_DATUM, 1, k == 4 && lockAlert ? P_ALERT : P_TEXT, fill, 0);
        } else if (mode == 5) {
            bg.fillRect(2, 2, 146, 34, P_PANEL);
            bg.drawRect(2, 2, 146, 34, P_WARN);
            bgText(l[0], 6, 5, TL_DATUM, 1, P_WARN, P_PANEL, 0);
            bgText(l[1], 6, 16, TL_DATUM, 1, P_TEXT, P_PANEL, 0);
            bgText(l[2], 6, 25, TL_DATUM, 1, P_DIM, P_PANEL, 0);
        } else if (mode == 6) {
            uint8_t fill = flash ? P_PANEL : P_BLACK;
            bg.fillRect(2, 2, 146, 44, fill);
            bg.drawRect(2, 2, 146, 44, P_WARN);
            bg.drawRect(3, 3, 144, 42, P_WARN);
            bgText(l[0], 7, 6, TL_DATUM, 2, P_WARN, fill, 0);
            bgText(l[1], 7, 24, TL_DATUM, 1, P_WARN, fill, 0);
            bgText(l[2], 7, 34, TL_DATUM, 1, P_TEXT, fill, 0);
        } else if (mode == 1) {
            bgText(l[0], 4, 2, TL_DATUM, 4, phos ? P_TEXT : P_WHITE, P_BLACK, 0);
            bgText(l[1], 104, 4, TL_DATUM, 2, P_TEXT, P_BLACK, 0);
            bgText(l[2], 4, 30, TL_DATUM, 1, P_TEXT, P_BLACK, 0);
            bgText(l[3], 4, 39, TL_DATUM, 1, P_DIM, P_BLACK, 0);
        } else {
            bgText(l[0], 4, 2, TL_DATUM, 4, P_DIM, P_BLACK, 0);
            bgText(l[1], 4, 30, TL_DATUM, 1, linkOk ? P_DIM : P_ALERT, P_BLACK, 0);
        }
        uiDirty(UI_TL.x0, UI_TL.y0, UI_TL.x1, UI_TL.y1);
    }

    // ---- Top-right status: mode + mission clock, link, battery, alert/beyond.
    char a[40], b[40], c[40], d[40];
    uint32_t s = now / 1000;
    snprintf(a, sizeof a, "T+%02lu:%02lu:%02lu", (unsigned long)(s / 3600), (unsigned long)(s / 60 % 60), (unsigned long)(s % 60));
    int n = 0;
    for (auto& t : tracks) n += (t.state == T_LIVE && t.shown);
    if (linkOk) snprintf(b, sizeof b, "TRK %d  LINK %luHz", n, (unsigned long)pktsPerSec);
    else        snprintf(b, sizeof b, "TRK -  NO LINK");
    snprintf(c, sizeof c, "BAT %d%%  %.2fV", battPercent(battV), battV);
    int nz = 0;
    for (auto& z : zones) nz += z.used;
    uint8_t dc = P_DIM;
    int bz = -1;
    for (int z = 0; z <= MAX_ZONES && bz < 0; z++) if (zst[z].breached) bz = z;
    if (bz >= 0) {
        if (bz == MAX_ZONES) snprintf(d, sizeof d, "GUARD BREACH %lus", (unsigned long)((now - zst[bz].since) / 1000));
        else                 snprintf(d, sizeof d, "Z%d BREACH %lus", bz + 1, (unsigned long)((now - zst[bz].since) / 1000));
        dc = P_WARN;
    } else if (beyondCount) {
        snprintf(d, sizeof d, "+%d BEYOND %ldm", beyondCount, (long)(rangeMm / 1000));
        dc = P_WARN;
    } else if (nz || guardMm) {
        snprintf(d, sizeof d, "%dZ%s  CLEAR", nz, guardMm ? "+G" : "");
        dc = P_OK;
    } else {
        snprintf(d, sizeof d, "CPA ALERT %.2fm", cpaMm / 1000.0f);
    }
    const char* mn = modeName();
    snprintf(sig, sizeof sig, "%d|%s|%s|%s|%s|%s|%d|%d", style, mn, a, b, c, d, linkOk, dc);
    if (force || strcmp(sig, sigTR) != 0) {
        strcpy(sigTR, sig);
        bg.fillRect(UI_TR.x0, UI_TR.y0, UI_TR.x1 - UI_TR.x0 + 1, UI_TR.y1 - UI_TR.y0 + 1, P_BLACK);
        uint8_t mc = !linkOk ? P_ALERT : (lockId ? P_LOCK : (liveCount ? P_TEXT : P_DIM));
        bgText(mn, W - 3, 1, TR_DATUM, 2, mc, P_BLACK, 0);
        bgText(a, W - 42, 5, TR_DATUM, 1, P_DIM, P_BLACK, 0);
        bgText(b, W - 3, 19, TR_DATUM, 1, linkOk ? P_TEXT : P_ALERT, P_BLACK, 0);
        uint8_t bc = battV < BATT_LOW_V ? P_ALERT : (battPercent(battV) < 30 ? P_WARN : P_OK);
        bgText(c, W - 3, 29, TR_DATUM, 1, bc, P_BLACK, 0);
        bgText(d, W - 3, 39, TR_DATUM, 1, dc, P_BLACK, 0);
        uiDirty(UI_TR.x0, UI_TR.y0, UI_TR.x1, UI_TR.y1);
    }

    // ---- LOCK / BRK button follows the lock state.
    bool hasLive = liveCount > 0;
    if (force || (lockId != 0) != lastBtnLock || hasLive != lastBtnLive) {
        lastBtnLock = lockId != 0; lastBtnLive = hasLive;
        if (lockId) drawButtonBg(BTN_LOCK, "BRK", P_LOCK, true);
        else        drawButtonBg(BTN_LOCK, "LOCK", hasLive ? P_EDGE : P_DIM, false);
    }
}

// =========================================================================
// Frame
// =========================================================================
static void renderFrame(uint32_t now) {
    nDirty = 0;
    for (int k = 0; k < nUiPend; k++) pushDirtyXY(uiPend[k].x0, uiPend[k].y0, uiPend[k].x1, uiPend[k].y1);
    nUiPend = 0;
    buildPrims(now);
    updateTrails(now);
    for (int k = 0; k < N_KEYS; k++) {
        if (memcmp(&cur[k], &prv[k], sizeof(Prim)) == 0) continue;
        if (prv[k].type) dirtyPrim(prv[k]);
        if (cur[k].type) dirtyPrim(cur[k]);
    }
    coalesce();
    for (int k = 0; k < nDirty; k++) composeRect(dirty[k]);
    memcpy(prv, cur, sizeof cur);
}

// ---- Zones: who is inside what ---------------------------------------------------------
static void updateZones(uint32_t now) {
    zoneBreachActive = false;
    for (int z = 0; z <= MAX_ZONES; z++) {
        ZoneState& st = zst[z];
        bool defined = z < MAX_ZONES ? zones[z].used : guardMm > 0;
        if (!defined) { st.breached = false; continue; }
        bool inside = false;
        uint8_t who = 0;
        for (const auto& t : tracks) {
            if (t.state != T_LIVE) continue;
            bool in = z < MAX_ZONES
                ? (t.dx >= zones[z].x0 && t.dx <= zones[z].x1 && t.dy >= zones[z].y0 && t.dy <= zones[z].y1)
                : (t.dist < guardMm);
            if (in) { inside = true; who = t.id; break; }
        }
        if (inside) {
            if (!st.breached) {
                st.breached = true; st.since = now; zoneChirp = true;
                Serial.printf("[cyd] %s%d BREACH by T%02u\n", z < MAX_ZONES ? "Z" : "GUARD", z < MAX_ZONES ? z + 1 : 0, (unsigned)who);
            }
            st.lastInside = now; st.who = who;
        } else if (st.breached && now - st.lastInside > ZONE_RELEASE_MS) {
            st.breached = false;
        }
        if (st.breached) zoneBreachActive = true;
    }

    // Heat map: count where live tracks are, 4x per second.
    if (now - lastHeatSampleMs >= HEAT_SAMPLE_MS) {
        lastHeatSampleMs = now;
        for (const auto& t : tracks) {
            int c, r;
            if (t.state == T_LIVE && heatCell(t.dx, t.dy, c, r) && heat[r][c] < 60000) heat[r][c]++;
        }
    }
}

// Recompute heat levels; with markDirty, queue the cells whose look changed.
static int heatRecompute(bool markDirty) {
    uint16_t mx = 1;
    for (auto& row : heat) for (auto v : row) mx = max(mx, v);
    int changed = 0;
    for (int r = 0; r < HEAT_ROWS; r++)
        for (int c = 0; c < HEAT_COLS; c++) {
            uint16_t v = heat[r][c];
            float q = (float)v / mx;
            uint8_t lvl = v < 3 ? 0 : (q > 0.6f ? 3 : (q > 0.25f ? 2 : 1));
            bool vs = vanish[r][c] >= VANISH_MARK;
            if (lvl == heatLvl[r][c] && vs == vanishShown[r][c]) continue;
            heatLvl[r][c] = lvl; vanishShown[r][c] = vs;
            changed++;
            if (markDirty) {
                int x0, y0, x1, y1;
                cellScreen(c, r, x0, y0, x1, y1);
                uiDirty(max(0, x0 - 2), max(0, y0 - 2), min(W - 1, x1 + 2), min(H - 1, y1 + 2));
            }
        }
    return changed;
}

static void drawOverlays(uint32_t now, bool force);

// Background changed underneath (heat map): redraw it in memory only; the
// changed cells are composed with everything on top, so nothing flickers.
static void heatTick(uint32_t now) {
    if (!heatOn || now - lastHeatDrawMs < HEAT_REDRAW_MS) return;
    lastHeatDrawMs = now;
    if (!heatRecompute(true)) return;
    drawBackground();
    drawOverlays(now, true);
}

static void repaintAll(uint32_t now) {
    heatRecompute(false);
    drawBackground();
    drawOverlays(now, true);
    bg.pushSprite(0, 0);
    memset(prv, 0, sizeof prv);
    for (auto& tr : trails) for (auto& p : tr.pts) p.drawn = false;
    nUiPend = 0;
}

// =========================================================================
// LED, backlight, sound
// =========================================================================
static void ledWrite(uint8_t r, uint8_t g, uint8_t b) {
    static int lr = -1, lg = -1, lb = -1;
    if (!ledOn) r = g = b = 0;
    if (r != lr) { ledcWrite(CH_LED_R, 255 - r); lr = r; }
    if (g != lg) { ledcWrite(CH_LED_G, 255 - g); lg = g; }
    if (b != lb) { ledcWrite(CH_LED_B, 255 - b); lb = b; }
}

static void updateLed(uint32_t now) {
    if (!linkOk)            ledWrite(0, 0, (now / 1000) % 2 ? 0 : 40);
    else if (alertActive)   ledWrite((now / 125) % 2 ? 255 : 0, 0, 0);
    else if (zoneBreachActive) { bool on = (now / 250) % 2; ledWrite(on ? 255 : 0, on ? 70 : 0, 0); }
    else if (lockId)        ledWrite(90, 25, 0);                          // locked: amber
    else if (primary >= 0)  ledWrite(0, 40, 0);
    else {
        float ph = (now % 3000) / 3000.0f;
        ledWrite(0, (uint8_t)(4 + 30 * (0.5f - 0.5f * cosf(ph * 2 * PI))), 0);
    }
}

static void setBacklight(uint8_t pct) { ledcWrite(CH_BL, (uint32_t)pct * 255 / 100); }
static void setAmp(bool on) { digitalWrite(AMP_EN, on ? LOW : HIGH); }

static constexpr float    PING_NEAR_M   = 0.5f, PING_FAR_M = 6.0f;
static constexpr uint32_t PING_NEAR_MS  = 167,  PING_FAR_MS = 1333;
static constexpr uint32_t PITCH_NEAR_HZ = 1500, PITCH_FAR_HZ = 600;
static constexpr uint32_t BEEP_MAX_MS   = 40;
static uint32_t lastPingMs = 0, beepOffMs = 0, pingsTotal = 0, pingsAtLast = 0, pingRate = 0;
static bool     beeping = false, hadTarget = false;

static float lerpClamped(float d, float dNear, float dFar, float vNear, float vFar) {
    float t = constrain((d - dNear) / (dFar - dNear), 0.0f, 1.0f);
    return vNear + (vFar - vNear) * t;
}

static void beepOff() { ledcWrite(PING_LEDC_CH, 0); beeping = false; }
static void beep(uint32_t hz, uint32_t ms, uint32_t now) {
    if (muted) return;
    ledcWriteTone(PING_LEDC_CH, hz);
    beeping = true;
    beepOffMs = now + ms;
}

static void updatePings(uint32_t now) {
    if (beeping && (int32_t)(now - beepOffMs) >= 0) beepOff();
    if (lockChirp) { lockChirp = false; beep(2200, 70, now); lastPingMs = now; return; }   // lock tone
    if (zoneChirp) { zoneChirp = false; beep(900, 120, now); lastPingMs = now; return; }   // zone entry
    int target = (lockSlot >= 0 && tracks[lockSlot].state == T_LIVE && tracks[lockSlot].shown) ? lockSlot : primary;
    if (target < 0) { hadTarget = false; return; }
    float distM = tracks[target].dist / 1000.0f;
    uint32_t interval = alertActive ? 120 : (uint32_t)lerpClamped(distM, PING_NEAR_M, PING_FAR_M, PING_NEAR_MS, PING_FAR_MS);
    if (!hadTarget || now - lastPingMs >= interval) {
        hadTarget = true;
        lastPingMs = now;
        pingsTotal++;
        blip.active = true; blip.startMs = now; blip.slot = target;
        uint32_t hz = alertActive ? 1800 : (uint32_t)lerpClamped(distM, PING_NEAR_M, PING_FAR_M, PITCH_NEAR_HZ, PITCH_FAR_HZ);
        beep(hz, min(BEEP_MAX_MS, interval / 3), now);
    }
}

// =========================================================================
// Settings
// =========================================================================
static void setStyle(uint8_t s) {
    style = s;
    TH = &kThemes[style];
    makeTrailColors();
    prefs.putUChar("style", style);
}

static int rangeIndex() {
    for (int i = 0; i < N_RANGES; i++) if (kRanges[i] == rangeMm) return i;
    return N_RANGES - 1;
}

static void nextRange(uint32_t now) {
    rangeMm = kRanges[(rangeIndex() + 1) % N_RANGES];
    prefs.putInt("range", (int)rangeMm);
    repaintAll(now);
    Serial.printf("[cyd] range %ld m\n", (long)(rangeMm / 1000));
}

static void toggleSound() {
    muted = !muted;
    if (muted && beeping) beepOff();
    prefs.putBool("muted", muted);
    setAmp(!muted);
    drawButtonBg(BTN_SOUND, muted ? "MUTE" : "SND", muted ? P_WARN : P_EDGE, !muted);
    Serial.printf("[cyd] sound %s\n", muted ? "MUTED" : "ON");
}

static void lockButton(uint32_t now) {
    if (lockId) breakLock(true, now);
    else if (primary >= 0) startLock(primary, now);
}

// Tap in the fan: lock the nearest target under the finger, or break lock.
static void fanTap(int x, int y, uint32_t now) {
    int best = -1, bestD = LOCK_TAP_PX * LOCK_TAP_PX;
    for (int i = 0; i < radarlink::MAX_TARGETS; i++) {
        const Track& t = tracks[i];
        if (t.state == T_NONE || !t.shown) continue;
        int d = (t.sx - x) * (t.sx - x) + (t.sy - y) * (t.sy - y);
        if (d < bestD) { bestD = d; best = i; }
    }
    if (best >= 0 && tracks[best].state == T_LIVE) {
        if (tracks[best].id != lockId) startLock(best, now);
    } else if (best < 0 && lockId) {
        breakLock(true, now);
    }
}

static bool inFan(int x, int y) {
    int xl, xr;
    return fanSpan(y, xl, xr) && x >= xl && x <= xr;
}

// =========================================================================
// Menu
// =========================================================================
static constexpr int MENU_COLS = 2, MENU_ROWS = 4;
static constexpr int MB_W = 150, MB_H = 46, MB_X0 = 8, MB_Y0 = 30, MB_GX = 156, MB_GY = 52;
enum : int { M_STYLE = 0, M_SCAN, M_TRAILS, M_CPA, M_BRIGHT, M_LED, M_ZONES, M_BACK };

static void menuButton(int idx, const char* top, const char* val, uint16_t c) {
    int x = MB_X0 + (idx % MENU_COLS) * MB_GX, y = MB_Y0 + (idx / MENU_COLS) * MB_GY;
    uint16_t fill = PC(P_PANEL);
    tft.fillRect(x, y, MB_W, MB_H, fill);
    tft.drawRect(x, y, MB_W, MB_H, c);
    tft.drawRect(x + 1, y + 1, MB_W - 2, MB_H - 2, c);
    tft.setTextColor(c, fill);
    tft.setTextDatum(TL_DATUM);
    tft.drawString(top, x + 7, y + 5, 1);
    tft.setTextDatum(ML_DATUM);
    tft.drawString(val, x + 7, y + 30, 4);
}

enum : int { Z_GUARD = 0, Z_DRAW, Z_CLEAR, Z_HEAT, Z_HEATCLR, Z_BACK };

static int zoneCount() { int n = 0; for (auto& z : zones) n += z.used; return n; }

static void drawZonesMenu() {
    tft.fillScreen(PC(P_BLACK));
    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(PC(P_WARN), PC(P_BLACK));
    tft.drawString("ZONES & MAP", 8, 6, 2);
    tft.drawFastHLine(8, 24, W - 16, PC(P_DIM));
    char s[16];
    if (guardMm) snprintf(s, sizeof s, "%.1f m", guardMm / 1000.0f); else strcpy(s, "OFF");
    menuButton(Z_GUARD, "GUARD RING", s, PC(P_WARN));
    int n = zoneCount();
    if (n < MAX_ZONES) snprintf(s, sizeof s, "Z%d >", n + 1); else strcpy(s, "FULL");
    menuButton(Z_DRAW, "DRAW ZONE (drag a box)", s, n < MAX_ZONES ? PC(P_WARN) : PC(P_DIM));
    snprintf(s, sizeof s, "%d zone%s", n, n == 1 ? "" : "s");
    menuButton(Z_CLEAR, "CLEAR ZONES", s, n ? PC(P_ALERT) : PC(P_DIM));
    menuButton(Z_HEAT, "HEAT MAP", heatOn ? "ON" : "OFF", PC(P_EDGE));
    menuButton(Z_HEATCLR, "CLEAR HEAT MAP", "RESET", PC(P_EDGE));
    menuButton(Z_BACK, "", "BACK", PC(P_OK));
}

static void drawMenu() {
    if (menuPage == 1) { drawZonesMenu(); return; }
    tft.fillScreen(PC(P_BLACK));
    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(PC(P_EDGE), PC(P_BLACK));
    tft.drawString("SYSTEM MENU", 8, 6, 2);
    tft.setTextColor(PC(P_DIM), PC(P_BLACK));
    tft.setTextDatum(TR_DATUM);
    tft.drawString(kStyleNames[style], W - 8, 9, 1);
    tft.drawFastHLine(8, 24, W - 16, PC(P_DIM));
    char s[16];
    static const char* scanNames[3] = {"PULSE", "SWEEP", "OFF"};
    static const char* trailNames[3] = {"OFF", "SHORT", "LONG"};
    menuButton(M_STYLE, "DISPLAY STYLE", kStyleNames[style], PC(P_EDGE));
    menuButton(M_SCAN, "SCAN ANIMATION", scanNames[scanMode[style]], PC(P_EDGE));
    menuButton(M_TRAILS, "TRAILS", trailNames[trailMode], PC(P_EDGE));
    snprintf(s, sizeof s, "%.2f m", cpaMm / 1000.0f);
    menuButton(M_CPA, "CPA ALERT DISTANCE", s, PC(P_EDGE));
    snprintf(s, sizeof s, "%u %%", brightPct);
    menuButton(M_BRIGHT, "SCREEN BRIGHTNESS", s, PC(P_EDGE));
    menuButton(M_LED, "RGB STATUS LED", ledOn ? "ON" : "OFF", PC(P_EDGE));
    menuButton(M_ZONES, "ZONES & HEAT MAP", "SETUP >", PC(P_EDGE));
    menuButton(M_BACK, "", "BACK", PC(P_OK));
}

static void openMenu()  { menuOpen = true; menuPage = 0; drawMenu(); }
static void closeMenu(uint32_t now) { menuOpen = false; repaintAll(now); }

static void saveZones() { prefs.putBytes("zones", zones, sizeof zones); }

static void zonesTap(int idx, uint32_t now) {
    switch (idx) {
        case Z_GUARD: {
            int k = 0;
            for (int i = 0; i < N_GUARD; i++) if (kGuardOpts[i] == guardMm) k = i;
            guardMm = kGuardOpts[(k + 1) % N_GUARD];
            prefs.putInt("guard", (int)guardMm);
            break;
        }
        case Z_DRAW:
            if (zoneCount() >= MAX_ZONES) return;
            menuOpen = false; drawMode = true; dragging = false;
            repaintAll(now);
            return;
        case Z_CLEAR:
            memset(zones, 0, sizeof zones);
            memset(zst, 0, sizeof zst);
            saveZones();
            break;
        case Z_HEAT:    heatOn = !heatOn; prefs.putBool("heat", heatOn); break;
        case Z_HEATCLR:
            memset(heat, 0, sizeof heat); memset(vanish, 0, sizeof vanish);
            break;
        case Z_BACK:    menuPage = 0; break;
        default: return;
    }
    drawMenu();
}

static void menuTap(int x, int y, uint32_t now) {
    if (x < MB_X0 || y < MB_Y0) return;
    int col = (x - MB_X0) / MB_GX, row = (y - MB_Y0) / MB_GY;
    if (col >= MENU_COLS || row >= MENU_ROWS) return;
    if (menuPage == 1) { zonesTap(row * MENU_COLS + col, now); return; }
    switch (row * MENU_COLS + col) {
        case M_STYLE:  setStyle((style + 1) % N_STYLES); break;
        case M_SCAN:
            scanMode[style] = (scanMode[style] + 1) % 3;
            prefs.putUChar(kScanKeys[style], scanMode[style]);
            break;
        case M_TRAILS:
            trailMode = (trailMode + 1) % 3;
            prefs.putUChar("trails", trailMode);
            break;
        case M_CPA: {
            int k = 0;
            for (int i = 0; i < N_CPA; i++) if (kCpaOpts[i] == cpaMm) k = i;
            cpaMm = kCpaOpts[(k + 1) % N_CPA];
            prefs.putInt("cpa", (int)cpaMm);
            break;
        }
        case M_BRIGHT:
            brightPct = brightPct >= 100 ? 30 : (brightPct >= 60 ? 100 : 60);
            setBacklight(brightPct);
            prefs.putUChar("bright", brightPct);
            break;
        case M_LED:   ledOn = !ledOn; prefs.putBool("led", ledOn); break;
        case M_ZONES: menuPage = 1; break;
        case M_BACK:  closeMenu(now); return;
    }
    drawMenu();
}

// =========================================================================
// Input
// =========================================================================
// Screen point -> radar millimetres (inverse of mmToScreen).
static void screenToMm(int sx, int sy, float& x, float& y) {
    float s = mmScale();
    x = (sx - CX) / s; if (kMirrorX) x = -x;
    y = (CY - sy) / s;
}

static void finishZone(uint32_t now) {
    int w = abs(dragX1 - dragX0), h = abs(dragY1 - dragY0);
    if (w < 8 || h < 8) return;                         // too small: keep drawing
    float ax, ay, bx, by;
    screenToMm(dragX0, dragY0, ax, ay);
    screenToMm(dragX1, dragY1, bx, by);
    for (auto& z : zones) {
        if (z.used) continue;
        z.x0 = (int16_t)min(ax, bx); z.x1 = (int16_t)max(ax, bx);
        z.y0 = (int16_t)max(0.0f, min(ay, by)); z.y1 = (int16_t)max(ay, by);
        z.used = 1;
        break;
    }
    saveZones();
    Serial.printf("[cyd] zone added (%d of %d)\n", zoneCount(), MAX_ZONES);
    drawMode = false;
    repaintAll(now);
}

static bool drawModeTouch(uint32_t now) {
    static bool wasDown = false;
    bool down = ts.touched();
    if (down) {
        TS_Point p = ts.getPoint();
        int x = constrain(map(p.x, RAW_X_MIN, RAW_X_MAX, 0, W - 1), 0, W - 1);
        int y = constrain(map(p.y, RAW_Y_MIN, RAW_Y_MAX, 0, H - 1), 0, H - 1);
        lastTouchMs = now;
        if (!dragging && !wasDown) {
            if (hit(BTN_MENU, x, y)) { drawMode = false; repaintAll(now); wasDown = true; return true; }
            if (inFan(x, y)) { dragging = true; dragX0 = dragX1 = x; dragY0 = dragY1 = y; }
        } else if (dragging) {
            dragX1 = (dragX1 + x) / 2;                  // light smoothing of the resistive touch
            dragY1 = (dragY1 + y) / 2;
        }
    } else if (dragging && now - lastTouchMs > 80) {    // finger lifted
        dragging = false;
        finishZone(now);
    }
    wasDown = down;
    return true;
}

static void handleTouch(uint32_t now) {
    static bool     wasDown = false;
    static uint32_t lastTapMs = 0;
    if (drawMode) { drawModeTouch(now); wasDown = ts.touched(); return; }
    bool down = ts.touched();
    if (down && !wasDown && now - lastTapMs > 250) {
        TS_Point p = ts.getPoint();
        int x = constrain(map(p.x, RAW_X_MIN, RAW_X_MAX, 0, W - 1), 0, W - 1);
        int y = constrain(map(p.y, RAW_Y_MIN, RAW_Y_MAX, 0, H - 1), 0, H - 1);
        lastTapMs = now;
        if (menuOpen)                  menuTap(x, y, now);
        else if (hit(BTN_SOUND, x, y)) toggleSound();
        else if (hit(BTN_LOCK, x, y))  lockButton(now);
        else if (hit(BTN_RANGE, x, y)) nextRange(now);
        else if (hit(BTN_MENU, x, y))  openMenu();
        else if (inFan(x, y))          fanTap(x, y, now);
    }
    wasDown = down;
}

static void printHelp() {
    Serial.println("[cyd] keys: r range  l lock/break  s sound  v style  ? help");
}

static void handleSerial(uint32_t now) {
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (menuOpen) { if (c == 'm') closeMenu(now); continue; }
        if (c == 'r') nextRange(now);
        if (c == 'l') lockButton(now);
        if (c == 's') toggleSound();
        if (c == 'v') { setStyle((style + 1) % N_STYLES); repaintAll(now); }
        if (c == '?') printHelp();
    }
}

// =========================================================================
// Boot self-test
// =========================================================================
static bool bootLine(int y, const char* item, const char* detail, bool ok) {
    uint16_t bgc = PC(P_BLACK);
    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(PC(P_DIM), bgc);
    tft.drawString(">", 8, y, 1);
    tft.setTextColor(PC(P_TEXT), bgc);
    tft.drawString(item, 20, y, 1);
    tft.setTextColor(PC(P_DIM), bgc);
    tft.drawString(detail, 86, y, 1);
    for (int x = 230; x < 280; x += 6) {
        tft.drawString(".", x, y, 1);
        delay(12);
        if (ts.touched()) return false;
    }
    tft.setTextColor(ok ? PC(P_OK) : PC(P_ALERT), bgc);
    tft.drawString(ok ? "OK" : "FAIL", 286, y, 1);
    return true;
}

static void bootSequence(bool espOk) {
    uint16_t bgc = PC(P_BLACK);
    tft.fillScreen(bgc);
    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(PC(P_EDGE), bgc);
    tft.drawString("MMWAVE TRACKER  //  DISPLAY UNIT", 8, 8, 2);
    tft.drawFastHLine(8, 27, W - 16, PC(P_DIM));
    char d[40];
    bool go = true;
    int y = 38;
    snprintf(d, sizeof d, "%s %dMHz", CYD_DRIVER_NAME, (int)(SPI_FREQUENCY / 1000000));
    go = go && bootLine(y, "DISPLAY", d, true);                       y += 14;
    go = go && bootLine(y, "TOUCH", "XPT2046 RESISTIVE", true);       y += 14;
    snprintf(d, sizeof d, "%u KB FREE", (unsigned)(ESP.getFreeHeap() / 1024));
    go = go && bootLine(y, "MEMORY", d, ESP.getFreeHeap() > 40000);   y += 14;
    snprintf(d, sizeof d, "%.2fV  %d%%", battV, battPercent(battV));
    go = go && bootLine(y, "POWER", d, battV > BATT_LOW_V);           y += 14;
    snprintf(d, sizeof d, "ESP-NOW CH%u", radarlink::WIFI_CHANNEL);
    go = go && bootLine(y, "RF LINK", d, espOk);                      y += 14;
    go = go && bootLine(y, "TRACKER", "KALMAN CV x3  TWS/STT", true); y += 14;
    snprintf(d, sizeof d, "CPA %.2fm  RNG %ldm", cpaMm / 1000.0f, (long)(rangeMm / 1000));
    go = go && bootLine(y, "ALERTS", d, true);                        y += 14;
    go = go && bootLine(y, "AUDIO", muted ? "MUTED" : "AMP ON", true); y += 20;
    if (go) {
        tft.setTextDatum(MC_DATUM);
        tft.setTextColor(PC(P_OK), bgc);
        tft.drawString("RADAR ONLINE", CX, y + 14, 4);
        uint32_t t0 = millis();
        while (millis() - t0 < 600 && !ts.touched()) delay(10);
    }
    for (int yy = 0; yy < H; yy += 16) {
        bg.pushSprite(0, yy, 0, yy, W, min(16, H - yy));
        if (yy + 16 < H) tft.drawFastHLine(0, yy + 16, W, PC(P_EDGE));
        delay(8);
    }
    while (ts.touched()) delay(10);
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
    Serial.println("=== Display unit: Phase 7b (zones, heat map, lock, modes, HUD) ===");
    Serial.printf("[cyd] driver %s, SPI %d MHz\n", CYD_DRIVER_NAME, (int)(SPI_FREQUENCY / 1000000));

    prefs.begin("radar", false);
    muted       = prefs.getBool("muted", false);
    trailMode   = min<uint8_t>(prefs.getUChar("trails", TRAILS_SHORT), TRAILS_LONG);
    ledOn       = prefs.getBool("led", true);
    brightPct   = prefs.getUChar("bright", 100);
    style       = min<uint8_t>(prefs.getUChar("style", STYLE_TACTICAL), N_STYLES - 1);
    for (int i = 0; i < N_STYLES; i++)
        scanMode[i] = min<uint8_t>(prefs.getUChar(kScanKeys[i], scanMode[i]), SCAN_OFF);
    TH          = &kThemes[style];
    rangeMm     = prefs.getInt("range", 6000);
    bool ok = false;
    for (int i = 0; i < N_RANGES; i++) ok |= (kRanges[i] == rangeMm);
    if (!ok) rangeMm = 6000;
    if (prefs.getBytes("zones", zones, sizeof zones) != sizeof zones) memset(zones, 0, sizeof zones);
    guardMm = prefs.getInt("guard", 0);
    ok = false;
    for (int i = 0; i < N_GUARD; i++) ok |= (kGuardOpts[i] == guardMm);
    if (!ok) guardMm = 0;
    heatOn = prefs.getBool("heat", false);
    cpaMm = prefs.getInt("cpa", 750);
    ok = false;
    for (int i = 0; i < N_CPA; i++) ok |= (kCpaOpts[i] == cpaMm);
    if (!ok) cpaMm = 750;

    ledcSetup(PING_LEDC_CH, 1000, 8);
    ledcAttachPin(SPEAKER, PING_LEDC_CH);
    ledcWrite(PING_LEDC_CH, 0);
    pinMode(AMP_EN, OUTPUT);
    setAmp(!muted);
    ledcSetup(CH_LED_R, 5000, 8); ledcAttachPin(LED_R, CH_LED_R);
    ledcSetup(CH_LED_G, 5000, 8); ledcAttachPin(LED_G, CH_LED_G);
    ledcSetup(CH_LED_B, 5000, 8); ledcAttachPin(LED_B, CH_LED_B);
    ledWrite(0, 0, 0);
    analogSetPinAttenuation(BATT_ADC, ADC_11db);
    updateBattery();

    tft.init();
    tft.setRotation(1);
    tft.invertDisplay(false);
    ledcSetup(CH_BL, 5000, 8);
    ledcAttachPin(BACKLIGHT, CH_BL);
    setBacklight(brightPct);
    tft.fillScreen(PC(P_BLACK));

    bg.setColorDepth(4);
    if (!bg.createSprite(W, H)) {
        Serial.println("[cyd] FATAL: could not allocate background sprite");
        tft.drawString("sprite alloc failed", 10, 10, 2);
        while (true) delay(1000);
    }
    bg.createPalette(kThemes[0].pal, 16);
    comp.setColorDepth(16);
    if (!comp.createSprite(COMP_MAX, COMP_MAX)) {
        Serial.println("[cyd] FATAL: could not allocate compose sprite");
        tft.drawString("compose alloc failed", 10, 10, 2);
        while (true) delay(1000);
    }
    makeTrailColors();

    touchSpi.begin(TOUCH_CLK, TOUCH_MISO, TOUCH_MOSI, TOUCH_CS);
    ts.begin(touchSpi);
    ts.setRotation(1);

    bool espOk = setupEspNow();
    Serial.printf("[cyd] MAC %s  ESP-NOW %s  free heap %u  style %s\n",
                  WiFi.macAddress().c_str(), espOk ? "ready" : "INIT FAILED",
                  (unsigned)ESP.getFreeHeap(), kStyleNames[style]);
    printHelp();

    drawBackground();
    drawOverlays(millis(), true);
    bootSequence(espOk);
    repaintAll(millis());
}

void loop() {
    uint32_t now = millis();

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
        applyPacket(p, now);
    }

    // Link state. Losing it turns live tracks into ghosts (a lock -> MEMORY).
    uint32_t lastRx = lastRxMs;
    linkOk = rxCount > 0 && (int32_t)(now - lastRx) < (int32_t)radarlink::LINK_TIMEOUT_MS;
    if (linkOk != linkWasOk) {
        linkWasOk = linkOk;
        Serial.printf("[cyd] link %s\n", linkOk ? "UP" : "LOST");
        if (!linkOk) {
            for (auto& t : tracks) if (t.state == T_LIVE) { t.state = T_GHOST; t.lostAt = now; }
        } else {
            linkUpAt = now;
            linkUps++;
        }
        everLinked = everLinked || linkOk;
    }

    handleTouch(now);
    handleSerial(now);

    updateTracks(now);
    updateLock(now);
    updateZones(now);
    if (!menuOpen) heatTick(now);
    updatePings(now);
    updateLed(now);

    if (!menuOpen) {
        if (now - lastOverlayMs >= OVERLAY_MS) {
            lastOverlayMs = now;
            drawOverlays(now, false);
        }
        if (now - lastFrameMs >= FRAME_MS) {
            lastFrameMs = now;
            uint32_t t0 = micros();
            patchCount = 0;
            renderFrame(now);
            uint32_t us = micros() - t0;
            drawUsSum += us; drawCalls++; patchesSum += patchCount;
            if (us > drawUsMax) drawUsMax = us;
            frames++;
        }
    }

    if (now - lastBattMs >= BATT_MS) { lastBattMs = now; updateBattery(); }

    if (now - lastStatsMs >= STATS_MS) {
        lastStatsMs = now;
        pktsPerSec = rxCount - countAtLast;  countAtLast = rxCount;
        fps = frames - framesAtLast;         framesAtLast = frames;
        pingRate = pingsTotal - pingsAtLast; pingsAtLast = pingsTotal;
        uint32_t drawAvg = drawCalls ? drawUsSum / drawCalls : 0;
        uint32_t patchAvg = drawCalls ? patchesSum / drawCalls : 0;
        Serial.printf("[cyd] %s link %s pkts/s=%lu lost=%lu fps=%lu draw=%lu/%luus patches=%lu",
                      modeName(), linkOk ? "OK" : "LOST", (unsigned long)pktsPerSec, (unsigned long)lostTotal,
                      (unsigned long)fps, (unsigned long)drawAvg, (unsigned long)drawUsMax, (unsigned long)patchAvg);
        drawUsSum = drawUsMax = drawCalls = patchesSum = 0;
        for (int i = 0; i < radarlink::MAX_TARGETS; i++) {
            const Track& t = tracks[i];
            if (t.state == T_NONE) continue;
            Serial.printf(" | T%02u%s %s %.2fm brg%+.0f hdg%03.0f %.2fm/s", (unsigned)t.id,
                          (lockId && t.id == lockId) ? "*" : "",
                          t.state == T_LIVE ? (t.alert ? "ALERT" : "live") : "ghost",
                          t.dist / 1000.0f, t.brg, t.hdg, t.speed / 1000.0f);
            if (t.cpaOk) Serial.printf(" cpa%.2fm/%.1fs", t.dcpa / 1000.0f, t.tcpa);
        }
        Serial.printf(" bat=%.2fV\n", battV);
    }
    delay(1);
}
