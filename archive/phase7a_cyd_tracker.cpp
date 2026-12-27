// =========================================================================
// DISPLAY UNIT — Phase 7a: tracker + tactical / phosphor display
// Board: LCDwiki-style "2.8inch ESP32-32E" (E32R28T, sold by ELEGOO) — NOT the
//        classic ESP32-2432S028R.
//        PlatformIO env: cyd_ili9341_std (40 MHz, default)
//                        cyd_ili9341_slow (20 MHz fallback)
//        Board pins that differ from the classic CYD:
//          IO4  = speaker amplifier ENABLE (active LOW)
//          IO22 / IO16 / IO17 = RGB LED red / green / blue (active LOW)
//          IO34 = battery voltage / 2 (ADC)
//
// WHAT'S NEW IN 7a
//   Tracker   A Kalman filter per target estimates position AND velocity, so
//             we get true heading and speed (the LD2450's own speed is only
//             the part straight toward / away from the radar).
//   Vectors   An arrow on each target = where it will be in 1 second.
//   CPA       Closest point of approach: if a target's course will bring it
//             within the alert distance in the next 3 s (or it is already
//             inside it), PROXIMITY ALERT: flashing box, red symbol, dashed
//             predicted path to an X at the closest point, fast pings,
//             red LED.
//   Ghosts    A target that vanishes mid-room (not at the edge of the fan)
//             becomes a hollow "ghost" that keeps coasting for 2.5 s inside a
//             growing uncertainty circle. If someone reappears near it, they
//             take back the same track number (REACQ).
//   Acquire   New tracks get closing corner brackets and an ACQ tag.
//   Styles    TACTICAL (cyan HUD, symbols, data tags, bearing scale) or
//             PHOSPHOR (green, sector-scanning beam that flares targets).
//   LED       Red flash = alert, green = tracking/idle, blue blink = no link.
//   Menu      MENU button: style, CPA alert distance, brightness, LED on/off.
//   Boot      Self-test sequence at power-up (tap to skip).
//   Zones (guard ring + drawn rectangles) arrive in 7b.
//
// SYMBOLS (tactical)   diamond = closing   square = opening / crossing
//                      red = alert          dashed circle = ghost (lost)
// TRACK NUMBERS T01..T99 belong to a person, not to a radar slot.
//
// Rendering: background (fan, rings, ticks, labels) is a 4-bit sprite.
// Everything on top is a list of primitives rebuilt every frame and
// compared with the previous frame; only patches whose content changed are
// composed off-screen and pushed, so nothing ever blinks.
//
// Serial keys (115200): r range  t trails  s sound  v style  ? help
//
// Pass criteria for Phase 7a
//   1. Boot sequence plays, ends in RADAR ONLINE, then the radar screen.
//   2. Walk across the room: the arrow points where you're walking (also
//      sideways — the old speed readout couldn't show that), HDG matches.
//   3. Walk straight at the radar: dashed path + X appear, PROXIMITY ALERT
//      flashes before you reach it, LED flashes red. Walk past at 2 m: no
//      alert.
//   4. Step behind a tall cabinet / out the door mid-fan: a ghost coasts on
//      and fades; step back out within 2 s: you keep your track number.
//   5. MENU -> STYLE switches TACTICAL <-> PHOSPHOR; settings survive reset.
//   6. fps stays ~30 (serial), dots never flicker.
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
static constexpr int SPEAKER = 26;     // PWM tone -> amplifier input
static constexpr int AMP_EN  = 4;      // amplifier enable, ACTIVE LOW
static constexpr int BATT_ADC = 34;    // battery voltage through a 1/2 divider
static constexpr int BACKLIGHT = 21;

// LEDC (PWM) channels. 4 = speaker tone. LEDs/backlight use the low-speed
// group (8+) so the tone's frequency changes can't disturb them.
static constexpr uint8_t PING_LEDC_CH = 4;
static constexpr uint8_t CH_LED_R = 8, CH_LED_G = 9, CH_LED_B = 10, CH_BL = 11;

// ---- Battery gauge ----------------------------------------------------------
// V_bat = 2 x V_pin. BATT_CAL = meter_volts / screen_volts once calibrated.
static constexpr float    BATT_DIVIDER = 2.0f;
static constexpr float    BATT_CAL     = 1.00f;
static constexpr float    BATT_LOW_V   = 3.50f;
static constexpr uint32_t BATT_MS      = 1000;

// ---- Touch calibration (measured in Phase 2) -------------------------------
static constexpr int RAW_X_MIN = 312, RAW_X_MAX = 3705;
static constexpr int RAW_Y_MIN = 571, RAW_Y_MAX = 3649;

// ---- Radar view geometry ----------------------------------------------------
static constexpr int   W = 320, H = 240;
static constexpr int   CX = 160, CY = 238;        // fan apex = radar position
static constexpr int   R_PX = 182;                // fan radius
static constexpr int   HALF_FOV = 60;             // degrees
static constexpr bool  kMirrorX = false;

// ---- Range ------------------------------------------------------------------
static constexpr int32_t kRanges[] = {2000, 3000, 4000, 6000};
static constexpr int     N_RANGES  = sizeof(kRanges) / sizeof(kRanges[0]);
static int32_t rangeMm = 6000;
static int32_t ringStepMm() { return rangeMm <= 3000 ? 500 : 1000; }

// ---- Tracker (Kalman filter, constant-velocity model) -------------------------
// State per axis: position (mm) and velocity (mm/s). KF_MEAS_MM = how much the
// LD2450's position jitters; KF_ACC = how hard people accelerate. Bigger
// KF_ACC = arrows react faster but wobble more.
static constexpr float    KF_MEAS_MM   = 120.0f;
static constexpr float    KF_ACC       = 1500.0f;     // mm/s^2
static constexpr float    KF_VMAX      = 4000.0f;     // clamp, mm/s
static constexpr float    JUMP_MM      = 1200.0f;     // bigger jump = restart the filter
static constexpr uint32_t GHOST_MS     = 2500;        // how long a lost target coasts
static constexpr float    GHOST_TAU_S  = 1.5f;        // ghosts slow down with this time constant
static constexpr float    RELINK_MM    = 700.0f;      // new detection this close to a ghost = same person
static constexpr float    RELINK_GROW  = 600.0f;      // ...plus this much per second lost
static constexpr uint32_t ACQ_MS       = 700;         // acquisition brackets animation
static constexpr float    ARROW_MIN    = 200.0f;      // mm/s: slower than this = no arrow
static constexpr float    VECTOR_S     = 1.0f;        // arrow length = 1 s of travel

// ---- CPA alert ------------------------------------------------------------------
static constexpr int32_t  kCpaOpts[]  = {500, 750, 1000, 1500};
static constexpr int      N_CPA       = 4;
static int32_t  cpaMm      = 750;                     // alert distance (menu)
static constexpr float    CPA_T_MAX   = 3.0f;         // look-ahead, s (walking at 1 m/s -> alert ~3 m out)
static constexpr float    CPA_PATH_T  = 6.0f;         // draw predicted path if CPA within this
static constexpr float    CPA_VMIN    = 250.0f;       // mm/s: slower = no prediction
static constexpr uint32_t ALERT_HOLD_MS = 800;

// ---- Timing -------------------------------------------------------------------
static constexpr uint32_t FRAME_MS   = 33;
static constexpr uint32_t OVERLAY_MS = 200;
static constexpr uint32_t STATS_MS   = 1000;

// ---- Styles -------------------------------------------------------------------
enum : uint8_t { STYLE_TACTICAL = 0, STYLE_PHOSPHOR = 1 };
static uint8_t style = STYLE_TACTICAL;

// Background palette indices (4-bit sprite).
enum : uint8_t { P_BLACK = 0, P_FAN, P_GRID, P_RING, P_EDGE, P_LABEL, P_TICK, P_COUNT };

struct Theme {
    uint16_t pal[P_COUNT];     // background palette
    uint16_t text, dim, accent, ok, warn, alert;
    uint16_t trk[3];           // track colours (by slot)
    uint16_t ghost, tagFill;
    uint16_t beam[4];          // phosphor sweep: beam + afterglow
};
static const Theme kThemes[2] = {
    {   // TACTICAL: cyan HUD
        { rgb(2, 5, 10), rgb(0, 16, 26), rgb(0, 62, 84), rgb(0, 84, 112), rgb(0, 200, 230),
          rgb(0, 140, 170), rgb(0, 180, 210) },
        rgb(0, 210, 240), rgb(0, 110, 135), rgb(0, 200, 230), rgb(0, 230, 120),
        rgb(255, 176, 0), rgb(255, 50, 50),
        { rgb(255, 230, 0), rgb(255, 90, 255), rgb(130, 255, 90) },
        rgb(120, 140, 150), rgb(0, 20, 28),
        { 0, 0, 0, 0 }
    },
    {   // PHOSPHOR: green CRT
        { rgb(0, 0, 0), rgb(0, 22, 4), rgb(5, 60, 10), rgb(9, 105, 18), rgb(25, 230, 45),
          rgb(12, 140, 24), rgb(15, 150, 30) },
        rgb(60, 255, 90), rgb(20, 120, 35), rgb(40, 230, 60), rgb(60, 255, 90),
        rgb(255, 176, 0), rgb(255, 50, 50),
        { rgb(200, 255, 200), rgb(200, 255, 200), rgb(200, 255, 200) },
        rgb(30, 110, 40), rgb(0, 0, 0),
        { rgb(190, 255, 190), rgb(70, 210, 80), rgb(35, 140, 45), rgb(15, 80, 22) }
    }
};
static const Theme* TH = &kThemes[0];

// ---- Objects --------------------------------------------------------------------
TFT_eSPI     tft;
TFT_eSprite  bg(&tft);
TFT_eSprite  comp(&tft);
static constexpr int COMP_MAX = 96;    // compose patch size (16-bit, 18 KB)
SPIClass     touchSpi(VSPI);
XPT2046_Touchscreen ts(TOUCH_CS, TOUCH_IRQ);
Preferences  prefs;
static uint16_t palSw[16];             // byte-swapped background palette (fast compose)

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
static bool     muted = false, trailsOn = false, ledOn = true;
static uint8_t  brightPct = 100;
static bool     linkOk = false, linkWasOk = false;
static bool     haveSeq = false;
static uint16_t lastSeq = 0;
static uint32_t lostTotal = 0, pktsPerSec = 0, countAtLast = 0;
static uint32_t frames = 0, fps = 0, framesAtLast = 0;
static float    battV = 0.0f;
static uint32_t lastBattMs = 0;
static uint32_t drawUsSum = 0, drawUsMax = 0, drawCalls = 0, patchesSum = 0;
static uint32_t lastFrameMs = 0, lastOverlayMs = 0, lastStatsMs = 0;
static bool     menuOpen = false;

// =========================================================================
// Tracks
// =========================================================================
enum : uint8_t { T_NONE = 0, T_LIVE, T_GHOST };

struct Track {
    uint8_t  state = T_NONE;
    uint8_t  id = 0;                     // T01..T99
    float    x = 0, y = 0, vx = 0, vy = 0;   // filter state (mm, mm/s)
    float    Px[3] = {0, 0, 0}, Py[3] = {0, 0, 0};   // covariance per axis
    uint32_t tMeas = 0;                  // last measurement time
    uint32_t born = 0, lostAt = 0, reacqAt = 0, flareMs = 0;
    int16_t  vRad = 0;                   // LD2450 radial speed, cm/s
    // per-frame display values
    bool     shown = false;              // inside the displayed range
    float    dx = 0, dy = 0;             // displayed position (mm)
    bool     dInit = false;
    int      sx = 0, sy = 0;
    float    speed = 0, hdg = 0, brg = 0, dist = 0;
    bool     cpaOk = false;              // prediction meaningful
    float    tcpa = 0, dcpa = 0, cpaX = 0, cpaY = 0;
    bool     alert = false;
    uint32_t alertUntil = 0;
};
static Track   tracks[radarlink::MAX_TARGETS];
static uint8_t nextId = 1;
static int     primary = -1;             // track shown top-left (alert first, else closest)
static bool    alertActive = false;
static int     beyondCount = 0;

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

// Where a track is now: live = short extrapolation, ghost = slowing coast.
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

// Lost near the edge of what the radar can see = it left. Lost mid-fan = ghost.
static bool lostAtEdge(float x, float y) {
    float d = hypotf(x, y);
    float b = fabsf(atan2f(x, y) * RAD_TO_DEG);
    return b > 50.0f || d > 5400.0f || d < 300.0f;
}

// Trails are indexed like tracks; when a track moves slot, its trail follows.
struct TrailPt;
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
            if (hypotf(zx - px, zy - py) > JUMP_MM) {      // teleported: new person
                kfInit(t, zx, zy, now);
                newTrackId(t);
                t.born = now; t.dInit = false;
            } else {
                kfStep(t, zx, zy, now);
            }
        } else {
            // New detection: is it a ghost coming back?
            int best = -1;
            float bestD = 1e9f;
            for (int j = 0; j < radarlink::MAX_TARGETS; j++) {
                if (tracks[j].state != T_GHOST) continue;
                if (j != (int)i && radarlink::slotValid(p, j)) continue;   // its own slot is back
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
                // Restart the position at the new sighting but keep the
                // velocity the ghost was coasting with (with less certainty).
                Track& r = tracks[i];
                float vx = r.vx, vy = r.vy;
                kfInit(r, zx, zy, now);
                r.vx = vx; r.vy = vy;
                r.Px[2] = r.Py[2] = 500.0f * 500.0f;
                r.state = T_LIVE;
                r.reacqAt = now;
            } else {
                t = Track();
                kfInit(t, zx, zy, now);
                newTrackId(t);
                t.state = T_LIVE;
                t.born = now;
            }
        }
        tracks[i].vRad = p.t[i].speed_cms;
    }
    // Slots that went quiet: ghost or gone.
    for (uint8_t i = 0; i < radarlink::MAX_TARGETS; i++) {
        Track& t = tracks[i];
        if (seen[i] || t.state != T_LIVE) continue;
        float x, y;
        trackPos(t, now, x, y);
        if (lostAtEdge(x, y)) t.state = T_NONE;
        else { t.state = T_GHOST; t.lostAt = now; }
    }
}

// Per-frame: expire ghosts, compute display values, CPA, alerts, primary.
static void updateTracks(uint32_t now) {
    beyondCount = 0;
    alertActive = false;
    for (auto& t : tracks) {
        if (t.state == T_GHOST && now - t.lostAt > GHOST_MS) t.state = T_NONE;
        if (t.state == T_NONE) { t.shown = false; t.alert = false; t.dInit = false; continue; }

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

        // Closest point of approach to the radar (at the origin).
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

    // Primary: the most urgent alert, else the closest live track on screen.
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

// =========================================================================
// Background
// =========================================================================
static void applyPalette() {
    for (int i = 0; i < 16; i++) {
        uint16_t c = i < P_COUNT ? TH->pal[i] : 0;
        bg.setPaletteColor(i, c);
        palSw[i] = (uint16_t)((c >> 8) | (c << 8));
    }
}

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
    applyPalette();
    bg.fillSprite(P_BLACK);
    bg.fillCircle(CX, CY, R_PX, P_FAN);
    int fx, fy;
    polar(420, -HALF_FOV, fx, fy);
    bg.fillTriangle(CX, CY, fx, fy, CX - 420, CY + 20, P_BLACK);
    polar(420, HALF_FOV, fx, fy);
    bg.fillTriangle(CX, CY, fx, fy, CX + 420, CY + 20, P_BLACK);

    for (int d = -30; d <= 30; d += 30) {
        polar(R_PX, d, fx, fy);
        bg.drawLine(CX, CY, fx, fy, P_GRID);
    }
    polar(R_PX, -HALF_FOV, fx, fy); bg.drawLine(CX, CY, fx, fy, P_EDGE);
    polar(R_PX,  HALF_FOV, fx, fy); bg.drawLine(CX, CY, fx, fy, P_EDGE);

    // Range rings.
    bg.setTextFont(1);
    int32_t step  = ringStepMm();
    int     rings = rangeMm / step;
    for (int k = 1; k <= rings; k++) {
        int32_t mm = k * step;
        float r = (float)R_PX * (float)mm / (float)rangeMm;
        drawArc(r, k == rings ? P_EDGE : P_RING);
        char lbl[16];
        bool whole = mm % 1000 == 0;
        if (style == STYLE_TACTICAL) {
            if (whole) snprintf(lbl, sizeof lbl, "%ldm", (long)(mm / 1000));
            else       snprintf(lbl, sizeof lbl, "%ld.%ld", (long)(mm / 1000), (long)((mm % 1000) / 100));
            int lx, ly;
            polar(r - 3, -55, lx, ly);              // along the left edge
            bg.setTextDatum(MC_DATUM);
            bg.setTextColor(P_LABEL);
            bg.drawString(lbl, lx + 4, ly);
        } else {
            if (whole) snprintf(lbl, sizeof lbl, "%ldM", (long)(mm / 1000));
            else       snprintf(lbl, sizeof lbl, "%ld.%ldM", (long)(mm / 1000), (long)((mm % 1000) / 100));
            bg.setTextDatum(BL_DATUM);
            bg.setTextColor(P_LABEL);
            bg.drawString(lbl, CX + 3, CY - (int)r - 1);
        }
    }

    if (style == STYLE_TACTICAL) {
        // Bearing scale outside the arc: ticks every 5°, labels every 30°.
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
        // Phosphor: inner ticks every 10°.
        for (int d = -HALF_FOV; d <= HALF_FOV; d += 10) {
            int len = d % 30 == 0 ? 10 : 6;
            int ax, ay, bx, by;
            polar(R_PX - 1, d, ax, ay);
            polar(R_PX - 1 - len, d, bx, by);
            bg.drawLine(ax, ay, bx, by, P_TICK);
        }
    }
    bg.fillTriangle(CX - 5, CY + 1, CX + 5, CY + 1, CX, CY - 6, P_EDGE);
}

// =========================================================================
// Trails (fading points; indexed like tracks)
// =========================================================================
static constexpr int      TRAIL_N       = 24;
static constexpr uint32_t TRAIL_LIFE_MS = 5000;
static constexpr uint32_t TRAIL_MIN_MS  = 120;
static constexpr int      TRAIL_STEP_PX = 4;
static constexpr int      TRAIL_LEVELS  = 4;
static constexpr int      TRAIL_R       = 1;
static constexpr int      TRAIL_ERASE   = TRAIL_R + 1;

struct TrailPt {
    int16_t  xmm = 0, ymm = 0;
    uint32_t t = 0;
    bool     valid = false, drawn = false;
    int16_t  sx = 0, sy = 0;
    uint8_t  level = 0;
};
struct Trail {
    TrailPt  pts[TRAIL_N];
    int      head = 0;
    uint32_t lastAddMs = 0;
    int      lastSx = -1000, lastSy = -1000;
};
static Trail    trails[radarlink::MAX_TARGETS];
static uint16_t trailColor[radarlink::MAX_TARGETS][TRAIL_LEVELS + 1];

static void moveTrail(int from, int to) {
    Trail tmp = trails[to];
    trails[to] = trails[from];
    trails[from] = tmp;
    trails[from].lastSx = -1000;
}

static void makeTrailColors() {
    for (int i = 0; i < radarlink::MAX_TARGETS; i++)
        for (int l = 1; l <= TRAIL_LEVELS; l++)
            trailColor[i][l] = tft.alphaBlend((uint8_t)(40 + 170 * l / TRAIL_LEVELS),
                                              style == STYLE_PHOSPHOR ? TH->beam[1] : TH->trk[i],
                                              TH->pal[P_FAN]);
}

// =========================================================================
// Primitives: everything drawn on top of the background
// =========================================================================
enum : uint8_t {
    PR_NONE = 0, PR_PATH, PR_CPAX, PR_GHOSTRING, PR_PINGRING, PR_FLARE, PR_BEAM,
    PR_ARROW, PR_SYMBOL, PR_BRACKETS, PR_TAG, PR_BANNER, PR_LAYERS
};
enum : uint8_t { SYM_BLOB = 0, SYM_DIAMOND, SYM_SQUARE, SYM_HOLLOW };
static constexpr uint8_t FLAG_PRIMARY = 0x80;

struct Prim {
    uint8_t  type, kind;
    int16_t  x0, y0, x1, y1, r;
    uint16_t c, c2;
    char     txt[2][12];
};

// Fixed key per primitive so frames can be compared item by item.
enum : int { K_PATH = 0, K_CPAX, K_GHOST, K_PING, K_FLARE, K_ARROW, K_SYM, K_BRK, K_TAG, K_PER_TRACK };
static constexpr int K_BEAM0  = K_PER_TRACK * radarlink::MAX_TARGETS;   // 4 beam lines
static constexpr int K_BANNER = K_BEAM0 + 4;
static constexpr int N_KEYS   = K_BANNER + 1;

static Prim cur[N_KEYS], prv[N_KEYS];
static int  order[N_KEYS], nOrder = 0;

static inline int keyOf(int track, int k) { return track * K_PER_TRACK + k; }

static constexpr int TAG_W = 52, TAG_H = 22;

// ---- Dirty rectangles -------------------------------------------------------
struct Rect { int x0, y0, x1, y1; };
static constexpr int DIRTY_MAX = 320;
static Rect dirty[DIRTY_MAX];
static int  nDirty = 0;

static void pushDirtyXY(int x0, int y0, int x1, int y1) {
    x0 = max(0, x0); y0 = max(0, y0); x1 = min(W - 1, x1); y1 = min(H - 1, y1);
    if (x1 < x0 || y1 < y0) return;
    if (nDirty < DIRTY_MAX) dirty[nDirty++] = {x0, y0, x1, y1};
    else {                                               // overflow: grow the last one
        Rect& r = dirty[DIRTY_MAX - 1];
        r = {min(r.x0, x0), min(r.y0, y0), max(r.x1, x1), max(r.y1, y1)};
    }
}

static void dirtyBox(int cx, int cy, int half) { pushDirtyXY(cx - half, cy - half, cx + half, cy + half); }

// A long line is covered by small boxes along it, not one huge rectangle.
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

static void dirtyPrim(const Prim& p) {
    switch (p.type) {
        case PR_SYMBOL:   dirtyBox(p.x0, p.y0, p.r + ((p.kind & FLAG_PRIMARY) ? 6 : 3)); break;
        case PR_PINGRING:
        case PR_FLARE:
        case PR_GHOSTRING:
        case PR_BRACKETS: dirtyBox(p.x0, p.y0, p.r + 3); break;
        case PR_CPAX:     pushDirtyXY(p.x0 - 6, p.y0 - 7, p.x0 + 26, p.y0 + 7); break;
        case PR_ARROW:    dirtyLine(p.x0, p.y0, p.x1, p.y1, 8); break;
        case PR_PATH:
        case PR_BEAM:     dirtyLine(p.x0, p.y0, p.x1, p.y1, 2); break;
        case PR_TAG:
            pushDirtyXY(p.x1 - 1, p.y1 - 1, p.x1 + TAG_W + 1, p.y1 + TAG_H + 1);
            dirtyLine(p.x0, p.y0, p.x1 + (p.x1 > p.x0 ? 0 : TAG_W), p.y1 + (p.y1 > p.y0 ? 0 : TAG_H), 2);
            break;
        case PR_BANNER:   pushDirtyXY(p.x0 - 70, p.y0 - 16, p.x0 + 70, p.y0 + 16); break;
        default: break;
    }
}

// Merge overlapping boxes when the merged box isn't much bigger.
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
            j = i;                                       // re-check against the bigger box
        }
    }
}

// ---- Drawing primitives into the compose sprite -------------------------------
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

static void drawPrim(const Prim& p, int ox, int oy) {
    int x0 = p.x0 - ox, y0 = p.y0 - oy, x1 = p.x1 - ox, y1 = p.y1 - oy;
    switch (p.type) {
        case PR_SYMBOL: {
            int r = p.r;
            uint8_t k = p.kind & 0x0F;
            if (p.kind & FLAG_PRIMARY) comp.drawCircle(x0, y0, r + 5, TFT_WHITE);
            if (k == SYM_BLOB) {
                comp.drawCircle(x0, y0, r + 2, tft.alphaBlend(90, p.c2, TH->pal[P_FAN]));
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
            } else {                                         // hollow ghost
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
        case PR_PATH:  dashedLine(x0, y0, x1, y1, p.c, 4, 4); break;
        case PR_BEAM:  comp.drawLine(x0, y0, x1, y1, p.c); break;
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
        case PR_BRACKETS: {
            int b = p.r, l = 5;
            for (int sx = -1; sx <= 1; sx += 2)
                for (int sy = -1; sy <= 1; sy += 2) {
                    int cx = x0 + sx * b, cy = y0 + sy * b;
                    comp.drawFastHLine(sx < 0 ? cx : cx - l + 1, cy, l, p.c);
                    comp.drawFastVLine(cx, sy < 0 ? cy : cy - l + 1, l, p.c);
                }
            break;
        }
        case PR_TAG:
            if (p.kind == 0) {                             // tactical box
                int lx = p.x1 > p.x0 ? x1 : x1 + TAG_W;
                int ly = p.y1 > p.y0 ? y1 : y1 + TAG_H;
                comp.drawLine(x0, y0, lx, ly, p.c);
                comp.fillRect(x1, y1, TAG_W, TAG_H, p.c2);
                comp.drawRect(x1, y1, TAG_W, TAG_H, p.c);
                comp.setTextDatum(TL_DATUM);
                comp.setTextColor(p.c);
                comp.drawString(p.txt[0], x1 + 3, y1 + 3, 1);
                comp.drawString(p.txt[1], x1 + 3, y1 + 12, 1);
            } else {                                       // phosphor: bare label
                comp.setTextDatum(TL_DATUM);
                comp.setTextColor(p.c);
                comp.drawString(p.txt[0], x1, y1, 1);
            }
            break;
        case PR_BANNER:
            comp.setTextDatum(MC_DATUM);
            comp.setTextColor(p.c);
            comp.drawString(p.txt[0], x0, y0, 4);
            break;
        default: break;
    }
}

// ---- Compose a screen rectangle: background + trails + primitives ----------------
static uint32_t patchCount = 0;

static void composeTile(int tx, int ty, int w, int h) {
    const uint8_t* b4 = (const uint8_t*)bg.getPointer();
    uint16_t* c16 = (uint16_t*)comp.getPointer();
    for (int y = 0; y < h; y++) {
        const uint8_t* row = b4 + (((ty + y) * W) >> 1);
        uint16_t* out = c16 + y * COMP_MAX;
        for (int x = 0; x < w; x++) {
            int px = tx + x;
            uint8_t b = row[px >> 1];
            out[x] = palSw[(px & 1) ? (b & 0x0F) : (b >> 4)];
        }
    }
    // Trails at the bottom.
    for (int i = 0; i < radarlink::MAX_TARGETS; i++)
        for (const auto& p : trails[i].pts) {
            if (!p.drawn) continue;
            if (p.sx + TRAIL_R < tx || p.sx - TRAIL_R >= tx + w || p.sy + TRAIL_R < ty || p.sy - TRAIL_R >= ty + h) continue;
            comp.fillRect(p.sx - tx - TRAIL_R, p.sy - ty - TRAIL_R, 2 * TRAIL_R + 1, 2 * TRAIL_R + 1, trailColor[i][p.level]);
        }
    // Primitives in layer order (only those whose box touches this tile).
    for (int k = 0; k < nOrder; k++) {
        const Prim& p = cur[order[k]];
        int bx0, by0, bx1, by1;
        if (p.type == PR_ARROW || p.type == PR_PATH || p.type == PR_BEAM || p.type == PR_TAG) {
            bx0 = min(p.x0, p.x1) - 8; bx1 = max(p.x0, p.x1) + (p.type == PR_TAG ? TAG_W : 0) + 8;
            by0 = min(p.y0, p.y1) - 8; by1 = max(p.y0, p.y1) + (p.type == PR_TAG ? TAG_H : 0) + 8;
        } else if (p.type == PR_CPAX) {
            bx0 = p.x0 - 6; bx1 = p.x0 + 26; by0 = p.y0 - 7; by1 = p.y0 + 7;
        } else if (p.type == PR_BANNER) {
            bx0 = p.x0 - 70; bx1 = p.x0 + 70; by0 = p.y0 - 16; by1 = p.y0 + 16;
        } else {
            int m = p.r + 6;
            bx0 = p.x0 - m; bx1 = p.x0 + m; by0 = p.y0 - m; by1 = p.y0 + m;
        }
        if (bx1 < tx || bx0 >= tx + w || by1 < ty || by0 >= ty + h) continue;
        drawPrim(p, tx, ty);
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
// Build this frame's primitives
// =========================================================================
struct Blip { bool active = false; uint32_t startMs = 0; int slot = -1; };
static Blip blip;
static constexpr uint32_t BLIP_MS = 280;
static constexpr int      BLIP_R0 = 11, BLIP_R1 = 26;

static constexpr uint32_t SWEEP_MS = 2000;           // one pass across the 120° fan
static constexpr uint32_t FLARE_MS = 500;

static float sweepAngle(uint32_t now, int& dir) {
    uint32_t ph = now % (2 * SWEEP_MS);
    if (ph < SWEEP_MS) { dir = 1;  return -HALF_FOV + 2.0f * HALF_FOV * ph / SWEEP_MS; }
    dir = -1;
    return HALF_FOV - 2.0f * HALF_FOV * (ph - SWEEP_MS) / SWEEP_MS;
}

static Prim& P_(int key, uint8_t type) {
    Prim& p = cur[key];
    p.type = type;
    return p;
}

// Keep a point inside the fan's circle (for arrow tips).
static void clampToFan(int& x, int& y) {
    float dx = x - CX, dy = y - CY;
    float d = hypotf(dx, dy);
    if (d > R_PX - 2) { x = CX + (int)(dx * (R_PX - 2) / d); y = CY + (int)(dy * (R_PX - 2) / d); }
}

static void buildPrims(uint32_t now) {
    memset(cur, 0, sizeof cur);
    bool phos = style == STYLE_PHOSPHOR;

    int dir = 1;
    float beamA = phos ? sweepAngle(now, dir) : 0;

    for (int i = 0; i < radarlink::MAX_TARGETS; i++) {
        Track& t = tracks[i];
        if (t.state == T_NONE || !t.shown) continue;
        mmToScreen(t.dx, t.dy, t.sx, t.sy);
        bool live  = t.state == T_LIVE;
        uint16_t col = t.alert ? TH->alert : (live ? TH->trk[i] : TH->ghost);

        // Predicted path to the closest point of approach.
        if (live && t.cpaOk && t.tcpa < CPA_PATH_T && inRange(t.cpaX, t.cpaY)) {
            int cx, cy;
            mmToScreen(t.cpaX, t.cpaY, cx, cy);
            Prim& p = P_(keyOf(i, K_PATH), PR_PATH);
            p.x0 = t.sx; p.y0 = t.sy; p.x1 = cx; p.y1 = cy;
            p.c = t.alert ? TH->alert : tft.alphaBlend(140, col, TH->pal[P_FAN]);
            Prim& x = P_(keyOf(i, K_CPAX), PR_CPAX);
            x.x0 = cx; x.y0 = cy; x.c = p.c;
        }

        // Ghost: growing uncertainty circle.
        if (!live) {
            float lostS = (now - t.lostAt) / 1000.0f;
            Prim& g = P_(keyOf(i, K_GHOST), PR_GHOSTRING);
            g.x0 = t.sx; g.y0 = t.sy;
            g.r = (int16_t)min(46.0f, 8.0f + (150.0f + 600.0f * lostS) * mmScale());
            uint8_t fade = (uint8_t)constrain(255 - 200 * (now - t.lostAt) / GHOST_MS, 40, 255);
            g.c = tft.alphaBlend(fade, TH->ghost, TH->pal[P_FAN]);
        }

        // Visual ping ring.
        if (blip.active && blip.slot == i) {
            uint32_t age = now - blip.startMs;
            if (age < BLIP_MS) {
                Prim& r = P_(keyOf(i, K_PING), PR_PINGRING);
                r.x0 = t.sx; r.y0 = t.sy;
                r.r = BLIP_R0 + (BLIP_R1 - BLIP_R0) * age / BLIP_MS;
                r.c = tft.alphaBlend((uint8_t)(255 - 255 * age / BLIP_MS), col, TH->pal[P_FAN]);
            }
        }

        // Phosphor: the beam lights the target as it passes.
        if (phos && live) {
            if (fabsf(beamA - t.brg) < 3.0f) t.flareMs = now;
            uint32_t age = now - t.flareMs;
            if (t.flareMs && age < FLARE_MS) {
                Prim& f = P_(keyOf(i, K_FLARE), PR_FLARE);
                f.x0 = t.sx; f.y0 = t.sy;
                f.r = 8 + 10 * age / FLARE_MS;
                uint8_t a = (uint8_t)(255 - 255 * age / FLARE_MS);
                f.c  = tft.alphaBlend(a, TH->beam[0], TH->pal[P_FAN]);
                f.c2 = tft.alphaBlend(a / 2, TH->beam[1], TH->pal[P_FAN]);
            }
        }

        // Heading vector: where it will be in VECTOR_S seconds.
        if (live && t.speed > ARROW_MIN) {
            int ex, ey;
            mmToScreen(t.dx + t.vx * VECTOR_S, t.dy + t.vy * VECTOR_S, ex, ey);
            clampToFan(ex, ey);
            if (abs(ex - t.sx) + abs(ey - t.sy) >= 6) {
                Prim& a = P_(keyOf(i, K_ARROW), PR_ARROW);
                a.x0 = t.sx; a.y0 = t.sy; a.x1 = ex; a.y1 = ey; a.c = col;
            }
        }

        // Symbol.
        Prim& s = P_(keyOf(i, K_SYM), PR_SYMBOL);
        s.x0 = t.sx; s.y0 = t.sy;
        if (!live)        { s.kind = SYM_HOLLOW; s.r = 5; s.c = col; }
        else if (phos)    { s.kind = SYM_BLOB;   s.r = 4; s.c = t.alert ? TH->alert : TH->trk[i];
                            s.c2 = t.alert ? TH->alert : TH->beam[1]; }
        else              { s.kind = (t.cpaOk || t.vRad < -10) ? SYM_DIAMOND : SYM_SQUARE;
                            s.r = 5; s.c = col; }
        if (i == primary && !phos) s.kind |= FLAG_PRIMARY;

        // Acquisition brackets close in on a new track.
        uint32_t acqAge = now - t.born;
        if (live && acqAge < ACQ_MS) {
            Prim& b = P_(keyOf(i, K_BRK), PR_BRACKETS);
            b.x0 = t.sx; b.y0 = t.sy;
            b.r = 22 - (int)(12 * acqAge / ACQ_MS);
            b.c = TFT_WHITE;
        }

        // Data tag.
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
            g.x1 = bx; g.y1 = by; g.c2 = TH->tagFill;
            const char* st = !live ? " LOST" : (acqAge < 1500 ? " ACQ" : ((now - t.reacqAt) < 1500 && t.reacqAt ? " REACQ" : ""));
            snprintf(g.txt[0], sizeof g.txt[0], "T%02u%s", (unsigned)t.id, st);
            if (live) snprintf(g.txt[1], sizeof g.txt[1], "%.1fm %.1f", t.dist / 1000.0f, t.speed / 1000.0f);
            else      snprintf(g.txt[1], sizeof g.txt[1], "%.1fs", (now - t.lostAt) / 1000.0f);
        }
    }

    // Phosphor sweep beam + afterglow.
    if (phos) {
        for (int k = 0; k < 4; k++) {
            float a = beamA - dir * 2.0f * k;
            if (a < -HALF_FOV || a > HALF_FOV) continue;
            Prim& b = P_(K_BEAM0 + k, PR_BEAM);
            int ex, ey;
            polar(R_PX - 1, a, ex, ey);
            b.x0 = CX; b.y0 = CY - 7; b.x1 = ex; b.y1 = ey;
            b.c = TH->beam[k];
        }
    }

    if (!linkOk) {
        Prim& b = P_(K_BANNER, PR_BANNER);
        b.x0 = CX; b.y0 = CY - R_PX / 2;
        b.c = TH->alert;
        strcpy(b.txt[0], "NO LINK");
    }

    // Draw order = layer order.
    nOrder = 0;
    for (uint8_t layer = 1; layer < PR_LAYERS; layer++)
        for (int k = 0; k < N_KEYS; k++)
            if (cur[k].type == layer) order[nOrder++] = k;
}

// =========================================================================
// Trails: sample + diff (same idea as Phase 6c)
// =========================================================================
static void eraseTrailPt(TrailPt& p) {
    if (p.drawn) dirtyBox(p.sx, p.sy, TRAIL_ERASE);
    p.drawn = false;
}

static void updateTrails(uint32_t now) {
    for (int i = 0; i < radarlink::MAX_TARGETS; i++) {
        const Track& t = tracks[i];
        Trail& tr = trails[i];
        if (t.state != T_LIVE || !t.shown) { tr.lastSx = -1000; }
        else if (now - tr.lastAddMs >= TRAIL_MIN_MS &&
                 abs(t.sx - tr.lastSx) + abs(t.sy - tr.lastSy) >= TRAIL_STEP_PX) {
            TrailPt& p = tr.pts[tr.head];
            eraseTrailPt(p);
            p.xmm = (int16_t)t.dx; p.ymm = (int16_t)t.dy; p.t = now; p.valid = true;
            tr.head = (tr.head + 1) % TRAIL_N;
            tr.lastAddMs = now; tr.lastSx = t.sx; tr.lastSy = t.sy;
        }
        for (auto& p : tr.pts) {
            bool want = false;
            int sx = 0, sy = 0;
            uint8_t lvl = 0;
            if (p.valid) {
                uint32_t age = now - p.t;
                if (age >= TRAIL_LIFE_MS) p.valid = false;
                else if (trailsOn && inRange(p.xmm, p.ymm)) {
                    want = true;
                    lvl = (uint8_t)(TRAIL_LEVELS - (age * TRAIL_LEVELS) / TRAIL_LIFE_MS);
                    mmToScreen(p.xmm, p.ymm, sx, sy);
                }
            }
            if (!want) { eraseTrailPt(p); continue; }
            if (p.drawn && p.sx == sx && p.sy == sy && p.level == lvl) continue;
            if (p.drawn) dirtyBox(p.sx, p.sy, TRAIL_ERASE);
            dirtyBox(sx, sy, TRAIL_ERASE);
            p.drawn = true; p.sx = sx; p.sy = sy; p.level = lvl;
        }
    }
}

// =========================================================================
// One frame
// =========================================================================

static void renderFrame(uint32_t now) {
    nDirty = 0;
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

// =========================================================================
// Overlays, buttons (outside the fan, drawn straight to the screen)
// =========================================================================
struct Button { int x, y, w, h; };
static constexpr Button BTN_SOUND = {2,   204, 44, 32};
static constexpr Button BTN_TRAIL = {50,  204, 44, 32};
static constexpr Button BTN_RANGE = {226, 204, 44, 32};
static constexpr Button BTN_MENU  = {274, 204, 44, 32};

static bool hit(const Button& b, int x, int y, int m = 6) {
    return x >= b.x - m && x < b.x + b.w + m && y >= b.y - m && y < b.y + b.h + m;
}

static void drawButton(const Button& b, const char* label, uint16_t c, bool lit) {
    uint16_t fill = style == STYLE_TACTICAL ? TH->tagFill : TH->pal[P_BLACK];
    tft.fillRect(b.x, b.y, b.w, b.h, fill);
    tft.drawRect(b.x, b.y, b.w, b.h, c);
    if (style == STYLE_TACTICAL) {
        tft.fillRect(b.x, b.y, 9, 2, lit ? TFT_WHITE : c);          // HUD "tab"
    } else {
        tft.drawRect(b.x + 2, b.y + 2, b.w - 4, b.h - 4, tft.alphaBlend(100, c, 0));
    }
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(c, fill);
    tft.drawString(label, b.x + b.w / 2, b.y + b.h / 2 + 1, 2);
}

static void drawButtons() {
    drawButton(BTN_SOUND, muted ? "MUTE" : "SND", muted ? TH->alert : TH->accent, !muted);
    drawButton(BTN_TRAIL, "TRL", trailsOn ? TH->accent : TH->dim, trailsOn);
    char s[12];
    snprintf(s, sizeof s, "RNG%ld", (long)(rangeMm / 1000));
    drawButton(BTN_RANGE, s, TH->accent, true);
    drawButton(BTN_MENU, "MENU", TH->warn, false);
}

static void drawText(const char* s, int x, int y, uint8_t datum, int font, uint16_t fg, int pad) {
    tft.setTextDatum(datum);
    tft.setTextColor(fg, TH->pal[P_BLACK]);
    tft.setTextPadding(pad);
    tft.drawString(s, x, y, font);
    tft.setTextPadding(0);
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

static int lastTopMode = -1;   // 0 = idle, 1 = track, 2 = alert

static void drawOverlays(uint32_t now) {
    char a[40], b[48];
    uint16_t bgc = TH->pal[P_BLACK];
    bool phos = style == STYLE_PHOSPHOR;

    // ---- Top-left: alert box, or the primary track, or idle.
    int mode = (primary >= 0 && tracks[primary].alert) ? 2 : (primary >= 0 ? 1 : 0);
    if (mode != lastTopMode) { tft.fillRect(0, 0, 150, 46, bgc); lastTopMode = mode; }
    if (mode == 2) {
        const Track& t = tracks[primary];
        bool on = (now / 250) % 2 == 0;
        uint16_t fill = on ? rgb(70, 0, 0) : bgc;
        tft.fillRect(2, 2, 146, 42, fill);
        tft.drawRect(2, 2, 146, 42, TH->alert);
        tft.drawRect(3, 3, 144, 40, TH->alert);
        tft.setTextDatum(TL_DATUM);
        tft.setTextColor(TH->alert, fill);
        tft.drawString(phos ? "PROXIMITY  ALERT" : "PROXIMITY ALERT", 7, 6, 2);
        if (t.cpaOk && t.dist >= cpaMm) snprintf(a, sizeof a, "T%02u CPA %.1fm IN %.1fs", (unsigned)t.id, t.dcpa / 1000.0f, t.tcpa);
        else                            snprintf(a, sizeof a, "T%02u INSIDE %.1fm", (unsigned)t.id, cpaMm / 1000.0f);
        tft.setTextColor(rgb(255, 150, 150), fill);
        tft.drawString(a, 7, 23, 1);
        snprintf(b, sizeof b, "RNG %.2fm BRG %+.0f", t.dist / 1000.0f, t.brg);
        tft.drawString(b, 7, 33, 1);
    } else if (mode == 1) {
        const Track& t = tracks[primary];
        snprintf(a, sizeof a, "%.2f m", t.dist / 1000.0f);
        drawText(a, 4, 2, TL_DATUM, 4, phos ? TH->text : TFT_WHITE, 96);
        snprintf(a, sizeof a, "T%02u", (unsigned)t.id);
        drawText(a, 104, 4, TL_DATUM, 2, TH->trk[primary], 40);
        if (t.speed > ARROW_MIN) snprintf(b, sizeof b, "BRG %+04.0f  HDG %03.0f", t.brg, t.hdg);
        else                     snprintf(b, sizeof b, "BRG %+04.0f  HDG ---", t.brg);
        drawText(b, 4, 28, TL_DATUM, 1, TH->text, 144);
        const char* mv = t.vRad < -10 ? "CLOSING" : (t.vRad > 10 ? "OPENING" : "HOLDING");
        snprintf(b, sizeof b, "SPD %.1f m/s  %s", t.speed / 1000.0f, mv);
        drawText(b, 4, 37, TL_DATUM, 1, TH->dim, 144);
    } else {
        drawText("--.-- m", 4, 2, TL_DATUM, 4, TH->dim, 96);
        drawText(linkOk ? (beyondCount ? "CONTACT BEYOND RANGE" : "SEARCHING...") : "NO LINK",
                 4, 28, TL_DATUM, 1, linkOk ? TH->dim : TH->alert, 144);
        drawText("", 4, 37, TL_DATUM, 1, TH->dim, 144);
    }

    // ---- Top-right: system status.
    int n = 0;
    for (auto& t : tracks) n += (t.state == T_LIVE && t.shown);
    if (linkOk) snprintf(a, sizeof a, "TRK %d  LINK %luHz", n, (unsigned long)pktsPerSec);
    else        snprintf(a, sizeof a, "TRK -  NO LINK");
    drawText(a, W - 3, 2, TR_DATUM, 1, linkOk ? TH->text : TH->alert, 120);
    snprintf(b, sizeof b, "BAT %d%%  %.2fV", battPercent(battV), battV);
    uint16_t bc = battV < BATT_LOW_V ? TH->alert : (battPercent(battV) < 30 ? TH->warn : TH->ok);
    drawText(b, W - 3, 12, TR_DATUM, 1, bc, 120);
    if (beyondCount) snprintf(b, sizeof b, "+%d BEYOND %ldm", beyondCount, (long)(rangeMm / 1000));
    else             snprintf(b, sizeof b, "CPA ALERT %.2fm", cpaMm / 1000.0f);
    drawText(b, W - 3, 22, TR_DATUM, 1, beyondCount ? TH->warn : TH->dim, 120);
    snprintf(b, sizeof b, "%s", phos ? "MODE PHOSPHOR" : "MODE TACTICAL");
    drawText(b, W - 3, 32, TR_DATUM, 1, TH->dim, 120);
}

// Repaint everything (style / range change, link change, after the menu).
static void repaintAll() {
    bg.pushSprite(0, 0);
    memset(prv, 0, sizeof prv);                 // nothing on screen yet
    for (auto& tr : trails) for (auto& p : tr.pts) p.drawn = false;
    drawButtons();
    lastTopMode = -1;
    lastOverlayMs = 0;
}

// =========================================================================
// LED, backlight, sound
// =========================================================================
static void ledWrite(uint8_t r, uint8_t g, uint8_t b) {
    static int lr = -1, lg = -1, lb = -1;
    if (!ledOn) r = g = b = 0;
    if (r != lr) { ledcWrite(CH_LED_R, 255 - r); lr = r; }   // active LOW
    if (g != lg) { ledcWrite(CH_LED_G, 255 - g); lg = g; }
    if (b != lb) { ledcWrite(CH_LED_B, 255 - b); lb = b; }
}

static void updateLed(uint32_t now) {
    if (!linkOk)            ledWrite(0, 0, (now / 1000) % 2 ? 0 : 40);            // blue blink
    else if (alertActive)   ledWrite((now / 125) % 2 ? 255 : 0, 0, 0);            // red flash 4 Hz
    else if (primary >= 0)  ledWrite(0, 40, 0);                                   // tracking
    else {                                                                         // idle breathe
        float ph = (now % 3000) / 3000.0f;
        ledWrite(0, (uint8_t)(4 + 30 * (0.5f - 0.5f * cosf(ph * 2 * PI))), 0);
    }
}

static void setBacklight(uint8_t pct) {
    ledcWrite(CH_BL, (uint32_t)pct * 255 / 100);
}

static void setAmp(bool on) { digitalWrite(AMP_EN, on ? LOW : HIGH); }

// ---- Sonar pings ---------------------------------------------------------------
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

static void updatePings(uint32_t now) {
    if (beeping && (int32_t)(now - beepOffMs) >= 0) beepOff();
    if (primary < 0) { hadTarget = false; if (beeping) beepOff(); return; }
    float distM = tracks[primary].dist / 1000.0f;
    uint32_t interval = alertActive ? 120 : (uint32_t)lerpClamped(distM, PING_NEAR_M, PING_FAR_M, PING_NEAR_MS, PING_FAR_MS);
    if (!hadTarget || now - lastPingMs >= interval) {
        hadTarget = true;
        lastPingMs = now;
        pingsTotal++;
        blip.active = true; blip.startMs = now; blip.slot = primary;
        if (!muted) {
            uint32_t hz = alertActive ? 1800 : (uint32_t)lerpClamped(distM, PING_NEAR_M, PING_FAR_M, PITCH_NEAR_HZ, PITCH_FAR_HZ);
            ledcWriteTone(PING_LEDC_CH, hz);
            beeping = true;
            beepOffMs = now + min(BEEP_MAX_MS, interval / 3);
        }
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

static void nextRange() {
    rangeMm = kRanges[(rangeIndex() + 1) % N_RANGES];
    prefs.putInt("range", (int)rangeMm);
    drawBackground();
    repaintAll();
    Serial.printf("[cyd] range %ld m\n", (long)(rangeMm / 1000));
}

static void toggleTrails() {
    trailsOn = !trailsOn;
    prefs.putBool("trails", trailsOn);
    drawButtons();
    Serial.printf("[cyd] trails %s\n", trailsOn ? "ON" : "OFF");
}

static void toggleSound() {
    muted = !muted;
    if (muted && beeping) beepOff();
    prefs.putBool("muted", muted);
    setAmp(!muted);
    drawButtons();
    Serial.printf("[cyd] sound %s\n", muted ? "MUTED" : "ON");
}

static void toggleStyle() {
    setStyle(style == STYLE_TACTICAL ? STYLE_PHOSPHOR : STYLE_TACTICAL);
    drawBackground();
    tft.fillScreen(TH->pal[P_BLACK]);
    repaintAll();
    Serial.printf("[cyd] style %s\n", style == STYLE_TACTICAL ? "TACTICAL" : "PHOSPHOR");
}

// =========================================================================
// Menu (full screen)
// =========================================================================
static constexpr int MENU_COLS = 2, MENU_ROWS = 3;
static constexpr int MB_W = 150, MB_H = 56, MB_X0 = 8, MB_Y0 = 34, MB_GX = 156, MB_GY = 66;
enum : int { M_STYLE = 0, M_CPA, M_BRIGHT, M_LED, M_ZONES, M_BACK };

static void menuButton(int idx, const char* top, const char* val, uint16_t c) {
    int x = MB_X0 + (idx % MENU_COLS) * MB_GX, y = MB_Y0 + (idx / MENU_COLS) * MB_GY;
    uint16_t fill = style == STYLE_TACTICAL ? TH->tagFill : TH->pal[P_BLACK];
    tft.fillRect(x, y, MB_W, MB_H, fill);
    tft.drawRect(x, y, MB_W, MB_H, c);
    tft.drawRect(x + 1, y + 1, MB_W - 2, MB_H - 2, c);
    tft.setTextColor(c, fill);
    tft.setTextDatum(TL_DATUM);
    tft.drawString(top, x + 8, y + 7, 1);
    tft.setTextDatum(ML_DATUM);
    tft.drawString(val, x + 8, y + 36, 4);
}

static void drawMenu() {
    tft.fillScreen(TH->pal[P_BLACK]);
    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(TH->accent, TH->pal[P_BLACK]);
    tft.drawString("SYSTEM MENU", 8, 8, 2);
    tft.drawFastHLine(8, 26, W - 16, TH->dim);
    char s[16];
    menuButton(M_STYLE, "DISPLAY STYLE", style == STYLE_TACTICAL ? "TACTICAL" : "PHOSPHOR", TH->accent);
    snprintf(s, sizeof s, "%.2f m", cpaMm / 1000.0f);
    menuButton(M_CPA, "CPA ALERT DISTANCE", s, TH->warn);
    snprintf(s, sizeof s, "%u %%", brightPct);
    menuButton(M_BRIGHT, "SCREEN BRIGHTNESS", s, TH->accent);
    menuButton(M_LED, "RGB STATUS LED", ledOn ? "ON" : "OFF", TH->accent);
    menuButton(M_ZONES, "ZONES", "in 7b", TH->dim);
    menuButton(M_BACK, "", "BACK", TH->ok);
}

static void openMenu()  { menuOpen = true; drawMenu(); }
static void closeMenu() { menuOpen = false; drawBackground(); tft.fillScreen(TH->pal[P_BLACK]); repaintAll(); }

static void menuTap(int x, int y) {
    int col = (x - MB_X0) / MB_GX, row = (y - MB_Y0) / MB_GY;
    if (x < MB_X0 || y < MB_Y0 || col >= MENU_COLS || row >= MENU_ROWS) return;
    int idx = row * MENU_COLS + col;
    switch (idx) {
        case M_STYLE:  setStyle(style == STYLE_TACTICAL ? STYLE_PHOSPHOR : STYLE_TACTICAL); break;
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
        case M_LED:    ledOn = !ledOn; prefs.putBool("led", ledOn); break;
        case M_ZONES:  return;
        case M_BACK:   closeMenu(); return;
    }
    drawMenu();
}

// =========================================================================
// Input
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
        if (menuOpen)                 menuTap(x, y);
        else if (hit(BTN_SOUND, x, y)) toggleSound();
        else if (hit(BTN_TRAIL, x, y)) toggleTrails();
        else if (hit(BTN_RANGE, x, y)) nextRange();
        else if (hit(BTN_MENU, x, y))  openMenu();
    }
    wasDown = down;
}

static void printHelp() {
    Serial.println("[cyd] keys: r range  t trails  s sound  v style  ? help");
}

static void handleSerial() {
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (menuOpen) { if (c == 'm') closeMenu(); continue; }
        if (c == 'r') nextRange();
        if (c == 't') toggleTrails();
        if (c == 's') toggleSound();
        if (c == 'v') toggleStyle();
        if (c == '?') printHelp();
    }
}

// =========================================================================
// Boot self-test
// =========================================================================
static bool bootLine(int y, const char* item, const char* detail, bool ok) {
    uint16_t bgc = TH->pal[P_BLACK];
    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(TH->dim, bgc);
    tft.drawString(">", 8, y, 1);
    tft.setTextColor(TH->text, bgc);
    tft.drawString(item, 20, y, 1);
    tft.setTextColor(TH->dim, bgc);
    tft.drawString(detail, 86, y, 1);
    for (int x = 230; x < 280; x += 6) {                    // "......" animation
        tft.drawString(".", x, y, 1);
        delay(12);
        if (ts.touched()) return false;
    }
    tft.setTextColor(ok ? TH->ok : TH->alert, bgc);
    tft.drawString(ok ? "OK" : "FAIL", 286, y, 1);
    return true;
}

static void bootSequence(bool espOk) {
    uint16_t bgc = TH->pal[P_BLACK];
    tft.fillScreen(bgc);
    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(TH->accent, bgc);
    tft.drawString("MMWAVE TRACKER  //  DISPLAY UNIT", 8, 8, 2);
    tft.drawFastHLine(8, 27, W - 16, TH->dim);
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
    go = go && bootLine(y, "TRACKER", "KALMAN CV x3", true);          y += 14;
    snprintf(d, sizeof d, "CPA %.2fm  RNG %ldm", cpaMm / 1000.0f, (long)(rangeMm / 1000));
    go = go && bootLine(y, "ALERTS", d, true);                        y += 14;
    go = go && bootLine(y, "AUDIO", muted ? "MUTED" : "AMP ON", true); y += 20;
    if (go) {
        tft.setTextDatum(MC_DATUM);
        tft.setTextColor(TH->ok, bgc);
        tft.drawString("RADAR ONLINE", CX, y + 14, 4);
        uint32_t t0 = millis();
        while (millis() - t0 < 600 && !ts.touched()) delay(10);
    }
    // Scan-line wipe into the radar screen.
    for (int yy = 0; yy < H; yy += 16) {
        bg.pushSprite(0, yy, 0, yy, W, min(16, H - yy));
        if (yy + 16 < H) tft.drawFastHLine(0, yy + 16, W, TH->accent);
        delay(8);
    }
    while (ts.touched()) delay(10);                         // don't turn the skip-tap into a button press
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
    Serial.println("=== Display unit: Phase 7a (tracker + tactical/phosphor display) ===");
    Serial.printf("[cyd] driver %s, SPI %d MHz\n", CYD_DRIVER_NAME, (int)(SPI_FREQUENCY / 1000000));

    // Saved settings.
    prefs.begin("radar", false);
    muted     = prefs.getBool("muted", false);
    trailsOn  = prefs.getBool("trails", false);
    ledOn     = prefs.getBool("led", true);
    brightPct = prefs.getUChar("bright", 100);
    style     = prefs.getUChar("style", STYLE_TACTICAL) ? STYLE_PHOSPHOR : STYLE_TACTICAL;
    TH        = &kThemes[style];
    rangeMm   = prefs.getInt("range", 6000);
    bool ok = false;
    for (int i = 0; i < N_RANGES; i++) ok |= (kRanges[i] == rangeMm);
    if (!ok) rangeMm = 6000;
    cpaMm = prefs.getInt("cpa", 750);
    ok = false;
    for (int i = 0; i < N_CPA; i++) ok |= (kCpaOpts[i] == cpaMm);
    if (!ok) cpaMm = 750;

    // Speaker, amp, LEDs.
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
    ledcSetup(CH_BL, 5000, 8);                      // backlight PWM (after tft.init)
    ledcAttachPin(BACKLIGHT, CH_BL);
    setBacklight(brightPct);
    tft.fillScreen(TH->pal[P_BLACK]);

    bg.setColorDepth(4);
    if (!bg.createSprite(W, H)) {
        Serial.println("[cyd] FATAL: could not allocate background sprite");
        tft.drawString("sprite alloc failed", 10, 10, 2);
        while (true) delay(1000);
    }
    bg.createPalette(kThemes[0].pal, P_COUNT);
    comp.setColorDepth(16);
    if (!comp.createSprite(COMP_MAX, COMP_MAX)) {
        Serial.println("[cyd] FATAL: could not allocate compose sprite");
        tft.drawString("compose alloc failed", 10, 10, 2);
        while (true) delay(1000);
    }
    makeTrailColors();
    drawBackground();

    touchSpi.begin(TOUCH_CLK, TOUCH_MISO, TOUCH_MOSI, TOUCH_CS);
    ts.begin(touchSpi);
    ts.setRotation(1);

    bool espOk = setupEspNow();
    Serial.printf("[cyd] MAC %s  ESP-NOW %s  free heap %u  style %s  range %ld m  cpa %.2f m\n",
                  WiFi.macAddress().c_str(), espOk ? "ready" : "INIT FAILED",
                  (unsigned)ESP.getFreeHeap(), style ? "PHOSPHOR" : "TACTICAL",
                  (long)(rangeMm / 1000), cpaMm / 1000.0f);
    printHelp();

    bootSequence(espOk);
    repaintAll();
}

void loop() {
    uint32_t now = millis();

    // 1) Newest packet -> tracker.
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

    // 2) Link state.
    uint32_t lastRx = lastRxMs;
    linkOk = rxCount > 0 && (int32_t)(now - lastRx) < (int32_t)radarlink::LINK_TIMEOUT_MS;
    if (!linkOk) for (auto& t : tracks) if (t.state == T_LIVE) { t.state = T_NONE; }
    if (linkOk != linkWasOk) {
        linkWasOk = linkOk;
        Serial.printf("[cyd] link %s\n", linkOk ? "UP" : "LOST");
        lastOverlayMs = 0;
    }

    // 3) Input.
    handleTouch();
    handleSerial();

    // 4) Tracks, alerts, pings, LED.
    updateTracks(now);
    updatePings(now);
    updateLed(now);

    if (!menuOpen) {
        // 5) Radar picture at ~30 fps.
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
        // 6) Text 5x/s (the alert box flashes at 4 Hz, so redraw it faster).
        if (now - lastOverlayMs >= (alertActive ? 60u : OVERLAY_MS)) {
            lastOverlayMs = now;
            drawOverlays(now);
        }
    }

    if (now - lastBattMs >= BATT_MS) { lastBattMs = now; updateBattery(); }

    // 7) Stats once per second.
    if (now - lastStatsMs >= STATS_MS) {
        lastStatsMs = now;
        pktsPerSec = rxCount - countAtLast;  countAtLast = rxCount;
        fps = frames - framesAtLast;         framesAtLast = frames;
        pingRate = pingsTotal - pingsAtLast; pingsAtLast = pingsTotal;
        uint32_t drawAvg = drawCalls ? drawUsSum / drawCalls : 0;
        uint32_t patchAvg = drawCalls ? patchesSum / drawCalls : 0;
        Serial.printf("[cyd] link %s pkts/s=%lu lost=%lu fps=%lu draw=%lu/%luus patches=%lu %s",
                      linkOk ? "OK" : "LOST", (unsigned long)pktsPerSec, (unsigned long)lostTotal,
                      (unsigned long)fps, (unsigned long)drawAvg, (unsigned long)drawUsMax,
                      (unsigned long)patchAvg, style ? "PHOS" : "TAC");
        drawUsSum = drawUsMax = drawCalls = patchesSum = 0;
        for (int i = 0; i < radarlink::MAX_TARGETS; i++) {
            const Track& t = tracks[i];
            if (t.state == T_NONE) continue;
            Serial.printf(" | T%02u %s %.2fm brg%+.0f hdg%03.0f %.2fm/s", (unsigned)t.id,
                          t.state == T_LIVE ? (t.alert ? "ALERT" : "live") : "ghost",
                          t.dist / 1000.0f, t.brg, t.hdg, t.speed / 1000.0f);
            if (t.cpaOk) Serial.printf(" cpa%.2fm/%.1fs", t.dcpa / 1000.0f, t.tcpa);
        }
        Serial.printf(" bat=%.2fV\n", battV);
    }
    delay(1);
}
