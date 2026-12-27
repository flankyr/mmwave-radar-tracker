// =========================================================================
// DISPLAY UNIT — Phase 2: CYD display + touch diagnostic
// Board: ESP32-2432S028R CYD, USB-C batch (PlatformIO env: cyd_ili9341 etc.)
//
// What you should see (landscape, 320x240):
//   top bar     "TL" left, driver name centre, "TR" right
//   5 bars      RED  GREEN  BLUE  WHITE  BLACK  (label printed in each bar)
//   cfg line    current colour setting; press BOOT to try the next one
//   ID line     what the display controller answered when asked its ID
//   touch box   tap/drag: a dot should appear under your finger
//   raw lines   raw touch numbers + running min/max (for calibration)
//   bottom      "BL" left, "BR" right
//
// How to read it
//   * Bars match their labels, WHITE bar is white  -> colour cfg is right
//   * WHITE bar black and BLACK bar white          -> needs inversion
//   * RED and BLUE swapped                         -> needs BGR swap
//   * TL/TR/BL/BR in wrong corners or mirrored text -> orientation fix
//     (we set that in Phase 5; just report it)
//   * Blank / static / shifted image               -> try another env
//
// Serial (115200) prints the same info plus this board's Wi-Fi MAC.
// =========================================================================
#include <Arduino.h>
#include <SPI.h>
#include <WiFi.h>
#include <TFT_eSPI.h>
#include <XPT2046_Touchscreen.h>

#ifndef CYD_DRIVER_NAME
#define CYD_DRIVER_NAME "unknown"
#endif

// ---- CYD pins (touch is on its own SPI bus) ------------------------------
static constexpr int TOUCH_CLK  = 25;
static constexpr int TOUCH_MOSI = 32;
static constexpr int TOUCH_MISO = 39;
static constexpr int TOUCH_CS   = 33;
static constexpr int TOUCH_IRQ  = 36;
static constexpr int BOOT_BTN   = 0;
static constexpr int LED_R = 4, LED_G = 16, LED_B = 17;   // active LOW
static constexpr int SPEAKER    = 26;

// ---- Landscape rotation + the MADCTL byte TFT_eSPI writes for it ---------
// (values copied from TFT_eSPI 2.5.43 rotation tables, so the BGR toggle
//  below only flips the colour-order bit and changes nothing else)
#if defined(ST7789_DRIVER)
static constexpr uint8_t LANDSCAPE_ROT = 1;
static constexpr uint8_t BASE_MADCTL   = TFT_MAD_MX | TFT_MAD_MV | TFT_MAD_COLOR_ORDER;
#elif defined(ILI9342_DRIVER)
static constexpr uint8_t LANDSCAPE_ROT = 0;   // panel is natively 320x240
static constexpr uint8_t BASE_MADCTL   = TFT_MAD_MX | TFT_MAD_COLOR_ORDER;
#else  // ILI9341 / ILI9341_2
static constexpr uint8_t LANDSCAPE_ROT = 1;
static constexpr uint8_t BASE_MADCTL   = TFT_MAD_MV | TFT_MAD_COLOR_ORDER;
#endif

// ---- Touch raw-to-screen mapping (rough; we calibrate later) -------------
static constexpr int RAW_X_MIN = 312, RAW_X_MAX = 3705;   // measured 2026-10-30
static constexpr int RAW_Y_MIN = 571, RAW_Y_MAX = 3649;

// ---- Layout --------------------------------------------------------------
static constexpr int W = 320, H = 240;
static constexpr int BAR_Y = 20, BAR_H = 50;
static constexpr int CFG_Y = 76;
static constexpr int ID_Y  = 96;
static constexpr int BOX_X = 4, BOX_Y = 108, BOX_W = W - 8, BOX_H = 92;
static constexpr int RAW_Y = 204, MINMAX_Y = 216, BOTTOM_Y = 230;

TFT_eSPI tft;
SPIClass touchSpi(VSPI);
XPT2046_Touchscreen ts(TOUCH_CS, TOUCH_IRQ);

static uint8_t colourCfg = 0;            // bit0 = invert, bit1 = BGR swap
static uint8_t idD3[3] = {0}, id04[3] = {0};
static int rawMinX = 4095, rawMaxX = 0, rawMinY = 4095, rawMaxY = 0;
static uint32_t lastTouchDrawMs = 0;

// -------------------------------------------------------------------------
static void readDisplayId() {
    // Best effort. ILI934x answers 0xD3 with 00 93 41 (or 93 42);
    // ST7789 answers 0x04 with 85 85 52. All 00 or FF = no answer.
    for (uint8_t i = 0; i < 3; i++) idD3[i] = tft.readcommand8(0xD3, i + 1);
    for (uint8_t i = 0; i < 3; i++) id04[i] = tft.readcommand8(0x04, i + 1);
}

static void applyColourCfg() {
    bool invert = colourCfg & 0x01;
    bool swap   = colourCfg & 0x02;
    tft.invertDisplay(invert);
    tft.writecommand(TFT_MADCTL);
    tft.writedata(BASE_MADCTL ^ (swap ? TFT_MAD_BGR : 0));
}

static void drawBar(int i, uint16_t fill, uint16_t text, const char* label) {
    const int bw = W / 5;
    int x = i * bw;
    tft.fillRect(x, BAR_Y, bw, BAR_H, fill);
    tft.drawRect(x, BAR_Y, bw, BAR_H, TFT_DARKGREY);
    tft.setTextColor(text, fill);
    tft.setTextDatum(MC_DATUM);
    tft.drawString(label, x + bw / 2, BAR_Y + BAR_H / 2, 2);
}

static void drawTouchBox() {
    tft.fillRect(BOX_X, BOX_Y, BOX_W, BOX_H, 0x2104);   // very dark grey
    tft.drawRect(BOX_X, BOX_Y, BOX_W, BOX_H, TFT_LIGHTGREY);
    tft.setTextColor(TFT_LIGHTGREY, 0x2104);
    tft.setTextDatum(MC_DATUM);
    tft.drawString("touch / drag here", BOX_X + BOX_W / 2, BOX_Y + BOX_H / 2, 2);
}

static void drawRawLines(int rx, int ry, int rz) {
    char buf[64];
    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.fillRect(0, RAW_Y, W, 22, TFT_BLACK);
    snprintf(buf, sizeof buf, "raw x=%4d y=%4d z=%4d", rx, ry, rz);
    tft.drawString(buf, 4, RAW_Y, 1);
    snprintf(buf, sizeof buf, "min/max  x %4d-%4d   y %4d-%4d", rawMinX, rawMaxX, rawMinY, rawMaxY);
    tft.drawString(buf, 4, MINMAX_Y, 1);
}

static void drawScreen() {
    tft.fillScreen(TFT_BLACK);

    // Top bar with corner markers
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.setTextDatum(TL_DATUM);  tft.drawString("TL", 2, 2, 2);
    tft.setTextDatum(TR_DATUM);  tft.drawString("TR", W - 2, 2, 2);
    tft.setTextDatum(TC_DATUM);
    tft.drawString("CYD test - " CYD_DRIVER_NAME, W / 2, 2, 2);

    // Colour bars
    drawBar(0, TFT_RED,   TFT_BLACK, "RED");
    drawBar(1, TFT_GREEN, TFT_BLACK, "GREEN");
    drawBar(2, TFT_BLUE,  TFT_WHITE, "BLUE");
    drawBar(3, TFT_WHITE, TFT_BLACK, "WHITE");
    drawBar(4, TFT_BLACK, TFT_WHITE, "BLACK");

    // Colour config line
    char buf[80];
    snprintf(buf, sizeof buf, "cfg %u/4  invert=%s  BGR-swap=%s",
             colourCfg + 1, (colourCfg & 1) ? "ON" : "OFF", (colourCfg & 2) ? "ON" : "OFF");
    tft.setTextColor(TFT_YELLOW, TFT_BLACK);
    tft.setTextDatum(TL_DATUM);
    tft.drawString(buf, 4, CFG_Y, 2);

    // Controller ID
    snprintf(buf, sizeof buf, "ID read disabled (0xD9 trick breaks this panel)");
    tft.setTextColor(TFT_CYAN, TFT_BLACK);
    tft.drawString(buf, 4, ID_Y, 1);

    drawTouchBox();
    drawRawLines(0, 0, 0);

    // Bottom corners + hint
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.setTextDatum(BL_DATUM);  tft.drawString("BL", 2, H - 1, 2);
    tft.setTextDatum(BR_DATUM);  tft.drawString("BR", W - 2, H - 1, 2);
    tft.setTextDatum(BC_DATUM);
    tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    tft.drawString("BOOT = next colour cfg", W / 2, H - 1, 1);

    Serial.printf("[cyd] %s\n", buf);
    Serial.printf("[cyd] colour cfg %u/4: invert=%s BGR-swap=%s\n", colourCfg + 1,
                  (colourCfg & 1) ? "ON" : "OFF", (colourCfg & 2) ? "ON" : "OFF");
}

static void handleTouch() {
    if (!ts.touched()) return;
    TS_Point p = ts.getPoint();
    rawMinX = min(rawMinX, (int)p.x);  rawMaxX = max(rawMaxX, (int)p.x);
    rawMinY = min(rawMinY, (int)p.y);  rawMaxY = max(rawMaxY, (int)p.y);

    int sx = constrain(map(p.x, RAW_X_MIN, RAW_X_MAX, 0, W - 1), 0, W - 1);
    int sy = constrain(map(p.y, RAW_Y_MIN, RAW_Y_MAX, 0, H - 1), 0, H - 1);

    // Only paint inside the touch box so the test pattern stays readable.
    if (sx > BOX_X + 2 && sx < BOX_X + BOX_W - 3 && sy > BOX_Y + 2 && sy < BOX_Y + BOX_H - 3)
        tft.fillCircle(sx, sy, 2, TFT_GREEN);

    uint32_t now = millis();
    if (now - lastTouchDrawMs > 60) {          // limit text redraws (~16 Hz)
        lastTouchDrawMs = now;
        drawRawLines(p.x, p.y, p.z);
        Serial.printf("[touch] raw x=%d y=%d z=%d -> screen %d,%d\n", p.x, p.y, p.z, sx, sy);
    }
}

static void handleBootButton() {
    static bool     lastLevel = HIGH;
    static uint32_t lastEdge  = 0;
    bool level = digitalRead(BOOT_BTN);
    if (level != lastLevel && millis() - lastEdge > 40) {
        lastEdge  = millis();
        lastLevel = level;
        if (level == LOW) {                         // pressed
            colourCfg = (colourCfg + 1) % 4;
            applyColourCfg();
            drawScreen();
        }
    }
}

void setup() {
    Serial.begin(115200);
    delay(300);
    Serial.println();
    Serial.println("=== Display unit: Phase 2 (CYD diagnostic) ===");

    // Quiet the extras: RGB LED off (active LOW), speaker input held low.
    pinMode(LED_R, OUTPUT); digitalWrite(LED_R, HIGH);
    pinMode(LED_G, OUTPUT); digitalWrite(LED_G, HIGH);
    pinMode(LED_B, OUTPUT); digitalWrite(LED_B, HIGH);
    pinMode(SPEAKER, OUTPUT); digitalWrite(SPEAKER, LOW);
    pinMode(BOOT_BTN, INPUT_PULLUP);

    WiFi.mode(WIFI_STA);
    Serial.printf("[cyd] Wi-Fi STA MAC: %s   <-- copy this for Phase 4\n",
                  WiFi.macAddress().c_str());
    Serial.printf("[cyd] driver build: %s\n", CYD_DRIVER_NAME);

    tft.init();
#ifdef SPI_18BIT_DRIVER
    // This panel ignores the 16-bit pixel format the ILI9341 init asks for
    // and stays at 18-bit (3 bytes per pixel). Set 18-bit explicitly so the
    // panel and TFT_eSPI (which now sends 3 bytes per pixel) agree.
    tft.writecommand(0x3A);      // COLMOD: interface pixel format
    tft.writedata(0x66);         // 18 bits per pixel
    Serial.println("[cyd] pixel format: 18-bit (COLMOD 0x66)");
#endif
    tft.setRotation(LANDSCAPE_ROT);
    // readDisplayId();  // DISABLED: the 0xD9 read trick scrambles this panel's settings
    applyColourCfg();
    Serial.printf("[cyd] screen %dx%d after rotation %u\n", tft.width(), tft.height(), LANDSCAPE_ROT);

    touchSpi.begin(TOUCH_CLK, TOUCH_MISO, TOUCH_MOSI, TOUCH_CS);
    ts.begin(touchSpi);
    ts.setRotation(1);

    drawScreen();
}

void loop() {
    handleBootButton();
    handleTouch();
    delay(5);
}
