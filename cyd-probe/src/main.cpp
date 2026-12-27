// =========================================================================
// DISPLAY UNIT — panel probe  (CYD, PlatformIO env: cyd_probe)
//
// Draws only big, simple shapes so a photo shows exactly how this panel
// maps colours and coordinates. Press BOOT to go to the next step.
// The serial monitor prints what each step SHOULD look like.
// =========================================================================
#include <Arduino.h>
#include <TFT_eSPI.h>

static constexpr int BOOT_BTN = 0;
static constexpr int LED_R = 4, LED_G = 16, LED_B = 17;

TFT_eSPI tft;
static int step = 0;
static constexpr int NUM_STEPS = 7;

static void corners(int w, int h) {
    const int s = 60;
    tft.fillScreen(TFT_BLACK);
    tft.fillRect(0,     0,     s, s, TFT_RED);     // top-left
    tft.fillRect(w - s, 0,     s, s, TFT_GREEN);   // top-right
    tft.fillRect(0,     h - s, s, s, TFT_BLUE);    // bottom-left
    tft.fillRect(w - s, h - s, s, s, TFT_WHITE);   // bottom-right
    tft.drawFastHLine(0, h / 2, w, TFT_YELLOW);    // horizontal centre line
    tft.drawFastVLine(w / 2, 0, h, TFT_MAGENTA);   // vertical centre line
    tft.drawRect(0, 0, w, h, TFT_CYAN);            // 1-px border round the edge
}

static void showStep() {
    const char* expect = "";
    switch (step) {
        case 0: tft.setRotation(0); tft.fillScreen(TFT_RED);
                expect = "PORTRAIT fill: whole screen solid RED, edge to edge"; break;
        case 1: tft.setRotation(1); tft.fillScreen(TFT_GREEN);
                expect = "LANDSCAPE fill: whole screen solid GREEN, edge to edge"; break;
        case 2: tft.setRotation(1); tft.fillScreen(TFT_BLUE);
                expect = "LANDSCAPE fill: whole screen solid BLUE"; break;
        case 3: tft.setRotation(1); tft.fillScreen(TFT_WHITE);
                expect = "LANDSCAPE fill: whole screen solid WHITE"; break;
        case 4: tft.setRotation(1); tft.fillScreen(TFT_BLACK);
                expect = "LANDSCAPE fill: whole screen solid BLACK"; break;
        case 5: tft.setRotation(1); corners(tft.width(), tft.height());
                expect = "LANDSCAPE corners (USB-C on the RIGHT): RED top-left, GREEN top-right, "
                         "BLUE bottom-left, WHITE bottom-right, yellow H line, magenta V line, cyan border"; break;
        case 6: tft.setRotation(0); corners(tft.width(), tft.height());
                expect = "PORTRAIT corners (hold board with USB-C at the BOTTOM): RED top-left, GREEN top-right, "
                         "BLUE bottom-left, WHITE bottom-right"; break;
    }
    Serial.printf("\n[probe] STEP %d/%d  (%dx%d)\n[probe] expect: %s\n",
                  step + 1, NUM_STEPS, tft.width(), tft.height(), expect);
}

void setup() {
    Serial.begin(115200);
    delay(300);
    Serial.println("\n=== CYD panel probe ===  press BOOT for next step");
    pinMode(LED_R, OUTPUT); digitalWrite(LED_R, HIGH);
    pinMode(LED_G, OUTPUT); digitalWrite(LED_G, HIGH);
    pinMode(LED_B, OUTPUT); digitalWrite(LED_B, HIGH);
    pinMode(BOOT_BTN, INPUT_PULLUP);

    tft.init();
    tft.invertDisplay(false);
    showStep();
}

void loop() {
    static bool last = HIGH;
    static uint32_t edge = 0;
    bool now = digitalRead(BOOT_BTN);
    if (now != last && millis() - edge > 40) {
        edge = millis();
        last = now;
        if (now == LOW) {
            step = (step + 1) % NUM_STEPS;
            showStep();
        }
    }
    delay(5);
}
