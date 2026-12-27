#include "OthersMenu.h"

#include "core/display.h"
#include "core/utils.h"
#include "modules/badusb_ble/ducky_typer.h"
#include "modules/bjs_interpreter/interpreter.h"
#include "modules/others/clicker.h"
#include "modules/others/ibutton.h"
#include "modules/others/mic.h"
#include "modules/others/qrcode_menu.h"
#include "modules/others/tururururu.h"
#include "modules/others/u2f.h"
#include "modules/others/radar_app.h"
// Removed: #include "modules/others/timer.h"
extern bool readBme280(float &tempC, float &humPct, float &pressHpa);
extern bool si5351_ready;
extern bool si5351_clk0_enabled;
extern uint32_t si5351_clk0_hz;
extern void setSi5351Clk0(uint32_t freqHz, bool enable);
extern void playMax98357TestTone();
static void radarApp() {
    RadarApp::begin(RADAR_OUT_PIN, RADAR_RX_PIN, RADAR_TX_PIN, 256000);

    const int cx = 96;
    const int cy = 88;
    const int maxR = 68;
    const uint16_t bgCol    = 0x00A0;
    const uint16_t ringCol  = 0x0320;
    const uint16_t sweepCol = 0x07E0;

    float prevAngleDeg = -90.0f;
    float angleDeg = -90.0f;
    int prevBx = 0, prevBy = 0, prevBr = 0;
    bool prevBlipDrawn = false;
    bool prevMotion = false;
    int blipPulse = 0;
    unsigned long lastFrameMs = 0;
    unsigned long lastHudMs = 0;

    tft.fillScreen(TFT_BLACK);
    tft.fillCircle(cx, cy, maxR, bgCol);
    tft.drawCircle(cx, cy, maxR, ringCol);
    tft.drawCircle(cx, cy, (maxR * 2) / 3, ringCol);
    tft.drawCircle(cx, cy, maxR / 3, ringCol);
    tft.drawFastHLine(cx - maxR, cy, maxR * 2, ringCol);
    tft.drawFastVLine(cx, cy - maxR, maxR * 2, ringCol);

    while (true) {
        if (check(EscPress) || check(SelPress)) break;
        RadarApp::poll();

        const auto& st = RadarApp::tracker.status();
        unsigned long now = millis();
        if (st.motion && !prevMotion) blipPulse = 14;
        prevMotion = st.motion;

        if (now - lastFrameMs >= 40) {
            lastFrameMs = now;

            // Erase old sweep fan & old blip only (no full-circle wipe)
            for (int t = 6; t >= 0; t--) {
                float oldRad = (prevAngleDeg - t * 6.0f) * 0.0174533f;
                int ox = cx + (int)(cosf(oldRad) * maxR);
                int oy = cy + (int)(sinf(oldRad) * maxR);
                tft.drawLine(cx, cy, ox, oy, bgCol);
            }
            if (prevBlipDrawn) {
                tft.fillCircle(prevBx, prevBy, prevBr + 4, bgCol);
                prevBlipDrawn = false;
            }

            // Restore static rings & crosshairs crossed by the erase
            tft.drawCircle(cx, cy, maxR, ringCol);
            tft.drawCircle(cx, cy, (maxR * 2) / 3, ringCol);
            tft.drawCircle(cx, cy, maxR / 3, ringCol);
            tft.drawFastHLine(cx - maxR, cy, maxR * 2, ringCol);
            tft.drawFastVLine(cx, cy - maxR, maxR * 2, ringCol);

            angleDeg += 5.0f;
            if (angleDeg >= 270.0f) angleDeg -= 360.0f;

            // Draw fading phosphor trail + bright sweep
            for (int t = 6; t >= 1; t--) {
                float rad = (angleDeg - t * 6.0f) * 0.0174533f;
                uint16_t col = (t <= 2) ? sweepCol : ringCol;
                tft.drawLine(cx, cy, cx + (int)(cosf(rad) * maxR),
                             cy + (int)(sinf(rad) * maxR), col);
            }
            float radNow = angleDeg * 0.0174533f;
            tft.drawLine(cx, cy, cx + (int)(cosf(radNow) * maxR),
                         cy + (int)(sinf(radNow) * maxR), TFT_WHITE);

            if (st.motion || blipPulse > 0) {
                prevBx = cx + 22;
                prevBy = cy - 18;
                prevBr = (blipPulse > 7) ? 6 : 4;
                tft.fillCircle(prevBx, prevBy, prevBr, TFT_RED);
                tft.drawCircle(prevBx, prevBy, prevBr + 3, TFT_ORANGE);
                prevBlipDrawn = true;
                if (blipPulse > 0) blipPulse--;
            }

            prevAngleDeg = angleDeg;
        }

        if (now - lastHudMs >= 250) {
            lastHudMs = now;
            tft.fillRect(180, 24, 138, 120, TFT_BLACK);
            tft.setTextSize(1);
            tft.setTextColor(sweepCol, TFT_BLACK);
            tft.setCursor(184, 28);
            tft.println(st.motion ? "CONTACT" : "SCANNING");
            tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
            tft.setCursor(184, 48);
            tft.printf("RX:%u", (unsigned)st.uartBytes);
            tft.setCursor(184, 66);
            tft.printf("OUT:%d", st.motion ? 1 : 0);
            tft.setCursor(184, 132);
            tft.setTextColor(TFT_DARKGREY, TFT_BLACK);
            tft.print("[ESC/SEL EXIT]");
        }

        delay(5);
    }
}

        if (now - lastHudMs >= 250) {
            lastHudMs = now;
            tft.fillRect(200, 24, 118, 120, TFT_BLACK);
            tft.setTextSize(1);
            tft.setTextColor(sweepCol, TFT_BLACK);
            tft.setCursor(204, 28);
            tft.println(st.motion ? "CONTACT" : "SCANNING");
            tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
            tft.setCursor(204, 48);
            tft.printf("RX:%u", (unsigned)st.uartBytes);
            tft.setCursor(204, 66);
            tft.printf("OUT:%d", st.motion ? 1 : 0);
            tft.setCursor(204, 132);
            tft.setTextColor(TFT_DARKGREY, TFT_BLACK);
            tft.print("[ESC/SEL EXIT]");
        }

        delay(5);
    }

    if (hasSprite) scope.deleteSprite();
}
static void bme280EnvApp() {
    tft.fillScreen(TFT_BLACK);
    unsigned long lastReadMs = 0;

    while (true) {
        if (check(EscPress) || check(SelPress)) {
            break;
        }

        unsigned long now = millis();
        if (lastReadMs == 0 || (now - lastReadMs >= 1000)) {
            lastReadMs = now;
            float tempC = 0.0f, humPct = 0.0f, pressHpa = 0.0f;

            tft.fillScreen(TFT_BLACK);
            tft.fillRect(0, 0, 320, 26, TFT_DARKCYAN);
            tft.setTextColor(TFT_WHITE, TFT_DARKCYAN);
            tft.setTextSize(2);
            tft.setCursor(8, 5);
            tft.print("BME280 ENV (CH2)");

            if (readBme280(tempC, humPct, pressHpa)) {
                float tempF = tempC * 1.8f + 32.0f;

                tft.setTextColor(TFT_YELLOW, TFT_BLACK);
                tft.setTextSize(3);
                tft.setCursor(10, 38);
                tft.printf("%.1fF", tempF);

                tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
                tft.setTextSize(2);
                tft.setCursor(150, 44);
                tft.printf("(%.1fC)", tempC);

                tft.setTextColor(TFT_CYAN, TFT_BLACK);
                tft.setTextSize(2);
                tft.setCursor(10, 82);
                tft.printf("Humidity: %.1f%%", humPct);

                tft.setTextColor(TFT_GREEN, TFT_BLACK);
                tft.setCursor(10, 112);
                tft.printf("Pressure: %.1f hPa", pressHpa);
            } else {
                tft.setTextColor(TFT_RED, TFT_BLACK);
                tft.setTextSize(2);
                tft.setCursor(10, 65);
                tft.print("BME280 not detected");
            }

            tft.setTextColor(TFT_DARKGREY, TFT_BLACK);
            tft.setTextSize(1);
            tft.setCursor(10, 152);
            tft.print("Press Back / Select to exit");
        }

        delay(20);
    }
}

static void si5351ClockApp() {
    const uint32_t steps[] = {1000, 10000, 100000, 1000000}; // 1 kHz, 10 kHz, 100 kHz, 1 MHz
    const char* stepLabels[] = {"1 kHz", "10 kHz", "100 kHz", "1 MHz"};
    int stepIdx = 2; // Start at 100 kHz step
    uint32_t freqHz = si5351_clk0_hz;
    bool enabled = false;
    bool redraw = true;

    while (true) {
        if (check(EscPress)) {
            setSi5351Clk0(freqHz, false); // Always mute RF output on exit
            break;
        }
        if (check(NextPress)) {
            if (freqHz + steps[stepIdx] <= 150000000) freqHz += steps[stepIdx];
            if (enabled) setSi5351Clk0(freqHz, true);
            redraw = true;
        }
        if (check(PrevPress)) {
            if (freqHz > 100000 + steps[stepIdx]) freqHz -= steps[stepIdx];
            else freqHz = 100000;
            if (enabled) setSi5351Clk0(freqHz, true);
            redraw = true;
        }
        if (check(SelPress)) {
            enabled = !enabled;
            setSi5351Clk0(freqHz, enabled);
            redraw = true;
        }
        if (check(UpPress) || check(DownPress)) {
            stepIdx = (stepIdx + 1) % 4;
            redraw = true;
        }

        if (redraw) {
            redraw = false;
            tft.fillScreen(TFT_BLACK);
            tft.fillRect(0, 0, 320, 26, TFT_DARKCYAN);
            tft.setTextColor(TFT_WHITE, TFT_DARKCYAN);
            tft.setTextSize(2);
            tft.setCursor(8, 5);
            tft.print("SI5351A CLK0 (CH3)");

            if (!si5351_ready) {
                tft.setTextColor(TFT_RED, TFT_BLACK);
                tft.setTextSize(2);
                tft.setCursor(10, 65);
                tft.print("Si5351A not detected");
            } else {
                tft.setTextColor(TFT_YELLOW, TFT_BLACK);
                tft.setTextSize(3);
                tft.setCursor(10, 40);
                tft.printf("%.3f MHz", freqHz / 1000000.0f);

                tft.setTextSize(2);
                tft.setCursor(10, 82);
                tft.setTextColor(enabled ? TFT_GREEN : TFT_RED, TFT_BLACK);
                tft.printf("Output: %s", enabled ? "ON (CLK0)" : "OFF (Muted)");

                tft.setTextColor(TFT_CYAN, TFT_BLACK);
                tft.setCursor(10, 110);
                tft.printf("Step: %s", stepLabels[stepIdx]);
            }

            tft.setTextColor(TFT_DARKGREY, TFT_BLACK);
            tft.setTextSize(1);
            tft.setCursor(10, 142);
            tft.print("Rotate: Freq | Click: ON/OFF");
            tft.setCursor(10, 154);
            tft.print("Up/Dn: Step  | Back: Mute & Exit");
        }
        delay(15);
    }
}
void OthersMenu::optionsMenu() {
    options = {
        {"QRCodes",      qrcode_menu                  },
        {"Megalodon",    shark_setup                  },
        {"BME280 Env",   bme280EnvApp                 },
        {"Si5351A Clock", si5351ClockApp              },
        {"Radar Tracker", radarApp                     },
        {"Amp Test Tone",   []() { playMax98357TestTone(); } },
#if defined(HAS_MICROPHONE)
        {"Microphone",   [this]() { micMenu(); }      }, //@deveclipse
#endif

// New consolidated BadUSB & HID submenu
#if !defined(LITE_VERSION)
        {"BadUSB & HID", [this]() { badUsbHidMenu(); }},
#endif

#ifndef LITE_VERSION
        {"iButton",      setup_ibutton                },
#endif

        // Timer removed - moved to another "Clock"
    };

    addOptionToMainMenu();
    loopOptions(options, MENU_TYPE_SUBMENU, "Others");
}

void OthersMenu::badUsbHidMenu() {
    options = {
#ifndef LITE_VERSION
        {"BadUSB",       [=]() { ducky_setup(hid_usb, false); }   },
        {"USB Keyboard", [=]() { ducky_keyboard(hid_usb, false); }},
#endif

#ifdef USB_as_HID
        {"USB Clicker",  clicker_setup                            },
        {"USB U2F",      u2f_setup                                },
#endif

        {"Back",         [this]() { optionsMenu(); }              },
    };

    loopOptions(options, MENU_TYPE_SUBMENU, "BadUSB & HID");
}

void OthersMenu::micMenu() {
    options = {
#if defined(HAS_MICROPHONE)
        {"Spectrum", mic_test                   },
        {"Record",   mic_record_app             },
#endif
        {"Back",     [this]() { optionsMenu(); }},
    };

    loopOptions(options, MENU_TYPE_SUBMENU, "Microphone");
}

void OthersMenu::drawIcon(float scale) {
    clearIconArea();

    // Dynamic radius calculation based on scale for responsive rendering
    int radius = scale * 7;

    // Center circle
    tft.fillCircle(iconCenterX, iconCenterY, radius, bruceConfig.priColor);

    // Concentric arcs - dynamically scaled for different screen sizes
    tft.drawArc(
        iconCenterX, iconCenterY, 2.5 * radius, 2 * radius, 0, 340, bruceConfig.priColor, bruceConfig.bgColor
    );

    tft.drawArc(
        iconCenterX, iconCenterY, 3.5 * radius, 3 * radius, 20, 360, bruceConfig.priColor, bruceConfig.bgColor
    );

    tft.drawArc(
        iconCenterX, iconCenterY, 4.5 * radius, 4 * radius, 0, 200, bruceConfig.priColor, bruceConfig.bgColor
    );

    tft.drawArc(
        iconCenterX,
        iconCenterY,
        4.5 * radius,
        4 * radius,
        240,
        360,
        bruceConfig.priColor,
        bruceConfig.bgColor
    );
}
