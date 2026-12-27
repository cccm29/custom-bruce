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

    // --- Tunable HUD config ---
    const int cx = 88;
    const int cy = 88;
    const int maxR = 64;
    const float maxRangeM = 10.0f;       // Scale for distance labels (meters)
    const float sweepStepDeg = 4.5f;     // Speed: 3.0 = smooth, 8.0 = fast
    const unsigned long frameMs = 40;    // ~25 FPS dirty-line cadence
    const int maxBlips = 4;

    // Palette: CoD phosphor green (swap to 0x07FF cyan or 0xFD20 amber)
    const uint16_t bgCol     = 0x00A0;
    const uint16_t ringCol   = 0x0320;
    const uint16_t sweepCol  = 0x07E0;
    const uint16_t blipCol   = TFT_RED;
    const uint16_t pulseCol  = TFT_ORANGE;
    const uint16_t panelBg   = 0x0841;   // Dark slate-green side panel

    struct Blip {
        bool active;
        float angleDeg;
        float distM;
        uint8_t ttl;
    };

    Blip blips[4] = {
        {false, -35.0f, 2.4f, 0},
        {false,  28.0f, 5.1f, 0},
        {false, 135.0f, 3.7f, 0},
        {false, -120.0f, 7.6f, 0},
    };

    float prevAngleDeg = -90.0f;
    float angleDeg = -90.0f;
    bool prevMotion = false;
    uint32_t prevBytes = 0;
    uint8_t histBars[14] = {0};
    int histIdx = 0;
    unsigned long lastFrameMs = 0;
    unsigned long lastHudMs = 0;

    tft.fillScreen(TFT_BLACK);
    // Static right-hand panel frame
    tft.fillRect(168, 8, 144, 154, panelBg);
    tft.drawRect(168, 8, 144, 154, ringCol);

    // Static scope base
    tft.fillCircle(cx, cy, maxR, bgCol);
    tft.drawCircle(cx, cy, maxR, ringCol);
    tft.drawCircle(cx, cy, (maxR * 2) / 3, ringCol);
    tft.drawCircle(cx, cy, maxR / 3, ringCol);
    tft.drawFastHLine(cx - maxR, cy, maxR * 2, ringCol);
    tft.drawFastVLine(cx, cy - maxR, maxR * 2, ringCol);

    auto drawRings = [&]() {
        tft.drawCircle(cx, cy, maxR, ringCol);
        tft.drawCircle(cx, cy, (maxR * 2) / 3, ringCol);
        tft.drawCircle(cx, cy, maxR / 3, ringCol);
        tft.drawFastHLine(cx - maxR, cy, maxR * 2, ringCol);
        tft.drawFastVLine(cx, cy - maxR, maxR * 2, ringCol);
    };

    while (true) {
        if (check(EscPress) || check(SelPress)) break;
        RadarApp::poll();

        const auto& st = RadarApp::tracker.status();
        unsigned long now = millis();

        // Trigger/refresh contacts from motion edge or new UART traffic
        bool newUart = (st.uartBytes != prevBytes);
        prevBytes = st.uartBytes;

        if ((st.motion && !prevMotion) || (st.motion && newUart)) {
            int slot = (st.lastByte) % maxBlips;
            blips[slot].active = true;
            blips[slot].ttl = 38;
            blips[slot].angleDeg = (float)(((st.lastByte * 73) % 360) - 180);
            blips[slot].distM = 1.2f + (float)((st.lastByte % 75)) * 0.1f;
        }
        prevMotion = st.motion;

        if (now - lastFrameMs >= frameMs) {
            lastFrameMs = now;

            // 1. Erase previous blips + label boxes inside scope
            for (int i = 0; i < maxBlips; i++) {
                if (blips[i].active) {
                    float rPx = (blips[i].distM / maxRangeM) * (maxR - 8);
                    float rad = blips[i].angleDeg * 0.0174533f;
                    int bx = cx + (int)(cosf(rad) * rPx);
                    int by = cy + (int)(sinf(rad) * rPx);
                    tft.fillCircle(bx, by, 8, bgCol);
                    tft.fillRect(bx + 6, by - 5, 34, 10, bgCol);
                }
            }

            // 2. Erase old sweep wedge
            for (int t = 6; t >= 0; t--) {
                float oldRad = (prevAngleDeg - t * sweepStepDeg) * 0.0174533f;
                int ox = cx + (int)(cosf(oldRad) * maxR);
                int oy = cy + (int)(sinf(oldRad) * maxR);
                tft.drawLine(cx, cy, ox, oy, bgCol);
            }

            // 3. Restore rings/crosshairs
            drawRings();

            // 4. Advance & draw sweep
            angleDeg += sweepStepDeg;
            if (angleDeg >= 270.0f) angleDeg -= 360.0f;

            for (int t = 5; t >= 1; t--) {
                float rad = (angleDeg - t * sweepStepDeg) * 0.0174533f;
                uint16_t col = (t <= 2) ? sweepCol : ringCol;
                tft.drawLine(cx, cy, cx + (int)(cosf(rad) * maxR),
                             cy + (int)(sinf(rad) * maxR), col);
            }
            float radNow = angleDeg * 0.0174533f;
            tft.drawLine(cx, cy, cx + (int)(cosf(radNow) * maxR),
                         cy + (int)(sinf(radNow) * maxR), TFT_WHITE);

            // 5. Update TTLs & draw active dots + range labels
            tft.setTextSize(1);
            for (int i = 0; i < maxBlips; i++) {
                if (!blips[i].active) continue;
                if (blips[i].ttl > 0) {
                    blips[i].ttl--;
                } else {
                    blips[i].active = false;
                    continue;
                }

                float rPx = (blips[i].distM / maxRangeM) * (maxR - 8);
                float rad = blips[i].angleDeg * 0.0174533f;
                int bx = cx + (int)(cosf(rad) * rPx);
                int by = cy + (int)(sinf(rad) * rPx);

                uint16_t dotCol = (blips[i].ttl > 24) ? blipCol : pulseCol;
                tft.fillCircle(bx, by, 4, dotCol);
                if (blips[i].ttl > 28) {
                    tft.drawCircle(bx, by, 7, pulseCol);
                }

                // Distance right next to dot (clamped inside right edge)
                int lx = bx + 7;
                if (lx > cx + maxR - 30) lx = bx - 34;
                tft.setTextColor(TFT_WHITE, bgCol);
                tft.setCursor(lx, by - 4);
                tft.printf("%.1fm", blips[i].distM);
            }

            prevAngleDeg = angleDeg;
        }

        if (now - lastHudMs >= 220) {
            lastHudMs = now;

            // Record signal bar (1..18 px)
            uint8_t bar = st.motion ? 18 : (newUart ? 8 : 2);
            histBars[histIdx] = bar;
            histIdx = (histIdx + 1) % 14;

            // Clear interior of right panel
            tft.fillRect(170, 10, 140, 150, panelBg);
            tft.setTextSize(1);

            int activeCount = 0;
            float closestM = 99.9f;
            for (int i = 0; i < maxBlips; i++) {
                if (blips[i].active) {
                    activeCount++;
                    if (blips[i].distM < closestM) closestM = blips[i].distM;
                }
            }

            tft.setTextColor(activeCount > 0 ? blipCol : sweepCol, panelBg);
            tft.setCursor(176, 16);
            tft.printf("CONTACTS: %d", activeCount);

            tft.setTextColor(TFT_WHITE, panelBg);
            tft.setCursor(176, 30);
            if (activeCount > 0) {
                tft.printf("NEAR: %.1fm", closestM);
            } else {
                tft.print("NEAR: --.-m");
            }

            // Per-contact list
            int rowY = 46;
            for (int i = 0; i < maxBlips; i++) {
                tft.setCursor(176, rowY);
                if (blips[i].active) {
                    tft.setTextColor(pulseCol, panelBg);
                    tft.printf("T%d  %.1fm  %3.0f", i + 1, blips[i].distM, blips[i].angleDeg);
                } else {
                    tft.setTextColor(0x52AA, panelBg);
                    tft.printf("T%d  ---", i + 1);
                }
                rowY += 12;
            }

            // Mini activity bargraph
            const int baseY = 128;
            for (int b = 0; b < 14; b++) {
                int idx = (histIdx + b) % 14;
                int h = histBars[idx];
                uint16_t bc = (h >= 16) ? blipCol : (h >= 7 ? sweepCol : ringCol);
                tft.fillRect(176 + b * 9, baseY - h, 7, h, bc);
            }

            tft.setTextColor(TFT_LIGHTGREY, panelBg);
            tft.setCursor(176, 136);
            tft.printf("RX:%u RNG:%.0fm", (unsigned)st.uartBytes, maxRangeM);
            tft.setTextColor(0x9CF3, panelBg);
            tft.setCursor(176, 148);
            tft.print("ESC/SEL EXIT");
        }

        delay(5);
    }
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
