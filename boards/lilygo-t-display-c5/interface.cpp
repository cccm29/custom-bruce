#include "core/powerSave.h"
#include "core/utils.h"
#include "hal/device.h"
#include "hal/inputs/buttons.h"
#include <interface.h>
#include <globals.h>
#include <esp_sleep.h>
#include "driver/rtc_io.h"
#include "driver/gpio.h"
#define BTN_A 0
#define BTN_ACT LOW
#define BTN_B 28

/***************************************************************************************
** LILYGO T-Display-C5 — Bruce board interface
** ST7789 170x320 (no touch), two physical buttons (IO0 + BOOT).
***************************************************************************************/
#include <Wire.h>
#include "Adafruit_seesaw.h"

#define SS_SWITCH_SELECT 1
#define SS_SWITCH_UP 2
#define SS_SWITCH_LEFT 3
#define SS_SWITCH_DOWN 4
#define SS_SWITCH_RIGHT 5
#define SEESAW_ADDR 0x49

Adafruit_seesaw ss;
int32_t last_encoder_pos = 0;
bool seesaw_ready = false;
bool wire_initialized = false;

void initAnoEncoder () {
    if (!wire_initialized) {
        Wire.begin(2, 3);
        Wire.setClock(100000);
        wire_initialized = true;
    }

    if (ss.begin(SEESAW_ADDR, false)) {
        ss.pinMode(SS_SWITCH_UP, INPUT_PULLUP);
        ss.pinMode(SS_SWITCH_DOWN, INPUT_PULLUP);
        ss.pinMode(SS_SWITCH_LEFT, INPUT_PULLUP);
        ss.pinMode(SS_SWITCH_RIGHT, INPUT_PULLUP);
        ss.pinMode(SS_SWITCH_SELECT, INPUT_PULLUP);
        last_encoder_pos = ss.getEncoderPosition();
        seesaw_ready = true;
    }
}

#include <driver/i2s_std.h>

#define MAX98357_BCLK 6
#define MAX98357_LRC  4
#define MAX98357_DIN  5
#define MAX98357_SD   27

static i2s_chan_handle_t max98357_tx_chan = nullptr;
static bool max98357_ready = false;

void setMax98357AmpEnabled(bool enabled) {
    digitalWrite(MAX98357_SD, enabled ? HIGH : LOW);
}
#include <math.h>
void initMax98357Audio();
void playMax98357TestTone() {
    if (!max98357_ready) initMax98357Audio();
    if (!max98357_ready || max98357_tx_chan == nullptr) return;
    setMax98357AmpEnabled(true); // Unmute MAX98357A (GPIO 1 HIGH)
    delay(15);                   // Let Class-D wake cleanly without pop

    const int sampleRate = 16000;
    const int durationSamples = sampleRate / 2; // 0.5 second tone
    int16_t buf[256];
    size_t bytesWritten = 0;

    for (int i = 0; i < durationSamples; i += 256) {
        for (int j = 0; j < 256; ++j) {
            float t = (float)(i + j) / (float)sampleRate;
            buf[j] = (int16_t)(sinf(2.0f * 3.14159265f * 440.0f * t) * 8000.0f);
        }
        i2s_channel_write(max98357_tx_chan, buf, sizeof(buf), &bytesWritten, portMAX_DELAY);
    }

    // Flush silence before shutting down SD so there is no end-click
    memset(buf, 0, sizeof(buf));
    i2s_channel_write(max98357_tx_chan, buf, sizeof(buf), &bytesWritten, portMAX_DELAY);
    delay(10);

    setMax98357AmpEnabled(false); // Re-mute MAX98357A (GPIO 1 LOW)
}
void initMax98357Audio() {
    pinMode(MAX98357_SD, OUTPUT);
    setMax98357AmpEnabled(false); // Keep amp hardware-muted during screen redraws
    if (max98357_ready && max98357_tx_chan != nullptr) {
        return;
    }

    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    esp_err_t err_new = i2s_new_channel(&chan_cfg, &max98357_tx_chan, nullptr);

    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(16000),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = (gpio_num_t)MAX98357_BCLK,
            .ws = (gpio_num_t)MAX98357_LRC,
            .dout = (gpio_num_t)MAX98357_DIN,
            .din = I2S_GPIO_UNUSED,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv = false,
            },
        },
    };

    esp_err_t err_init = (err_new == ESP_OK)
        ? i2s_channel_init_std_mode(max98357_tx_chan, &std_cfg)
        : ESP_FAIL;

    esp_err_t err_en = (err_init == ESP_OK)
        ? i2s_channel_enable(max98357_tx_chan)
        : ESP_FAIL;

    Serial.printf("[I2S] new=%d (%s) init=%d (%s) en=%d (%s)\n",
                  (int)err_new, esp_err_to_name(err_new),
                  (int)err_init, esp_err_to_name(err_init),
                  (int)err_en, esp_err_to_name(err_en));

    max98357_ready = (err_new == ESP_OK && err_init == ESP_OK && err_en == ESP_OK);
}
 
#define MUX_ADDR 0x70
static uint8_t mux_last_status = 255;
static uint32_t wire_backoff_until = 0;
static bool wire_bus_faulted = false;

static bool wireBackoffActive(const char *tag) {
    if (wire_backoff_until == 0) return false;
    uint32_t now = millis();
    if ((int32_t)(now - wire_backoff_until) < 0) return true;
    wire_backoff_until = 0;
    Serial.printf("[I2C] %s retrying after backoff\n", tag);
    return false;
}

static void tripWireBackoff(const char *tag, uint32_t ms = 5000) {
    wire_backoff_until = millis() + ms;
    if (!wire_bus_faulted) {
        wire_bus_faulted = true;
        Serial.printf("[I2C] %s faulted -> backing off %lu ms\n", tag, (unsigned long)ms);
    }
}
void selectMuxChannel(uint8_t channel) {
    if (wireBackoffActive("MUX")) {
        mux_last_status = 255;
        return;
    }
    if (!wire_initialized) {
        Wire.begin(2, 3);
        Wire.setClock(100000);
        wire_initialized = true;
    }
    Wire.beginTransmission(MUX_ADDR);
    Wire.write(1 << channel); // channel 2 -> 0x04
    mux_last_status = Wire.endTransmission();
    if (mux_last_status != 0) {
        wire_initialized = false;
        tripWireBackoff("MUX", 5000);
        return;
    }
    wire_bus_faulted = false;
    Serial.printf("[MUX] 0x70 channel %u -> status %u\n", channel, mux_last_status);
}
#define BME280_ADDR 0x77

struct Bme280Calib {
    uint16_t dig_T1;
    int16_t dig_T2, dig_T3;
    uint16_t dig_P1;
    int16_t dig_P2, dig_P3, dig_P4, dig_P5, dig_P6, dig_P7, dig_P8, dig_P9;
    uint8_t dig_H1, dig_H3;
    int16_t dig_H2, dig_H4, dig_H5;
    int8_t dig_H6;
};

static Bme280Calib bme_cal;
static bool bme_ready = false;
static int32_t bme_t_fine = 0;
static uint8_t bme_addr = BME280_ADDR;

static bool bmeReadBytesAt(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len) {
    if (wireBackoffActive("BME280")) return false;
    Wire.beginTransmission(addr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) {
        wire_initialized = false;
        tripWireBackoff("BME280", 5000);
        return false;
    }
    if (Wire.requestFrom(addr, len) != len) {
        wire_initialized = false;
        tripWireBackoff("BME280", 5000);
        return false;
    }
    for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
    return true;
}

static bool bmeReadBytes(uint8_t reg, uint8_t *buf, uint8_t len) {
    return bmeReadBytesAt(bme_addr, reg, buf, len);
}

static bool bmeWriteReg(uint8_t reg, uint8_t val) {
    if (wireBackoffActive("BME280")) return false;
    Wire.beginTransmission(BME280_ADDR);
    Wire.write(reg);
    Wire.write(val);
    if (Wire.endTransmission() != 0) {
        wire_initialized = false;
        tripWireBackoff("BME280", 5000);
        return false;
    }
    return true;
}

static bool initBme280OnChannel2() {
  bme_ready = false;
  selectMuxChannel(2);
  if (mux_last_status != 0) return false;

  uint8_t id = 0;
  if (!bmeReadBytes(0xD0, &id, 1) || id != 0x60) return false;

  uint8_t c1[26], c2[7];
  if (!bmeReadBytes(0x88, c1, 26)) return false;
  if (!bmeReadBytes(0xE1, c2, 7)) return false;

  bme_cal.dig_T1 = (uint16_t)(c1[1] << 8 | c1[0]);
  bme_cal.dig_T2 = (int16_t)(c1[3] << 8 | c1[2]);
  bme_cal.dig_T3 = (int16_t)(c1[5] << 8 | c1[4]);

  bme_cal.dig_P1 = (uint16_t)(c1[7] << 8 | c1[6]);
  bme_cal.dig_P2 = (int16_t)(c1[9] << 8 | c1[8]);
  bme_cal.dig_P3 = (int16_t)(c1[11] << 8 | c1[10]);
  bme_cal.dig_P4 = (int16_t)(c1[13] << 8 | c1[12]);
  bme_cal.dig_P5 = (int16_t)(c1[15] << 8 | c1[14]);
  bme_cal.dig_P6 = (int16_t)(c1[17] << 8 | c1[16]);
  bme_cal.dig_P7 = (int16_t)(c1[19] << 8 | c1[18]);
  bme_cal.dig_P8 = (int16_t)(c1[21] << 8 | c1[20]);
  bme_cal.dig_P9 = (int16_t)(c1[23] << 8 | c1[22]);

  bme_cal.dig_H1 = c1[25];
  bme_cal.dig_H2 = (int16_t)(c2[1] << 8 | c2[0]);
  bme_cal.dig_H3 = c2[2];
  bme_cal.dig_H4 = (int16_t)((c2[3] << 4) | (c2[4] & 0x0F));
  bme_cal.dig_H5 = (int16_t)((c2[5] << 4) | (c2[4] >> 4));
  bme_cal.dig_H6 = (int8_t)c2[6];

  // Low-heat forced mode: Humidity x1, Temp x1, Press x1, IIR filter off, Sleep until read
    if (!bmeWriteReg(0xF2, 0x01)) return false; // osrs_h = x1
    if (!bmeWriteReg(0xF5, 0x00)) return false; // filter = off
    if (!bmeWriteReg(0xF4, 0x24)) return false; // osrs_t = x1, osrs_p = x1, mode = Sleep

    bme_ready = true;
    Serial.println("[BME280] initialized at 0x77 (ch2, low-heat forced mode)");
  return true;
}

bool readBme280(float &tempC, float &humPct, float &pressHpa) {
  if (!bme_ready) return false;
  selectMuxChannel(2);
  if (mux_last_status != 0) return false;
// Trigger one forced measurement (~9ms), then chip automatically returns to sleep
    if (!bmeWriteReg(0xF4, 0x25)) return false;
    delay(10);
  uint8_t raw[8];
  if (!bmeReadBytes(0xF7, raw, 8)) return false;

  int32_t adc_P = ((int32_t)raw[0] << 12) | ((int32_t)raw[1] << 4) | (raw[2] >> 4);
  int32_t adc_T = ((int32_t)raw[3] << 12) | ((int32_t)raw[4] << 4) | (raw[5] >> 4);
  int32_t adc_H = ((int32_t)raw[6] << 8)  | (int32_t)raw[7];
  if (adc_T == 0x80000) return false;

  // Bosch datasheet 32-bit integer compensation
  int32_t var1 = ((((adc_T >> 3) - ((int32_t)bme_cal.dig_T1 << 1))) * ((int32_t)bme_cal.dig_T2)) >> 11;
  int32_t var2 = (((((adc_T >> 4) - ((int32_t)bme_cal.dig_T1)) * ((adc_T >> 4) - ((int32_t)bme_cal.dig_T1))) >> 12) * ((int32_t)bme_cal.dig_T3)) >> 14;
  bme_t_fine = var1 + var2;
  tempC = ((bme_t_fine * 5 + 128) >> 8) / 100.0f;

  int64_t p1 = ((int64_t)bme_t_fine) - 128000;
  int64_t p2 = p1 * p1 * (int64_t)bme_cal.dig_P6;
  p2 = p2 + ((p1 * (int64_t)bme_cal.dig_P5) << 17);
  p2 = p2 + (((int64_t)bme_cal.dig_P4) << 35);
  p1 = ((p1 * p1 * (int64_t)bme_cal.dig_P3) >> 8) + ((p1 * (int64_t)bme_cal.dig_P2) << 12);
  p1 = (((((int64_t)1) << 47) + p1)) * ((int64_t)bme_cal.dig_P1) >> 33;
  if (p1 == 0) return false;
  int64_t p = 1048576 - adc_P;
  p = (((p << 31) - p2) * 3125) / p1;
  p1 = (((int64_t)bme_cal.dig_P9) * (p >> 13) * (p >> 13)) >> 25;
  p2 = (((int64_t)bme_cal.dig_P8) * p) >> 19;
  p = ((p + p1 + p2) >> 8) + (((int64_t)bme_cal.dig_P7) << 4);
  pressHpa = (p / 256.0f) / 100.0f;

  int32_t h = (bme_t_fine - ((int32_t)76800));
  h = (((((adc_H << 14) - (((int32_t)bme_cal.dig_H4) << 20) - (((int32_t)bme_cal.dig_H5) * h)) + ((int32_t)16384)) >> 15) *
       (((((((h * ((int32_t)bme_cal.dig_H6)) >> 10) * (((h * ((int32_t)bme_cal.dig_H3)) >> 11) + ((int32_t)32768))) >> 10) + ((int32_t)2097152)) *
         ((int32_t)bme_cal.dig_H2) + 8192) >> 14));
  h = (h - (((((h >> 15) * (h >> 15)) >> 7) * ((int32_t)bme_cal.dig_H1)) >> 4));
  h = (h < 0 ? 0 : (h > 419430400 ? 419430400 : h));
  humPct = (h >> 12) / 1024.0f;
  return true;
}
bool si5351_ready = false;

bool initSi5351OnChannel3() {
    selectMuxChannel(3);
    if (mux_last_status != 0) return false;

    // Ping Si5351A default I2C address (0x60) and read device status register 0x00
    Wire.beginTransmission(0x60);
    Wire.write(0x00);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((uint8_t)0x60, (uint8_t)1) != 1) return false;
    uint8_t status = Wire.read();

    // Disable all outputs cleanly on boot (register 0x03 = 0xFF) so RF pins stay quiet until used
    Wire.beginTransmission(0x60);
    Wire.write(0x03);
    Wire.write(0xFF);
    if (Wire.endTransmission() != 0) return false;

    si5351_ready = true;
    Serial.printf("[Si5351A] initialized at 0x60 (ch3, status=0x%02X, outputs disabled)\n", status);
    return true;
}

bool si5351_clk0_enabled = false;
uint32_t si5351_clk0_hz = 10000000; // Default 10.000 MHz

static void si5351WriteReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(0x60);
    Wire.write(reg);
    Wire.write(val);
    Wire.endTransmission();
}

void setSi5351Clk0(uint32_t freqHz, bool enable) {
    if (!si5351_ready) return;
    if (freqHz < 100000) freqHz = 100000;       // 100 kHz min
    if (freqHz > 150000000) freqHz = 150000000; // 150 MHz max
    si5351_clk0_hz = freqHz;
    si5351_clk0_enabled = enable;

    selectMuxChannel(3);
    if (mux_last_status != 0) return;

    if (!enable) {
        si5351WriteReg(0x03, 0xFF); // Disable all outputs
        return;
    }

    // Choose Multisynth integer divider (even integer) so PLL stays in 600–900 MHz range
    uint32_t div = 900000000ULL / freqHz;
    if (div % 2 != 0) div--;
    if (div < 6) div = 6;
    if (div > 900) div = 900;

    uint64_t pllFreq = (uint64_t)freqHz * div;
    const uint32_t xtal = 25000000; // 25 MHz crystal
    uint32_t a = pllFreq / xtal;
    uint32_t rem = pllFreq % xtal;
    uint32_t c = 1048575; // Max denominator (2^20 - 1)
    uint32_t b = ((uint64_t)rem * c) / xtal;

    uint32_t p1 = 128 * a + ((128 * b) / c) - 512;
    uint32_t p2 = 128 * b - c * ((128 * b) / c);
    uint32_t p3 = c;

    // Program PLLA (registers 26..33)
    si5351WriteReg(26, (p3 >> 8) & 0xFF);
    si5351WriteReg(27, p3 & 0xFF);
    si5351WriteReg(28, (p1 >> 16) & 0x03);
    si5351WriteReg(29, (p1 >> 8) & 0xFF);
    si5351WriteReg(30, p1 & 0xFF);
    si5351WriteReg(31, ((p3 >> 12) & 0xF0) | ((p2 >> 16) & 0x0F));
    si5351WriteReg(32, (p2 >> 8) & 0xFF);
    si5351WriteReg(33, p2 & 0xFF);

    // Program MultiSynth0 integer divider (registers 42..49)
    uint32_t msP1 = 128 * div - 512;
    si5351WriteReg(42, 0x00);
    si5351WriteReg(43, 0x01);
    si5351WriteReg(44, (msP1 >> 16) & 0x03);
    si5351WriteReg(45, (msP1 >> 8) & 0xFF);
    si5351WriteReg(46, msP1 & 0xFF);
    si5351WriteReg(47, 0x00);
    si5351WriteReg(48, 0x00);
    si5351WriteReg(49, 0x00);

    // Power up CLK0 (8 mA drive, PLLA source) and reset PLLA
    si5351WriteReg(16, 0x4F);
    si5351WriteReg(177, 0xA0);
    si5351WriteReg(3, 0xFE); // Enable CLK0 only (bit 0 = 0)
}
/***************************************************************************************
** Function name: _setup_gpio()
***************************************************************************************/
void _setup_gpio() {
#if defined(TFT_BL)
#if defined(SOC_RTCIO_INPUT_OUTPUT_SUPPORTED) && SOC_RTCIO_INPUT_OUTPUT_SUPPORTED
    rtc_gpio_hold_dis((gpio_num_t)TFT_BL);
#endif
    gpio_hold_dis((gpio_num_t)TFT_BL);
    gpio_deep_sleep_hold_dis();
#endif
    bruceConfigPins.i2c_bus = {(gpio_num_t)2, (gpio_num_t)3}; // sda, scl (Grove)
    bruceConfigPins.rfTx = GPIO_NUM_NC;
    bruceConfigPins.rfRx = GPIO_NUM_NC;
    bruceConfigPins.rfModule = CC1101_SPI_MODULE;
    bruceConfigPins.irTx = GPIO_NUM_NC;
    bruceConfigPins.irRx = GPIO_NUM_NC;
    bruceConfigPins.rotation = 1;
    bruceConfigPins.uart_bus = {(gpio_num_t)12, (gpio_num_t)11}; // rx, tx
    bruceConfigPins.gps_bus = {GPIO_NUM_NC, GPIO_NUM_NC};
    bruceConfigPins.badusb_bus = {GPIO_NUM_NC, GPIO_NUM_NC};
    bruceConfigPins.SDCARD_bus = {
        (gpio_num_t)6, (gpio_num_t)5, (gpio_num_t)4, (gpio_num_t)10
    }; // sck,miso,mosi,cs (no microSD on this board)
    // Board's default/generic SPI bus (used by drivers without their own bus, e.g. RC522-SPI)
    bruceConfigPins.outer_bus = {(gpio_num_t)7, (gpio_num_t)1, (gpio_num_t)9, (gpio_num_t)4};
    bruceConfigPins.PN532_bus = {(gpio_num_t)7, (gpio_num_t)1, (gpio_num_t)9, (gpio_num_t)4};
    // CC1101/NRF24/W5500 share the radio SPI bus (sck=7, miso=1, mosi=9, cs=5, control=6)
    bruceConfigPins.CC1101_bus = {
        (gpio_num_t)7, (gpio_num_t)1, (gpio_num_t)9, (gpio_num_t)5, (gpio_num_t)6, GPIO_NUM_NC
    }; // sck,miso,mosi,cs,gdo0,gdo2
    bruceConfigPins.NRF24_bus = {
        (gpio_num_t)7, (gpio_num_t)1, (gpio_num_t)9, (gpio_num_t)5, (gpio_num_t)6
    }; // sck,miso,mosi,cs(ss),ce
    #if !defined(LITE_VERSION)
    bruceConfigPins.W5500_bus = {
        (gpio_num_t)7, (gpio_num_t)1, (gpio_num_t)9, (gpio_num_t)5, (gpio_num_t)6, GPIO_NUM_NC
    }; // sck,miso,mosi,cs,int,rst
    #endif

    pinMode(TFT_CS, OUTPUT);
    digitalWrite(TFT_CS, HIGH);
    pinMode(TFT_MOSI, OUTPUT);
    digitalWrite(TFT_MOSI, HIGH);
    pinMode(TFT_SCLK, OUTPUT);

    pinMode(TFT_BL, OUTPUT);
    digitalWrite(TFT_BL, HIGH);
    pinMode(TFT_RST, OUTPUT);
    pinMode(TFT_DC, OUTPUT);
    digitalWrite(TFT_DC, HIGH);
selectMuxChannel(2);
#ifdef HAS_2_BUTTONS
    hal_buttons_init_2(DeviceButtons{BTN_B, BTN_A}, 600);
#endif

    // All external SPI radios share CS=4 / control=5 on this board.
    pinMode(bruceConfigPins.NRF24_bus.cs, OUTPUT);
    pinMode(bruceConfigPins.CC1101_bus.cs, OUTPUT);
#if !defined(LITE_VERSION)
    pinMode(bruceConfigPins.W5500_bus.cs, OUTPUT);
    digitalWrite(bruceConfigPins.W5500_bus.cs, HIGH);
#endif
    digitalWrite(bruceConfigPins.NRF24_bus.cs, HIGH);
    digitalWrite(bruceConfigPins.CC1101_bus.cs, HIGH);

    if (bruceConfigPins.SDCARD_bus.cs >= 0) { // no microSD on the T-Display-C5
        pinMode(bruceConfigPins.SDCARD_bus.cs, OUTPUT);
        digitalWrite(bruceConfigPins.SDCARD_bus.cs, HIGH);
    }

    pinMode(TFT_CS, OUTPUT);
    digitalWrite(TFT_CS, HIGH);
    pinMode(27, OUTPUT);
    digitalWrite(27, LOW);
}

/***************************************************************************************
** Function name: _post_setup_gpio()
***************************************************************************************/
void _post_setup_gpio() {
    // No touch controller on this board — nothing to calibrate.
}

/*********************************************************************
** Function: setBrightness
** Backlight is a plain GPIO (BL=25) on PWM. The display does NOT
** depend on the AXP2602 — its begin() only wakes the battery fuel
** gauge, it gates no display rail — so no PMU init is needed to get
** a picture. AXP2602 is only required for the battery readouts below.
**********************************************************************/
void _setBrightness(uint8_t brightval) {
    // NOTE: analogWrite()/LEDC auto-attach on GPIO25 can fail silently on the
    // ESP32-C5 with this core and leave the backlight pin undriven (black
    // screen). Drive it as a plain digital on/off instead so the panel is
    // always lit. PWM dimming can be restored later with an explicit
    // ledcAttach(TFT_BL, 5000, 8) once confirmed working.
    pinMode(TFT_BL, OUTPUT);
    digitalWrite(TFT_BL, brightval > 0 ? HIGH : LOW);
}

/*********************************************************************
** Function: InputHandler
** BTN_B (28) -> Next (click) / Sel (double click or hold)
** BTN_A (0)  -> Prev (click) / Esc (double click or hold)
**********************************************************************/
static void latchBacklightOffForDeepSleep(const char *tag) {
    _setBrightness(0);
#if defined(TFT_BL)
    pinMode(TFT_BL, OUTPUT);
    digitalWrite(TFT_BL, LOW);
#if defined(SOC_RTCIO_INPUT_OUTPUT_SUPPORTED) && SOC_RTCIO_INPUT_OUTPUT_SUPPORTED
    esp_err_t rtc_err = rtc_gpio_hold_en((gpio_num_t)TFT_BL);
    Serial.printf("[PWR] %s rtc_gpio_hold_en=%d (%s)\n", tag, (int)rtc_err, esp_err_to_name(rtc_err));
#endif
    esp_err_t gpio_err = gpio_hold_en((gpio_num_t)TFT_BL);
    Serial.printf("[PWR] %s gpio_hold_en=%d (%s)\n", tag, (int)gpio_err, esp_err_to_name(gpio_err));
#endif
    esp_deep_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_ON);
    gpio_deep_sleep_hold_en();
    Serial.flush();
}

static void enterIo00DeepSleep() {
    latchBacklightOffForDeepSleep("io00");
    delay(20);
    esp_deep_sleep_start();
}
void InputHandler(void) {
    static unsigned long lastRetry = 0;
    if (!seesaw_ready && millis() - lastRetry > 1000) {
        lastRetry = millis();
        initAnoEncoder();
    }

    if (seesaw_ready) {
        static bool lastAnoSel = false;
        static bool lastAnoEsc = false;
        static bool lastAnoUp = false;
        static bool lastAnoDown = false;
        static bool lastAnoRight = false;

        int32_t new_pos = ss.getEncoderPosition();
        bool anoSel = !ss.digitalRead(SS_SWITCH_SELECT);
        bool anoEsc = !ss.digitalRead(SS_SWITCH_LEFT);   // Left / Esc
        bool anoUp = !ss.digitalRead(SS_SWITCH_UP);
        bool anoDown = !ss.digitalRead(SS_SWITCH_DOWN);
        bool anoRight = !ss.digitalRead(SS_SWITCH_RIGHT);

        wakeUpScreen(); // Always ensure screen wakes up on any input

    // Rotary encoder rotation
        if (new_pos != last_encoder_pos) {
            if (new_pos > last_encoder_pos) {
                NextPress = true;
            } else {
                PrevPress = true;
            }
            last_encoder_pos = new_pos;
            AnyKeyPress = true;
        }

      // Button presses using Bruce's existing variables
        if (anoSel && !lastAnoSel ) {SelPress = true ; AnyKeyPress = true ; }
        if (anoEsc && !lastAnoEsc ) {PrevPress = true ; AnyKeyPress = true ; }
        if (anoUp && !lastAnoUp ) {UpPress = true ; AnyKeyPress = true ; }
        if (anoDown && !lastAnoDown ) {DownPress = true ; AnyKeyPress = true ; }
        if (anoRight && !lastAnoRight ) {NextPress = true ; AnyKeyPress = true ; }

        lastAnoSel = anoSel;
        lastAnoEsc = anoEsc;
        lastAnoUp = anoUp;
        lastAnoDown = anoDown;
        lastAnoRight = anoRight;
    }
pinMode(BTN_A, INPUT_PULLUP);
    static bool lastBtnA = false;
    static unsigned long btnAPressStart = 0;
    static bool deepSleepTriggered = false;
    static bool ignoreReleaseAfterWake = false;
    static bool wakeChecked = false;

    if (!wakeChecked) {
        wakeChecked = true;
        if (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_GPIO) {
            ignoreReleaseAfterWake = true;
            lastBtnA = (digitalRead(BTN_A) == BTN_ACT);
        }
    }

    bool btnAPressed = (digitalRead(BTN_A) == BTN_ACT);
    unsigned long nowMs = millis();

    if (btnAPressed && !lastBtnA) {
        btnAPressStart = nowMs;
        deepSleepTriggered = false;
        ignoreReleaseAfterWake = false;
        wakeUpScreen();
        _setBrightness(255);
        AnyKeyPress = true;
    } else if (btnAPressed && lastBtnA) {
        if (!deepSleepTriggered && (nowMs - btnAPressStart >= 3000UL)) {
            deepSleepTriggered = true;
            Serial.println("[PWR] 3s threshold hit -> deep sleep");
            Serial.flush();
            while (digitalRead(BTN_A) == BTN_ACT) {
                delay(10);
            }
            delay(50);
            esp_deep_sleep_enable_gpio_wakeup(1ULL << BTN_A, ESP_GPIO_WAKEUP_GPIO_LOW);
            enterIo00DeepSleep();
        }
    } else if (!btnAPressed && lastBtnA) {
        unsigned long heldMs = nowMs - btnAPressStart;
        Serial.printf("[PWR] IO00 released after %lu ms\n", heldMs);
        if (!deepSleepTriggered && !ignoreReleaseAfterWake && heldMs < 3000UL) {
            EscPress = true;
            AnyKeyPress = true;
        }
        ignoreReleaseAfterWake = false;
        deepSleepTriggered = false;
    }
    lastBtnA = btnAPressed;
}
void printMuxBootStatus() {
    initBme280OnChannel2();
    initSi5351OnChannel3();
}

void powerOff() {
    latchBacklightOffForDeepSleep("powerOff");
    delay(20);
    esp_deep_sleep_start();
}

void checkReboot() {
    static bool muxBootPrinted = false;
    if (!muxBootPrinted) {
        muxBootPrinted = true;
        printMuxBootStatus();
    }
}
