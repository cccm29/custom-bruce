#include "core/powerSave.h"
#include "core/utils.h"
#include "hal/device.h"
#include "hal/inputs/buttons.h"
#include <interface.h>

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
#define MUX_ADDR 0x70
static uint8_t mux_last_status = 255;

void selectMuxChannel(uint8_t channel) {
  if (!wire_initialized) {
    Wire.begin(2, 3);
    Wire.setClock(100000);
    wire_initialized = true;
  }
  Wire.beginTransmission(MUX_ADDR);
  Wire.write(1 << channel); // channel 2 -> 0x04
  mux_last_status = Wire.endTransmission();
  Serial.printf("[MUX] 0x70 channel %u -> status %u\n", channel, mux_last_status);
}
static uint8_t bme_found_addr = 0;
static uint8_t bme_chip_id = 0;

static void probeBme280OnChannel2() {
  bme_found_addr = 0;
  bme_chip_id = 0;
  selectMuxChannel(2);
  if (mux_last_status != 0) {
    Serial.printf("[BME280] skipped probe, mux status=%u\n", mux_last_status);
    return;
  }

  const uint8_t candidates[2] = {0x76, 0x77};
  for (uint8_t i = 0; i < 2; i++) {
    uint8_t addr = candidates[i];
    Wire.beginTransmission(addr);
    uint8_t ack = Wire.endTransmission();
    if (ack == 0) {
      bme_found_addr = addr;
      Wire.beginTransmission(addr);
      Wire.write(0xD0); // BME280 chip ID register
      if (Wire.endTransmission(false) == 0 && Wire.requestFrom(addr, (uint8_t)1) == 1) {
        bme_chip_id = Wire.read();
      }
      break;
    }
  }

  if (bme_found_addr != 0) {
    Serial.printf("[BME280] found at 0x%02X, chip_id=0x%02X\n", bme_found_addr, bme_chip_id);
  } else {
    Serial.println("[BME280] not found on ch2 (0x76/0x77)");
  }
}
/***************************************************************************************
** Function name: _setup_gpio()
***************************************************************************************/
void _setup_gpio() {
    bruceConfigPins.i2c_bus = {(gpio_num_t)2, (gpio_num_t)3}; // sda, scl (Grove)
    bruceConfigPins.rfTx = 2;
    bruceConfigPins.rfRx = 3;
    bruceConfigPins.irTx = 1;
    bruceConfigPins.irRx = 1;
    bruceConfigPins.rotation = 1;
    bruceConfigPins.uart_bus = {(gpio_num_t)12, (gpio_num_t)11}; // rx, tx
    bruceConfigPins.gps_bus = {(gpio_num_t)4, (gpio_num_t)5};    // rx, tx (shares radio pins 4/5)
    bruceConfigPins.badusb_bus = {(gpio_num_t)2, (gpio_num_t)3}; // rx, tx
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
                DownPress = true;
                NextPress = true;
            } else {
                UpPress = true;
                PrevPress = true;
            }
            last_encoder_pos = new_pos;
            AnyKeyPress = true;
        }

        // Button presses using Bruce's existing variables
        if (anoSel && !lastAnoSel) { SelPress = true; AnyKeyPress = true; }
        if (anoEsc && !lastAnoEsc) { EscPress = true; PrevPress = true; AnyKeyPress = true; }
        if (anoUp && !lastAnoUp) { UpPress = true; AnyKeyPress = true; }
        if (anoDown && !lastAnoDown) { DownPress = true; AnyKeyPress = true; }
        if (anoRight && !lastAnoRight) { NextPress = true; AnyKeyPress = true; }

        lastAnoSel = anoSel;
        lastAnoEsc = anoEsc;
        lastAnoUp = anoUp;
        lastAnoDown = anoDown;
        lastAnoRight = anoRight;
    }
}
void printMuxBootStatus() {
  delay(1500);
  probeBme280OnChannel2();
  Serial.printf("[MUX-BOOT] 0x70 channel 2 -> status %u | bme=0x%02X id=0x%02X\n",
                mux_last_status, bme_found_addr, bme_chip_id);
}
/*********************************************************************
** Function: powerOff
**********************************************************************/
void powerOff() {}
void checkReboot () {
  static bool muxBootPrinted = false;
  if (!muxBootPrinted) {
    muxBootPrinted = true;
    printMuxBootStatus();
  }
}
