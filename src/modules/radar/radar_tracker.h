#pragma once
#include <Arduino.h>

struct RadarStatus {
    bool motion = false;
    bool uartSeen = false;
    uint32_t uartBytes = 0;
    uint32_t lastMotionMs = 0;
    uint8_t lastByte = 0;
};

class RadarTracker {
public:
    void begin(int outPin, int rxPin = -1, int txPin = -1, uint32_t baud = 256000) {
        _outPin = outPin;
        _rxPin = rxPin;
        _txPin = txPin;
        _baud = baud;

        if (_outPin >= 0) {
            pinMode(_outPin, INPUT);
            _status.motion = digitalRead(_outPin);
        }

        if (_rxPin >= 0 && _txPin >= 0) {
            Serial1.end();
            Serial1.begin(_baud, SERIAL_8N1, _rxPin, _txPin);
            _uartEnabled = true;
        }
    }

    void poll() {
        uint32_t now = millis();

        if (_outPin >= 0) {
            bool state = digitalRead(_outPin);
            if (state != _status.motion) {
                _status.motion = state;
                if (state) _status.lastMotionMs = now;
                Serial.printf("[RADAR] OUT=%d\n", state ? 1 : 0);
            }
        }

        if (_uartEnabled) {
            size_t drained = 0;
            while (Serial1.available() > 0 && drained < 64) {
                uint8_t b = static_cast<uint8_t>(Serial1.read());
                _status.lastByte = b;
                _status.uartBytes++;
                _status.uartSeen = true;
                drained++;
            }
            if (drained > 0 && (now - _lastLogMs) >= 1000) {
                _lastLogMs = now;
                Serial.printf("[RADAR] UART bytes=%u last=0x%02X\n",
                              (unsigned)_status.uartBytes, _status.lastByte);
            }
        }
    }

    const RadarStatus& status() const { return _status; }

private:
    int _outPin = -1;
    int _rxPin = -1;
    int _txPin = -1;
    uint32_t _baud = 256000;
    bool _uartEnabled = false;
    uint32_t _lastLogMs = 0;
    RadarStatus _status;
};
