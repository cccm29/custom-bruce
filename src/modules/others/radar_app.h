#pragma once
#include <Arduino.h>
#include "../radar/radar_tracker.h"
#ifndef RADAR_OUT_PIN
#define RADAR_OUT_PIN 4
#endif
#ifndef RADAR_RX_PIN
#define RADAR_RX_PIN 5
#endif
#ifndef RADAR_TX_PIN
#define RADAR_TX_PIN 6
#endif
namespace RadarApp {
    inline RadarTracker tracker;
    inline bool initialized = false;

    inline void begin(int outPin, int rxPin = -1, int txPin = -1, uint32_t baud = 256000) {
        if (!initialized) {
            tracker.begin(outPin, rxPin, txPin, baud);
            initialized = true;
        }
    }

    inline void poll() {
        if (initialized) {
            tracker.poll();
        }
    }
}
