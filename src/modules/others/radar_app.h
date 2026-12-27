#pragma once
#include <Arduino.h>
#include "../radar/radar_tracker.h"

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
