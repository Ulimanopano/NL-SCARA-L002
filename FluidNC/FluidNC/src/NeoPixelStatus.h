// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

#pragma once

#include "Config.h"
#include "Module.h"
#include "Stepping.h"

/**
 * NeoPixel Status Ring for SCARA Robot.
 * Controls a 16-LED WS2812B ring on GPIO15 through RMT channel 7
 * (the RMT stepping engine allocates channels from 0 upward).
 *
 * Mapping:
 * LEDs 0-3:   Axis X (Red)
 * LEDs 4-7:   Axis Y (Green)
 * LEDs 8-11:  Axis Z (Blue)
 * LEDs 12-13: Axis A (Orange)
 * LEDs 14-15: Tool (not wired yet)
 * Alarm state: the whole ring blinks white.
 */

class NeoPixelStatus : public Module {
public:
    struct Color {
        uint8_t r, g, b;
    };

    static const uint8_t NUM_LEDS = 16;
    static const uint8_t NEO_PIN  = 15;

    NeoPixelStatus(const char* name) : Module(name) {}
    void init() override;
    void poll() override;

private:
    static const int N_AXES       = 4;
    static const int OFF_DELAY_MS = 100;

    Color    _leds[NUM_LEDS]          = {};
    Color    _sent[NUM_LEDS]          = {};
    bool     _ready                   = false;
    bool     _forceSend               = true;
    uint32_t _lastUpdateMs            = 0;
    steps_t  _lastSteps[N_AXES]       = { 0 };
    uint32_t _lastMoveMs[N_AXES]      = { 0 };
    bool     _moving[N_AXES]          = { false };

    void setSector(uint8_t start, uint8_t end, Color color);
    void sendData();
};

extern NeoPixelStatus* neopixel_status;
