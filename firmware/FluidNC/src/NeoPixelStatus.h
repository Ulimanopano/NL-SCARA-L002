// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

#pragma once

#include "Config.h"
#include "Module.h"
#include "Stepping.h"

#include <esp_err.h>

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

public:
    // Diagnostic ($NeoPixel/Test): hold the data line at a fixed level so it
    // can be checked with a multimeter.  Normal = run the ring as usual.
    // Solid = whole ring one color, frame re-sent every 100 ms.
    enum class TestMode { Normal, High, Low, Solid };
    bool     setTestMode(TestMode mode, Color color = { 0, 0, 0 });
    TestMode testMode() const { return _testMode; }

    // Transmit statistics, reported by $NeoPixel/Test
    uint32_t  framesSent() const { return _framesSent; }
    uint32_t  sendErrors() const { return _sendErrors; }
    uint32_t  busySkips() const { return _busySkips; }
    esp_err_t lastError() const { return _lastError; }

private:
    TestMode  _testMode   = TestMode::Normal;
    Color     _testColor  = { 0, 0, 0 };
    uint32_t  _framesSent = 0;
    uint32_t  _sendErrors = 0;
    uint32_t  _busySkips  = 0;
    esp_err_t _lastError  = 0;
};

extern NeoPixelStatus* neopixel_status;
