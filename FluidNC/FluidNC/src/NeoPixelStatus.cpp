// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

#include "NeoPixelStatus.h"
#include "NutsBolts.h"  // get_ms
#include "System.h"     // sys
#include "Machine/MachineConfig.h"

#include <driver/rmt.h>

namespace {
    const NeoPixelStatus::Color COLOR_RED    = { 255, 0, 0 };
    const NeoPixelStatus::Color COLOR_GREEN  = { 0, 255, 0 };
    const NeoPixelStatus::Color COLOR_BLUE   = { 0, 0, 255 };
    const NeoPixelStatus::Color COLOR_ORANGE = { 255, 165, 0 };
    const NeoPixelStatus::Color COLOR_WHITE  = { 255, 255, 255 };
    const NeoPixelStatus::Color COLOR_OFF    = { 0, 0, 0 };

    const rmt_channel_t NEO_RMT = RMT_CHANNEL_7;

    // clk_div 2 -> 40 MHz, 25 ns per tick. WS2812B: 0 = 0.4/0.85 us, 1 = 0.8/0.45 us
    const uint16_t T0H = 16, T0L = 34, T1H = 32, T1L = 18;

    rmt_item32_t items[NeoPixelStatus::NUM_LEDS * 24];

    const uint8_t sectorStart[] = { 0, 4, 8, 12 };
    const uint8_t sectorEnd[]   = { 3, 7, 11, 13 };
    const NeoPixelStatus::Color sectorColor[] = { COLOR_RED, COLOR_GREEN, COLOR_BLUE, COLOR_ORANGE };
}

void NeoPixelStatus::setSector(uint8_t start, uint8_t end, Color color) {
    for (uint8_t i = start; i <= end && i < NUM_LEDS; ++i) {
        _leds[i] = color;
    }
}

void NeoPixelStatus::init() {
    rmt_config_t cfg  = RMT_DEFAULT_CONFIG_TX((gpio_num_t)NEO_PIN, NEO_RMT);
    cfg.clk_div       = 2;
    cfg.mem_block_num = 1;
    if (rmt_config(&cfg) != ESP_OK || rmt_driver_install(NEO_RMT, 0, 0) != ESP_OK) {
        log_warn("NeoPixel ring: RMT init failed on gpio." << int(NEO_PIN));
        return;
    }
    _ready = true;

    auto n_axis = config->_axes->_numberAxis;
    for (int i = 0; i < N_AXES && i < n_axis; ++i) {
        _lastSteps[i] = Stepping::getSteps(axis_t(i));
    }
    sendData();  // start dark
    log_info("NeoPixel ring: " << int(NUM_LEDS) << " LEDs on gpio." << int(NEO_PIN));
}

void NeoPixelStatus::poll() {
    if (!_ready) {
        return;
    }
    uint32_t now = get_ms();
    if (now - _lastUpdateMs < 20) {
        return;
    }
    _lastUpdateMs = now;

    setSector(0, NUM_LEDS - 1, COLOR_OFF);

    // An axis is "moving" while its step count changes, plus OFF_DELAY_MS
    auto n_axis = config->_axes->_numberAxis;
    for (int i = 0; i < N_AXES && i < n_axis; ++i) {
        steps_t steps = Stepping::getSteps(axis_t(i));
        if (steps != _lastSteps[i]) {
            _lastSteps[i]  = steps;
            _lastMoveMs[i] = now;
            _moving[i]     = true;
        } else if (_moving[i] && now - _lastMoveMs[i] >= OFF_DELAY_MS) {
            _moving[i] = false;
        }
        if (_moving[i]) {
            setSector(sectorStart[i], sectorEnd[i], sectorColor[i]);
        }
    }

    // Alarm: whole ring blinks white, 500 ms on / 500 ms off
    if (sys.state() == State::Alarm && (now / 500) % 2 == 0) {
        setSector(0, NUM_LEDS - 1, COLOR_WHITE);
    }

    sendData();
}

void NeoPixelStatus::sendData() {
    if (!_forceSend && memcmp(_leds, _sent, sizeof(_leds)) == 0) {
        return;  // nothing changed
    }
    // Previous frame still going out: try again on the next poll
    if (rmt_wait_tx_done(NEO_RMT, 0) != ESP_OK) {
        return;
    }
    int n = 0;
    for (int i = 0; i < NUM_LEDS; ++i) {
        uint8_t grb[3] = { _leds[i].g, _leds[i].r, _leds[i].b };
        for (int c = 0; c < 3; ++c) {
            for (int bit = 7; bit >= 0; --bit) {
                bool one          = (grb[c] >> bit) & 1;
                items[n].level0    = 1;
                items[n].duration0 = one ? T1H : T0H;
                items[n].level1    = 0;
                items[n].duration1 = one ? T1L : T0L;
                ++n;
            }
        }
    }
    // The idle line stays low between frames (>= 20 ms), which is the WS2812 reset
    rmt_write_items(NEO_RMT, items, n, false);
    memcpy(_sent, _leds, sizeof(_leds));
    _forceSend = false;
}

// Instancia global para acceso desde el sistema
NeoPixelStatus* neopixel_status = nullptr;
