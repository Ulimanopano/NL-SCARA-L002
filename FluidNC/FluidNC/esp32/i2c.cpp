// Copyright 2022 - Mitch Bradley
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

#include "Platform.h"
#if !USE_ARDUINO_I2C_DRIVER

#    include <driver/i2c.h>
#    include <driver/gpio.h>
#    include <esp_timer.h>
#    include <esp_rom_sys.h>  // esp_rom_delay_us
#    include <algorithm>

#    include "Driver/fluidnc_i2c.h"
#    include "Logging.h"

// cppcheck-suppress unusedFunction
bool i2c_master_init(objnum_t bus_number, pinnum_t sda_pin, pinnum_t scl_pin, uint32_t frequency) {
    i2c_config_t conf     = {};
    conf.mode             = I2C_MODE_MASTER;
    conf.sda_io_num       = (gpio_num_t)sda_pin;
    conf.scl_io_num       = (gpio_num_t)scl_pin;
    conf.sda_pullup_en    = GPIO_PULLUP_ENABLE;
    conf.scl_pullup_en    = GPIO_PULLUP_ENABLE;
    conf.master.clk_speed = frequency;

    esp_err_t ret = i2c_param_config((i2c_port_t)bus_number, &conf);
    if (ret != ESP_OK) {
        log_error("i2c_param_config failed");
        return true;
    }
    ret = i2c_driver_install((i2c_port_t)bus_number, conf.mode, 0, 0, 0);
    if (ret != ESP_OK) {
        return true;
    }

    // Source: esp32-hal-i2c.c

    // Clock Stretching Timeout: 20b:esp32, 5b:esp32-c3, 24b:esp32-s2
    //
    // #ifdef CONFIG_IDF_TARGET_ESP32S3
    //     i2c_set_timeout((i2c_port_t)bus_number, 0x0000001FU);
    // #else
    //     i2c_set_timeout((i2c_port_t)bus_number, 0xfffff);
    // #endif
    return false;
}

// cppcheck-suppress unusedFunction
int i2c_write(objnum_t bus_number, uint8_t address, const uint8_t* data, size_t count) {
#    if 0
        esp_err_t        ret = ESP_FAIL;
        i2c_cmd_handle_t cmd = NULL;

        //short implementation does not support zero size writes (example when scanning) PR in IDF?
        //ret =  i2c_master_write_to_device((i2c_port_t)bus_number, address, buff, size, timeOutMillis / portTICK_PERIOD_MS);

        uint8_t cmd_buff[I2C_LINK_RECOMMENDED_SIZE(1)] = { 0 };

        cmd = i2c_cmd_link_create_static(cmd_buff, I2C_LINK_RECOMMENDED_SIZE(1));
        ret = i2c_master_start(cmd);
        if (ret != ESP_OK) {
            goto end;
        }
        ret = i2c_master_write_byte(cmd, (address << 1) | I2C_MASTER_WRITE, true);
        if (ret != ESP_OK) {
            goto end;
        }
        if (count) {
            ret = i2c_master_write(cmd, data, count, true);
            if (ret != ESP_OK) {
                goto end;
            }
        }
        ret = i2c_master_stop(cmd);
        if (ret != ESP_OK) {
            goto end;
        }
        ret = i2c_master_cmd_begin((i2c_port_t)bus_number, cmd, 10 / portTICK_PERIOD_MS);

    end:
        if (cmd != NULL) {
            i2c_cmd_link_delete_static(cmd);
        }
        return ret ? -1 : count;
#    else
    auto err = i2c_master_write_to_device((i2c_port_t)bus_number, address, data, count, 10 / portTICK_PERIOD_MS);
    if (err == ESP_OK) {
        return count;
    } else {
        return -1;
    }
#    endif
}

// cppcheck-suppress unusedFunction
int i2c_read(objnum_t bus_number, uint8_t address, uint8_t* data, size_t count) {
    return i2c_master_read_from_device((i2c_port_t)bus_number, address, data, count, 10 / portTICK_PERIOD_MS) ? -1 : count;
}

// Microseconds until the pin reads high, or -1 after timeout_us
static int32_t wait_high_us(gpio_num_t pin, int32_t timeout_us) {
    int64_t start = esp_timer_get_time();
    while (!gpio_get_level(pin)) {
        int64_t elapsed = esp_timer_get_time() - start;
        if (elapsed > timeout_us) {
            return -1;
        }
    }
    return int32_t(esp_timer_get_time() - start);
}

// Hands both pins from the I2C peripheral to plain open-drain GPIO, released
static void detach_pins(objnum_t bus_number, gpio_num_t sda, gpio_num_t scl) {
    i2c_driver_delete(i2c_port_t(bus_number));
    for (auto pin : { sda, scl }) {
        gpio_reset_pin(pin);  // detaches the I2C signals from the pin
        gpio_set_direction(pin, GPIO_MODE_INPUT_OUTPUT_OD);
        gpio_set_pull_mode(pin, GPIO_PULLUP_ONLY);
        gpio_set_level(pin, 1);
    }
}

static void test_line(gpio_num_t pin, I2CLineTest& result) {
    // Open drain: level 1 releases the line, level 0 pulls it low
    gpio_set_level(pin, 1);
    gpio_set_pull_mode(pin, GPIO_PULLUP_ONLY);
    esp_rom_delay_us(100);
    result.idleHigh = gpio_get_level(pin);

    gpio_set_level(pin, 0);
    esp_rom_delay_us(100);
    result.drivesLow = !gpio_get_level(pin);

    gpio_set_level(pin, 1);
    result.riseUs = wait_high_us(pin, 10000);

    gpio_set_pull_mode(pin, GPIO_FLOATING);
    gpio_set_level(pin, 0);
    esp_rom_delay_us(100);
    gpio_set_level(pin, 1);
    result.riseNoPullUs = wait_high_us(pin, 10000);

    gpio_set_pull_mode(pin, GPIO_PULLUP_ONLY);
}

// cppcheck-suppress unusedFunction
bool i2c_line_test(objnum_t     bus_number,
                   pinnum_t     sda_pin,
                   pinnum_t     scl_pin,
                   uint32_t     frequency,
                   I2CLineTest& sda,
                   I2CLineTest& scl,
                   int&         stuckClocks,
                   bool&        sdaLowAfter) {
    auto sdaPin = gpio_num_t(sda_pin);
    auto sclPin = gpio_num_t(scl_pin);

    detach_pins(bus_number, sdaPin, sclPin);

    test_line(sdaPin, sda);
    test_line(sclPin, scl);

    // Bus recovery: 9 clocks with SDA released, then a STOP
    stuckClocks = 0;
    for (int i = 0; i < 9; ++i) {
        gpio_set_level(sclPin, 0);
        esp_rom_delay_us(5);
        gpio_set_level(sclPin, 1);
        if (wait_high_us(sclPin, 1000) < 0) {
            ++stuckClocks;
        }
        esp_rom_delay_us(5);
    }
    gpio_set_level(sclPin, 0);
    esp_rom_delay_us(5);
    gpio_set_level(sdaPin, 0);
    esp_rom_delay_us(5);
    gpio_set_level(sclPin, 1);
    esp_rom_delay_us(5);
    gpio_set_level(sdaPin, 1);
    esp_rom_delay_us(100);
    sdaLowAfter = !gpio_get_level(sdaPin);

    i2c_master_init(bus_number, sda_pin, scl_pin, frequency);
    return true;
}

// Half of the bit-bang clock period: 50 us (~10 kHz) for the diagnostics, set by i2c_bb_init()
static uint32_t bb_half_us = 50;

// Releases SCL and waits for it to go high; returns false if held low for over 1 ms
static bool bb_scl_high(gpio_num_t scl) {
    gpio_set_level(scl, 1);
    return wait_high_us(scl, 1000) >= 0;
}

// Sends one byte MSB first and returns true if the slave pulled SDA low (ACK)
static bool bb_write_byte(gpio_num_t sda, gpio_num_t scl, uint8_t value, int& stretched) {
    for (int bit = 7; bit >= 0; --bit) {
        gpio_set_level(sda, (value >> bit) & 1);
        esp_rom_delay_us(bb_half_us);
        if (!bb_scl_high(scl)) {
            ++stretched;
        }
        esp_rom_delay_us(bb_half_us);
        gpio_set_level(scl, 0);
    }
    gpio_set_level(sda, 1);  // release SDA for the ACK bit
    esp_rom_delay_us(bb_half_us);
    if (!bb_scl_high(scl)) {
        ++stretched;
    }
    bool ack = !gpio_get_level(sda);
    esp_rom_delay_us(bb_half_us);
    gpio_set_level(scl, 0);
    return ack;
}

// Reads one byte MSB first, then sends ACK (more bytes follow) or NACK (last byte)
static uint8_t bb_read_byte(gpio_num_t sda, gpio_num_t scl, bool ack, int& stretched) {
    uint8_t value = 0;
    gpio_set_level(sda, 1);  // the slave drives SDA
    for (int bit = 0; bit < 8; ++bit) {
        esp_rom_delay_us(bb_half_us);
        if (!bb_scl_high(scl)) {
            ++stretched;
        }
        value = (value << 1) | gpio_get_level(sda);
        esp_rom_delay_us(bb_half_us);
        gpio_set_level(scl, 0);
    }
    gpio_set_level(sda, ack ? 0 : 1);
    esp_rom_delay_us(bb_half_us);
    if (!bb_scl_high(scl)) {
        ++stretched;
    }
    esp_rom_delay_us(bb_half_us);
    gpio_set_level(scl, 0);
    gpio_set_level(sda, 1);
    return value;
}

// START, or repeated START when SCL is low: SDA falls while SCL is high
static void bb_start(gpio_num_t sda, gpio_num_t scl, int& stretched) {
    gpio_set_level(sda, 1);
    esp_rom_delay_us(bb_half_us);
    if (!bb_scl_high(scl)) {
        ++stretched;
    }
    esp_rom_delay_us(bb_half_us);
    gpio_set_level(sda, 0);
    esp_rom_delay_us(bb_half_us);
    gpio_set_level(scl, 0);
}

// STOP: SDA rises while SCL is high
static void bb_stop(gpio_num_t sda, gpio_num_t scl, int& stretched) {
    gpio_set_level(sda, 0);
    esp_rom_delay_us(bb_half_us);
    if (!bb_scl_high(scl)) {
        ++stretched;
    }
    esp_rom_delay_us(bb_half_us);
    gpio_set_level(sda, 1);
    esp_rom_delay_us(2 * bb_half_us);
}

// cppcheck-suppress unusedFunction
bool i2c_bitbang_read_test(objnum_t       bus_number,
                           pinnum_t       sda_pin,
                           pinnum_t       scl_pin,
                           uint32_t       frequency,
                           const uint8_t* addresses,
                           int            n,
                           uint8_t        reg,
                           int            reps,
                           int*           okCounts,
                           uint16_t*      values,
                           int32_t*       sums,
                           int*           mismatches) {
    auto sda = gpio_num_t(sda_pin);
    auto scl = gpio_num_t(scl_pin);
    detach_pins(bus_number, sda, scl);

    int stretched = 0;
    for (int i = 0; i < n; ++i) {
        okCounts[i]   = 0;
        mismatches[i] = 0;
        values[i]     = 0;
        sums[i]       = 0;
        bool haveFirst = false;
        uint16_t first = 0;
        for (int r = 0; r < reps; ++r) {
            uint8_t address = addresses[i];
            bb_start(sda, scl, stretched);
            bool ok = bb_write_byte(sda, scl, uint8_t(address << 1), stretched) && bb_write_byte(sda, scl, reg, stretched);
            if (ok) {
                bb_start(sda, scl, stretched);
                ok = bb_write_byte(sda, scl, uint8_t((address << 1) | 1), stretched);
            }
            if (ok) {
                uint8_t  hi    = bb_read_byte(sda, scl, true, stretched);
                uint8_t  lo    = bb_read_byte(sda, scl, false, stretched);
                uint16_t value = uint16_t((hi << 8) | lo);
                ++okCounts[i];
                values[i] = value;
                sums[i] += int16_t(value);
                if (!haveFirst) {
                    first     = value;
                    haveFirst = true;
                } else if (value != first) {
                    ++mismatches[i];
                }
            }
            bb_stop(sda, scl, stretched);
        }
    }

    i2c_master_init(bus_number, sda_pin, scl_pin, frequency);
    return true;
}

// cppcheck-suppress unusedFunction
int i2c_bitbang_scan(objnum_t bus_number,
                     pinnum_t sda_pin,
                     pinnum_t scl_pin,
                     uint32_t frequency,
                     uint8_t  first,
                     uint8_t  last,
                     uint8_t* found,
                     int      max_found,
                     int&     stretched) {
    auto sda = gpio_num_t(sda_pin);
    auto scl = gpio_num_t(scl_pin);
    detach_pins(bus_number, sda, scl);

    int n     = 0;
    stretched = 0;
    for (int address = first; address <= last; ++address) {
        bb_start(sda, scl, stretched);
        bool ack = bb_write_byte(sda, scl, uint8_t(address << 1), stretched);  // write direction
        bb_stop(sda, scl, stretched);

        if (ack && n < max_found) {
            found[n++] = uint8_t(address);
        }
    }

    i2c_master_init(bus_number, sda_pin, scl_pin, frequency);
    return n;
}
// Software I2C master used instead of the peripheral, see fluidnc_i2c.h
static gpio_num_t bb_sda = GPIO_NUM_NC;
static gpio_num_t bb_scl = GPIO_NUM_NC;

// cppcheck-suppress unusedFunction
bool i2c_bb_init(objnum_t bus_number, pinnum_t sda_pin, pinnum_t scl_pin, uint32_t frequency) {
    bb_sda     = gpio_num_t(sda_pin);
    bb_scl     = gpio_num_t(scl_pin);
    bb_half_us = std::max<uint32_t>(1, 500000 / std::max<uint32_t>(frequency, 1));
    detach_pins(bus_number, bb_sda, bb_scl);
    return true;
}

// cppcheck-suppress unusedFunction
int i2c_bb_write(uint8_t address, const uint8_t* data, size_t count) {
    int  stretched = 0;
    bb_start(bb_sda, bb_scl, stretched);
    bool ok = bb_write_byte(bb_sda, bb_scl, uint8_t(address << 1), stretched);
    for (size_t i = 0; ok && i < count; ++i) {
        ok = bb_write_byte(bb_sda, bb_scl, data[i], stretched);
    }
    bb_stop(bb_sda, bb_scl, stretched);
    return ok && !stretched ? int(count) : -1;
}

// cppcheck-suppress unusedFunction
int i2c_bb_read(uint8_t address, uint8_t* data, size_t count) {
    int  stretched = 0;
    bb_start(bb_sda, bb_scl, stretched);
    bool ok = bb_write_byte(bb_sda, bb_scl, uint8_t((address << 1) | 1), stretched);
    for (size_t i = 0; ok && i < count; ++i) {
        data[i] = bb_read_byte(bb_sda, bb_scl, i + 1 < count, stretched);
    }
    bb_stop(bb_sda, bb_scl, stretched);
    return ok && !stretched ? int(count) : -1;
}
#endif
