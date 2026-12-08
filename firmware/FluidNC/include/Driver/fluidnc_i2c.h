// Copyright 2022 - Mitch Bradley
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

#pragma once

#include "Pins/PinDetail.h"  // pinnum_t

// I2C interface

bool i2c_master_init(objnum_t bus_number, pinnum_t sda_pin, pinnum_t scl_pin, uint32_t frequency);
int  i2c_write(objnum_t bus_number, uint8_t address, const uint8_t* data, size_t count);
int  i2c_read(objnum_t bus_number, uint8_t address, uint8_t* data, size_t count);

// Electrical test of one bus line, done with the I2C peripheral detached
struct I2CLineTest {
    bool    idleHigh;     // reads high when released, internal pull-up on
    bool    drivesLow;    // reads low while the ESP32 drives it low
    int32_t riseUs;       // time to read high after release, internal pull-up on; -1 = never
    int32_t riseNoPullUs; // same with the internal pull-up off (external pull-ups only); -1 = never
};

// Tests SDA and SCL, then clocks SCL 9 times and sends a STOP to free a slave
// that holds SDA low.  stuckClocks counts clocks where SCL did not go high;
// sdaLowAfter says SDA was still low after that.  The bus is re-initialized at
// the end.  Returns false if not supported by the driver.
bool i2c_line_test(objnum_t   bus_number,
                   pinnum_t   sda_pin,
                   pinnum_t   scl_pin,
                   uint32_t   frequency,
                   I2CLineTest& sda,
                   I2CLineTest& scl,
                   int&       stuckClocks,
                   bool&      sdaLowAfter);

// Scans addresses first..last by bit-banging the pins at about 10 kHz, bypassing
// the I2C peripheral, and stores the addresses that ACK in found[].  stretched
// counts clocks where SCL stayed low for over 1 ms.  The bus is re-initialized at
// the end.  Returns the number found, or -1 if not supported by the driver.
int i2c_bitbang_scan(objnum_t bus_number,
                     pinnum_t sda_pin,
                     pinnum_t scl_pin,
                     uint32_t frequency,
                     uint8_t  first,
                     uint8_t  last,
                     uint8_t* found,
                     int      max_found,
                     int&     stretched);

// Reads the 16-bit register reg of each of the n addresses reps times by
// bit-banging, to check data integrity without the I2C peripheral.  okCounts[i]
// counts complete transfers with every byte ACKed; values[i] is the last value
// read, sums[i] the sum of the values read as signed 16-bit, and mismatches[i]
// counts reads that differed from the first one.  The bus is re-initialized at
// the end.  Returns false if not supported.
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
                           int*           mismatches);

// Software (bit-banged) I2C master on the bus pins, for boards where the I2C
// peripheral does not work.  i2c_bb_init() detaches the peripheral from the
// pins; frequency sets the bit rate.  Read/write return count, or -1 on a NACK
// or when SCL is held low.  i2c_bb_init() returns false if not supported.
bool i2c_bb_init(objnum_t bus_number, pinnum_t sda_pin, pinnum_t scl_pin, uint32_t frequency);
int  i2c_bb_write(uint8_t address, const uint8_t* data, size_t count);
int  i2c_bb_read(uint8_t address, uint8_t* data, size_t count);
