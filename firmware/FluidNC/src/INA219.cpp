// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

/*
INA219 current monitor module.

Reads up to 5 INA219 sensors on an I2C bus, one sensor per poll() step so the
main loop is never blocked for long.  Each sensor can trip a MotorOvercurrent
alarm (State::Alarm, cleared with $X) and the readings can be appended to the
realtime status report as |Imot:a0,a1,a2,a3,a4 and |Vmot:v0,...  $INA prints the readings.

Example config:

ina219:
  i2c_num: 0
  poll_ms: 100
  trip_samples: 3
  report_status: true
  sensor0:
    name: X
    address: 0x40
    shunt_ohms: 0.1
    max_amps: 1.5
    tool_max_amps: 1=0 100=2.5   # optional, per M6 tool number
*/

#include "Config.h"

#if MAX_N_I2C
#    include "INA219.h"
#    include "Module.h"
#    include "Machine/MachineConfig.h"
#    include "MotionControl.h"  // mc_critical
#    include "NutsBolts.h"      // get_ms
#    include "Settings.h"       // UserCommand, anyState
#    include "Protocol.h"
#    include "State.h"
#    include "Alarm.h"
#    include "MyIOStream.h"  // setprecision
#    include "GCode.h"       // gc_state.current_tool
#    include "Driver/watchdog.h"  // feed_watchdog
#    include "Driver/fluidnc_i2c.h"  // i2c_line_test

#    include <cmath>
#    include <cstdio>
#    include <cstring>
#    include <cstdlib>
#    include <algorithm>
#    include <utility>
#    include <vector>
#    include <mutex>

namespace {
    // INA219 registers
    const uint8_t REG_CONFIG = 0x00;
    const uint8_t REG_SHUNT  = 0x01;  // signed, LSB = 10 uV
    const uint8_t REG_BUS    = 0x02;  // bits 15..3, LSB = 4 mV

    // 32V bus range, PGA /8 (+-320 mV shunt), 12-bit ADCs, continuous shunt+bus.
    // With a 0.1 ohm shunt that is a +-3.2 A range.
    const uint16_t CONFIG_VALUE = 0x399F;

    const uint8_t MAX_FAILURES = 5;

    // A healthy transfer takes well under 1 ms.  One that takes longer than this means the
    // driver waited out a bus timeout , so the
    // sensor goes offline at once instead of blocking the main loop MAX_FAILURES times.
    const uint32_t STALL_MS = 50;

    // Samples averaged by INA219::measure()
    const int MEASURE_SAMPLES = 4;

    class INA219Sensor : public Configuration::Configurable {
    public:
        INA219Sensor(objnum_t index) : _index(index) {}

        objnum_t    _index;
        std::string _name;
        std::string _addressText = "0x40";
        float       _shuntOhms   = 0.1f;
        float       _maxAmps     = 0.0f;
        std::string _toolMaxText;
        uint32_t    _i2cNum = MAX_N_I2C;  // MAX_N_I2C = use the bus of the ina219 section

        // (tool number, max amps), sorted by tool number
        std::vector<std::pair<uint32_t, float>> _toolMax;
        bool                                    _toolMaxError = false;

        uint8_t _address  = 0x40;
        bool    _online   = false;
        uint8_t _failures = 0;
        uint8_t _over     = 0;
        float   _amps     = 0.0f;
        float   _volts    = 0.0f;
        bool    _invert   = false;

        // Sign applied to the shunt reading (see the invert config item)
        float sign() const { return _invert ? -1.0f : 1.0f; }

        void group(Configuration::HandlerBase& handler) override {
            // @config i2c_num
            // @default (the ina219 i2c_num)
            // Optional: put this sensor on another i2cN bus (for example a tool sensor on i2c1).
            handler.item("i2c_num", _i2cNum, 0, MAX_N_I2C);

            // @config name
            // @default sensorN
            // Label used in alarm messages and in $INA output.
            handler.item("name", _name, 0, 16);

            // @config address
            // @default 0x40
            // 7-bit I2C address, 0x40..0x4F (set by A0/A1). Decimal or 0x hex.
            handler.item("address", _addressText, 1, 6);

            // @config shunt_ohms
            // @default 0.1
            // Value of the shunt resistor in ohms.
            handler.item("shunt_ohms", _shuntOhms, 0.001f, 100.0f);

            // @config max_amps
            // @default 0
            // Current above which a MotorOvercurrent alarm is raised. 0 = measure only.
            handler.item("max_amps", _maxAmps, 0.0f, 100.0f);

            // @config tool_max_amps
            // @default ""
            // Per-tool limits as "tool=amps" pairs, e.g. "1=0 100=2.5". The entry with the
            // highest tool number <= the current tool applies; below the first entry,
            // max_amps applies. 0 = measure only for that tool.
            handler.item("tool_max_amps", _toolMaxText, 0, 128);

            // @config invert
            // @default false
            // Flip the sign of the current, for a module wired with VIN+ and VIN- swapped
            // relative to the current flow.  Limits compare the magnitude either way.
            handler.item("invert", _invert);
        }

        // Max amps for the given tool; 0 means no alarm
        float limitFor(uint32_t tool) const {
            float limit = _maxAmps;
            for (auto& entry : _toolMax) {
                if (entry.first > tool) {
                    break;
                }
                limit = entry.second;
            }
            return limit;
        }

        void afterParse() override {
            if (_name.empty()) {
                _name = "sensor" + std::to_string(_index);
            }
            char* end   = nullptr;
            auto  value = strtoul(_addressText.c_str(), &end, 0);
            _address    = (end && *end == '\0' && value <= 0x7f) ? uint8_t(value) : 0;

            _toolMax.clear();
            _toolMaxError = false;
            const char* p = _toolMaxText.c_str();
            while (*p) {
                if (*p == ' ') {
                    ++p;
                    continue;
                }
                char* next;
                auto  tool = strtoul(p, &next, 10);
                if (next == p || *next != '=') {
                    _toolMaxError = true;
                    break;
                }
                p          = next + 1;
                float amps = strtof(p, &next);
                if (next == p || amps < 0.0f) {
                    _toolMaxError = true;
                    break;
                }
                p = next;
                _toolMax.emplace_back(uint32_t(tool), amps);
            }
            std::sort(_toolMax.begin(), _toolMax.end());
        }

        void validate() override {
            Assert(_address >= 0x40 && _address <= 0x4f, "INA219 %s: address must be 0x40..0x4F", _name.c_str());
            Assert(!_toolMaxError, "INA219 %s: tool_max_amps must look like 1=0 100=2.5", _name.c_str());
        }

        std::string addressString() const {
            char buf[8];
            snprintf(buf, sizeof(buf), "0x%02X", _address);
            return buf;
        }
    };

    class INA219Monitor : public ConfigurableModule, public Module {
        static const int MAX_SENSORS = 5;

        static INA219Monitor* _instance;

        uint32_t      _i2cNum       = 0;
        uint32_t      _pollMs       = 100;
        uint32_t      _tripSamples  = 3;
        bool          _reportStatus = false;
        INA219Sensor* _sensors[MAX_SENSORS] = { nullptr };

        Machine::I2CBus* _bus        = nullptr;
        int              _next       = 0;
        uint32_t         _lastMs     = 0;
        uint32_t         _intervalMs = 100;
        int32_t          _lastTool   = 0;
        uint32_t         _holdoffMs  = 0;  // get_ms() until which alarms are suppressed
        bool             _bitbang    = false;

        // poll() runs in the polling task, $INA and measure() in the main task.  The lock keeps
        // their transfers (and a register pointer write with its read) from interleaving.
        std::recursive_mutex _lock;

        // gc_state.current_tool is -1 until the first M6/M61
        static uint32_t currentTool() { return gc_state.current_tool < 0 ? 0 : uint32_t(gc_state.current_tool); }

        uint32_t _curBus = 0;  // i2c bus that _bus (and the bit-bang state) points to

        // Points _bus (and the bit-bang driver) at bus n.  Caller must hold _lock.
        bool selectBus(uint32_t n) {
            if (n >= MAX_N_I2C || !config->_i2c[n]) {
                return false;
            }
            if (_bus && n == _curBus) {
                return true;
            }
            _bus    = config->_i2c[n];
            _curBus = n;
            if (_bitbang) {
                startBitbang();
            }
            return true;
        }

        bool selectBusFor(const INA219Sensor& s) { return selectBus(s._i2cNum >= MAX_N_I2C ? _i2cNum : s._i2cNum); }

        void startBitbang() {
            auto caps = Pin::Capabilities::Native | Pin::Capabilities::Input | Pin::Capabilities::Output;
            if (!i2c_bb_init(_bus->_busNumber, _bus->_sda.getNative(caps), _bus->_scl.getNative(caps), _bus->_frequency)) {
                log_warn("INA219: bitbang not supported on this platform, using the I2C peripheral");
                _bitbang = false;
            }
        }

        int busWrite(uint8_t address, const uint8_t* data, size_t count) {
            return _bitbang ? i2c_bb_write(address, data, count) : _bus->write(address, data, count);
        }

        int busRead(uint8_t address, uint8_t* data, size_t count) {
            return _bitbang ? i2c_bb_read(address, data, count) : _bus->read(address, data, count);
        }

        bool readRegister(const INA219Sensor& s, uint8_t reg, int16_t& value) {
            std::lock_guard<std::recursive_mutex> guard(_lock);
            if (!selectBusFor(s)) {
                return false;
            }
            uint8_t address = s._address;
            if (busWrite(address, &reg, 1) != 1) {
                return false;
            }
            uint8_t buf[2];
            if (busRead(address, buf, 2) != 2) {
                return false;
            }
            value = int16_t((buf[0] << 8) | buf[1]);
            return true;
        }

        bool configure(INA219Sensor& s) {
            std::lock_guard<std::recursive_mutex> guard(_lock);
            uint8_t data[3] = { REG_CONFIG, uint8_t(CONFIG_VALUE >> 8), uint8_t(CONFIG_VALUE & 0xff) };
            if (!selectBusFor(s)) {
                s._online = false;
                return false;
            }
            s._online       = busWrite(s._address, data, 3) == 3;
            s._failures     = 0;
            s._over         = 0;
            return s._online;
        }

        // Configures every offline sensor.  Stops at the first stalled transfer, since the
        // rest would wait out the same bus timeout; returns false in that case.
        bool probeOffline(bool verbose) {
            bool ok = true;
            for (auto s : _sensors) {
                if (!s || s->_online) {
                    continue;
                }
                feed_watchdog();
                uint32_t start = get_ms();
                if (configure(*s)) {
                    if (verbose) {
                        log_info("INA219 " << s->_name << " at " << s->addressString() << " max_amps:" << s->_maxAmps);
                    }
                } else {
                    if (verbose) {
                        log_warn("INA219 " << s->_name << " at " << s->addressString() << " not found");
                    }
                    if (get_ms() - start > STALL_MS) {
                        ok = false;
                        break;
                    }
                }
            }
            updateInterval();
            return ok;
        }

        void updateInterval() {
            uint32_t n = 0;
            for (auto s : _sensors) {
                if (s && s->_online) {
                    ++n;
                }
            }
            // _pollMs is the period of a full sweep over all online sensors
            _intervalMs = n ? std::max<uint32_t>(1, _pollMs / n) : _pollMs;
        }

        void sample(INA219Sensor& s) {
            int16_t  shunt, bus;
            uint32_t start = get_ms();
            if (!readRegister(s, REG_SHUNT, shunt) || !readRegister(s, REG_BUS, bus)) {
                bool stalled = get_ms() - start > STALL_MS;
                if (++s._failures >= MAX_FAILURES || stalled) {
                    s._online = false;
                    log_warn("INA219 " << s._name << " (" << s.addressString() << ") stopped responding"
                                       << (stalled ? " (I2C timeout)" : "") << "; $INA retries");
                    updateInterval();
                }
                return;
            }
            s._failures = 0;
            s._amps     = s.sign() * shunt * 10e-6f / s._shuntOhms;
            s._volts    = (uint16_t(bus) >> 3) * 0.004f;

            float limit = s.limitFor(currentTool());
            if (limit <= 0.0f || fabsf(s._amps) <= limit || int32_t(get_ms() - _holdoffMs) < 0) {
                s._over = 0;
                return;
            }
            if (++s._over < _tripSamples) {
                return;
            }
            s._over = 0;
            if (state_is(State::Alarm) || state_is(State::Critical) || state_is(State::ConfigAlarm)) {
                return;
            }
            log_error("INA219 " << s._name << " overcurrent: " << setprecision(2) << s._amps << " A > " << setprecision(2) << limit << " A");
            // Stops motion; the default alarm path leaves motors enabled when idle_ms is 255
            mc_critical(ExecAlarm::MotorOvercurrent);
        }

        static void reportLine(Channel& out, const char* name, const Pin& pin, const I2CLineTest& t) {
            log_msg_to(out,
                       name << " " << pin.name() << " idle:" << (t.idleHigh ? "high" : "LOW") << " drive_low:"
                            << (t.drivesLow ? "ok" : "FAIL") << " rise:" << t.riseUs << "us rise_no_pullup:" << t.riseNoPullUs
                            << "us");
        }

        // $INA=pins: electrical test of SDA/SCL plus bus recovery; -1 us means it never went high
        static Error testLines(Channel& out) {
            auto        bus = _instance->_bus;
            auto        caps = Pin::Capabilities::Native | Pin::Capabilities::Input | Pin::Capabilities::Output;
            I2CLineTest sda, scl;
            int         stuckClocks;
            bool        sdaLowAfter;
            if (!i2c_line_test(bus->_busNumber,
                               bus->_sda.getNative(caps),
                               bus->_scl.getNative(caps),
                               bus->_frequency,
                               sda,
                               scl,
                               stuckClocks,
                               sdaLowAfter)) {
                log_msg_to(out, "I2C line test not supported on this platform");
                return Error::Ok;
            }
            reportLine(out, "SDA", bus->_sda, sda);
            reportLine(out, "SCL", bus->_scl, scl);
            log_msg_to(out, "Recovery: 9 clocks, " << stuckClocks << " with SCL held low; SDA after STOP:" << (sdaLowAfter ? "LOW" : "high"));
            if (_instance->_bitbang) {
                _instance->startBitbang();  // the test handed the pins back to the I2C peripheral
            }
            return Error::Ok;
        }

        static Error showReadings(const char* value, AuthenticationLevel auth_level, Channel& out) {
            auto self = _instance;
            if (!self || !self->_bus) {
                log_msg_to(out, "INA219 not available");
                return Error::Ok;
            }
            std::lock_guard<std::recursive_mutex> guard(self->_lock);
            self->selectBus(self->_i2cNum);  // scan/pins/bitscan work on the section's main bus
            if (value && strcmp(value, "scan") == 0) {
                // Probe the INA219 address range by writing only the register pointer, which
                // changes no INA219 setting.  A write is used because a read from an absent
                // address waits out a driver timeout instead of returning a quick NACK.
                int found = 0;
                for (uint8_t address = 0x40; address <= 0x4f; ++address) {
                    feed_watchdog();
                    uint32_t start = get_ms();
                    if (self->busWrite(address, &REG_SHUNT, 1) == 1) {
                        char hex[8];
                        snprintf(hex, sizeof(hex), "0x%02X", address);
                        log_msg_to(out, "I2C device at " << hex);
                        ++found;
                    } else if (get_ms() - start > STALL_MS) {
                        // Every other address would time out the same way
                        log_msg_to(out, "I2C transfer timed out (no device answering?); $INA=pins tests the lines");
                        break;
                    }
                }
                log_msg_to(out, "I2C scan: " << found << " device(s)");
                return Error::Ok;
            }
            if (value && strcmp(value, "pins") == 0) {
                return testLines(out);
            }
            if (value && strcmp(value, "bitscan") == 0) {
                // Same probe as scan but bit-banged, to tell driver problems from silent devices
                auto    bus  = self->_bus;
                auto    caps = Pin::Capabilities::Native | Pin::Capabilities::Input | Pin::Capabilities::Output;
                uint8_t found[16];
                int     stretched;
                int     n = i2c_bitbang_scan(
                    bus->_busNumber, bus->_sda.getNative(caps), bus->_scl.getNative(caps), bus->_frequency, 0x08, 0x77, found, 16, stretched);
                if (n < 0) {
                    log_msg_to(out, "I2C bit-bang scan not supported on this platform");
                    return Error::Ok;
                }
                for (int i = 0; i < n; ++i) {
                    char hex[8];
                    snprintf(hex, sizeof(hex), "0x%02X", found[i]);
                    log_msg_to(out, "Bit-bang ACK at " << hex);
                }
                log_msg_to(out, "Bit-bang scan 0x08-0x77: " << n << " device(s), " << stretched << " clock(s) held low");
                if (self->_bitbang) {
                    self->startBitbang();  // the scan handed the pins back to the I2C peripheral
                }
                return Error::Ok;
            }
            if (value && strcmp(value, "bitread") == 0) {
                // Bit-banged reads of the config register (0x399F after power-up) to check data integrity
                const int REPS = 20;
                auto      bus  = self->_bus;
                auto      caps = Pin::Capabilities::Native | Pin::Capabilities::Input | Pin::Capabilities::Output;
                auto      sda  = bus->_sda.getNative(caps);
                auto      scl  = bus->_scl.getNative(caps);
                uint8_t   found[16];
                int       stretched;
                int       n = i2c_bitbang_scan(bus->_busNumber, sda, scl, bus->_frequency, 0x40, 0x4f, found, 16, stretched);
                if (n < 0) {
                    log_msg_to(out, "I2C bit-bang not supported on this platform");
                    return Error::Ok;
                }
                int      okCounts[16], mismatches[16];
                uint16_t values[16];
                int32_t  sums[16];
                i2c_bitbang_read_test(
                    bus->_busNumber, sda, scl, bus->_frequency, found, n, REG_CONFIG, REPS, okCounts, values, sums, mismatches);
                for (int i = 0; i < n; ++i) {
                    char text[40];
                    snprintf(text, sizeof(text), "0x%02X config:0x%04X", found[i], values[i]);
                    log_msg_to(out, "Bit-bang read " << text << " ok:" << okCounts[i] << "/" << REPS << " changed:" << mismatches[i]);
                }

                // Current (average of REPS shunt readings) and VMOT voltage, to find which motor each sensor measures
                int      shuntOk[16], busOk[16];
                uint16_t busValues[16];
                int32_t  shuntSums[16];
                i2c_bitbang_read_test(
                    bus->_busNumber, sda, scl, bus->_frequency, found, n, REG_SHUNT, REPS, shuntOk, values, shuntSums, mismatches);
                i2c_bitbang_read_test(
                    bus->_busNumber, sda, scl, bus->_frequency, found, n, REG_BUS, 1, busOk, busValues, sums, mismatches);
                for (int i = 0; i < n; ++i) {
                    float shuntOhms = 0.1f;
                    for (auto s : self->_sensors) {
                        if (s && s->_address == found[i]) {
                            shuntOhms = s->_shuntOhms;
                        }
                    }
                    char hex[8];
                    snprintf(hex, sizeof(hex), "0x%02X", found[i]);
                    if (!shuntOk[i] || !busOk[i]) {
                        log_msg_to(out, "Bit-bang " << hex << " current read failed");
                        continue;
                    }
                    float amps  = float(shuntSums[i]) / shuntOk[i] * 10e-6f / shuntOhms;
                    float volts = (busValues[i] >> 3) * 0.004f;
                    log_msg_to(out, "Bit-bang " << hex << " I:" << setprecision(3) << amps << "A V:" << setprecision(2) << volts << "V");
                }
                log_msg_to(out, "Bit-bang read: " << n << " device(s)");
                if (self->_bitbang) {
                    self->startBitbang();  // the test handed the pins back to the I2C peripheral
                }
                return Error::Ok;
            }
            if (!self->probeOffline(false)) {
                log_msg_to(out, "I2C transfer timed out (no device answering?); $INA=pins tests the lines");
            }
            for (auto s : self->_sensors) {
                if (!s) {
                    continue;
                }
                if (s->_online) {
                    log_msg_to(out,
                               "INA219 " << s->_name << " " << s->addressString() << " I:" << setprecision(2) << s->_amps
                                         << "A V:" << setprecision(2) << s->_volts << "V Max:" << setprecision(2)
                                         << s->limitFor(currentTool()) << "A");
                } else {
                    log_msg_to(out, "INA219 " << s->_name << " " << s->addressString() << " not responding");
                }
            }
            return Error::Ok;
        }

    public:
        INA219Monitor(const char* name) : ConfigurableModule(name), Module(name) {}

        void group(Configuration::HandlerBase& handler) override {
            // @config i2c_num
            // @default 0
            // Which i2cN bus the sensors are on.
            handler.item("i2c_num", _i2cNum, 0, MAX_N_I2C - 1);

            // @config poll_ms
            // @default 100
            // Time for one full sweep over all sensors, in milliseconds.
            handler.item("poll_ms", _pollMs, 10, 10000);

            // @config trip_samples
            // @default 3
            // Consecutive over-limit readings of a sensor needed to raise the alarm.
            handler.item("trip_samples", _tripSamples, 1, 100);

            // @config report_status
            // @default false
            // Adds |Imot:a0,a1,a2,a3,a4 (amps) and |Vmot:v0,v1,v2,v3,v4 (bus volts) to the
            // realtime status report.
            handler.item("report_status", _reportStatus);

            // @config bitbang
            // @default false
            // Drive the bus pins in software instead of with the I2C peripheral, for boards
            // where the peripheral fails.  The i2cN frequency sets the bit rate.
            handler.item("bitbang", _bitbang);

            handler.sections("sensor", 0, MAX_SENSORS, false, _sensors);
        }

        void afterParse() override {
            if (!config->_i2c[_i2cNum]) {
                log_error("i2c" << _i2cNum << " section must be defined for ina219");
            }
            for (auto sn : _sensors) {
                if (sn && sn->_i2cNum < MAX_N_I2C && !config->_i2c[sn->_i2cNum]) {
                    log_error("INA219 " << sn->_name << ": i2c" << sn->_i2cNum << " section must be defined");
                }
            }
        }

        void init() override {
            _instance = this;
            _bus      = config->_i2c[_i2cNum];
            _curBus   = _i2cNum;
            if (!_bus) {
                return;
            }
            if (_bitbang) {
                startBitbang();
                log_info("INA219: bitbang I2C at " << _bus->_frequency << " Hz");
            }
            if (!probeOffline(true)) {
                log_warn("INA219: I2C transfer timed out, remaining sensors skipped; $INA=pins tests the lines");
            }
            new UserCommand("INA", "INA219/Show", showReadings, anyState);
            // ConfigurableModule only gets init(); register as a Module too for poll() and status_fields()
            ModuleFactory::add(static_cast<Module*>(this));
        }

        void poll() override {
            if (!_bus) {
                return;
            }
            uint32_t now = get_ms();
            if (now - _lastMs < _intervalMs) {
                return;
            }
            // A $INA command holds the bus; skip this turn rather than block the polling task
            std::unique_lock<std::recursive_mutex> guard(_lock, std::try_to_lock);
            if (!guard.owns_lock()) {
                return;
            }
            _lastMs = now;

            // A tool change restarts the trip counters and suppresses alarms for one sweep,
            // so neither the switching transient nor the previous tool's limit can trip.
            if (gc_state.current_tool != _lastTool) {
                _lastTool  = gc_state.current_tool;
                _holdoffMs = now + _pollMs;
                for (auto s : _sensors) {
                    if (s) {
                        s->_over = 0;
                    }
                }
            }

            for (int tries = 0; tries < MAX_SENSORS; ++tries) {
                _next  = (_next + 1) % MAX_SENSORS;
                auto s = _sensors[_next];
                if (s && s->_online) {
                    sample(*s);
                    return;
                }
            }
        }

        bool measure(const char* name, float& amps) {
            if (!_bus) {
                return false;
            }
            std::lock_guard<std::recursive_mutex> guard(_lock);
            for (auto s : _sensors) {
                if (!s || s->_name != name) {
                    continue;
                }
                if (!s->_online && !configure(*s)) {
                    return false;
                }
                float sum = 0.0f;
                for (int i = 0; i < MEASURE_SAMPLES; ++i) {
                    int16_t shunt;
                    if (!readRegister(*s, REG_SHUNT, shunt)) {
                        return false;
                    }
                    sum += s->sign() * shunt * 10e-6f / s->_shuntOhms;
                    delay_ms(2);  // a 12-bit conversion takes 532 us
                }
                amps = s->_amps = sum / MEASURE_SAMPLES;
                return true;
            }
            return false;
        }

        static INA219Monitor* instance() { return _instance; }

        void status_fields(Print& out) override {
            if (!_reportStatus || !_bus) {
                return;
            }
            out << "|Imot:";
            for (int i = 0; i < MAX_SENSORS; ++i) {
                if (i) {
                    out << ',';
                }
                auto s = _sensors[i];
                if (s && s->_online) {
                    out << setprecision(2) << s->_amps;
                }
            }
            out << "|Vmot:";
            for (int i = 0; i < MAX_SENSORS; ++i) {
                if (i) {
                    out << ',';
                }
                auto s = _sensors[i];
                if (s && s->_online) {
                    out << setprecision(2) << s->_volts;
                }
            }
        }
    };

    INA219Monitor* INA219Monitor::_instance = nullptr;

    ConfigurableModuleFactory::InstanceBuilder<INA219Monitor> ina219_module __attribute__((init_priority(110))) ("ina219");
}

bool INA219::measure(const char* name, float& amps) {
    auto monitor = INA219Monitor::instance();
    return monitor && monitor->measure(name, amps);
}
#else
#    include "INA219.h"

bool INA219::measure(const char* name, float& amps) {
    return false;
}
#endif
