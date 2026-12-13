// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

/*
ToolPWM spindle: one output pin shared by a gripper servo and a laser.

The pin is claimed once, by this spindle.  Two LEDC channels drive it: the
laser PWM (pwm_hz) and a servo signal (servo_hz, min/max_pulse_us).  M6
selects which one is routed to the pin through the GPIO matrix:

  tool <  gripper_tool_num   -> no tool, pin held at the laser-off level (LOW, or HIGH
                                with output_pin :low); also the power-up state
  tool >= gripper_tool_num   -> gripper: servo pulses, M3 Sn sets the position,
                                M5 keeps the last position (pulses continue)
  tool >= laser_tool_num     -> laser: behaves like the Laser spindle (M4 dynamic power)

Interlock: the laser connector is powered through an INA219 sensor and the
servo connector is not.  Before switching, the sensor's idle current is
measured: above laser_detect_amps a laser is attached, so gripper mode is
refused; at or below it, laser mode is refused.  If the sensor does not
respond both are refused.  A refused M6 keeps the current mode and raises
a GCode Error alarm.

Example config:

ToolPWM:
  output_pin: gpio.13
  pwm_hz: 5000
  speed_map: 0=0% 1000=100%
  gripper_tool_num: 1
  laser_tool_num: 100
  servo_hz: 50
  min_pulse_us: 1000
  max_pulse_us: 2000
  interlock: true
  interlock_sensor: tool
  laser_detect_amps: 0.05
*/

#include "Spindles/LaserSpindle.h"
#include "Driver/PwmPin.h"
#include "INA219.h"
#include "GCode.h"      // gc_state
#include "Protocol.h"   // send_alarm
#include "NutsBolts.h"  // delay_ms
#include "MyIOStream.h"

#include <driver/gpio.h>
#include <esp_rom_gpio.h>
#include <soc/gpio_struct.h>
#include <soc/gpio_sig_map.h>
#include <cmath>

namespace Spindles {
    class ToolPWM : public Laser {
        enum class Mode : uint8_t { None, Gripper, Laser };

        // Configurable
        uint32_t    _gripperTool     = 1;
        uint32_t    _laserTool       = 100;
        uint32_t    _servoHz         = 50;
        uint32_t    _minPulseUs      = 1000;
        uint32_t    _maxPulseUs      = 2000;
        bool        _interlock       = true;
        std::string _interlockSensor = "tool";
        float       _laserDetectAmps = 0.05f;

        volatile Mode _mode      = Mode::None;
        bool          _holdServo = true;  // M5 in gripper mode keeps the last position
        PwmPin*       _servo     = nullptr;
        pinnum_t      _gpio      = 0;

        // GPIO matrix output signals of the two LEDC channels
        uint32_t _laserSignal = SIG_GPIO_OUT_IDX;
        bool     _laserInvert = false;
        uint32_t _servoSignal = SIG_GPIO_OUT_IDX;
        bool     _servoInvert = false;

        uint32_t _laserMaxDuty    = 1;
        uint32_t _servoMinCounts  = 0;
        uint32_t _servoSpanCounts = 0;
        uint32_t _servoDuty       = UINT32_MAX;

        Mode modeFor(uint32_t tool) const {
            if (tool >= _laserTool) {
                return Mode::Laser;
            }
            if (tool >= _gripperTool) {
                return Mode::Gripper;
            }
            return Mode::None;
        }

        static const char* modeName(Mode mode) {
            switch (mode) {
                case Mode::Gripper:
                    return "gripper";
                case Mode::Laser:
                    return "laser";
                default:
                    return "none";
            }
        }

        // The LEDC driver routes the pin to its channel when a PwmPin is created;
        // remember that routing so it can be restored later.
        void readRoute(uint32_t& signal, bool& invert) {
            signal = GPIO.func_out_sel_cfg[_gpio].func_sel;
            invert = GPIO.func_out_sel_cfg[_gpio].inv_sel;
        }

        void setServo(uint32_t devSpeed);

        void route(Mode mode) {
            switch (mode) {
                case Mode::None:
                    // Sin herramienta el pin queda en el nivel de "láser apagado": 0 V, o
                    // 3.3 V si output_pin lleva :low (láser que prende con la señal en bajo)
                    esp_rom_gpio_connect_out_signal(_gpio, SIG_GPIO_OUT_IDX, false, false);
                    gpio_set_level(gpio_num_t(_gpio), _laserInvert ? 1 : 0);
                    break;
                case Mode::Gripper:
                    // No position is known yet, so start at the S0 position
                    _servoDuty = UINT32_MAX;
                    setServo(0);
                    _holdServo = false;
                    esp_rom_gpio_connect_out_signal(_gpio, _servoSignal, _servoInvert, false);
                    break;
                case Mode::Laser:
                    _current_pwm_duty = 0;
                    _output_pin.setDuty(0);
                    esp_rom_gpio_connect_out_signal(_gpio, _laserSignal, _laserInvert, false);
                    break;
            }
            _mode = mode;
        }

        bool interlockAllows(Mode target, uint32_t tool) {
            delay_ms(50);  // let the laser driver settle after the spindle stop

            float amps;
            if (!INA219::measure(_interlockSensor.c_str(), amps)) {
                log_error("M6 T" << tool << " rechazado: el sensor INA219 '" << _interlockSensor << "' no responde");
                return false;
            }
            bool laserPresent = fabsf(amps) > _laserDetectAmps;
            if (target == Mode::Gripper && laserPresent) {
                log_error("M6 T" << tool << " rechazado: laser conectado (" << setprecision(3) << amps << " A > " << setprecision(3)
                                 << _laserDetectAmps << " A)");
                return false;
            }
            if (target == Mode::Laser && !laserPresent) {
                log_error("M6 T" << tool << " rechazado: laser no detectado (" << setprecision(3) << amps << " A <= " << setprecision(3)
                                 << _laserDetectAmps << " A)");
                return false;
            }
            return true;
        }

    public:
        ToolPWM(const char* name) : Laser(name) {}

        void group(Configuration::HandlerBase& handler) override {
            Laser::group(handler);

            // @config gripper_tool_num
            // @default 1
            // M6 tool numbers from this one up (below laser_tool_num) select the gripper servo.
            handler.item("gripper_tool_num", _gripperTool, 1, MaxToolNumber);

            // @config laser_tool_num
            // @default 100
            // M6 tool numbers from this one up select the laser.
            handler.item("laser_tool_num", _laserTool, 2, MaxToolNumber);

            // @config servo_hz
            // @default 50
            // Servo pulse frequency in gripper mode.
            handler.item("servo_hz", _servoHz, 20, 400);

            // @config min_pulse_us
            // @default 1000
            // Servo pulse width for the first speed_map entry (S0).
            handler.item("min_pulse_us", _minPulseUs, 100, 5000);

            // @config max_pulse_us
            // @default 2000
            // Servo pulse width for the last speed_map entry.
            handler.item("max_pulse_us", _maxPulseUs, 100, 5000);

            // @config interlock
            // @default true
            // Checks the laser current before M6 changes mode. Disable only for testing.
            handler.item("interlock", _interlock);

            // @config interlock_sensor
            // @default tool
            // Name of the ina219 sensor that powers the laser connector.
            handler.item("interlock_sensor", _interlockSensor, 1, 16);

            // @config laser_detect_amps
            // @default 0.05
            // Idle current above which a laser is considered connected.
            handler.item("laser_detect_amps", _laserDetectAmps, 0.0f, 10.0f);
        }

        void validate() override {
            Laser::validate();
            Assert(_gripperTool < _laserTool, "ToolPWM: gripper_tool_num must be less than laser_tool_num");
            Assert(_minPulseUs < _maxPulseUs, "ToolPWM: min_pulse_us must be less than max_pulse_us");
            Assert(_maxPulseUs < 1000000 / _servoHz, "ToolPWM: max_pulse_us must be shorter than the servo period");
        }

        void init() override {
            // Claims output_pin and creates the laser PWM channel, routed to the pin
            Laser::init();
            if (!_output_pin.defined()) {
                return;
            }
            _gpio         = _output_pin.getNative(Pin::Capabilities::Native | Pin::Capabilities::PWM);
            _laserMaxDuty = _output_pin.maxDuty();
            readRoute(_laserSignal, _laserInvert);

            if (!_servo) {
                _servo = new PwmPin(_gpio, _laserInvert, _servoHz);  // routes the pin to the servo channel
                readRoute(_servoSignal, _servoInvert);
            }
            uint64_t periodUs = 1000000 / _servoHz;
            _servoMinCounts   = uint32_t(uint64_t(_minPulseUs) * _servo->period() / periodUs);
            _servoSpanCounts  = uint32_t(uint64_t(_maxPulseUs - _minPulseUs) * _servo->period() / periodUs);

            route(Mode::None);
            log_info(name() << " gripper T" << _gripperTool << "+ " << _servoHz << "Hz " << _minPulseUs << "-" << _maxPulseUs << "us, laser T"
                            << _laserTool << "+ " << _pwm_freq << "Hz, interlock:" << (_interlock ? _interlockSensor : std::string("off"))
                            << ", mode: none");
        }

        bool isRateAdjusted() override { return _mode == Mode::Laser; }

        void config_message() override {
            log_info(name() << " Out:" << _output_pin.name() << " Freq:" << _pwm_freq << "Hz Period:" << _output_pin.maxDuty() << atc_info());
        }

        void setState(SpindleState state, SpindleSpeed speed) override {
            _holdServo = state == SpindleState::Disable;
            PWM::setState(state, speed);
        }

        void set_output(uint32_t duty) override;
        void setSpeedfromISR(uint32_t dev_speed) override;

        IsrSpeedFn isr_speed_fn() override;

        bool tool_change(uint32_t tool_number, bool pre_select, bool set_tool, Channel* channel) override {
            if (pre_select || !_servo) {
                return false;
            }
            Mode target = modeFor(tool_number);
            if (target == _mode) {
                return false;
            }
            stop();
            if (_interlock && target != Mode::None && !interlockAllows(target, tool_number)) {
                // M6 copies selected_tool into current_tool after this returns; keep the old tool.
                // current_tool is -1 (unknown) after a reset, while selected_tool is unsigned
                // and starts at 0, so -1 must not be copied into it.
                gc_state.selected_tool = gc_state.current_tool < 0 ? 0 : gc_state.current_tool;
                send_alarm(ExecAlarm::GCodeError);
                return false;
            }
            route(target);
            log_info(name() << " mode: " << modeName(target));
            return false;
        }
    };

    // IRAM_ATTR functions are defined out of the class body: inline IRAM functions
    // fail to link on Xtensa ("literal placed after use").
    void IRAM_ATTR ToolPWM::setServo(uint32_t devSpeed) {
        if (devSpeed == _servoDuty) {
            return;
        }
        _servoDuty = devSpeed;
        _servo->setDuty(_servoMinCounts + uint32_t((uint64_t(_servoSpanCounts) * devSpeed) / _laserMaxDuty));
    }

    void IRAM_ATTR ToolPWM::set_output(uint32_t duty) {
        switch (_mode) {
            case Mode::Laser:
                PWM::set_output(duty);
                break;
            case Mode::Gripper:
                if (!_holdServo) {
                    setServo(duty);
                }
                break;
            default:
                break;
        }
    }

    // Only the laser is driven from the step ISR (M4 power vs. speed); the
    // gripper position changes only through setState().
    void IRAM_ATTR ToolPWM::setSpeedfromISR(uint32_t dev_speed) {
        if (_mode == Mode::Laser) {
            OnOff::set_enable(gc_state.modal.spindle != SpindleState::Disable);
            PWM::set_output(dev_speed);
        }
    }

    static void IRAM_ATTR tool_pwm_speed_thunk(Spindle* s, uint32_t dev_speed) {
        static_cast<ToolPWM*>(s)->ToolPWM::setSpeedfromISR(dev_speed);
    }
    Spindle::IsrSpeedFn ToolPWM::isr_speed_fn() {
        return tool_pwm_speed_thunk;
    }

    namespace {
        SpindleFactory::InstanceBuilder<ToolPWM> registration("ToolPWM");
    }
}
