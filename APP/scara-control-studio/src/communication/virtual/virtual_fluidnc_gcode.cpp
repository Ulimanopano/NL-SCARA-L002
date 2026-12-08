// G-code, $J, $X y M6 del FluidNC simulado. Sigue GCode.cpp,
// ProcessSettings.cpp y esp32/ToolSpindle.cpp del firmware (solo lectura).
#include "virtual_fluidnc.h"

#include <QRegularExpression>
#include <cmath>
#include <memory>
#include <vector>

namespace {

struct Word {
    char letter;
    double value;
};

// Quita comentarios "; ..." y "( ... )", espacios y pasa a mayúsculas
QString cleanLine(const QString& raw) {
    QString line = raw;
    const int semicolon = line.indexOf(';');
    if (semicolon >= 0) line = line.left(semicolon);
    static const QRegularExpression paren(R"(\([^)]*\))");
    line.remove(paren);
    return line.toUpper().remove(' ').remove('\t');
}

// 0 = bien; 1 = falta la letra; 2 = número mal formado (Error.h:15-16)
int parseWords(const QString& line, std::vector<Word>& words) {
    static const QRegularExpression word(R"(([A-Z])([-+]?(?:\d+\.?\d*|\.\d+)))");
    int pos = 0;
    while (pos < line.size()) {
        const auto m = word.match(line, pos, QRegularExpression::NormalMatch,
                                  QRegularExpression::AnchorAtOffsetMatchOption);
        if (!m.hasMatch()) return line[pos].isLetter() ? 2 : 1;
        words.push_back({m.captured(1)[0].toLatin1(), m.captured(2).toDouble()});
        pos = m.capturedEnd();
    }
    return 0;
}

int code10(double v) { return int(std::lround(v * 10)); }

}  // namespace

// ------------------------------------------------------------------- G-code

int VirtualFluidNC::compileGcode(const QString& rawLine, LineJob& job) {
    const QString line = cleanLine(rawLine);
    if (line.isEmpty()) return ErrOk;
    std::vector<Word> words;
    if (const int e = parseWords(line, words)) return e;

    bool absolute = m_absolute;
    double unitScale = m_unitScale;
    int motionMode = m_motionMode;
    bool motionCommand = false;
    std::optional<double> f, s, t;
    std::optional<double> axis[3];
    std::optional<Spindle> spindle;
    bool m6 = false;

    for (const Word& w : words) {
        switch (w.letter) {
            case 'G':
                switch (code10(w.value)) {
                    case 0: motionMode = 0; motionCommand = true; break;
                    case 10: motionMode = 1; motionCommand = true; break;
                    case 170: case 940: break;            // G17, G94: ya activos
                    case 200: unitScale = 25.4; break;    // G20
                    case 210: unitScale = 1.0; break;     // G21
                    case 900: absolute = true; break;     // G90
                    case 910: absolute = false; break;    // G91
                    default: return ErrUnsupportedCommand;
                }
                break;
            case 'M':
                switch (code10(w.value)) {
                    case 30: spindle = Spindle::Cw; break;
                    case 40: spindle = Spindle::Ccw; break;
                    case 50: spindle = Spindle::Off; break;
                    case 60: m6 = true; break;
                    default: return ErrUnsupportedCommand;  // M2, M30, M7... no se simulan
                }
                break;
            case 'F': f = w.value; break;
            case 'S': s = w.value; break;
            case 'T': t = w.value; break;
            case 'X': axis[0] = w.value; break;
            case 'Y': axis[1] = w.value; break;
            case 'Z': axis[2] = w.value; break;
            case 'N': break;
            default: return ErrUnsupportedCommand;
        }
    }

    const bool axisWords = axis[0] || axis[1] || axis[2];
    const double feed = f ? *f * unitScale : m_feed;
    if ((axisWords || motionCommand) && motionMode == 1 && feed <= 0.0) {
        return ErrUndefinedFeedRate;  // GCode.cpp:1402-1405
    }
    Vec3 target = m_parserPos;
    if (axisWords) {
        for (int i = 0; i < 3; ++i) {
            if (!axis[i]) continue;
            const double v = *axis[i] * unitScale;
            target[i] = absolute ? v : m_parserPos[i] + v;
        }
        if (!checkNegativeSide(target)) return ErrTravelExceeded;
    }

    // Validado: se aplican los modos (el orden sigue GCode.cpp:1661-1783)
    m_absolute = absolute;
    m_unitScale = unitScale;
    m_motionMode = motionMode;
    m_feed = feed;

    // [4] Velocidad S: si el husillo está encendido y la línea no es un
    // movimiento láser, espera a que termine el movimiento (1709-1718).
    if (s && *s != m_spindleS) {
        const double speed = *s;
        const bool laserIsMotion = m_toolMode == ToolMode::Laser && axisWords;
        if (m_spindle != Spindle::Off && !laserIsMotion) {
            job.steps.push_back([this] { return bufferSynchronized(); });
            job.steps.push_back([this, speed] {
                setSpindleState(m_spindle, speed);
                return true;
            });
        }
        job.steps.push_back([this, speed] {
            m_spindleS = speed;
            return true;
        });
    }

    // [5] T solo elige la herramienta
    if (t) m_selectedTool = int(*t);

    // [M6] Cambio de herramienta, solo si cambia (1724-1748)
    if (m6 && m_selectedTool != m_currentTool) {
        job.steps.push_back([this] { return bufferSynchronized(); });
        addToolChangeSteps(job, m_selectedTool);
    }

    // [7] M3/M4/M5: si cambia el estado, espera el movimiento (1771-1782)
    if (spindle && *spindle != m_spindle) {
        const Spindle next = *spindle;
        job.steps.push_back([this] { return bufferSynchronized(); });
        job.steps.push_back([this, next] {
            setSpindleState(next, m_spindleS);
            m_spindle = next;
            return true;
        });
    }

    // Movimiento: espera lugar en el planificador (planner_blocks)
    if (axisWords) {
        const double moveFeed = motionMode == 0 ? 0.0 : feed;
        job.steps.push_back([this, target, moveFeed] {
            if (!plannerHasRoom()) return false;
            const Vec3& from = m_parserPos;
            const double d = std::abs(target[0] - from[0]) + std::abs(target[1] - from[1]) +
                             std::abs(target[2] - from[2]);
            if (d > 1e-9) queueBlock({target, moveFeed, false});  // largo 0: sin bloque
            return true;
        });
    }

    if (job.steps.empty()) job.steps.push_back([] { return true; });
    return ErrOk;
}

// ----------------------------------------------------------------------- $J

int VirtualFluidNC::compileJog(const QString& text, LineJob& job) {
    // notIdleOrJog (Settings.cpp:45-47)
    if (m_state != State::Idle && m_state != State::Jog) return ErrIdleError;

    const QString line = cleanLine(text);
    std::vector<Word> words;
    if (const int e = parseWords(line, words)) return e;

    bool absolute = m_absolute;   // solo para este jog (GCode.cpp:1636-1639)
    double unitScale = m_unitScale;
    std::optional<double> f;
    std::optional<double> axis[3];
    for (const Word& w : words) {
        switch (w.letter) {
            case 'G':
                switch (code10(w.value)) {
                    case 200: unitScale = 25.4; break;
                    case 210: unitScale = 1.0; break;
                    case 530: break;  // G53: coordenadas de máquina (WCO = 0)
                    case 900: absolute = true; break;
                    case 910: absolute = false; break;
                    default: return ErrInvalidJogCommand;  // GCode.cpp:1640-1648
                }
                break;
            case 'F': f = w.value; break;
            case 'X': axis[0] = w.value; break;
            case 'Y': axis[1] = w.value; break;
            case 'Z': axis[2] = w.value; break;
            case 'N': break;
            case 'S':
            case 'T':
                return 36;  // GcodeUnusedWords (GCode.cpp:1609-1626)
            default:
                return ErrInvalidJogCommand;
        }
    }
    if (!f) return ErrUndefinedFeedRate;  // GCode.cpp:1041-1043

    Vec3 target = m_parserPos;
    for (int i = 0; i < 3; ++i) {
        if (!axis[i]) continue;
        const double v = *axis[i] * unitScale;
        target[i] = absolute ? v : m_parserPos[i] + v;
    }
    if (!checkNegativeSide(target)) return ErrTravelExceeded;

    const double feed = *f * unitScale;
    job.steps.push_back([this, target, feed] {
        // Si se canceló mientras esperaba, termina sin moverse (Jog.cpp:24-26)
        if (m_jogCancel || (m_state != State::Idle && m_state != State::Jog)) return true;
        if (!plannerHasRoom()) return false;
        const Vec3& from = m_parserPos;
        const double d = std::abs(target[0] - from[0]) + std::abs(target[1] - from[1]) +
                         std::abs(target[2] - from[2]);
        if (d > 1e-9) queueBlock({target, feed, true});
        return true;
    });
    return ErrOk;
}

// ----------------------------------------------------------------------- $X

int VirtualFluidNC::compileUnlock(LineJob& job) {
    // ProcessSettings.cpp:310-331: fuera de Alarm no hace nada (también en
    // Critical: tras ALARM:1 hace falta el reset).
    if (m_state != State::Alarm) return ErrOk;
    job.steps.push_back([this] {
        emitInfo("Caution: Unlocked");  // Report.cpp:102
        m_state = State::Idle;
        return true;
    });
    return ErrOk;
}

// ----------------------------------------------------------------------- M6

void VirtualFluidNC::addToolChangeSteps(LineJob& job, int tool) {
    // GCode.cpp:1724-1748 y ToolSpindle.cpp:250-270
    struct Ctx {
        ToolMode target = ToolMode::None;
        bool change = false;
        bool interlock = false;
        qint64 readyMs = 0;
    };
    auto ctx = std::make_shared<Ctx>();

    job.steps.push_back([this, ctx, tool] {
        emitInfo(QString("Current T:%1 Selected T:%2").arg(m_currentTool).arg(tool));
        ctx->target = tool >= m_cfg.laserToolNum     ? ToolMode::Laser
                      : tool >= m_cfg.gripperToolNum ? ToolMode::Gripper
                                                     : ToolMode::None;
        ctx->change = ctx->target != m_toolMode;
        if (ctx->change) {
            stopSpindleOutput();
            ctx->interlock = m_cfg.interlock && ctx->target != ToolMode::None;
            if (ctx->interlock) {
                // delay_ms(50) antes de medir (ToolSpindle.cpp:135)
                ctx->readyMs = m_simMs + 50;
                startTimer(50, [] {});
            }
        }
        return true;
    });
    job.steps.push_back([this, ctx] { return !ctx->interlock || m_simMs >= ctx->readyMs; });
    job.steps.push_back([this, ctx, tool] {
        if (ctx->change) {
            bool allowed = true;
            if (ctx->interlock) {
                const QString sensor = m_cfg.interlockSensor;
                const double limit = m_cfg.laserDetectAmps;
                if (m_opt.laserSensor == LaserSensor::NotResponding) {
                    emitError(QString("M6 T%1 rechazado: el sensor INA219 '%2' no responde")
                                  .arg(tool).arg(sensor));
                    allowed = false;
                } else {
                    const double amps = m_opt.laserSensor == LaserSensor::LaserDetected ? 0.1 : 0.0;
                    const bool laserPresent = std::abs(amps) > limit;
                    if (ctx->target == ToolMode::Gripper && laserPresent) {
                        emitError(QString("M6 T%1 rechazado: laser conectado (%2 A > %3 A)")
                                      .arg(tool).arg(amps, 0, 'f', 3).arg(limit, 0, 'f', 3));
                        allowed = false;
                    } else if (ctx->target == ToolMode::Laser && !laserPresent) {
                        emitError(QString("M6 T%1 rechazado: laser no detectado (%2 A <= %3 A)")
                                      .arg(tool).arg(amps, 0, 'f', 3).arg(limit, 0, 'f', 3));
                        allowed = false;
                    }
                }
            }
            if (allowed) {
                m_toolMode = ctx->target;
                const char* name = ctx->target == ToolMode::Laser     ? "laser"
                                   : ctx->target == ToolMode::Gripper ? "gripper"
                                                                      : "none";
                emitInfo(QString("ToolPWM mode: %1").arg(name));
            } else {
                // Conserva la herramienta anterior y alarma después del ok
                m_selectedTool = m_currentTool < 0 ? 0 : m_currentTool;
                m_pendingAlarm = 17;  // GCodeError
            }
        }
        m_currentTool = m_selectedTool;  // GCode.cpp:1742-1744
        m_ovrCounter = 0;
        return true;
    });
}
