#include "virtual_fluidnc.h"

#include <QRegularExpression>
#include <algorithm>
#include <cmath>
#include <limits>

namespace {
constexpr qint64 kNever = std::numeric_limits<qint64>::max();

// Report.cpp:71-91: milímetros con 3 decimales
QString axisValues(const Vec3& v) {
    return QString("%1,%2,%3")
        .arg(v[0], 0, 'f', 3)
        .arg(v[1], 0, 'f', 3)
        .arg(v[2], 0, 'f', 3);
}

// RealtimeCmd.h:17-46: Ctrl-X, ?, ~, ! y todo byte >= 0x80
bool isRealtime(unsigned char c) {
    return c == 0x18 || c == '?' || c == '~' || c == '!' || c >= 0x80;
}
}  // namespace

VirtualFluidNC::VirtualFluidNC(const FluidConfig& config, std::shared_ptr<SimClock> clock,
                               Options options, QObject* parent)
    : ITransport(parent),
      m_cfg(config),
      m_clock(clock ? std::move(clock) : std::make_shared<SteadySimClock>()),
      m_opt(options) {
    m_simMs = m_clock->nowMs();
    m_truePos = m_opt.startTruePosition;
    for (int i = 0; i < 3; ++i) m_mposOffset[i] = -m_truePos[i];
    m_tickTimer.setInterval(std::max(1, m_opt.tickIntervalMs));
    QObject::connect(&m_tickTimer, &QTimer::timeout, this, &VirtualFluidNC::pump);
}

VirtualFluidNC::~VirtualFluidNC() = default;

QString VirtualFluidNC::greeting() {
    // SettingsDefinitions.cpp:107-108: "Grbl \V [FluidNC \B (\X) \H]"
    return "Grbl 4.1 [FluidNC virtual (sim) '$' for help]";
}

// --------------------------------------------------------------- ITransport

bool VirtualFluidNC::connect(const QString&, int) {
    if (m_connected) return true;
    m_connected = true;
    advanceTo(m_clock->nowMs());
    if (m_opt.autoTick) m_tickTimer.start();
    emit connected();
    return true;
}

void VirtualFluidNC::disconnect() {
    if (!m_connected) return;
    m_connected = false;
    m_tickTimer.stop();
    m_out.clear();
    emit disconnected();
}

bool VirtualFluidNC::isConnected() const {
    return m_connected;
}

bool VirtualFluidNC::sendData(const QString& data) {
    if (!m_connected) return false;
    advanceTo(m_clock->nowMs());
    receive(data.toLatin1());
    processInput();
    if (!m_flushScheduled) {
        m_flushScheduled = true;
        QTimer::singleShot(0, this, [this] {
            m_flushScheduled = false;
            flushOutput();
        });
    }
    return true;
}

void VirtualFluidNC::pump() {
    advanceTo(m_clock->nowMs());
    processInput();
    flushOutput();
}

void VirtualFluidNC::powerCycle() {
    m_rx.clear();
    m_job.reset();
    m_state = State::Idle;
    m_holdComplete = false;
    m_jogCancel = false;
    m_motion.reset();
    cancelTimer();
    m_homeCycles.clear();
    m_homePhase = HomePhase::None;
    m_lastAlarm = 0;
    m_pendingAlarm = 0;
    m_queue.clear();
    m_decelerating = false;
    m_truePos = m_opt.startTruePosition;
    for (int i = 0; i < 3; ++i) m_mposOffset[i] = -m_truePos[i];
    m_toolMode = ToolMode::None;  // al encender, sin herramienta (ToolSpindle.cpp:11)
    stopSpindleOutput();
    resetParser();
    m_wcoCounter = 0;
    m_ovrCounter = 0;
    m_simMs = m_clock->nowMs();
    // Pin activo al arrancar: aviso antes del saludo (Protocol.cpp:709-715) y
    // ALARM:11 por el pin (EventPin.cpp:6-18, estado Starting)
    if (m_estop) emitWarn("Input pin(s) active on startup:E");
    emitLine("");
    emitLine(greeting());
    if (m_estop) raiseAlarm(11);  // StartupPin
    flushOutput();
}

// ------------------------------------------------------------------- Salida

void VirtualFluidNC::emitLine(const QString& line) {
    m_out += line;
    m_out += '\n';  // Channel.cpp:467-472
}

void VirtualFluidNC::flushOutput() {
    if (m_out.isEmpty() || !m_connected) {
        m_out.clear();
        return;
    }
    const QString out = m_out;
    m_out.clear();
    emit dataReceived(out);
}

QString VirtualFluidNC::errorText(int code) {
    // Error.cpp
    switch (code) {
        case 1: return "Expected GCodecommand letter";
        case ErrBadNumberFormat: return "Bad GCode number format";
        case ErrInvalidStatement: return "Invalid $ statement";
        case ErrIdleError: return "Command requires idle state";
        case ErrSystemGcLock: return "GCode cannot be executed in lock or alarm state";
        case ErrTravelExceeded: return "Max travel exceeded during jog";
        case ErrInvalidJogCommand: return "Invalid jog command";
        case ErrSingleAxisHoming: return "Single axis homing not allowed";
        case ErrUnsupportedCommand: return "Unsupported GCode command";
        case ErrUndefinedFeedRate: return "Gcode undefined feed rate";
        case 36: return "Gcode unused words";
        case ErrCheckStartupPins: return "Check startup pins";
        default: return QString("Error %1").arg(code);
    }
}

void VirtualFluidNC::ack(int error) {
    // Channel.cpp:449-465 (verbose_errors agrega el texto)
    if (error == ErrOk) {
        emitLine("ok");
        return;
    }
    emitLine(QString("error:%1").arg(error));
    if (m_cfg.verboseErrors) emitError(errorText(error));
}

QString VirtualFluidNC::stateName() const {
    // Report.cpp:425-455
    switch (m_state) {
        case State::Idle: return "Idle";
        case State::Cycle: return "Run";
        case State::Hold:
            if (!m_jogCancel) return m_holdComplete ? "Hold:0" : "Hold:1";
            return "Jog";
        case State::Jog: return "Jog";
        case State::Homing: return "Home";
        case State::Alarm:
        case State::Critical: return "Alarm";
    }
    return "Idle";
}

Vec3 VirtualFluidNC::machinePosition() const {
    // La posición del firmware son pasos enteros: MPos = pasos / steps_per_mm,
    // con pasos = lroundf(mpos * steps_per_mm) (System.cpp:43-48). Así el MPos
    // reportado tiene la resolución de los pasos por grado de la placa.
    const Vec3 p = truePosition();
    Vec3 mpos{};
    for (int i = 0; i < 3; ++i) {
        const double value = p[i] + m_mposOffset[i];
        const double steps = m_cfg.axes[i].stepsPerMm;
        mpos[i] = steps > 0.0 ? double(std::lround(value * steps)) / steps : value;
    }
    return mpos;
}

void VirtualFluidNC::setConfig(const FluidConfig& config) {
    // Como cargar otra config en la placa y reiniciarla
    m_cfg = config;
    m_switchStuck = {false, false, false};
    if (!m_cfg.hasEstop) m_estop = false;
    powerCycle();
}

bool VirtualFluidNC::setEstopPressed(bool pressed) {
    if (!m_cfg.hasEstop) return false;
    if (pressed == m_estop) return true;
    advanceTo(m_clock->nowMs());
    m_estop = pressed;
    if (!pressed) return true;  // soltarlo no hace nada (el pin avisa al activarse)

    // protocol_do_fault_pin (Protocol.cpp:1450-1455): en movimiento, Idle o Hold
    // -> mc_critical(HardStop): alto en seco (MotionControl.cpp:439-445) y ALARM:13
    const bool stops = m_state == State::Cycle || m_state == State::Jog ||
                       m_state == State::Homing || m_state == State::Hold ||
                       m_state == State::Idle;
    if (stops) {
        if (m_state == State::Homing) {
            m_homeCycles.clear();
            m_homePhase = HomePhase::None;
            cancelTimer();
        }
        stopMotionAt(m_simMs);
        m_decelerating = false;
        m_jogCancel = false;
        m_holdComplete = false;
    }
    // log_info va antes: send_alarm solo encola el evento
    emitInfo("Stopped by estop_pin");
    if (stops) raiseAlarm(13);
    processInput();
    if (!m_flushScheduled) {
        m_flushScheduled = true;
        QTimer::singleShot(0, this, [this] {
            m_flushScheduled = false;
            flushOutput();
        });
    }
    return true;
}

Vec3 VirtualFluidNC::truePosition() const {
    if (!m_motion) return m_truePos;
    return m_motion->profile.positionAt((m_simMs - m_motion->startMs) / 1000.0);
}

double VirtualFluidNC::realtimeRateMmPerMin() const {
    if (!m_motion) return 0.0;
    return m_motion->profile.speedAt((m_simMs - m_motion->startMs) / 1000.0) * 60.0;
}

// Interruptor del lado del homing, en mpos_mm + pulloff_mm (marco físico)
bool VirtualFluidNC::isSwitchPressed(int axis) const {
    if (axis < 0 || axis > 2) return false;
    if (m_switchStuck[axis]) return true;
    const auto& a = m_cfg.axes[axis];
    if (!a.present || !a.hasHoming) return false;
    const bool hasSwitch = a.positiveDirection ? a.hasPosLimit : a.hasNegLimit;
    if (!hasSwitch) return false;
    const double p = truePosition()[axis];
    const double sw = a.switchMposMm();
    return a.positiveDirection ? p >= sw - 1e-6 : p <= sw + 1e-6;
}

void VirtualFluidNC::setSwitchStuck(int axis, bool stuck) {
    if (axis >= 0 && axis < 3) m_switchStuck[axis] = stuck;
}

// ---------------------------------------------------------------- Movimiento

void VirtualFluidNC::startMotion(const MotionProfile& profile, MotionKind kind) {
    ActiveMotion m;
    m.profile = profile;
    m.startMs = m_simMs;
    m.kind = kind;
    m.endMs = m_simMs + qint64(std::ceil(profile.duration() * 1000.0 - 1e-6));

    // Primer interruptor que pisaría (solo acercándose a él)
    const bool watch = kind == MotionKind::Program || homingApproach();
    double best = std::numeric_limits<double>::infinity();
    for (int i = 0; watch && i < 3; ++i) {
        const auto& a = m_cfg.axes[i];
        if (!a.present || !a.hasHoming) continue;
        if (kind == MotionKind::Program && !a.hardLimits) continue;
        const bool hasSwitch = a.positiveDirection ? a.hasPosLimit : a.hasNegLimit;
        if (!hasSwitch) continue;
        const double u = profile.direction()[i];
        const double toward = a.positiveDirection ? u : -u;
        if (toward <= 1e-12) continue;
        // Solo al cruzarlo: si ya está presionado no hay un flanco nuevo
        // (el pin avisa al activarse: Machine/LimitPin.cpp:54-90, EventPin.cpp:6-18).
        const double gap = (a.switchMposMm() - profile.start()[i]) / u;
        if (gap <= 1e-9 || gap > profile.length() + 1e-9) continue;
        const double t = profile.timeAtDistance(gap);
        if (t < best) {
            best = t;
            m.switchAxis = i;
            m.switchT = t;
        }
    }
    if (m.switchAxis >= 0) {
        m.switchMs = m_simMs + qint64(std::ceil(best * 1000.0 - 1e-6));
    }
    m_motion = m;
}

void VirtualFluidNC::stopMotionAt(qint64 ms) {
    if (!m_motion) return;
    double t = (ms - m_motion->startMs) / 1000.0;
    if (m_motion->switchMs >= 0 && ms >= m_motion->switchMs) t = m_motion->switchT;
    m_truePos = m_motion->profile.positionAt(t);
    m_motion.reset();
}

void VirtualFluidNC::onMotionSwitch() {
    const int axis = m_motion->switchAxis;
    if (m_motion->kind == MotionKind::Homing) {
        homingLimitReached(axis);
        return;
    }
    // Final de carrera fuera del homing (Protocol.cpp:1437-1447 y
    // MotionControl.cpp:439-445): se detiene en seco y ALARM:1 (Critical).
    // Lo pendiente queda en la cola hasta el reset.
    stopMotionAt(m_simMs);
    m_decelerating = false;
    m_jogCancel = false;
    m_holdComplete = false;
    raiseAlarm(1);
}

void VirtualFluidNC::onMotionEnd() {
    const MotionKind kind = m_motion->kind;
    stopMotionAt(m_motion->endMs);
    if (kind == MotionKind::Homing) {
        homingCycleStop();
        return;
    }
    if (m_decelerating) {
        onHoldStopped();
        return;
    }
    // Bloque terminado (Protocol.cpp:1136-1150): sigue con el próximo o Idle
    if (!m_queue.empty()) m_queue.pop_front();
    if (m_state != State::Cycle && m_state != State::Jog) return;
    if (!m_queue.empty()) {
        startNextBlock();
    } else {
        m_state = State::Idle;
    }
}

void VirtualFluidNC::startTimer(qint64 delayMs, std::function<void()> action) {
    m_timerMs = m_simMs + std::max<qint64>(0, delayMs);
    m_timerAction = std::move(action);
}

void VirtualFluidNC::cancelTimer() {
    m_timerMs = -1;
    m_timerAction = nullptr;
}

// ------------------------------------------------------------------ Alarmas

namespace {
// Protocol.cpp:36-57
QString alarmName(int code) {
    switch (code) {
        case 1: return "Hard Limit";
        case 2: return "Soft Limit";
        case 3: return "Abort Cycle";
        case 4: return "Probe Fail Initial";
        case 5: return "Probe Fail Contact";
        case 6: return "Homing Fail Reset";
        case 7: return "Homing Fail Door";
        case 8: return "Homing Fail Pulloff";
        case 9: return "Homing Fail Approach";
        case 10: return "Spindle Control";
        case 11: return "Input Pin Initially On";
        case 12: return "Ambiguous Switch";
        case 13: return "Hard Stop";
        case 14: return "Unhomed";
        case 15: return "Init";
        case 16: return "Expander Reset";
        case 17: return "GCode Error";
        case 18: return "Probe Hard Limit";
        case 19: return "Motor Overcurrent";
        default: return "None";
    }
}
}  // namespace

void VirtualFluidNC::raiseAlarm(int code) {
    // Protocol.cpp:736-766 (alarm_msg en 459-463)
    m_lastAlarm = code;
    if (m_cfg.offOnAlarm) stopSpindleOutput();  // off_on_alarm: true
    const bool critical = code == 1 || code == 2 || code == 13;
    m_state = critical ? State::Critical : State::Alarm;
    emitInfo("ALARM: " + alarmName(code));
    emitLine(QString("ALARM:%1").arg(code));
    if (critical) emitError("Reset to continue");  // Report.cpp:100
}

bool VirtualFluidNC::isBusyState() const {
    return m_state == State::Homing || m_state == State::Cycle || m_state == State::Hold ||
           m_state == State::Jog;
}

void VirtualFluidNC::reportStatus() {
    // Report.cpp:498-618
    QString msg = "<" + stateName();
    // En Home se informa la posición de los motores (Report.cpp:505);
    // en cartesiano es la misma.
    msg += "|MPos:" + axisValues(machinePosition());
    msg += QString("|FS:%1,%2").arg(qRound(realtimeRateMmPerMin())).arg(qRound(m_outputSpeed));

    QString pins;
    for (int i = 0; i < 3; ++i) {
        if (isSwitchPressed(i)) pins += QChar(m_cfg.axes[i].name);
    }
    if (m_estop) pins += 'E';                        // Control::report_status
    if (!pins.isEmpty()) msg += "|Pn:" + pins;  // Report.cpp:465-488

    const bool busy = isBusyState();
    if (m_wcoCounter > 0) {
        --m_wcoCounter;
    } else {
        m_wcoCounter = busy ? 30 - 1 : 10 - 1;  // Config.h:96-97
        if (m_ovrCounter == 0) m_ovrCounter = 1;
        msg += "|WCO:" + axisValues({0, 0, 0});
    }
    if (m_ovrCounter > 0) {
        --m_ovrCounter;
    } else {
        m_ovrCounter = busy ? 20 - 1 : 10 - 1;  // Config.h:94-95
        msg += "|Ov:100,100,100";
        if (m_spindle == Spindle::Cw) msg += "|A:S";
        if (m_spindle == Spindle::Ccw) msg += "|A:C";
    }
    msg += ">";
    emitLine(msg);
}

// ------------------------------------------------------------------ Entrada

int VirtualFluidNC::rxBytesPending() const {
    return int(m_rx.size()) + (m_job ? m_job->bytes : 0);
}

void VirtualFluidNC::receive(const QByteArray& bytes) {
    bool overflowed = false;
    for (char ch : bytes) {
        const auto c = static_cast<unsigned char>(ch);
        if (isRealtime(c)) {
            handleRealtime(ch);
            continue;
        }
        if (rxBytesPending() + 1 > m_opt.rxBufferLimit) {
            overflowed = true;  // vigilancia: la app se pasó de su límite
            continue;
        }
        m_rx.append(ch);
        m_maxRxPending = std::max(m_maxRxPending, rxBytesPending());
    }
    if (overflowed) ++m_rxOverflows;
}

void VirtualFluidNC::handleRealtime(char c) {
    switch (static_cast<unsigned char>(c)) {
        // RealtimeCmd.cpp:8-100
        case '?':
            reportStatus();
            break;
        case '!':
            feedHold();
            break;
        case '~':
            cycleStart();
            break;
        case 0x18:
            realtimeReset();
            break;
        case 0x85:  // JogCancel: solo en Jog (RealtimeCmd.cpp:28-31)
            if (m_state == State::Jog) beginJogCancel();
            break;
        default:
            break;  // overrides, macros y puerta: no se simulan
    }
}

bool VirtualFluidNC::takeLine(QString& line, int& bytes) {
    // Channel.cpp:192-222: CR, LF o CR-LF terminan una línea
    for (int i = 0; i < m_rx.size(); ++i) {
        const char c = m_rx[i];
        if (c == '\r' || c == '\n') {
            int end = i + 1;
            if (c == '\r' && end < m_rx.size() && m_rx[end] == '\n') ++end;
            line = QString::fromLatin1(m_rx.left(i));
            bytes = end;
            m_rx.remove(0, end);
            return true;
        }
    }
    return false;
}

void VirtualFluidNC::processInput() {
    while (true) {
        if (m_job) {
            runJob();
            if (m_job) return;  // sigue bloqueada
            continue;
        }
        autoCycleStart();  // Protocol.cpp:623-627, en cada vuelta
        QString line;
        int bytes = 0;
        if (!takeLine(line, bytes)) return;
        startLine(line, bytes);
    }
}

void VirtualFluidNC::startLine(const QString& rawLine, int bytes) {
    const QString line = rawLine.trimmed();
    LineJob job;
    job.line = line;
    job.bytes = bytes;

    int error = ErrOk;
    if (line.isEmpty()) {
        error = ErrOk;  // ProcessSettings.cpp: línea vacía -> ok
    } else if (line.startsWith('$') || line.startsWith('[')) {
        error = compileDollar(line, job);
    } else if (m_state == State::Alarm || m_state == State::Jog) {
        // ProcessSettings.cpp:1390-1392
        error = ErrSystemGcLock;
    } else {
        error = compileGcode(line, job);
        if (error != ErrOk) emitError("Bad GCode: " + line);  // ProcessSettings.cpp:1394-1396
    }

    if (error != ErrOk || job.steps.empty()) {
        ack(error);
        return;
    }
    m_job = std::move(job);
    runJob();
}

void VirtualFluidNC::runJob() {
    while (m_job && !m_job->steps.empty()) {
        if (!m_job->steps.front()()) return;  // bloqueada: se reintenta luego
        if (!m_job) return;                   // un reset la descartó
        m_job->steps.pop_front();
    }
    if (m_job) {
        m_job.reset();
        ack(ErrOk);
        autoCycleStart();
    }
    // send_alarm() durante la línea: el evento se atiende después del ok
    if (m_pendingAlarm) {
        const int alarm = m_pendingAlarm;
        m_pendingAlarm = 0;
        raiseAlarm(alarm);
    }
}

// --------------------------------------------------------------------- Tiempo

void VirtualFluidNC::advanceTo(qint64 nowMs) {
    while (true) {
        const qint64 next = nextEventMs();
        if (next > nowMs) break;
        m_simMs = std::max(m_simMs, next);
        handleEventsAt(m_simMs);
        processInput();
    }
    m_simMs = std::max(m_simMs, nowMs);
}

qint64 VirtualFluidNC::nextEventMs() const {
    qint64 next = kNever;
    if (m_timerMs >= 0) next = std::min(next, m_timerMs);
    if (m_motion) {
        next = std::min(next, m_motion->switchMs >= 0 ? m_motion->switchMs : m_motion->endMs);
    }
    return next;
}

void VirtualFluidNC::handleEventsAt(qint64 ms) {
    if (m_timerMs >= 0 && m_timerMs <= ms) {
        auto action = std::move(m_timerAction);
        cancelTimer();
        if (action) action();
        return;
    }
    if (m_motion) {
        if (m_motion->switchMs >= 0 && m_motion->switchMs <= ms) {
            onMotionSwitch();
        } else if (m_motion->endMs <= ms) {
            onMotionEnd();
        }
    }
}

// ------------------------------------------------------------------ Comandos

int VirtualFluidNC::compileDollar(const QString& line, LineJob& job) {
    const QString cmd = line.mid(1).trimmed().toUpper();

    // $H, $HX, $HY, $HZ (ProcessSettings.cpp:1116-1119)
    if (cmd == "H") return compileHoming(0, job);
    if (cmd == "HX") return compileHoming(1 << 0, job);
    if (cmd == "HY") return compileHoming(1 << 1, job);
    if (cmd == "HZ") return compileHoming(1 << 2, job);

    // $X (ProcessSettings.cpp:310-331, anyState)
    if (cmd == "X") return compileUnlock(job);

    // $J=... (ProcessSettings.cpp:613-630, notIdleOrJog)
    if (cmd.startsWith("J=")) return compileJog(line.mid(line.indexOf('=') + 1), job);

    return ErrInvalidStatement;
}
