#include "robot_session.h"
#include "laser_filter.h"
#include <QDir>
#include <QFile>
#include <QTextStream>
#include <QTimer>
#include <algorithm>
#include <cmath>
#include "../cam/core/toolpath.h"
#include "../cam/exporters/gcode_exporter.h"
#include "../cam/exporters/plan_toolpath.h"
#include "../communication/fluid/fluid_alarms.h"
#include "../execution/gcode/gcode_streamer.h"
#include "../robot/fluid_backend.h"
#include "../simulation/kinematics/forward_kinematics.h"
#include "../simulation/kinematics/inverse_kinematics.h"
#include "../simulation/simulation_controller.h"

namespace {
    // F del movimiento a la posición de trabajo (grados o mm por minuto)
    constexpr int kCalibrationFeed = 500;

    // Cada cuánto se revisa el estado de movimiento por si algo no avisó
    constexpr int kMotionPollMs = 100;

    QString stateName(RobotState state) {
        switch (state) {
            case RobotState::IDLE:  return "Idle";
            case RobotState::RUN:   return "Run";
            case RobotState::HOLD:  return "Hold";
            case RobotState::JOG:   return "Jog";
            case RobotState::ALARM: return "Alarm";
            case RobotState::DOOR:  return "Door";
            case RobotState::CHECK: return "Check";
            case RobotState::HOME:  return "Home";
            case RobotState::SLEEP: return "Sleep";
            case RobotState::UNKNOWN: break;
        }
        return "desconocido";
    }

    // Estados en los que FluidNC no mueve los motores. Cualquier otro
    // (Run, Jog, Home, Hold frenando, Door, desconocido) se trata como movimiento.
    bool stateIsStill(RobotState state) {
        return state == RobotState::IDLE || state == RobotState::ALARM ||
               state == RobotState::CHECK || state == RobotState::SLEEP;
    }
}

RobotSession::RobotSession(const scara::RobotSpec& spec, RobotBackend* backend, QObject* parent)
    : QObject(parent), spec_(spec), backend_(backend) {
    // El robot virtual arranca en home
    virtual_position_ = spec_.home;

    if (!backend_) {
        backend_ = new FluidBackend(this);
    }

    forward_kinematics_ = std::make_unique<ForwardKinematics>(spec_.l1_mm, spec_.l2_mm);
    inverse_kinematics_ = std::make_unique<InverseKinematics>(spec_.l1_mm, spec_.l2_mm);

    simulation_ = new SimulationController(this);
    simulation_->initialize(spec_.l1_mm, spec_.l2_mm,
                            forward_kinematics_.get(), inverse_kinematics_.get());
    connect(simulation_, &SimulationController::position_updated,
            this, &RobotSession::onVirtualPosition);
    for (auto signal : {&SimulationController::simulation_started,
                        &SimulationController::simulation_paused,
                        &SimulationController::simulation_stopped,
                        &SimulationController::simulation_finished}) {
        connect(simulation_, signal, this, &RobotSession::refreshMotion);
    }

    // Trabajos: cada uno se valida contra los límites antes de enviarse
    streamer_ = new GCodeStreamer(this);
    streamer_->setRobotBackend(backend_);
    // Hasta saber la placa, el recorrido es el del perfil
    travel_min_ = {spec_.j1.min, spec_.j2.min, spec_.z.min};
    travel_max_ = {spec_.j1.max, spec_.j2.max, spec_.z.max};
    applyTravelLimits();

    connect(streamer_, &GCodeStreamer::completed, this, [this]() {
        log("✅ Ejecución de G-code completada");
        // "Completada" = FluidNC aceptó la última línea, no que el robot ya
        // llegó: hasta el siguiente reporte se cuenta como movimiento
        if (isConnected()) pending_motion_ = PendingMotion::Acked;
        refreshMotion();
    });
    connect(streamer_, &GCodeStreamer::errorOccurred, this, [this](const QString& error) {
        last_job_error_ = error;
        log(QString("❌ Error en ejecución de G-code: %1").arg(error));
        emit statusMessage(error, 10000);
        refreshMotion();
    });
    connect(streamer_, &GCodeStreamer::progressChanged, this, [this](int current, int total) {
        // Un trabajo tiene miles de líneas: solo se anota cada 10 %
        if (total > 0 && current * 10 / total != (current - 1) * 10 / total) {
            log(QString("📊 Progreso: %1/%2").arg(current).arg(total));
        }
    });

    connect(backend_, &RobotBackend::commStateChanged, this, &RobotSession::onCommStateChanged);
    connect(backend_, &RobotBackend::robotStateChanged, this, &RobotSession::onRobotStateChanged);
    connect(backend_, &RobotBackend::positionUpdated, this, &RobotSession::onMachinePosition);
    connect(backend_, &RobotBackend::errorOccurred, this, [this](const QString& error) {
        log(QString("❌ Error ESP32: %1").arg(error));
    });
    connect(backend_, &RobotBackend::lineAcknowledged, this, &RobotSession::onLineAcknowledged);
    // Secuencias de homing: avanzan con cada línea confirmada
    connect(backend_, &RobotBackend::lineAcknowledged,
            this, &RobotSession::onCalibrationCommandCompleted);
    connect(backend_, &RobotBackend::alarmRaised, this, &RobotSession::onAlarm);
    connect(backend_, &RobotBackend::feedbackMessage, this, &RobotSession::onFeedbackMessage);
    connect(backend_, &RobotBackend::controllerRestarted, this, &RobotSession::onControllerRestarted);
    connect(backend_, &RobotBackend::motorCurrentsUpdated, this,
            [this](const QList<double>& amps, const QList<double>& volts) {
                last_amps_ = amps;
                emit motorCurrentsChanged(amps, volts);
            });

    // Red de seguridad: si algún cambio no avisó, el estado se corrige solo
    motion_timer_ = new QTimer(this);
    connect(motion_timer_, &QTimer::timeout, this, &RobotSession::refreshMotion);
    motion_timer_->start(kMotionPollMs);

    last_moving_ = isMoving();
    last_blocker_ = jogBlocker();
    last_motion_text_ = motionText();
}

RobotSession::~RobotSession() {
    motion_timer_->stop();
    // La simulación deja de pintar antes de que se borre la vista 3D
    simulation_->stop();
    simulation_->set_visualizer(nullptr);
    delete streamer_;   // antes que el backend: su destructor lo usa
    streamer_ = nullptr;
}

DeterministicComm* RobotSession::comm() const {
    auto* fluid = qobject_cast<FluidBackend*>(backend_);
    return fluid ? fluid->getComm() : nullptr;
}

// ============================================================================
// Conexión
// ============================================================================
bool RobotSession::isConnected() const {
    return backend_ && backend_->getCommState() == CommState::CONNECTED;
}

bool RobotSession::connectVirtual() {
    if (!backend_->hasFixedTransport()) {
        log("⚠️ Esta sesión es del robot físico: usa Serial o WiFi");
        return false;
    }
    log("🔌 Conectando al FluidNC simulado (no se abre ningún puerto)");
    connection_detail_ = "FluidNC simulado";
    if (backend_->connect()) return true;
    log("❌ No se pudo iniciar el FluidNC simulado");
    return false;
}

bool RobotSession::connectSerial(const QString& port, int baud_rate) {
    if (backend_->hasFixedTransport()) {
        // Con el simulador nunca se crea ni se cambia el transporte
        log("⛔ Sesión del FluidNC simulado: no se conecta a ningún puerto");
        return false;
    }
    log(QString("🔌 Conectando a ESP32: %1 · %2 baudios").arg(port).arg(baud_rate));
    backend_->setSerialPort(port, baud_rate);
    connection_detail_ = QString("%1 · %2 baudios").arg(port).arg(baud_rate);
    if (backend_->connect()) {
        log("✅ Conexión ESP32 exitosa");
        return true;
    }
    log("❌ Falló conexión ESP32");
    emit warning("Error de conexión", QString("No se pudo conectar al ESP32 en %1").arg(port));
    return false;
}

bool RobotSession::connectWifi(const QString& ip, int port) {
    if (backend_->hasFixedTransport()) {
        log("⛔ Sesión del FluidNC simulado: no se conecta a ninguna red");
        return false;
    }
    log(QString("🔌 Conectando a FluidNC por WiFi: %1:%2").arg(ip).arg(port));
    backend_->setWifiTarget(ip, port);
    connection_detail_ = QString("WiFi %1:%2").arg(ip).arg(port);
    if (backend_->connect()) {
        log("✅ Conexión WiFi exitosa");
        return true;
    }
    log("❌ Falló conexión WiFi");
    emit warning("Error de conexión",
                 QString("No se pudo conectar a FluidNC en %1:%2").arg(ip).arg(port));
    return false;
}

void RobotSession::disconnectRobot() {
    log("🔌 Desconectando ESP32...");
    if (isConnected()) {
        stopAll();   // no dejar movimiento ni láser activos al soltar la conexión
    }
    backend_->disconnect();
    log("✅ ESP32 desconectado");
}

void RobotSession::onCommStateChanged(CommState state) {
    const bool connected = (state == CommState::CONNECTED);
    // Posición y estado reales solo valen mientras dure la conexión
    machine_position_valid_ = false;
    robot_state_valid_ = false;
    robot_state_ = RobotState::UNKNOWN;
    // Una conexión nueva no hereda el homing ni la alarma de la anterior
    homed_axes_.clear();
    last_alarm_ = 0;
    pending_motion_ = PendingMotion::None;
    if (!connected) {
        endCalibration();
    }
    const QString who = backend_->hasFixedTransport() ? "FluidNC simulado" : "Robot (FluidNC)";
    log(QString("🔌 %1 %2").arg(who, connected ? "conectado" : "desconectado"));
    emit connectionChanged(connected);
    emit positionChanged();
    last_amps_.clear();
    emit motorCurrentsChanged({}, {});   // las lecturas de la conexión anterior ya no valen
    refreshMotion();
}

// ============================================================================
// Posición y estado
// ============================================================================
scara::JointPos RobotSession::position() const {
    return positionIsReal() ? machine_position_ : virtual_position_;
}

scara::CartPos RobotSession::toolPosition() const {
    return scara::ScaraKinematics(spec_).forward(position());
}

bool RobotSession::positionIsReal() const {
    return isConnected() && machine_position_valid_;
}

void RobotSession::onMachinePosition(double j1, double j2, double z) {
    // MPos de FluidNC: X→J1, Y→J2 (grados, marco FÍSICO), Z en mm
    machine_position_ = {j1, j2, z};
    machine_position_valid_ = true;
    emit positionChanged();
    refreshMotion();
}

void RobotSession::onRobotStateChanged(RobotState state) {
    const bool entering_alarm = state == RobotState::ALARM &&
                                !(robot_state_valid_ && robot_state_ == RobotState::ALARM);
    robot_state_ = state;
    robot_state_valid_ = true;
    last_report_.restart();

    // El JOG enviado ya se ve en FluidNC: desde aquí manda su estado
    if (pending_motion_ != PendingMotion::None &&
        (!stateIsStill(state) || state == RobotState::ALARM ||
         pending_motion_ == PendingMotion::Acked)) {
        pending_motion_ = PendingMotion::None;
    }

    if (calibration_step_ == CalibrationStep::HOME_CONFIRMING ||
        calibration_step_ == CalibrationStep::HOME_B_CONFIRMING) {
        confirmHoming(state);
    }
    if (entering_alarm) {
        // Puede llegar sin un "ALARM:n" (p. ej. al conectar a un robot ya en alarma)
        if (isJobRunning()) {
            streamer_->abort("FluidNC entró en alarma: trabajo cancelado en la app "
                             "(no se envió reset).");
        }
        clearHomed("FluidNC en alarma");
    }
    refreshMotion();
}

bool RobotSession::isHomed() const {
    return homed_axes_.contains('X') && homed_axes_.contains('Y') && homed_axes_.contains('Z');
}

void RobotSession::clearHomed(const QString& reason) {
    if (homed_axes_.isEmpty()) return;
    homed_axes_.clear();
    log(QString("⚠️ Homing perdido (%1): la posición no es confiable hasta un nuevo "
                "homing completo.").arg(reason));
    emit positionChanged();
}

void RobotSession::onFeedbackMessage(const QString& message) {
    // FluidNC (Homing::set_mpos) manda "Homed:<ejes>" al terminar cada ciclo,
    // después del retroceso. Es la única fuente del estado de homing.
    if (!message.startsWith("Homed:")) return;
    const QString axes = message.mid(6);
    QString homed;
    for (QChar axis : QString("XYZ")) {
        if (homed_axes_.contains(axis) || axes.contains(axis)) homed += axis;
    }
    homed_axes_ = homed;
    log(QString("🏠 FluidNC confirmó el homing de %1 (con homing: %2)").arg(axes, homed_axes_));
    emit positionChanged();
    refreshMotion();
}

void RobotSession::onAlarm(int code) {
    last_alarm_ = code;
    pending_motion_ = PendingMotion::None;
    const QString text = FluidAlarms::describe(code);
    log("🚨 " + text);
    // Se cancela solo en la app: la cola local ya se vació y NO se envía reset
    // (tras ALARM:1 un reset dejaría a FluidNC en Idle). El PARO es del usuario.
    if (isJobRunning()) {
        streamer_->abort(QString("Trabajo cancelado por %1 (no se envió reset).").arg(text));
    }
    backend_->cancelQueued();
    if (calibration_in_progress_) {
        log("❌ Homing fallido: " + text);
        endCalibration();
    }
    clearHomed(text);
    emit warning("Alarma de FluidNC", text + "\n\n" + FluidAlarms::advice(code));
    emit statusMessage(text + " — " + FluidAlarms::advice(code), 15000);
    refreshMotion();
}

void RobotSession::onControllerRestarted() {
    log("🔄 FluidNC se reinició (llegó su mensaje de arranque)");
    if (isJobRunning()) {
        streamer_->abort("La placa de FluidNC se reinició: trabajo cancelado.");
    }
    if (calibration_in_progress_) {
        log("❌ Homing interrumpido: la placa se reinició");
        endCalibration();
    }
    clearHomed("la placa se reinició");
    refreshMotion();
}

bool RobotSession::hasRobotState() const {
    // Un estado viejo no sirve: si dejan de llegar reportes el robot puede
    // haber empezado a moverse (o la conexión haberse colgado)
    return robot_state_valid_ && last_report_.isValid() &&
           last_report_.elapsed() <= report_timeout_ms_;
}

void RobotSession::onVirtualPosition(double j1, double j2, double z, bool laser_on) {
    Q_UNUSED(laser_on);
    // Viene del animador de la simulación, en marco FÍSICO
    virtual_position_ = {j1, j2, z};
    emit positionChanged();
}

bool RobotSession::isJobRunning() const {
    return streamer_ && streamer_->isRunning();
}

bool RobotSession::robotMayBeMoving() const {
    return !robotMotionReason().isEmpty();
}

QString RobotSession::robotMotionReason() const {
    if (!isConnected()) return QString();
    // Sin un reporte reciente no se puede decir que esté quieto
    if (!robot_state_valid_) return "Aún no llega el estado del robot.";
    if (!hasRobotState()) {
        return QString("No llegan reportes de FluidNC desde hace más de %1 s. "
                       "Revisa la conexión o usa PARO.").arg(report_timeout_ms_ / 1000.0, 0, 'f', 0);
    }
    if (stateIsStill(robot_state_)) return QString();
    switch (robot_state_) {
        case RobotState::HOLD:
            return "El robot está en pausa (Hold). Usa Reanudar o PARO.";
        case RobotState::DOOR:
            return "FluidNC indica puerta abierta (Door).";
        case RobotState::UNKNOWN:
            return "Estado de FluidNC desconocido. Espera o usa PARO.";
        default:
            return QString("El robot aún se está moviendo (FluidNC: %1). "
                           "Espera a que termine o usa PARO.").arg(stateName(robot_state_));
    }
}

bool RobotSession::isAlarm() const {
    return isConnected() && hasRobotState() && robot_state_ == RobotState::ALARM;
}

bool RobotSession::isMoving() const {
    return (simulation_ && simulation_->is_playing()) || isJobRunning() ||
           calibration_in_progress_ || pending_motion_ != PendingMotion::None ||
           robotMayBeMoving();
}

QString RobotSession::busyReason() const {
    if (!isMoving()) return QString();
    const QString reason = jogBlocker();
    return reason.isEmpty() ? QString("Hay un movimiento en curso.") : reason;
}

QString RobotSession::jogBlocker() const {
    if (isConnected() && !machine_position_valid_)
        return "Aún no llega la posición del robot.";
    if (isJobRunning())
        return "Hay un trabajo en curso. Usa PARO para cancelarlo.";
    if (calibration_in_progress_) return "Homing en curso.";
    if (pending_motion_ != PendingMotion::None)
        return "Esperando a que FluidNC confirme el movimiento enviado.";
    if (simulation_ && simulation_->is_playing())
        return "Hay un movimiento en curso. Espera a que termine o usa PARO.";
    return robotMotionReason();
}

QString RobotSession::motionText() const {
    const bool app_moving = (simulation_ && simulation_->is_playing()) ||
                            isJobRunning() || calibration_in_progress_ ||
                            pending_motion_ != PendingMotion::None;
    if (!isConnected()) {
        return app_moving ? "En movimiento" : "Quieto";
    }
    if (!hasRobotState()) return "Sin estado";

    const QString fluid = stateName(robot_state_);
    switch (robot_state_) {
        case RobotState::IDLE:
            // Se acaba de mandar algo y FluidNC aún no lo reporta
            return app_moving ? "En movimiento" : "Quieto";
        case RobotState::ALARM: return "Alarma";
        case RobotState::HOLD:  return "En pausa · Hold";
        case RobotState::DOOR:  return "Puerta · Door";
        case RobotState::CHECK: return "Prueba · Check";
        case RobotState::SLEEP: return "Dormido · Sleep";
        case RobotState::UNKNOWN: return "Estado desconocido";
        default: return "En movimiento · " + fluid;
    }
}

void RobotSession::refreshMotion() {
    const bool moving = isMoving();
    const QString blocker = jogBlocker();
    const QString text = motionText();
    if (moving == last_moving_ && blocker == last_blocker_ && text == last_motion_text_) {
        return;
    }
    last_moving_ = moving;
    last_blocker_ = blocker;
    last_motion_text_ = text;
    emit motionChanged();
}

// ============================================================================
// Movimiento manual
// ============================================================================
void RobotSession::rejectMotion(const QString& reason) {
    log("⛔ " + reason);
    emit statusMessage(reason, 4000);
}

void RobotSession::jogJoint(int axis, double delta, double speed) {
    if (const QString blocker = jogBlocker(); !blocker.isEmpty()) {
        rejectMotion(blocker);
        return;
    }

    const scara::PathPlanner planner(spec_);
    const scara::JointPos from = position();
    scara::JointPos to = from;
    (axis == 0 ? to.j1 : to.j2) += delta;
    // Si el paso se pasa del límite, se detiene en el límite
    to = planner.kinematics().clamp(to);

    if (std::abs(axis == 0 ? to.j1 - from.j1 : to.j2 - from.j2) < 1e-3) {
        rejectMotion(QString("J%1 ya está en su límite.").arg(axis + 1));
        return;
    }
    runJog(planner.planJointMove(from, {to}, speed));
}

void RobotSession::jogCartesian(double dx, double dy, double dz, double speed) {
    if (const QString blocker = jogBlocker(); !blocker.isEmpty()) {
        rejectMotion(blocker);
        return;
    }

    const scara::PathPlanner planner(spec_);
    const scara::JointPos from = position();
    scara::CartPos target = planner.kinematics().forward(from);
    target.x += dx;
    target.y += dy;
    target.z += dz;
    runJog(planner.planLinearMove(from, target, speed));
}

void RobotSession::runJog(const scara::Plan& plan) {
    if (!plan.ok()) {
        rejectMotion("No se puede mover ahí: " + QString::fromStdString(plan.error));
        return;
    }
    if (plan.points.size() < 2) return;

    const scara::JointPos& from = plan.points.front().q;
    const scara::JointPos& to = plan.points.back().q;

    log(QString("🎮 JOG → J1 %1°, J2 %2°, Z %3 mm")
        .arg(to.j1, 0, 'f', 2).arg(to.j2, 0, 'f', 2).arg(to.z, 0, 'f', 2));

    // Con robot: solo se envía el destino articular (con el avance que da la
    // misma duración) y la posición llega de los reportes. No se anima nada.
    if (isConnected()) {
        const double feed = std::max(1.0, scara::jointFeed(from, to, plan.duration()));
        const QString command = QString("$J=G90 X%1 Y%2 Z%3 F%4")
            .arg(to.j1, 0, 'f', 3)
            .arg(to.j2, 0, 'f', 3)
            .arg(to.z, 0, 'f', 3)
            .arg(feed, 0, 'f', 1);
        log("📤 Enviando a FluidNC: " + command);
        if (backend_->sendCommand(command, CommandType::JOG)) {
            pending_motion_ = PendingMotion::Sent;
        }
        refreshMotion();
        return;
    }
    playOnSimulation(plan);
}

void RobotSession::onLineAcknowledged(int id, CommandType type, bool success) {
    Q_UNUSED(id);
    if (type != CommandType::JOG || pending_motion_ != PendingMotion::Sent) return;
    // Con ok, el siguiente reporte ya muestra el JOG (o su fin); con error no hay JOG
    pending_motion_ = success ? PendingMotion::Acked : PendingMotion::None;
    refreshMotion();
}

bool RobotSession::playOnSimulation(const scara::Plan& plan) {
    if (!simulation_ || !simulation_->loadTrajectory(scara::toSimulation(plan))) {
        return false;
    }
    simulation_->play();
    refreshMotion();
    return true;
}

// ============================================================================
// Homing y alarma
// ============================================================================
void RobotSession::homeElbow() {
    log("🏠 Homing del codo (J2)...");
    if (!isConnected()) {
        log("⚠️ Robot no conectado: el homing del codo solo funciona con el robot");
        return;
    }
    if (const QString blocker = jogBlocker(); !blocker.isEmpty()) {
        rejectMotion(blocker);
        return;
    }
    // Mientras dura, J2 no tiene homing confirmado
    homed_axes_.remove('Y');
    emit positionChanged();
    // Primero $X; al confirmarse sigue $HY (ver onCalibrationCommandCompleted)
    log("📤 Enviando: $X");
    backend_->sendCommand("$X", CommandType::UNLOCK);
    calibration_step_ = CalibrationStep::CALIBRATE_B_X_SENT;
    calibration_in_progress_ = true;
    refreshMotion();
}

void RobotSession::homeAll() {
    if (calibration_in_progress_) {
        log("⚠️ Ya hay un homing en curso...");
        return;
    }
    if (isJobRunning()) {
        rejectMotion("Hay un trabajo en curso. Usa PARO para cancelarlo.");
        return;
    }
    // En Alarm sí se permite: el homing es la forma normal de salir de ella
    if (const QString reason = robotMotionReason(); !reason.isEmpty()) {
        rejectMotion("Homing no iniciado: " + reason);
        return;
    }

    log("🏠 Homing completo (Z → J2 → J1)...");
    const scara::JointPos from = position();

    // Con robot: se envía $H y la posición llega de los reportes (sin animar)
    if (isConnected()) {
        // Hasta que FluidNC lo confirme eje por eje, no hay homing
        homed_axes_.clear();
        emit positionChanged();
        calibration_in_progress_ = true;
        calibration_step_ = CalibrationStep::HOME_SENT;
        log("📤 Enviando comando $H (Home) a FluidNC...");
        backend_->sendCommand("$H", CommandType::HOME);
        refreshMotion();
        return;
    }
    // Sin conexión no hay respuesta que esperar: solo se mueve el robot virtual
    log("⚠️ Robot no conectado - solo simulación");

    // Mismo orden que el homing de FluidNC: Z, luego codo (Y), luego hombro (X)
    const scara::JointPos home = spec_.home;
    const scara::Plan plan = scara::PathPlanner(spec_).planJointMove(
        from, {{from.j1, from.j2, home.z}, {from.j1, home.j2, home.z}, home},
        spec_.j1.max_velocity);
    if (!plan.ok()) {
        log("⚠️ No se puede simular el homing: " + QString::fromStdString(plan.error));
        refreshMotion();
        return;
    }
    log(QString("🏠 Moviendo a home: J1 %1°, J2 %2°, Z %3 mm")
        .arg(home.j1).arg(home.j2).arg(home.z));
    playOnSimulation(plan);
}

void RobotSession::unlockAlarm() {
    if (!isConnected()) {
        emit statusMessage("Robot no conectado: no se envió $X.", 4000);
        log("⚠️ Desbloquear alarma: robot no conectado, no se envió nada");
        return;
    }
    backend_->sendCommand("$X", CommandType::UNLOCK);
    log("📤 Enviando: $X (Desbloquear alarma)");
    if (isAlarm() && FluidAlarms::needsReset(last_alarm_)) {
        const QString text = FluidAlarms::describe(last_alarm_) + ": " +
                             FluidAlarms::advice(last_alarm_);
        log("⚠️ " + text);
        emit statusMessage(text, 15000);
        return;
    }
    emit statusMessage(
        "$X enviado — verifica que la causa esté resuelta y haz homing antes de mover", 6000);
}

void RobotSession::goToWorkPosition() {
    const scara::Plan plan = scara::PathPlanner(spec_).planJointMove(
        position(), {spec_.work_position}, kCalibrationFeed);
    const QString target = QString("J1 %1°, J2 %2°, Z %3 mm")
        .arg(spec_.work_position.j1).arg(spec_.work_position.j2).arg(spec_.work_position.z);
    if (!isConnected()) {
        rejectMotion("Conecta el robot para ir a la posición de trabajo.");
        return;
    }
    if (isAlarm()) {
        rejectMotion("FluidNC está en alarma. Resuelve la causa y haz homing completo antes.");
        return;
    }
    if (!isHomed()) {
        rejectMotion("Haz homing completo antes de ir a la posición de trabajo: "
                     "sin homing la posición no es confiable.");
        return;
    }
    if (const QString blocker = jogBlocker(); !blocker.isEmpty()) {
        rejectMotion(blocker);
        return;
    }
    // VERIFICAR EN HARDWARE: Y145 deja el brazo casi extendido (la singularidad
    // está en Y = 145.5 con el offset actual) y la auto-colisión física no se puede
    // verificar desde código. Probar a F50 o menos antes de confiar en F500.
    log("🏭 Ir a la posición de trabajo: " + target);
    runJog(plan);
}

void RobotSession::onCalibrationCommandCompleted(int id, CommandType type, bool success) {
    Q_UNUSED(id);
    // Llega por cada línea confirmada, también las de un trabajo
    if (!calibration_in_progress_) return;

    if (!success) {
        log(QString("❌ Error en un comando de homing - Tipo: %1").arg(static_cast<int>(type)));
        endCalibration();
        refreshMotion();
        return;
    }

    switch (calibration_step_) {
        case CalibrationStep::HOME_SENT:
            // FluidNC responde ok a $H al terminar aunque el homing falle:
            // se confirma con el siguiente reporte de estado (ver confirmHoming)
            log("⏳ $H respondió ok; esperando el estado de FluidNC para confirmar...");
            calibration_step_ = CalibrationStep::HOME_CONFIRMING;
            break;

        case CalibrationStep::CALIBRATE_B_X_SENT:
            // $X confirmado en el homing del codo: sigue $HY (codo = eje Y)
            log("✅ $X completado, enviando $HY...");
            log("📤 Enviando: $HY");
            backend_->sendCommand("$HY", CommandType::HOME);
            calibration_step_ = CalibrationStep::HOME_B_SENT;
            break;

        case CalibrationStep::HOME_B_SENT:
            log("⏳ $HY respondió ok; esperando el estado de FluidNC para confirmar...");
            calibration_step_ = CalibrationStep::HOME_B_CONFIRMING;
            break;

        default:
            // Esperando el reporte: otras confirmaciones no cambian nada
            break;
    }
    refreshMotion();
}

void RobotSession::confirmHoming(RobotState state) {
    // Un reporte "Home" aún es del homing: se sigue esperando
    if (state == RobotState::HOME) return;
    const bool full = (calibration_step_ == CalibrationStep::HOME_CONFIRMING);
    const QString name = full ? "Homing completo ($H)" : "Homing del codo ($HY)";
    endCalibration();
    calibration_step_ = CalibrationStep::COMPLETED;

    if (state == RobotState::ALARM) {
        const QString text = QString("%1 fallido: FluidNC respondió ok pero quedó en alarma%2.")
            .arg(name)
            .arg(last_alarm_ ? " (" + FluidAlarms::describe(last_alarm_) + ")" : QString());
        log("❌ " + text);
        emit warning("Homing fallido", text);
        return;
    }
    const bool confirmed = full ? isHomed() : homed_axes_.contains('Y');
    if (confirmed) {
        log(QString("✅ %1 terminado. Usa «Ir a posición de trabajo» cuando quieras.").arg(name));
    } else {
        log(QString("⚠️ %1 terminó sin alarma, pero FluidNC no confirmó el homing de todos "
                    "los ejes (con homing: %2). La posición no es confiable.")
                .arg(name, homed_axes_.isEmpty() ? QString("ninguno") : homed_axes_));
    }
}

void RobotSession::endCalibration() {
    calibration_in_progress_ = false;
    calibration_step_ = CalibrationStep::NONE;
}

// ============================================================================
// PARO, pausa y reanudar
// ============================================================================
void RobotSession::stopAll() {
    // Un reset con el robot en movimiento pierde la posición (ALARM:3 / ALARM:6)
    const bool was_moving = isMoving();
    endCalibration();
    pending_motion_ = PendingMotion::None;
    if (simulation_) {
        simulation_->stop();
    }

    const bool connected = isConnected();

    // El streamer envía el reset al detenerse; sin trabajo se envía directo
    if (isJobRunning()) {
        streamer_->stop();
    } else if (connected) {
        backend_->stop();
    }

    if (connected && was_moving) {
        clearHomed("reset durante un movimiento");
    }

    const QString message = connected
        ? "⛔ PARO enviado. Comprueba que el láser esté apagado y haz homing antes de volver a mover."
        : "⛔ PARO: sin conexión, NO se envió nada al robot. Si se mueve, corta la alimentación.";
    log(message);
    emit statusMessage(message, 15000);
    refreshMotion();
}

void RobotSession::pause() {
    const bool simulating = simulation_ && simulation_->is_playing();
    if (simulating) {
        simulation_->pause();
    }
    const bool sent = isConnected() && backend_->pause();
    const QString message = sent
        ? "⏸ Pausa enviada. No es un estado seguro para acercarte: usa PARO y corta la alimentación."
        : simulating ? "⏸ Simulación en pausa (no se envió nada al robot)."
                     : "⏸ No se envió la pausa: robot sin conexión.";
    log(message);
    emit statusMessage(message, 8000);
    refreshMotion();
}

void RobotSession::resume() {
    const bool simulating = simulation_ && simulation_->is_paused();
    if (simulating) {
        simulation_->resume();
    }
    const bool sent = isConnected() && backend_->resume();
    const QString message = sent ? "▶ Reanudar enviado."
        : simulating ? "▶ Simulación reanudada (no se envió nada al robot)."
                     : "▶ No se envió: robot sin conexión.";
    log(message);
    emit statusMessage(message, 5000);
    refreshMotion();
}

void RobotSession::releaseConnection() {
    if (isConnected()) {
        backend_->disconnect();
    }
}

// ============================================================================
// Trabajos CAM
// ============================================================================
// Única fuente de movimiento: simulación y ejecución usan el mismo planificador
scara::Plan RobotSession::planToolpath(const Toolpath& toolpath) const {
    std::vector<scara::Stroke> strokes;
    strokes.reserve(toolpath.contours.size());
    for (const Contour& contour : toolpath.contours) {
        scara::Stroke stroke;
        stroke.closed = contour.is_closed;
        for (size_t i = 0; i < contour.points.size(); ++i) {
            stroke.points.push_back({contour.points[i].x(), contour.points[i].y()});
            // Uniforme en modo vectorial, variable en modo raster
            stroke.power.push_back(contour.laserPowerAt(i, toolpath.laser_power));
        }
        strokes.push_back(std::move(stroke));
    }
    scara::imageToTable(strokes);
    // Altura de corte del trabajo (panel CAM); si no la trae, la del perfil
    scara::RobotSpec spec = spec_;
    if (!std::isnan(toolpath.work_z)) {
        if (toolpath.work_z < spec.z.min || toolpath.work_z > spec.z.max) {
            scara::Plan rejected;
            rejected.error = QString("Z de corte %1 mm fuera del recorrido de Z (%2 a %3 mm)")
                                 .arg(toolpath.work_z, 0, 'f', 1)
                                 .arg(spec.z.min, 0, 'f', 0)
                                 .arg(spec.z.max, 0, 'f', 0)
                                 .toStdString();
            return rejected;
        }
        spec.work_z_mm = toolpath.work_z;
    }
    return scara::PathPlanner(spec).planJob(strokes, toolpath.feedrate, position());
}

bool RobotSession::simulateToolpath(const Toolpath& toolpath) {
    // Con robot el 3D muestra solo lo que reporta FluidNC: no se anima una predicción
    if (isConnected()) {
        const QString reason = "Con el robot conectado el 3D muestra la posición real. "
                               "Desconecta para simular el trabajo.";
        log("⛔ Simulación no iniciada: " + reason);
        emit warning("No se puede simular", reason);
        return false;
    }
    const scara::Plan plan = planToolpath(toolpath);
    if (!plan.ok()) {
        const QString error = QString::fromStdString(plan.error);
        log("⛔ Simulación no iniciada: " + error);
        emit warning("No se puede simular", error);
        return false;
    }
    if (!playOnSimulation(plan)) {
        return false;
    }
    log(QString("🎬 Simulando %1 trazos, duración estimada %2 s")
            .arg(toolpath.contourCount())
            .arg(plan.duration(), 0, 'f', 1));
    return true;
}

bool RobotSession::executeToolpath(const Toolpath& toolpath) {
    // Se planifica de nuevo: nunca se envía una trayectoria vieja
    const scara::Plan plan = planToolpath(toolpath);
    if (!plan.ok()) {
        const QString error = QString::fromStdString(plan.error);
        log("⛔ Trabajo no iniciado: " + error);
        emit warning("Trabajo no iniciado", error);
        return false;
    }
    log(QString("📐 Trayectoria lista, duración estimada %1 s").arg(plan.duration(), 0, 'f', 1));

    // Potencia: 255 relativo = power_percent del láser = S (power_percent × 10)
    const double percent = std::clamp(toolpath.power_percent, 0.0, 100.0);
    const double s_max = percent / 100.0 * kFluidSpindleMax;
    const ToolPath planned = toToolPath(plan);   // con nombre: el for no debe usar un temporal
    ToolPath job;
    for (ToolPathPoint point : planned.get_points()) {
        point.laser_power = int(std::lround(point.laser_power / 255.0 * s_max));
        job.add_point(point);
    }
    const double cut_z = std::isnan(toolpath.work_z) ? spec_.work_z_mm : toolpath.work_z;
    log(QString("⚙️ Potencia máx. %1 % (S%2 de S%3), Z de corte %4 mm")
            .arg(percent, 0, 'f', 1)
            .arg(std::lround(s_max))
            .arg(std::lround(kFluidSpindleMax))
            .arg(cut_z, 0, 'f', 1));

    GCodeExporter exporter(nullptr);
    return executeGCode(exporter.generate_gcode(job, GCodeConfig()));
}

bool RobotSession::executeGCode(const QString& gcode) {
    auto refuse = [this](const QString& text) {
        log("⛔ " + text);
        emit warning("Trabajo no iniciado", text);
        return false;
    };
    log("🎯 Ejecutando G-code en FluidNC...");
    if (const QString reason = startProgram(gcode); !reason.isEmpty()) return refuse(reason);
    return true;
}

QString RobotSession::startProgram(const QString& gcode) {
    if (!isConnected()) return "Conecta el robot antes de ejecutar.";
    if (isJobRunning()) return "Ya hay un trabajo en curso. Pulsa PARO antes de iniciar otro.";
    if (!machine_position_valid_)
        return "Aún no llega la posición del robot. Espera un momento y vuelve a intentar.";
    if (calibration_in_progress_) return "Hay un homing en curso.";
    if (const QString reason = robotMotionReason(); !reason.isEmpty()) return reason;
    if (isAlarm()) {
        return "FluidNC está en alarma. Resuelve la causa, desbloquea ($X) "
               "o haz homing antes de ejecutar.";
    }
    if (!isHomed()) {
        return "Haz homing completo ($H) antes de ejecutar un trabajo: sin homing "
               "la posición no es confiable.";
    }

    // Sin láser: se quitan sus comandos y se mueven solo los motores
    QString program = gcode;
    int laser_words = 0;
    LaserFilter::strip(gcode, &laser_words);
    if (laser_words > 0 && !laser_enabled_) {
        program = LaserFilter::strip(gcode);
        log(QString("🚫 Trabajo SIN láser: la casilla \"Láser conectado\" está desmarcada; "
                    "se quitaron %1 comandos del láser (M3/M4/M6/S/T)").arg(laser_words));
    } else if (laser_words > 0) {
        log("🔴 Trabajo CON láser: se envían sus comandos (M6 T100, M4 S...). Usa lentes de protección.");
        // Con interlock, FluidNC rechaza M6 T100 (y entra en alarma) si el INA
        // del láser no ve corriente: se avisa antes con la última lectura
        if (last_amps_.size() > kLaserSensorIndex) {
            const double amps = last_amps_[kLaserSensorIndex];
            if (std::isnan(amps)) {
                log("⚠️ El INA del láser no responde: FluidNC rechazará M6 T100 (laser no detectado).");
            } else if (std::abs(amps) <= kLaserDetectAmps) {
                log(QString("⚠️ El INA del láser marca %1 A (≤ %2 A): FluidNC rechazará M6 T100 "
                            "por \"laser no detectado\". ¿Está conectado el láser?")
                        .arg(amps, 0, 'f', 2).arg(kLaserDetectAmps, 0, 'f', 2));
            }
        }
    }

    // El streamer lee de archivo. Va en la carpeta temporal del usuario: la de la
    // app puede ser de solo lectura (p. ej. Archivos de programa)
    const QString temp_path = QDir::temp().filePath("scara_control_studio_job.ngc");
    QFile temp_file(temp_path);
    if (!temp_file.open(QIODevice::WriteOnly | QIODevice::Text)) {
        return "No se pudo crear el archivo temporal para el G-code.";
    }
    QTextStream out(&temp_file);
    out << program;
    temp_file.close();

    // Cargar (valida contra los límites) y empezar
    last_job_error_.clear();
    if (!streamer_->loadFile(temp_path)) {
        return last_job_error_.isEmpty() ? "Error al cargar el archivo G-code." : last_job_error_;
    }
    log(QString("✅ Archivo G-code cargado con %1 líneas").arg(streamer_->getTotalLines()));

    if (!streamer_->start()) {
        return last_job_error_.isEmpty() ? "No se pudo iniciar el trabajo." : last_job_error_;
    }
    log("▶️ Iniciando streaming de G-code...");
    refreshMotion();
    return QString();
}

void RobotSession::setLaserEnabled(bool enabled) {
    if (enabled == laser_enabled_) return;
    laser_enabled_ = enabled;
    log(enabled ? "🔴 Láser habilitado: los trabajos se envían con sus comandos del láser"
                : "🚫 Láser deshabilitado: los trabajos se envían solo con movimientos");
}

void RobotSession::applyTravelLimits() {
    SafetyLimits job_limits;
    job_limits.joint_limits.theta1_min = travel_min_.j1;
    job_limits.joint_limits.theta1_max = travel_max_.j1;
    job_limits.joint_limits.theta2_min = travel_min_.j2;
    job_limits.joint_limits.theta2_max = travel_max_.j2;
    job_limits.joint_limits.z_min = travel_min_.z;
    job_limits.joint_limits.z_max = travel_max_.z;
    streamer_->setLimits(job_limits);
}

void RobotSession::setBoardTravel(const QString& board, const scara::JointPos& min,
                                  const scara::JointPos& max) {
    // El más restrictivo entre el perfil y la placa
    travel_min_ = {std::max(spec_.j1.min, min.j1), std::max(spec_.j2.min, min.j2),
                   std::max(spec_.z.min, min.z)};
    travel_max_ = {std::min(spec_.j1.max, max.j1), std::min(spec_.j2.max, max.j2),
                   std::min(spec_.z.max, max.z)};
    travel_board_ = board;
    applyTravelLimits();
    log(QString("📏 Recorrido (perfil y placa %1): J1 [%2, %3]°, J2 [%4, %5]°, Z [%6, %7] mm")
            .arg(board)
            .arg(travel_min_.j1, 0, 'f', 1).arg(travel_max_.j1, 0, 'f', 1)
            .arg(travel_min_.j2, 0, 'f', 1).arg(travel_max_.j2, 0, 'f', 1)
            .arg(travel_min_.z, 0, 'f', 1).arg(travel_max_.z, 0, 'f', 1));
}

QString RobotSession::checkTravel(const scara::JointPos& q) const {
    const struct {
        const char* name;
        double value, min, max;
        const char* unit;
    } axes[] = {{"J1", q.j1, travel_min_.j1, travel_max_.j1, "°"},
                {"J2", q.j2, travel_min_.j2, travel_max_.j2, "°"},
                {"Z", q.z, travel_min_.z, travel_max_.z, " mm"}};
    for (const auto& a : axes) {
        if (a.value < a.min - 1e-6 || a.value > a.max + 1e-6) {
            return QString("%1 = %2%3 fuera del recorrido [%4, %5]%3 (perfil%6)")
                .arg(a.name)
                .arg(a.value, 0, 'f', 2)
                .arg(QString::fromUtf8(a.unit))
                .arg(a.min, 0, 'f', 1)
                .arg(a.max, 0, 'f', 1)
                .arg(travel_board_.isEmpty() ? QString() : " y placa " + travel_board_);
        }
    }
    return QString();
}

QString RobotSession::moveAlong(const scara::Plan& plan, const QString& description) {
    if (!plan.ok()) return QString::fromStdString(plan.error);
    if (plan.points.size() < 2) return "Ya está en ese destino.";

    if (!isConnected()) {
        // Sin robot: solo el robot virtual (como el JOG sin conexión)
        if (const QString blocker = jogBlocker(); !blocker.isEmpty()) return blocker;
        if (!playOnSimulation(plan)) return "No se pudo animar el movimiento.";
        log(description);
        return QString();
    }

    // Con FluidNC: mismas reglas que un trabajo
    if (isAlarm()) {
        return "FluidNC está en alarma. Resuelve la causa, desbloquea ($X) o haz homing antes.";
    }
    if (!isHomed()) {
        return "Haz homing completo ($H) antes: sin homing la posición no es confiable.";
    }
    if (const QString blocker = jogBlocker(); !blocker.isEmpty()) return blocker;

    // Cada punto dentro del recorrido (perfil ∩ placa): la placa no tiene
    // soft limits, así que nada fuera de rango llega a FluidNC
    for (const scara::PlanPoint& p : plan.points) {
        if (const QString reason = checkTravel(p.q); !reason.isEmpty()) {
            return "Punto fuera del recorrido: " + reason + ". No se envió nada.";
        }
    }

    // Avance bajo y fijo (kFluidMoveFeed), sin importar la velocidad pedida
    QStringList lines{"G21", "G90", "M5"};   // milímetros/grados, absoluto, láser apagado
    for (size_t i = 1; i < plan.points.size(); ++i) {
        const scara::PlanPoint& p = plan.points[i];
        if (!p.send) continue;
        lines << QString("G1 X%1 Y%2 Z%3 F%4")
                     .arg(p.q.j1, 0, 'f', 3)
                     .arg(p.q.j2, 0, 'f', 3)
                     .arg(p.q.z, 0, 'f', 3)
                     .arg(kFluidMoveFeed, 0, 'f', 0);
    }
    if (const QString reason = startProgram(lines.join('\n') + '\n'); !reason.isEmpty()) {
        return reason;
    }
    log(QString("%1 (enviado a FluidNC a F%2)").arg(description).arg(kFluidMoveFeed, 0, 'f', 0));
    return QString();
}

// ============================================================================
// Terminal FluidNC
// ============================================================================
void RobotSession::sendTerminalCommand(const QString& command) {
    backend_->sendCommand(command, CommandType::GCODE);
}

void RobotSession::sendTerminalRealtime(const QString& command) {
    // Ctrl-X desde la terminal es un PARO: también aborta el trabajo
    if (command == QString(QChar(0x18))) {
        stopAll();
        return;
    }
    CommandType type = CommandType::STATUS_REQUEST;
    if (command == "!") type = CommandType::PAUSE;
    else if (command == "~") type = CommandType::RESUME;
    backend_->sendRealtime(command, type, /*silent=*/false);
}
