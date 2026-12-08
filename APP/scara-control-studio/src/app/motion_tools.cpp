#include "motion_tools.h"
#include <algorithm>
#include <cmath>
#include "robot_session.h"

namespace {
    // El rastro guarda un punto cada medio milímetro, con un máximo
    constexpr double kTrailStepMm = 0.5;
    constexpr std::size_t kTrailMax = 20000;

    QString mm(double value) { return QString::number(value, 'f', 1); }

    double distance(const scara::CartPos& a, const scara::CartPos& b) {
        return std::hypot(a.x - b.x, a.y - b.y, a.z - b.z);
    }

    bool sameJoints(const scara::JointPos& a, const scara::JointPos& b, double tolerance) {
        return std::abs(a.j1 - b.j1) <= tolerance && std::abs(a.j2 - b.j2) <= tolerance &&
               std::abs(a.z - b.z) <= tolerance;
    }

    scara::Plan failed(const QString& reason) {
        scara::Plan plan;
        plan.error = reason.toStdString();
        return plan;
    }
}

MotionTools::MotionTools(RobotSession* session, QObject* parent)
    : QObject(parent), session_(session) {
    Q_ASSERT(session_);
    // El rastro sale de la posición de la sesión: sin conexión la animada y con
    // FluidNC la que reporta (MPos)
    connect(session_, &RobotSession::positionChanged, this, &MotionTools::onPosition);
    trail_.push_back(session_->toolPosition());
}

void MotionTools::onPosition() {
    // Rastro de la herramienta: propio, no depende de las líneas de la
    // trayectoria (SimulationController::play() las borra en cada movimiento)
    const scara::CartPos p = session_->toolPosition();
    if (trail_.empty() || distance(trail_.back(), p) >= kTrailStepMm) {
        trail_.push_back(p);
        if (trail_.size() > kTrailMax) {
            trail_.erase(trail_.begin(), trail_.begin() + (trail_.size() - kTrailMax));
        }
        emit trailChanged();
    }
}

// ============================================================================
// Planes (sin mover nada)
// ============================================================================
scara::Plan MotionTools::planTo(const scara::JointPos& from, const scara::JointPos& target,
                                 Move move, double speed) const {
    const scara::PathPlanner planner(session_->spec());
    // Sin recortes: un destino fuera de límites es un error
    if (const std::string error = planner.kinematics().checkLimits(target); !error.empty()) {
        return failed(QString::fromStdString(error));
    }
    if (move == Move::Joint) {
        return planner.planJointMove(from, {target}, speed);
    }
    scara::Plan plan = planner.planLinearMove(from, planner.kinematics().forward(target), speed);
    if (!plan.ok()) return plan;
    // En una recta el codo no cambia de lado: puede llegarse al mismo X, Y con
    // otra postura. Entonces no es el destino pedido.
    if (!sameJoints(plan.points.back().q, target, 0.01)) {
        return failed("en línea recta se llegaría con el codo del otro lado; "
                      "usa movimiento articular");
    }
    return plan;
}

scara::Plan MotionTools::planTo(const scara::JointPos& from, const scara::CartPos& target,
                                 Move move, double speed) const {
    const scara::PathPlanner planner(session_->spec());
    if (move == Move::Linear) {
        return planner.planLinearMove(from, target, speed);
    }
    const scara::IkResult ik = planner.kinematics().inverse(target);
    if (ik.candidates.empty()) {
        return failed(QString::fromStdString(ik.error));
    }
    // Con dos posturas posibles se queda la del codo actual
    const scara::Elbow elbow = planner.kinematics().elbowOf(from);
    scara::JointPos q = ik.candidates.front().q;
    for (const scara::IkCandidate& candidate : ik.candidates) {
        if (candidate.elbow == elbow) q = candidate.q;
    }
    return planner.planJointMove(from, {q}, speed);
}

// ============================================================================
// Ir a
// ============================================================================
QString MotionTools::start(const scara::Plan& plan, const scara::CartPos& destination,
                            const QString& description) {
    // Sin conexión anima el robot virtual; con FluidNC envía un G-code corto sin láser
    const QString reason = session_->moveAlong(plan, description);
    if (reason.isEmpty()) {
        target_ = destination;
        emit targetChanged();
    }
    return reason;
}

QString MotionTools::goToJoints(const scara::JointPos& target, Move move, double speed) {
    if (const QString blocker = session_->jogBlocker(); !blocker.isEmpty()) return blocker;
    const scara::Plan plan = planTo(session_->position(), target, move, speed);
    if (!plan.ok()) {
        return QString("No se puede ir a J1 %1°, J2 %2°, Z %3 mm: %4")
            .arg(mm(target.j1), mm(target.j2), mm(target.z), QString::fromStdString(plan.error));
    }
    return start(plan, plan.points.back().p,
                 QString("🎯 Ir a J1 %1°, J2 %2°, Z %3 mm (%4)")
                     .arg(mm(target.j1), mm(target.j2), mm(target.z),
                          move == Move::Joint ? "articular" : "línea recta"));
}

QString MotionTools::goToCartesian(const scara::CartPos& target, Move move, double speed) {
    if (const QString blocker = session_->jogBlocker(); !blocker.isEmpty()) return blocker;
    const scara::Plan plan = planTo(session_->position(), target, move, speed);
    if (!plan.ok()) {
        return QString("No se puede ir a X %1, Y %2, Z %3 mm: %4")
            .arg(mm(target.x), mm(target.y), mm(target.z), QString::fromStdString(plan.error));
    }
    return start(plan, target,
                 QString("🎯 Ir a X %1, Y %2, Z %3 mm (%4)")
                     .arg(mm(target.x), mm(target.y), mm(target.z),
                          move == Move::Joint ? "articular" : "línea recta"));
}

// ============================================================================
// Puntos guardados
// ============================================================================
QString MotionTools::savePoint() {
    if (session_->isMoving()) return "Espera a que termine el movimiento para guardar el punto.";
    SavedPoint point;
    point.name = QString("P%1").arg(next_point_++);
    point.q = session_->position();
    point.p = session_->toolPosition();
    points_.push_back(point);
    emit pointsChanged();
    return QString();
}

void MotionTools::removePoint(int index) {
    if (index < 0 || index >= static_cast<int>(points_.size())) return;
    points_.erase(points_.begin() + index);
    emit pointsChanged();
}

QString MotionTools::goToPoint(int index, Move move, double speed) {
    if (index < 0 || index >= static_cast<int>(points_.size())) return "Elige un punto de la lista.";
    if (const QString blocker = session_->jogBlocker(); !blocker.isEmpty()) return blocker;
    const SavedPoint& point = points_[static_cast<std::size_t>(index)];
    const scara::Plan plan = planTo(session_->position(), point.q, move, speed);
    if (!plan.ok()) {
        return QString("No se puede ir a %1: %2").arg(point.name, QString::fromStdString(plan.error));
    }
    return start(plan, point.p, QString("🎯 Ir a %1 (%2)").arg(point.name,
                 move == Move::Joint ? "articular" : "línea recta"));
}

QString MotionTools::playSequence(Move move, double speed) {
    if (points_.empty()) return "No hay puntos guardados.";
    if (const QString blocker = session_->jogBlocker(); !blocker.isEmpty()) return blocker;

    // Primero se planifican TODOS los tramos; si uno falla no se mueve nada
    scara::Plan sequence;
    scara::JointPos from = session_->position();
    QString from_name = "la posición actual";
    for (const SavedPoint& point : points_) {
        const scara::Plan leg = planTo(from, point.q, move, speed);
        if (!leg.ok()) {
            return QString("No se puede ir de %1 a %2: %3. No se movió nada.")
                .arg(from_name, point.name, QString::fromStdString(leg.error));
        }
        // Un tramo se pega al anterior sin repetir su punto de partida
        const double offset = sequence.duration();
        for (std::size_t i = sequence.points.empty() ? 0 : 1; i < leg.points.size(); ++i) {
            scara::PlanPoint sample = leg.points[i];
            sample.t += offset;
            sequence.points.push_back(sample);
        }
        from = leg.points.back().q;
        from_name = point.name;
    }
    if (sequence.points.size() < 2) return "Todos los puntos están en la posición actual.";

    QStringList names;
    for (const SavedPoint& point : points_) names << point.name;
    return start(sequence, points_.back().p,
                 QString("🎯 Secuencia %1 (%2)").arg(names.join(" → "),
                         move == Move::Joint ? "articular" : "línea recta"));
}

// ============================================================================
// Rastro
// ============================================================================
void MotionTools::clearTrail() {
    trail_.clear();
    trail_.push_back(session_->toolPosition());   // el rastro sigue desde aquí
    target_.reset();
    emit trailChanged();
    emit targetChanged();
}
