#pragma once
#include <QObject>
#include <QString>
#include <optional>
#include <vector>
#include "../motion/path_planner.h"

class RobotSession;

// "Ir a", Puntos y rastro de una sección, sin nada de ventana:
//   - "Ir a" un destino articular (J1, J2, Z) o cartesiano (X, Y, Z),
//   - puntos guardados y su secuencia,
//   - marcador del destino y rastro de la herramienta.
//
// Trabaja con cualquier RobotSession: todo se planifica con
// PathPlanner/ScaraKinematics y se mueve con RobotSession::moveAlong (sin
// conexión anima el robot virtual; con FluidNC, físico o simulado, envía un
// G-code corto sin láser, con homing completo y sin alarma).
//
// Regla: si un destino no es posible se devuelve el motivo y no se mueve nada.
// Nunca se recorta un destino.
class MotionTools : public QObject {
    Q_OBJECT

public:
    enum class Move {
        Joint,    // interpolación articular (cada eje a su ritmo)
        Linear    // la herramienta va en línea recta
    };

    struct SavedPoint {
        QString name;          // "P1", "P2"...
        scara::JointPos q;
        scara::CartPos p;
    };

    explicit MotionTools(RobotSession* session, QObject* parent = nullptr);

    // Todas devuelven vacío si el movimiento empezó; si no, el motivo.
    // speed: °/min en movimiento articular, mm/min en línea recta.

    // --- Ir a ---
    QString goToJoints(const scara::JointPos& target, Move move, double speed);
    QString goToCartesian(const scara::CartPos& target, Move move, double speed);

    // --- Puntos guardados ---
    const std::vector<SavedPoint>& points() const { return points_; }
    QString savePoint();                 // guarda la posición actual
    void removePoint(int index);
    QString goToPoint(int index, Move move, double speed);
    // Valida TODOS los tramos antes de moverse; si uno no se puede, dice cuál
    QString playSequence(Move move, double speed);

    // --- Destino y rastro de la herramienta ---
    std::optional<scara::CartPos> target() const { return target_; }
    const std::vector<scara::CartPos>& trail() const { return trail_; }
    void clearTrail();                   // borra el rastro y el marcador del destino

    // Planes (sin mover nada); el motivo va en plan.error
    scara::Plan planTo(const scara::JointPos& from, const scara::JointPos& target,
                       Move move, double speed) const;
    scara::Plan planTo(const scara::JointPos& from, const scara::CartPos& target,
                       Move move, double speed) const;

signals:
    void pointsChanged();
    void trailChanged();
    void targetChanged();

private:
    QString start(const scara::Plan& plan, const scara::CartPos& destination,
                  const QString& description);
    void onPosition();

    RobotSession* session_;
    std::vector<SavedPoint> points_;
    int next_point_ = 1;
    std::optional<scara::CartPos> target_;
    std::vector<scara::CartPos> trail_;
};
