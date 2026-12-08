#pragma once
#include "scara_kinematics.h"
#include "../simulation/trajectory/simulation_trajectory.h"
#include <memory>
#include <string>
#include <vector>

namespace scara {

struct Point2 {
    double x = 0.0;
    double y = 0.0;
};

/** Un trazo de corte en el plano de la mesa (mm). */
struct Stroke {
    std::vector<Point2> points;
    std::vector<int> power;  // potencia con la que se LLEGA a cada punto
    bool closed = false;
};

enum class MoveType {
    Start,   // posición de partida; no genera movimiento
    Rapid,   // interpolación articular con el láser apagado (G0 / JOG)
    Linear   // la herramienta avanza en línea recta (G1)
};

struct PlanPoint {
    JointPos q;
    CartPos p;
    double t = 0.0;        // segundos desde el inicio
    double feed = 0.0;     // F para FluidNC: distancia articular por minuto
    MoveType type = MoveType::Start;
    bool laser = false;
    int power = 0;
    bool move_xy = true;   // false: el movimiento es solo en Z
    bool move_z = true;    // false: el movimiento es solo en J1/J2
    bool send = true;      // false: punto intermedio solo para dibujar
};

/** Resultado del planificador. Si hay error no se devuelve ningún punto. */
struct Plan {
    std::vector<PlanPoint> points;
    std::string error;

    bool ok() const { return error.empty() && !points.empty(); }
    double duration() const { return points.empty() ? 0.0 : points.back().t; }
};

class PathPlanner {
public:
    explicit PathPlanner(const RobotSpec& spec) : kinematics_(spec) {}

    const ScaraKinematics& kinematics() const { return kinematics_; }

    /**
     * Trabajo de corte: sube a la altura segura si hace falta, se coloca sobre el
     * primer punto, baja, recorre cada trazo en rectas sin cambiar la
     * configuración del codo y termina en la altura segura.
     */
    Plan planJob(const std::vector<Stroke>& strokes, double tool_speed_mm_min,
                 const JointPos& start) const;

    /** Movimientos articulares encadenados (JOG por eje, homing). */
    Plan planJointMove(const JointPos& start, const std::vector<JointPos>& targets,
                       double speed_units_min) const;

    /** Recta de la herramienta hasta `target` sin cambiar la configuración del codo. */
    Plan planLinearMove(const JointPos& start, const CartPos& target,
                        double speed_mm_min) const;

private:
    ScaraKinematics kinematics_;
};

/**
 * Pasa un diseño del plano de la imagen (Y hacia abajo) al de la mesa (Y hacia
 * adelante, visto desde arriba). Voltea en Y sobre el centro del diseño, así
 * conserva su posición y no sale grabado en espejo.
 */
void imageToTable(std::vector<Stroke>& strokes);

/** F para llegar de `from` a `to` en `seconds` (movimiento en un solo tramo). */
double jointFeed(const JointPos& from, const JointPos& to, double seconds);

std::shared_ptr<Simulation::Trajectory> toSimulation(const Plan& plan);

} // namespace scara
