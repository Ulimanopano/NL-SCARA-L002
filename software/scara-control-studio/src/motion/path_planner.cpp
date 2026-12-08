#include "path_planner.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace scara {
namespace {

constexpr double kSameMm = 1e-3;        // puntos más cercanos que esto se juntan
constexpr double kSameJoint = 1e-6;
constexpr double kStartTolerance = 0.5; // margen para la posición leída del robot
constexpr double kPreviewStep = 5.0;    // grados o mm entre muestras de un rápido

double largestChange(const JointPos& a, const JointPos& b) {
    return std::max({std::abs(b.j1 - a.j1), std::abs(b.j2 - a.j2), std::abs(b.z - a.z)});
}

double jointDistance(const JointPos& a, const JointPos& b) {
    return std::hypot(b.j1 - a.j1, b.j2 - a.j2, b.z - a.z);
}

// Minutos que necesita el eje más lento, sin pasar de `speed` ni de su máximo
double jointMinutes(const RobotSpec& spec, const JointPos& a, const JointPos& b, double speed) {
    return std::max({std::abs(b.j1 - a.j1) / std::min(speed, spec.j1.max_velocity),
                     std::abs(b.j2 - a.j2) / std::min(speed, spec.j2.max_velocity),
                     std::abs(b.z - a.z) / std::min(speed, spec.z.max_velocity)});
}

// Acumula los puntos de un plan
class Builder {
public:
    Builder(const ScaraKinematics& kinematics, const JointPos& start)
        : kinematics_(kinematics) {
        PlanPoint first;
        first.q = start;
        first.p = kinematics_.forward(start);
        plan_.points.push_back(first);
    }

    const JointPos& position() const { return plan_.points.back().q; }
    Plan take() { return std::move(plan_); }

    // Interpolación articular (todos los ejes salen y llegan juntos)
    void rapid(const JointPos& target, bool move_xy, bool move_z,
               double speed = HUGE_VAL) {
        const JointPos from = position();
        const double change = largestChange(from, target);
        if (change < kSameJoint) return;

        const double start_time = plan_.points.back().t;
        const double minutes = jointMinutes(kinematics_.spec(), from, target, speed);
        const int samples = std::max(1, static_cast<int>(std::ceil(change / kPreviewStep)));
        for (int i = 1; i <= samples; ++i) {
            const double u = static_cast<double>(i) / samples;
            PlanPoint point;
            point.q = i == samples ? target
                                   : JointPos{from.j1 + u * (target.j1 - from.j1),
                                              from.j2 + u * (target.j2 - from.j2),
                                              from.z + u * (target.z - from.z)};
            point.p = kinematics_.forward(point.q);
            point.t = start_time + u * minutes * 60.0;
            point.feed = jointDistance(from, target) / minutes;
            point.type = MoveType::Rapid;
            point.move_xy = move_xy;
            point.move_z = move_z;
            point.send = i == samples;
            plan_.points.push_back(point);
        }
    }

    void linear(const JointPos& target, const CartPos& cart, double tool_speed,
                bool laser, int power) {
        const PlanPoint& previous = plan_.points.back();
        const double length = std::hypot(cart.x - previous.p.x, cart.y - previous.p.y,
                                         cart.z - previous.p.z);
        const double minutes = std::max(
            length / tool_speed,
            jointMinutes(kinematics_.spec(), previous.q, target, HUGE_VAL));
        if (!(minutes > 0.0)) return;

        PlanPoint point;
        point.q = target;
        point.p = cart;
        point.t = previous.t + minutes * 60.0;
        point.feed = jointDistance(previous.q, target) / minutes;
        point.type = MoveType::Linear;
        point.laser = laser;
        point.power = power;
        plan_.points.push_back(point);
    }

private:
    const ScaraKinematics& kinematics_;
    Plan plan_;
};

Plan failed(const std::string& message) {
    Plan plan;
    plan.error = message;
    return plan;
}

// Comprueba la posición de partida y la recorta si apenas se sale
std::string prepareStart(const ScaraKinematics& kinematics, JointPos& start) {
    const std::string error = kinematics.checkLimits(start, kStartTolerance);
    if (!error.empty()) {
        return "La posición actual está fuera de límites (" + error + "). Haz homing.";
    }
    start = kinematics.clamp(start);
    return "";
}

struct Sample {
    CartPos p;
    int power;
};

// Parte la polilínea en tramos de segment_mm como máximo
std::vector<Sample> densify(const Stroke& stroke, double z, double segment_mm) {
    std::vector<Sample> samples;
    if (stroke.points.empty()) return samples;

    auto power_at = [&stroke](std::size_t i) {
        return i < stroke.power.size() ? stroke.power[i] : 0;
    };
    Point2 last = stroke.points.front();
    samples.push_back({{last.x, last.y, z}, 0});

    auto extend = [&](const Point2& to, int power) {
        const double length = std::hypot(to.x - last.x, to.y - last.y);
        if (length < kSameMm) return;
        const int pieces = std::max(1, static_cast<int>(std::ceil(length / segment_mm)));
        for (int k = 1; k <= pieces; ++k) {
            const double u = static_cast<double>(k) / pieces;
            samples.push_back({{last.x + u * (to.x - last.x), last.y + u * (to.y - last.y), z},
                               power});
        }
        last = to;
    };

    for (std::size_t i = 1; i < stroke.points.size(); ++i) {
        extend(stroke.points[i], power_at(i));
    }
    // El cierre vuelve al punto 0, con la potencia de ese punto
    if (stroke.closed && stroke.points.size() > 2) {
        extend(stroke.points.front(), power_at(0));
    }
    return samples;
}

// Resuelve todos los puntos con una misma configuración de codo
struct Branch {
    std::vector<JointPos> q;
    std::size_t reached = 0;  // puntos resueltos antes de fallar
    std::string error;
};

Branch solveBranch(const ScaraKinematics& kinematics, const std::vector<Sample>& samples,
                   Elbow elbow) {
    Branch branch;
    branch.q.reserve(samples.size());
    for (const Sample& sample : samples) {
        const IkResult ik = kinematics.inverse(sample.p);
        const IkCandidate* match = nullptr;
        for (const IkCandidate& candidate : ik.candidates) {
            if (candidate.elbow == elbow || candidate.elbow == Elbow::Straight) {
                match = &candidate;
                break;
            }
        }
        if (!match) {
            branch.error = ik.candidates.empty()
                               ? ik.error
                               : "exige cambiar la configuración del codo a mitad de la recta";
            return branch;
        }
        branch.q.push_back(match->q);
        ++branch.reached;
    }
    return branch;
}

// Elige la configuración: la actual si sirve; si el brazo está extendido, la más cercana
Branch chooseBranch(const ScaraKinematics& kinematics, const std::vector<Sample>& samples,
                    const JointPos& from, Elbow preferred) {
    const Elbow first = preferred == Elbow::Negative ? Elbow::Negative : Elbow::Positive;
    const Elbow second = first == Elbow::Positive ? Elbow::Negative : Elbow::Positive;

    Branch a = solveBranch(kinematics, samples, first);
    const bool a_ok = a.error.empty();
    if (a_ok && preferred != Elbow::Straight) return a;

    Branch b = solveBranch(kinematics, samples, second);
    const bool b_ok = b.error.empty();
    if (a_ok && b_ok) {
        return largestChange(from, a.q.front()) <= largestChange(from, b.q.front()) ? a : b;
    }
    if (a_ok) return a;
    if (b_ok) return b;
    return a.reached >= b.reached ? a : b;  // el error del intento que llegó más lejos
}

} // namespace

void imageToTable(std::vector<Stroke>& strokes) {
    double low = HUGE_VAL;
    double high = -HUGE_VAL;
    for (const Stroke& stroke : strokes) {
        for (const Point2& point : stroke.points) {
            low = std::min(low, point.y);
            high = std::max(high, point.y);
        }
    }
    for (Stroke& stroke : strokes) {
        for (Point2& point : stroke.points) {
            point.y = low + high - point.y;
        }
    }
}

double jointFeed(const JointPos& from, const JointPos& to, double seconds) {
    return seconds > 0.0 ? jointDistance(from, to) * 60.0 / seconds : 0.0;
}

Plan PathPlanner::planJob(const std::vector<Stroke>& strokes, double tool_speed_mm_min,
                          const JointPos& start) const {
    const RobotSpec& spec = kinematics_.spec();
    if (!(tool_speed_mm_min > 0.0)) return failed("La velocidad debe ser mayor que cero.");

    JointPos from = start;
    if (const std::string error = prepareStart(kinematics_, from); !error.empty()) {
        return failed(error);
    }

    Builder builder(kinematics_, from);
    Elbow elbow = kinematics_.elbowOf(from);
    bool positioned = false;
    int failed_strokes = 0;
    std::string first_error;

    for (std::size_t s = 0; s < strokes.size(); ++s) {
        const auto samples = densify(strokes[s], spec.work_z_mm, spec.segment_mm);
        if (samples.size() < 2) continue;

        const Branch branch = chooseBranch(kinematics_, samples, builder.position(), elbow);
        if (!branch.error.empty()) {
            if (failed_strokes++ == 0) {
                const CartPos& p = samples[branch.reached].p;
                char text[96];
                std::snprintf(text, sizeof(text), "Trazo %zu, punto (%.1f, %.1f) mm: ",
                              s + 1, p.x, p.y);
                first_error = text + branch.error;
            }
            continue;
        }
        if (failed_strokes > 0) continue;  // solo se sigue para contar errores

        const JointPos& first = branch.q.front();
        if (!positioned) {
            JointPos at = builder.position();
            if (at.z < spec.safe_z_mm) {
                at.z = spec.safe_z_mm;
                builder.rapid(at, false, true);
            }
            // Sin Z: el robot conserva la altura mientras se coloca
            builder.rapid({first.j1, first.j2, at.z}, true, false);
            builder.rapid(first, false, true);
            positioned = true;
        } else {
            builder.rapid(first, true, true);
        }

        for (std::size_t i = 1; i < samples.size(); ++i) {
            builder.linear(branch.q[i], samples[i].p, tool_speed_mm_min, true, samples[i].power);
        }
        elbow = kinematics_.elbowOf(builder.position());
    }

    if (failed_strokes > 0) {
        return failed(first_error + " (" + std::to_string(failed_strokes) +
                      " trazo(s) no se pueden hacer; mueve o reduce el diseño)");
    }
    if (!positioned) return failed("No hay trazos que recorrer.");

    JointPos retract = builder.position();
    if (retract.z < spec.safe_z_mm) {
        retract.z = spec.safe_z_mm;
        builder.rapid(retract, false, true);
    }
    return builder.take();
}

Plan PathPlanner::planJointMove(const JointPos& start, const std::vector<JointPos>& targets,
                                double speed_units_min) const {
    if (!(speed_units_min > 0.0)) return failed("La velocidad debe ser mayor que cero.");

    JointPos from = start;
    if (const std::string error = prepareStart(kinematics_, from); !error.empty()) {
        return failed(error);
    }

    Builder builder(kinematics_, from);
    for (const JointPos& target : targets) {
        if (const std::string error = kinematics_.checkLimits(target); !error.empty()) {
            return failed(error);
        }
        const JointPos at = builder.position();
        const bool xy = std::abs(target.j1 - at.j1) >= kSameJoint ||
                        std::abs(target.j2 - at.j2) >= kSameJoint;
        const bool z = std::abs(target.z - at.z) >= kSameJoint;
        builder.rapid(target, xy, z, speed_units_min);
    }
    return builder.take();
}

Plan PathPlanner::planLinearMove(const JointPos& start, const CartPos& target,
                                 double speed_mm_min) const {
    if (!(speed_mm_min > 0.0)) return failed("La velocidad debe ser mayor que cero.");

    JointPos from = start;
    if (const std::string error = prepareStart(kinematics_, from); !error.empty()) {
        return failed(error);
    }

    const CartPos origin = kinematics_.forward(from);
    const double length = std::hypot(target.x - origin.x, target.y - origin.y,
                                     target.z - origin.z);
    Builder builder(kinematics_, from);
    if (length < kSameMm) return builder.take();

    const double segment = kinematics_.spec().segment_mm;
    const int pieces = std::max(1, static_cast<int>(std::ceil(length / segment)));
    std::vector<Sample> samples;
    samples.reserve(pieces);
    for (int k = 1; k <= pieces; ++k) {
        const double u = static_cast<double>(k) / pieces;
        samples.push_back({{origin.x + u * (target.x - origin.x),
                            origin.y + u * (target.y - origin.y),
                            origin.z + u * (target.z - origin.z)}, 0});
    }

    const Branch branch = chooseBranch(kinematics_, samples, from, kinematics_.elbowOf(from));
    if (!branch.error.empty()) return failed(branch.error);

    for (std::size_t i = 0; i < samples.size(); ++i) {
        builder.linear(branch.q[i], samples[i].p, speed_mm_min, false, 0);
    }
    return builder.take();
}

std::shared_ptr<Simulation::Trajectory> toSimulation(const Plan& plan) {
    auto trajectory = std::make_shared<Simulation::Trajectory>();
    trajectory->points.reserve(plan.points.size());
    for (const PlanPoint& point : plan.points) {
        Simulation::TrajectoryPoint sample;
        sample.t = point.t;
        sample.x = point.p.x;
        sample.y = point.p.y;
        sample.z = point.p.z;
        sample.laser_on = point.laser;
        sample.laser_power = point.power;
        sample.theta1 = point.q.j1;  // marco físico
        sample.theta2 = point.q.j2;
        sample.has_angles = true;
        trajectory->points.push_back(sample);
    }
    trajectory->total_time = plan.duration();
    return trajectory;
}

} // namespace scara
