#include "scara_kinematics.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace scara {
namespace {

// Margen de redondeo: el G-code lleva 3 decimales
constexpr double kLimitTolerance = 4e-4;
constexpr double kStraightDegrees = 1e-3;

std::string outOfLimits(const char* joint, double value, const JointSpec& s, const char* unit) {
    char text[128];
    std::snprintf(text, sizeof(text), "%s = %.2f%s fuera de límites [%.1f, %.1f]",
                  joint, value, unit, s.min, s.max);
    return text;
}

// Lleva un ángulo al giro (±360°) que cae dentro del rango, si existe
double wrapIntoRange(double angle, const JointSpec& s) {
    for (double candidate : {angle, angle - 360.0, angle + 360.0}) {
        if (candidate >= s.min - kLimitTolerance && candidate <= s.max + kLimitTolerance) {
            return candidate;
        }
    }
    return angle;
}

} // namespace

ScaraKinematics::ScaraKinematics(const RobotSpec& spec)
    : spec_(spec), fk_(spec.l1_mm, spec.l2_mm), ik_(spec.l1_mm, spec.l2_mm) {}

CartPos ScaraKinematics::forward(const JointPos& q) const {
    const auto [x, y, z] = fk_.calculate(q.j1 - spec_.offset_j1, q.j2 - spec_.offset_j2, q.z);
    return {x, y, z};
}

Elbow ScaraKinematics::elbowOf(const JointPos& q) const {
    // 90° matemático = brazo extendido
    const double bend = q.j2 - spec_.offset_j2 - 90.0;
    if (std::abs(bend) < kStraightDegrees) return Elbow::Straight;
    return bend > 0.0 ? Elbow::Positive : Elbow::Negative;
}

std::string ScaraKinematics::checkLimits(const JointPos& q, double tolerance) const {
    auto outside = [tolerance](const JointSpec& s, double v) {
        return !(v >= s.min - tolerance && v <= s.max + tolerance);  // NaN cuenta como fuera
    };
    if (outside(spec_.j1, q.j1)) return outOfLimits("J1 (hombro)", q.j1, spec_.j1, "°");
    if (outside(spec_.j2, q.j2)) return outOfLimits("J2 (codo)", q.j2, spec_.j2, "°");
    if (outside(spec_.z, q.z)) return outOfLimits("Z", q.z, spec_.z, " mm");
    return "";
}

JointPos ScaraKinematics::clamp(const JointPos& q) const {
    return {std::clamp(q.j1, spec_.j1.min, spec_.j1.max),
            std::clamp(q.j2, spec_.j2.min, spec_.j2.max),
            std::clamp(q.z, spec_.z.min, spec_.z.max)};
}

IkResult ScaraKinematics::inverse(const CartPos& p) const {
    IkResult result;
    const auto solutions = ik_.calculate(p.x, p.y, p.z);
    if (solutions.empty()) {
        result.error = "fuera del alcance del brazo";
        return result;
    }

    for (const auto& solution : solutions) {
        JointPos q{wrapIntoRange(solution.theta1 + spec_.offset_j1, spec_.j1),
                   wrapIntoRange(solution.theta2 + spec_.offset_j2, spec_.j2),
                   p.z};
        const std::string limit_error = checkLimits(q, kLimitTolerance);
        if (!limit_error.empty()) {
            if (result.error.empty()) result.error = limit_error;
            continue;
        }
        q = clamp(q);
        const Elbow elbow = elbowOf(q);
        // Con el brazo extendido las dos soluciones son la misma
        if (elbow == Elbow::Straight && !result.candidates.empty() &&
            result.candidates.front().elbow == Elbow::Straight) {
            continue;
        }
        result.candidates.push_back({q, elbow});
    }

    if (!result.candidates.empty()) result.error.clear();
    return result;
}

} // namespace scara
