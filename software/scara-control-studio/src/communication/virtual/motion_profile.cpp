#include "motion_profile.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace {
constexpr double kEps = 1e-9;
}

MotionProfile MotionProfile::plan(const Vec3& start, const Vec3& end, double feedMmPerMin,
                                  const FluidConfig& cfg) {
    MotionProfile p;
    p.m_start = start;

    Vec3 delta{end[0] - start[0], end[1] - start[1], end[2] - start[2]};
    const double length = std::sqrt(delta[0] * delta[0] + delta[1] * delta[1] + delta[2] * delta[2]);
    if (length < kEps) {
        return p;  // vacío
    }
    p.m_length = length;
    for (int i = 0; i < 3; ++i) p.m_dir[i] = delta[i] / length;

    // Límites por eje (Planner.cpp: limit_rate_by_axis_maximum y
    // limit_acceleration_by_axis_maximum).
    double rapid = std::numeric_limits<double>::infinity();
    double accel = std::numeric_limits<double>::infinity();
    for (int i = 0; i < 3; ++i) {
        const double u = std::abs(p.m_dir[i]);
        if (u < kEps) continue;
        rapid = std::min(rapid, cfg.axes[i].maxRateMmPerMin / 60.0 / u);
        accel = std::min(accel, cfg.axes[i].accelMmPerSec2 / u);
    }
    p.m_accel = accel;

    double vMax = rapid;
    if (feedMmPerMin > 0.0) {
        vMax = std::min(rapid, feedMmPerMin / 60.0);  // Planner.cpp:257
    }
    p.shape(0.0, vMax);
    return p;
}

MotionProfile MotionProfile::stopping(const MotionProfile& from, double t) {
    MotionProfile p;
    p.m_start = from.positionAt(t);
    p.m_dir = from.m_dir;
    p.m_accel = from.m_accel;
    const double v = from.speedAt(t);
    if (v < kEps) {
        return p;  // ya está quieto
    }
    p.m_length = v * v / (2.0 * p.m_accel);
    p.shape(v, v);
    return p;
}

// Trapecio desde v0 hasta reposo en m_length, sin pasar de vMax.
void MotionProfile::shape(double v0, double vMax) {
    const double a = m_accel;
    m_v0 = v0;
    // Velocidad pico posible si acelera desde v0 y frena a 0 en m_length.
    const double vReach = std::sqrt((2.0 * a * m_length + v0 * v0) / 2.0);
    m_vPeak = std::max(v0, std::min(vMax, vReach));

    m_tAccel = (m_vPeak - v0) / a;
    m_tDecel = m_vPeak / a;
    const double dAccel = (v0 + m_vPeak) * 0.5 * m_tAccel;
    const double dDecel = m_vPeak * 0.5 * m_tDecel;
    const double dCruise = std::max(0.0, m_length - dAccel - dDecel);
    m_tCruise = m_vPeak > kEps ? dCruise / m_vPeak : 0.0;
}

double MotionProfile::speedAt(double t) const {
    if (isEmpty() || t <= 0.0) return isEmpty() ? 0.0 : m_v0;
    if (t < m_tAccel) return m_v0 + m_accel * t;
    t -= m_tAccel;
    if (t < m_tCruise) return m_vPeak;
    t -= m_tCruise;
    if (t < m_tDecel) return m_vPeak - m_accel * t;
    return 0.0;
}

double MotionProfile::distanceAt(double t) const {
    if (isEmpty() || t <= 0.0) return 0.0;
    if (t >= duration()) return m_length;

    double d = 0.0;
    const double ta = std::min(t, m_tAccel);
    d += m_v0 * ta + 0.5 * m_accel * ta * ta;
    t -= ta;
    if (t <= 0.0) return d;

    const double tc = std::min(t, m_tCruise);
    d += m_vPeak * tc;
    t -= tc;
    if (t <= 0.0) return d;

    const double td = std::min(t, m_tDecel);
    d += m_vPeak * td - 0.5 * m_accel * td * td;
    return std::min(d, m_length);
}

Vec3 MotionProfile::positionAt(double t) const {
    const double d = distanceAt(t);
    return {m_start[0] + m_dir[0] * d, m_start[1] + m_dir[1] * d, m_start[2] + m_dir[2] * d};
}

double MotionProfile::timeAtDistance(double distance) const {
    if (isEmpty() || distance <= 0.0) return 0.0;
    if (distance >= m_length) return duration();
    // distanceAt es monótona: bisección.
    double lo = 0.0, hi = duration();
    for (int i = 0; i < 60; ++i) {
        const double mid = 0.5 * (lo + hi);
        if (distanceAt(mid) < distance) lo = mid; else hi = mid;
    }
    return hi;
}
