#pragma once

#include "fluid_config.h"

#include <array>

using Vec3 = std::array<double, 3>;

/**
 * @brief Un movimiento recto con perfil trapezoidal (acelera, crucero, frena).
 *
 * Como el planificador de FluidNC (Planner.cpp:251-258 y 352-358), la
 * velocidad y la aceleración del movimiento se limitan por eje según la
 * dirección: v <= max_rate_i / |u_i| y a <= accel_i / |u_i|. Así cada eje
 * sigue su propio trapecio, proporcional al del movimiento, sin pasarse de
 * sus límites.
 *
 * Simplificación: cada movimiento arranca y
 * termina en reposo; no se unen segmentos como hace el planificador real.
 *
 * Unidades: mm, segundos. Las velocidades de G-code (mm/min) se convierten.
 */
class MotionProfile {
public:
    MotionProfile() = default;

    /// Movimiento de start a end. feedMmPerMin <= 0 significa rápido (G0).
    static MotionProfile plan(const Vec3& start, const Vec3& end, double feedMmPerMin,
                              const FluidConfig& cfg);

    /// Frenado desde el instante t de `from` hasta detenerse, con la
    /// aceleración de ese movimiento (para "!" y la cancelación de jog).
    static MotionProfile stopping(const MotionProfile& from, double t);

    bool isEmpty() const { return m_length <= 0.0; }
    double length() const { return m_length; }
    double duration() const { return m_tAccel + m_tCruise + m_tDecel; }
    double peakSpeed() const { return m_vPeak; }       // mm/s
    double acceleration() const { return m_accel; }     // mm/s²
    double accelTime() const { return m_tAccel; }
    double cruiseTime() const { return m_tCruise; }
    double decelTime() const { return m_tDecel; }
    const Vec3& start() const { return m_start; }
    Vec3 end() const { return positionAt(duration()); }
    const Vec3& direction() const { return m_dir; }

    double distanceAt(double t) const;   // recorrido a lo largo del movimiento
    double speedAt(double t) const;      // mm/s
    Vec3 positionAt(double t) const;

    /// Primer instante en que el recorrido llega a `distance` (o duration()).
    double timeAtDistance(double distance) const;

private:
    void shape(double v0, double vMax);

    Vec3 m_start{0, 0, 0};
    Vec3 m_dir{0, 0, 0};
    double m_length = 0.0;
    double m_v0 = 0.0;
    double m_vPeak = 0.0;
    double m_accel = 1.0;
    double m_tAccel = 0.0;
    double m_tCruise = 0.0;
    double m_tDecel = 0.0;
};
