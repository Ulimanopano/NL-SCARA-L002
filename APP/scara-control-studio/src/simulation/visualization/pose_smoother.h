#pragma once

#include <QtGlobal>
#include "../../motion/robot_spec.h"

/**
 * @brief Suavizado de la pose del 3D entre reportes de FluidNC (solo vista).
 *
 * La sesión guarda la posición real (MPos) y los números la muestran tal
 * cual. El 3D, en cambio, va del pose que está dibujando al último reporte
 * en línea recta articular, durante el intervalo medido entre reportes
 * (unos 250 ms). Así no da saltos a 4 Hz, a cambio de un retraso de un
 * intervalo (riesgo aceptado en el plan).
 *
 * Seguridad de la vista:
 *  - La pose dibujada siempre está dentro de los límites articulares del
 *    perfil: un reporte fuera de rango (durante el homing) se dibuja en el
 *    límite, nunca en una pose imposible.
 *  - Un salto grande (el MPos que cambia de referencia al terminar un ciclo
 *    de homing, una reconexión) se dibuja de inmediato, sin barrer el brazo.
 *  - Un reporte no finito se ignora.
 */
class PoseSmoother {
public:
    struct Options {
        qint64 minIntervalMs = 50;     // límites del intervalo medido
        qint64 maxIntervalMs = 500;
        qint64 defaultIntervalMs = 250;
        double jumpThreshold = 20.0;   // grados o mm entre dos reportes
    };

    explicit PoseSmoother(const scara::RobotSpec& spec, Options options = Options());

    /// Dibuja `pose` ya, sin transición (al empezar a seguir al robot).
    void reset(const scara::JointPos& pose, qint64 nowMs);
    /// Llegó un reporte.
    void setTarget(const scara::JointPos& reported, qint64 nowMs);

    /// Pose a dibujar ahora (siempre dentro de los límites).
    scara::JointPos poseAt(qint64 nowMs) const;
    /// true si ya llegó al último reporte.
    bool settledAt(qint64 nowMs) const;
    bool hasPose() const { return m_hasPose; }
    const scara::JointPos& target() const { return m_target; }

    scara::JointPos clampToLimits(const scara::JointPos& pose) const;

private:
    scara::RobotSpec m_spec;
    Options m_opt;
    bool m_hasPose = false;
    scara::JointPos m_from;
    scara::JointPos m_target;
    qint64 m_startMs = 0;
    qint64 m_durationMs = 0;
    qint64 m_lastReportMs = -1;
};
