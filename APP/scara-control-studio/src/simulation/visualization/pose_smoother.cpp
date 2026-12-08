#include "pose_smoother.h"

#include <algorithm>
#include <cmath>

PoseSmoother::PoseSmoother(const scara::RobotSpec& spec, Options options)
    : m_spec(spec), m_opt(options) {}

scara::JointPos PoseSmoother::clampToLimits(const scara::JointPos& p) const {
    return {std::clamp(p.j1, m_spec.j1.min, m_spec.j1.max),
            std::clamp(p.j2, m_spec.j2.min, m_spec.j2.max),
            std::clamp(p.z, m_spec.z.min, m_spec.z.max)};
}

void PoseSmoother::reset(const scara::JointPos& pose, qint64 nowMs) {
    if (!std::isfinite(pose.j1) || !std::isfinite(pose.j2) || !std::isfinite(pose.z)) return;
    m_target = clampToLimits(pose);
    m_from = m_target;
    m_startMs = nowMs;
    m_durationMs = 0;
    m_lastReportMs = nowMs;
    m_hasPose = true;
}

void PoseSmoother::setTarget(const scara::JointPos& reported, qint64 nowMs) {
    if (!std::isfinite(reported.j1) || !std::isfinite(reported.j2) || !std::isfinite(reported.z)) {
        return;  // un reporte roto no mueve el 3D
    }
    if (!m_hasPose) {
        reset(reported, nowMs);
        return;
    }

    const scara::JointPos next = clampToLimits(reported);
    const scara::JointPos current = poseAt(nowMs);
    const double jump = std::max({std::abs(next.j1 - current.j1), std::abs(next.j2 - current.j2),
                                  std::abs(next.z - current.z)});

    // Intervalo medido entre reportes (para llegar justo cuando llega el siguiente)
    qint64 interval = m_opt.defaultIntervalMs;
    if (m_lastReportMs >= 0 && nowMs > m_lastReportMs) interval = nowMs - m_lastReportMs;
    interval = std::clamp(interval, m_opt.minIntervalMs, m_opt.maxIntervalMs);
    m_lastReportMs = nowMs;

    m_target = next;
    m_startMs = nowMs;
    if (jump > m_opt.jumpThreshold) {
        m_from = next;      // salto: se dibuja ya
        m_durationMs = 0;
    } else {
        m_from = current;
        m_durationMs = interval;
    }
}

scara::JointPos PoseSmoother::poseAt(qint64 nowMs) const {
    if (m_durationMs <= 0 || nowMs >= m_startMs + m_durationMs) return m_target;
    const double s = std::clamp(double(nowMs - m_startMs) / double(m_durationMs), 0.0, 1.0);
    // Entre dos poses dentro de los límites, la recta articular también lo está
    return {m_from.j1 + (m_target.j1 - m_from.j1) * s,
            m_from.j2 + (m_target.j2 - m_from.j2) * s,
            m_from.z + (m_target.z - m_from.z) * s};
}

bool PoseSmoother::settledAt(qint64 nowMs) const {
    return m_durationMs <= 0 || nowMs >= m_startMs + m_durationMs;
}
