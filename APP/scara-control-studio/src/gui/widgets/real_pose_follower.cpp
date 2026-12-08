#include "real_pose_follower.h"
#include "../../app/robot_session.h"

RealPoseFollower::RealPoseFollower(RobotSession* session, DrawFn draw, QObject* parent,
                                   ClockFn clock)
    : QObject(parent),
      m_session(session),
      m_draw(std::move(draw)),
      m_clock(std::move(clock)),
      m_smoother(session->spec()) {
    m_elapsed.start();
    m_timer.setInterval(kFrameMs);
    connect(&m_timer, &QTimer::timeout, this, &RealPoseFollower::tick);
    connect(m_session, &RobotSession::positionChanged, this, &RealPoseFollower::onPositionChanged);
}

qint64 RealPoseFollower::now() const {
    return m_clock ? m_clock() : m_elapsed.elapsed();
}

void RealPoseFollower::onPositionChanged() {
    if (!m_session->positionIsReal()) {
        // Sin posición real (desconectado o esperando el primer reporte): la
        // vista vuelve a ser de la simulación
        m_following = false;
        m_timer.stop();
        return;
    }
    const scara::JointPos reported = m_session->position();
    if (m_following) {
        // positionChanged también avisa de otras cosas (p. ej. el homing):
        // la misma pose no reinicia la transición
        const scara::JointPos next = m_smoother.clampToLimits(reported);
        const scara::JointPos& last = m_smoother.target();
        if (next.j1 == last.j1 && next.j2 == last.j2 && next.z == last.z) return;
    }
    if (!m_following) {
        m_following = true;
        m_smoother.reset(reported, now());  // primer reporte: sin transición
    } else {
        m_smoother.setTarget(reported, now());
    }
    tick();
    if (!m_smoother.settledAt(now())) m_timer.start();
}

void RealPoseFollower::tick() {
    if (!m_following || !m_smoother.hasPose()) {
        m_timer.stop();
        return;
    }
    const qint64 t = now();
    if (m_draw) m_draw(m_smoother.poseAt(t));
    if (m_smoother.settledAt(t)) m_timer.stop();
}
