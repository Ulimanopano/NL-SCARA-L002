#pragma once

#include <QElapsedTimer>
#include <QObject>
#include <QTimer>
#include <functional>
#include "../../simulation/visualization/pose_smoother.h"

class RobotSession;

/**
 * @brief Hace que el 3D siga la posición real de la sesión (MPos), suavizada.
 *
 * Solo actúa mientras la sesión tiene posición real (robot o FluidNC
 * simulado conectado). Sin conexión no dibuja nada: ahí el 3D lo mueve la
 * simulación como antes. `draw` recibe la pose a dibujar (en la app,
 * Visualizer3D::update_robot_pose); las pruebas pasan su propia función y
 * su propio reloj.
 */
class RealPoseFollower : public QObject {
    Q_OBJECT

public:
    using DrawFn = std::function<void(const scara::JointPos&)>;
    using ClockFn = std::function<qint64()>;

    RealPoseFollower(RobotSession* session, DrawFn draw, QObject* parent = nullptr,
                     ClockFn clock = {});

    /// Dibuja la pose de este instante (lo llama el temporizador; público para pruebas).
    void tick();
    bool isFollowing() const { return m_following; }
    const PoseSmoother& smoother() const { return m_smoother; }

    static constexpr int kFrameMs = 16;  // ~60 cuadros por segundo

private:
    void onPositionChanged();
    qint64 now() const;

    RobotSession* m_session;
    DrawFn m_draw;
    ClockFn m_clock;
    QElapsedTimer m_elapsed;
    QTimer m_timer;
    PoseSmoother m_smoother;
    bool m_following = false;
};
