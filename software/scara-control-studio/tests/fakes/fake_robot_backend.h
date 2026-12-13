#pragma once

#include <QStringList>
#include "../../src/robot/robot_backend.h"

/**
 * @brief RobotBackend falso: no abre ningún puerto ni manda nada a un robot.
 *
 * Guarda lo que se le "envía" y permite simular la conexión y los reportes
 * de estado de FluidNC (Idle/Run/Jog/...).
 */
class FakeRobotBackend : public RobotBackend {
    Q_OBJECT

public:
    explicit FakeRobotBackend(QObject* parent = nullptr,
                              CommState initial = CommState::CONNECTED)
        : RobotBackend(parent), m_commState(initial), m_nextId(0) {}

    bool connect() override {
        m_connectCalls++;
        setCommState(CommState::CONNECTED);
        return true;
    }
    void disconnect() override { setCommState(CommState::DISCONNECTED); }
    CommState getCommState() const override { return m_commState; }

    RobotState getRobotState() const override { return m_robotState; }
    void getPosition(double& x, double& y, double& z) const override { x = y = z = 0.0; }

    bool jogCartesian(double, double, double, double = 1000.0) override { return true; }
    bool home() override { return true; }

    int executeGCode(const QString& gcode) override {
        int id = m_nextId++;
        m_sentLines.append(gcode);
        return id;
    }

    bool sendCommand(const QString& command, CommandType) override {
        m_sentCommands.append(command);
        return m_commState == CommState::CONNECTED;
    }
    bool sendRealtime(const QString& command, CommandType, bool) override {
        m_sentRealtime.append(command);
        return m_commState == CommState::CONNECTED;
    }

    bool pause() override { m_pauseCalls++; return true; }
    bool resume() override { m_resumeCalls++; return true; }
    bool stop() override { m_stopCalls++; return true; }
    void cancelQueued() override { m_cancelQueuedCalls++; }
    int discardUnanswered() override { m_discardCalls++; return 4; }

    QStringList sentLines() const { return m_sentLines; }
    QStringList sentCommands() const { return m_sentCommands; }
    QStringList sentRealtime() const { return m_sentRealtime; }
    int stopCalls() const { return m_stopCalls; }
    int pauseCalls() const { return m_pauseCalls; }
    int resumeCalls() const { return m_resumeCalls; }
    int connectCalls() const { return m_connectCalls; }
    int cancelQueuedCalls() const { return m_cancelQueuedCalls; }
    int discardCalls() const { return m_discardCalls; }

    // Como un "ALARM:n", un "[MSG:...]" o el saludo de arranque de FluidNC
    void raiseAlarm(int code) { emit alarmRaised(code); }
    void sendFeedback(const QString& message) { emit feedbackMessage(message); }
    void restartController() { emit controllerRestarted(); }
    // FluidNC confirma el homing de cada ciclo con "[MSG:Homed:<ejes>]"
    void reportHomed(const QString& axes = "XYZ") { sendFeedback("Homed:" + axes); }

    void acknowledge(int id, CommandType type, bool success) {
        emit lineAcknowledged(id, type, success);
    }

    void simulateDisconnect() {
        emit commStateChanged(CommState::DISCONNECTED);
    }

    void setCommState(CommState state) {
        m_commState = state;
        emit commStateChanged(state);
    }

    // Como un reporte "<Run|MPos:j1,j2,z|...>" de FluidNC
    void reportStatus(RobotState state, double j1, double j2, double z) {
        m_robotState = state;
        emit robotStateChanged(state);
        emit positionUpdated(j1, j2, z);
    }

private:
    CommState m_commState;
    RobotState m_robotState = RobotState::IDLE;
    int m_nextId;
    int m_stopCalls = 0;
    int m_pauseCalls = 0;
    int m_resumeCalls = 0;
    int m_connectCalls = 0;
    int m_cancelQueuedCalls = 0;
    int m_discardCalls = 0;
    QStringList m_sentLines;
    QStringList m_sentCommands;
    QStringList m_sentRealtime;
};
