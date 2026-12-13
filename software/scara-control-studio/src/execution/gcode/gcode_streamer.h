#pragma once

#include <QObject>
#include <QElapsedTimer>
#include <QFile>
#include <QSet>
#include <QStringList>
#include "../../communication/comm_types.h"
#include "../../robot/robot_backend.h"
#include "../../control/safety/safety_limits.h"

/**
 * @brief Streamer de G-code: encola todo el job de una vez en DeterministicComm
 * y sigue el progreso por ack de id, dejando el ritmo de envío al
 * character-counting interno.
 */
class GCodeStreamer : public QObject {
    Q_OBJECT

public:
    explicit GCodeStreamer(QObject* parent = nullptr);
    ~GCodeStreamer();

    bool loadFile(const QString& path);
    // Valida todo el trabajo contra los límites y, solo si pasa, lo encola.
    // Devuelve false (y emite errorOccurred) si no se inició.
    bool start();
    void pause();
    void resume();
    // PARO del usuario: detiene el trabajo y envía el reset (Ctrl-X) a FluidNC
    void stop();
    // Cancela el trabajo solo en la app: vacía la cola local y NO envía nada a
    // FluidNC (ni reset). Se usa ante un error:, una alarma o una desconexión.
    // Emite errorOccurred(reason) si había un trabajo en curso y reason no está vacío.
    void abort(const QString& reason);

    bool isRunning() const { return m_running; }
    bool isPaused() const { return m_paused; }

    int getTotalLines() const { return m_totalLines; }
    int getCurrentLine() const { return m_currentLine; }

    void setRobotBackend(RobotBackend* backend) { m_robot = backend; }
    void setLimits(const SafetyLimits& limits) { m_limits = limits; }
    // Tiempo en Idle sin ningún ok, con líneas sin responder, para dar el
    // trabajo por trabado (se le suma la pausa G4 más larga del trabajo).
    void setStallTimeout(int ms) { m_stallTimeoutMs = ms; }

signals:
    void started();
    void paused();
    void resumed();
    void stopped();
    void progressChanged(int current, int total);
    void errorOccurred(const QString& error);
    void completed();

private slots:
    void onLineAcknowledged(int id, CommandType type, bool success);
    void onRobotCommStateChanged(CommState state);
    // Llega con cada reporte de estado (cada 250 ms)
    void onRobotStateReported(RobotState state);

private:
    void parseFile();
    void reset();

    QFile m_file;
    QStringList m_lines;
    QSet<int> m_pendingIds;

    bool m_running;
    bool m_paused;
    int m_currentLine;
    int m_totalLines;

    RobotBackend* m_robot;
    SafetyLimits m_limits;

    // Detección de trabajo trabado: FluidNC en Idle con líneas sin responder.
    // Además del tiempo se piden varios reportes: si la app se congela, al
    // volver puede leer uno o dos reportes viejos antes que los ok.
    static constexpr int kStallMinReports = 5;
    int m_stallTimeoutMs = 5000;
    int m_longestDwellMs = 0;
    int m_idleReports = 0;
    QElapsedTimer m_idleSince;
};
