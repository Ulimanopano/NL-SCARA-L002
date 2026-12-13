#pragma once

#include <QObject>
#include <QQueue>
#include <QTimer>
#include "comm_types.h"
#include "comm_events.h"
#include "transport/i_transport.h"

/**
 * @brief Comunicación determinista con ESP32/FluidNC
 *
 * Cola FIFO de líneas con character-counting (respeta el buffer RX de 127
 * bytes de FluidNC) más una vía separada para comandos de tiempo real de 1
 * byte (?, !, ~, Ctrl-X) que nunca llevan '\n' ni generan 'ok'.
 */
class DeterministicComm : public QObject {
    Q_OBJECT

public:
    explicit DeterministicComm(QObject* parent = nullptr, ITransport* transport = nullptr);
    ~DeterministicComm();

    // Conexión
    bool connect(const QString& port, int baudRate = 115200);
    void disconnect();
    CommState getState() const { return m_state; }

    // Envío de comandos (cola FIFO, esperan 'ok'/'error:')
    int enqueueCommand(const QString& command, CommandType type = CommandType::GCODE);
    bool sendCommand(const QString& command, CommandType type = CommandType::GCODE);
    bool sendJogCommand(double dx, double dy, double dz, double feedrate);
    bool sendAbsoluteMove(double theta1, double theta2, double z, double feedrate);

    // Comando de tiempo real de 1 byte: sin '\n', fuera de la cola, sin ack.
    // silent=true evita que se emita commandSent/responseReceived (usado por
    // el poll de fondo para no ensuciar la terminal).
    bool sendRealtime(const QString& rtCommand, CommandType type = CommandType::STATUS_REQUEST, bool silent = false);

    // Estado del robot
    RobotState getRobotState() const { return m_robotState; }
    void requestStatus();
    void unlock();

    // Descarta las líneas que aún no se enviaron, SIN mandar nada a FluidNC.
    // Las que ya están en el búfer de FluidNC siguen contando hasta su ok/error.
    void cancelQueued();
    // Olvida todo, también lo enviado sin respuesta (se perdió su ok), SIN mandar
    // nada. Devuelve cuántas líneas enviadas quedaron sin respuesta.
    int discardUnanswered();
    int queuedCount() const { return m_lineQueue.size(); }

    // Acceso a eventos
    CommEvents* getEvents() const { return m_events; }

    void setTransport(ITransport* transport);
    ITransport* transport() const { return m_transport; }

signals:
    void commStateChanged(CommState);
    void robotStateChanged(RobotState);
    void positionUpdated(double x, double y, double z);
    void errorOccurred(const QString& error);

    // Señales de logging para la terminal
    void commandSent(const QString& command, CommandType type);
    void responseReceived(const QString& response);
    void statusReportReceived(const QString& report);
    void connectionEvent(const QString& event);

private slots:
    void onSerialDataReceived(const QString& data);
    void onStatusTimer();

private:
    struct QueuedLine {
        int id;
        QString line;
        CommandType type;
    };
    struct InFlightLine {
        int id;
        int byteLength;
        CommandType type;
    };

    void processStatusReport(const QString& report);
    void processResponse(const QString& response);
    void pump();
    void acknowledgeInFlight(bool success);
    void clearQueue();
    void wireTransport();

    CommEvents* m_events;
    CommState m_state;
    RobotState m_robotState;

    ITransport* m_transport;
    QString m_port;
    int m_baudRate;

    QQueue<QueuedLine> m_lineQueue;
    QQueue<InFlightLine> m_inFlight;
    int m_bytesInFlight;
    int m_nextCommandId;
    bool m_nextStatusReportSilent;

    static const int RX_BUFFER_LIMIT = 127;

    QTimer* m_statusTimer;
    QString m_receiveBuffer;
};
