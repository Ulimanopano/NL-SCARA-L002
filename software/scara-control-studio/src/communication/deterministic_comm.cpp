#include "deterministic_comm.h"
#include "fluid/fluid_protocol.h"
#include "fluid/fluid_parser.h"
#include "transport/serial_transport.h"
#include <QTimer>
#include <QDebug>

DeterministicComm::DeterministicComm(QObject* parent, ITransport* transport)
    : QObject(parent)
    , m_state(CommState::DISCONNECTED)
    , m_robotState(RobotState::IDLE)
    , m_transport(nullptr)
    , m_baudRate(115200)
    , m_bytesInFlight(0)
    , m_nextCommandId(0)
    , m_nextStatusReportSilent(false) {

    m_events = new CommEvents(this);
    m_statusTimer = new QTimer(this);
    setTransport(transport ? transport : new SerialTransport(this));

    QObject::connect(m_statusTimer, &QTimer::timeout, this, &DeterministicComm::onStatusTimer);
}

void DeterministicComm::setTransport(ITransport* transport) {
    if (m_transport) {
        QObject::disconnect(m_transport, nullptr, nullptr, nullptr);
        if (m_transport->parent() == this) {
            m_transport->deleteLater();
        }
    }
    m_transport = transport;
    wireTransport();
}

void DeterministicComm::wireTransport() {
    QObject::connect(m_transport, &ITransport::dataReceived, this, &DeterministicComm::onSerialDataReceived);
    QObject::connect(m_transport, &ITransport::connected, [this]() {
        m_state = CommState::CONNECTED;
        emit m_events->commStateChanged(m_state);
        emit connectionEvent("Conexión establecida");
        m_statusTimer->start(250);
    });
    QObject::connect(m_transport, &ITransport::disconnected, [this]() {
        m_state = CommState::DISCONNECTED;
        clearQueue();
        emit m_events->commStateChanged(m_state);
        emit connectionEvent("Conexión cerrada");
    });
    QObject::connect(m_transport, &ITransport::errorOccurred, [this](const QString& error) {
        m_state = CommState::DISCONNECTED;
        clearQueue();
        emit m_events->commStateChanged(m_state);
        emit m_events->errorOccurred(error);
    });
}

DeterministicComm::~DeterministicComm() {
    disconnect();
}

bool DeterministicComm::connect(const QString& port, int baudRate) {
    m_port = port;
    m_baudRate = baudRate;
    qDebug() << "[DEBUG] DeterministicComm::connect called with port:" << port << "baud:" << baudRate;
    emit connectionEvent(QString("Conectando a %1 @ %2 bps").arg(port).arg(baudRate));
    if (m_transport->connect(port, baudRate)) {
        qDebug() << "[DEBUG] Serial transport connected successfully";
        return true;
    } else {
        qDebug() << "[DEBUG] Serial transport connection failed";
        return false;
    }
}

void DeterministicComm::disconnect() {
    emit connectionEvent("Desconectando de ESP32...");
    m_statusTimer->stop();
    m_transport->disconnect();
    clearQueue();
}

int DeterministicComm::enqueueCommand(const QString& command, CommandType type) {
    if (m_state != CommState::CONNECTED) return -1;

    int id = m_nextCommandId++;
    m_lineQueue.enqueue({id, command, type});
    pump();
    return id;
}

bool DeterministicComm::sendCommand(const QString& command, CommandType type) {
    return enqueueCommand(command, type) >= 0;
}

bool DeterministicComm::sendJogCommand(double dx, double dy, double dz, double feedrate) {
    QString command = FluidProtocol::buildJogCommand(dx, dy, dz, feedrate);
    return sendCommand(command, CommandType::JOG);
}

bool DeterministicComm::sendAbsoluteMove(double theta1, double theta2, double z, double feedrate) {
    QString command = FluidProtocol::buildAbsoluteMoveCommand(theta1, theta2, z, feedrate);
    return sendCommand(command, CommandType::GCODE);
}

bool DeterministicComm::sendRealtime(const QString& rtCommand, CommandType type, bool silent) {
    if (m_state != CommState::CONNECTED) return false;

    if (rtCommand == FluidProtocol::STATUS_REQUEST) {
        m_nextStatusReportSilent = silent;
    }

    if (!silent) {
        qDebug() << "[ESP32 TX-RT]" << rtCommand << "(Type:" << static_cast<int>(type) << ")";
        emit commandSent(rtCommand, type);
    }

    bool sent = m_transport->sendData(rtCommand);

    if (rtCommand == FluidProtocol::RESET) {
        clearQueue();
    }

    return sent;
}

void DeterministicComm::requestStatus() {
    sendRealtime(FluidProtocol::STATUS_REQUEST, CommandType::STATUS_REQUEST, /*silent=*/false);
}

void DeterministicComm::unlock() {
    sendCommand(FluidProtocol::UNLOCK_COMMAND, CommandType::UNLOCK);
}

void DeterministicComm::onSerialDataReceived(const QString& data) {
    m_receiveBuffer += data;

    int newlineIndex;
    while ((newlineIndex = m_receiveBuffer.indexOf('\n')) != -1) {
        QString line = m_receiveBuffer.left(newlineIndex).trimmed();
        m_receiveBuffer = m_receiveBuffer.mid(newlineIndex + 1);
        if (!line.isEmpty()) {
            processResponse(line);
        }
    }
}

void DeterministicComm::processStatusReport(const QString& report) {
    emit statusReportReceived(report);

    RobotState state;
    double x, y, z;
    if (FluidParser::parseStatusReport(report, state, x, y, z)) {
        m_robotState = state;
        emit m_events->robotStateChanged(state);
        emit m_events->positionUpdated(x, y, z);
    }
    QList<double> amps;
    if (FluidParser::parseMotorCurrents(report, amps)) {
        QList<double> volts;
        FluidParser::parseMotorVoltages(report, volts);
        emit m_events->motorCurrentsUpdated(amps, volts);
    }
}

void DeterministicComm::processResponse(const QString& response) {
    qDebug() << "[ESP32 RX]" << response;

    if (response.startsWith('<') && response.endsWith('>')) {
        bool silent = m_nextStatusReportSilent;
        m_nextStatusReportSilent = false;
        if (!silent) {
            emit responseReceived(response);
        }
        processStatusReport(response);
        return;
    }

    emit responseReceived(response);

    if (response.startsWith(FluidProtocol::ALARM_PREFIX)) {
        bool ok = false;
        const int code = response.mid(FluidProtocol::ALARM_PREFIX.size()).toInt(&ok);
        if (ok) {
            // FluidNC ya no ejecutará lo que falta: nada más sale de la cola.
            // No se envía reset: eso solo lo decide el usuario con PARO.
            cancelQueued();
            emit m_events->alarmRaised(code);
        }
        return;
    }
    if (response.startsWith("[MSG:") && response.endsWith(']')) {
        emit m_events->feedbackMessage(response.mid(5, response.size() - 6));
        return;
    }
    if (response.startsWith(FluidProtocol::BANNER_PREFIX)) {
        // La placa arrancó de nuevo: lo que estaba en su búfer se perdió
        clearQueue();
        emit m_events->controllerRestarted();
        return;
    }

    if (response == FluidProtocol::OK_RESPONSE) {
        acknowledgeInFlight(true);
    } else if (response.startsWith(FluidProtocol::ERROR_RESPONSE)) {
        acknowledgeInFlight(false);
        emit m_events->errorOccurred("ESP32 Error: " + response);
    }
}

void DeterministicComm::acknowledgeInFlight(bool success) {
    if (m_inFlight.isEmpty()) {
        qWarning() << "[DeterministicComm] ok/error recibido sin comando en vuelo — se ignora";
        return;
    }

    InFlightLine line = m_inFlight.dequeue();
    m_bytesInFlight -= line.byteLength;
    emit m_events->lineAcknowledged(line.id, line.type, success);
    pump();
}

void DeterministicComm::pump() {
    while (!m_lineQueue.isEmpty()) {
        int lineBytes = m_lineQueue.head().line.toUtf8().size() + 1; // +1 por '\n'
        bool wouldOverflow = (m_bytesInFlight + lineBytes) > RX_BUFFER_LIMIT;
        if (wouldOverflow && !m_inFlight.isEmpty()) {
            break; // esperar a que lleguen acks y liberen espacio en el buffer
        }

        QueuedLine line = m_lineQueue.dequeue();
        qDebug() << "[ESP32 TX]" << line.line << "(Type:" << static_cast<int>(line.type) << ", id:" << line.id << ")";
        emit commandSent(line.line, line.type);
        m_transport->sendData(line.line + "\n");

        m_inFlight.enqueue({line.id, lineBytes, line.type});
        m_bytesInFlight += lineBytes;
    }
}

void DeterministicComm::cancelQueued() {
    m_lineQueue.clear();
}

int DeterministicComm::discardUnanswered() {
    const int unanswered = m_inFlight.size();
    clearQueue();
    return unanswered;
}

void DeterministicComm::clearQueue() {
    m_lineQueue.clear();
    m_inFlight.clear();
    m_bytesInFlight = 0;
}

void DeterministicComm::onStatusTimer() {
    sendRealtime(FluidProtocol::STATUS_REQUEST, CommandType::STATUS_REQUEST, /*silent=*/true);
}
