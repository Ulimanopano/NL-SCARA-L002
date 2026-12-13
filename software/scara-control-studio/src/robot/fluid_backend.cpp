#include "fluid_backend.h"
#include "../communication/fluid/fluid_protocol.h"
#include "../communication/transport/serial_transport.h"
#include "../communication/transport/tcp_transport.h"
#include <QDebug>

FluidBackend::TransportFactory FluidBackend::realTransports() {
    return [](ConnectionMode mode, QObject* parent) -> ITransport* {
        if (mode == ConnectionMode::Wifi) return new TcpTransport(parent);
        return new SerialTransport(parent);
    };
}

FluidBackend::FluidBackend(QObject* parent)
    : FluidBackend(realTransports(), parent) {}

FluidBackend::FluidBackend(TransportFactory factory, QObject* parent)
    : RobotBackend(parent), m_factory(std::move(factory)) {
    m_comm = new DeterministicComm(this);
    wireComm();
}

FluidBackend::FluidBackend(FixedTransport fixed, QObject* parent)
    : RobotBackend(parent), m_fixed(true) {
    // El transporte queda como hijo del canal: se borra con él y nunca se cambia
    m_comm = new DeterministicComm(this, fixed.transport);
    fixed.transport->setParent(m_comm);
    wireComm();
}

void FluidBackend::wireComm() {
    QObject::connect(m_comm->getEvents(), &CommEvents::commStateChanged,
            this, &FluidBackend::onCommStateChanged);
    QObject::connect(m_comm->getEvents(), &CommEvents::robotStateChanged,
            this, &FluidBackend::onRobotStateChanged);
    QObject::connect(m_comm->getEvents(), &CommEvents::positionUpdated,
            this, &FluidBackend::onPositionUpdated);
    QObject::connect(m_comm->getEvents(), &CommEvents::errorOccurred,
            this, &FluidBackend::onErrorOccurred);
    QObject::connect(m_comm->getEvents(), &CommEvents::lineAcknowledged,
            this, &FluidBackend::lineAcknowledged);
    QObject::connect(m_comm->getEvents(), &CommEvents::alarmRaised,
            this, &FluidBackend::alarmRaised);
    QObject::connect(m_comm->getEvents(), &CommEvents::feedbackMessage,
            this, &FluidBackend::feedbackMessage);
    QObject::connect(m_comm->getEvents(), &CommEvents::controllerRestarted,
            this, &FluidBackend::controllerRestarted);
    QObject::connect(m_comm->getEvents(), &CommEvents::motorCurrentsUpdated,
            this, &FluidBackend::motorCurrentsUpdated);
}

FluidBackend::~FluidBackend() {
    disconnect();
}

void FluidBackend::setSerialPort(const QString& port, int baudRate) {
    if (m_fixed) return;  // el simulador no tiene puertos
    m_mode = ConnectionMode::Serial;
    m_port = port;
    m_baudRate = baudRate;
}

void FluidBackend::setWifiTarget(const QString& ip, int port) {
    if (m_fixed) return;
    m_mode = ConnectionMode::Wifi;
    m_wifiIp = ip;
    m_wifiPort = port;
}

bool FluidBackend::connect() {
    if (m_fixed) {
        // Mismo transporte siempre; la dirección no se usa
        return m_comm->connect(QString(), 0);
    }

    if (m_mode == ConnectionMode::Wifi) {
        if (m_wifiIp.isEmpty()) {
            emit errorOccurred("Dirección IP no configurada");
            return false;
        }
        qDebug() << "[DEBUG] FluidBackend::connect wifi:" << m_wifiIp << "port:" << m_wifiPort;
        m_comm->setTransport(m_factory(ConnectionMode::Wifi, m_comm));
        return m_comm->connect(m_wifiIp, m_wifiPort);
    }

    if (m_port.isEmpty()) {
        emit errorOccurred("Serial port not configured");
        return false;
    }
    qDebug() << "[DEBUG] FluidBackend::connect port:" << m_port << "baud:" << m_baudRate;
    m_comm->setTransport(m_factory(ConnectionMode::Serial, m_comm));
    return m_comm->connect(m_port, m_baudRate);
}

void FluidBackend::disconnect() {
    m_comm->disconnect();
}

CommState FluidBackend::getCommState() const {
    return m_comm->getState();
}

RobotState FluidBackend::getRobotState() const {
    return m_cachedRobotState;
}

void FluidBackend::getPosition(double& x, double& y, double& z) const {
    x = m_cachedX;
    y = m_cachedY;
    z = m_cachedZ;
}

bool FluidBackend::jogCartesian(double dx, double dy, double dz, double feedrate) {
    return m_comm->sendJogCommand(dx, dy, dz, feedrate);
}

bool FluidBackend::moveToAngles(double theta1, double theta2, double z, double feedrate) {
    return m_comm->sendAbsoluteMove(theta1, theta2, z, feedrate);
}

bool FluidBackend::home() {
    return m_comm->sendCommand(FluidProtocol::HOME_COMMAND, CommandType::HOME);
}

int FluidBackend::executeGCode(const QString& gcode) {
    return m_comm->enqueueCommand(gcode, CommandType::GCODE);
}

bool FluidBackend::sendCommand(const QString& command, CommandType type) {
    return m_comm->sendCommand(command, type);
}

bool FluidBackend::sendRealtime(const QString& command, CommandType type, bool silent) {
    return m_comm->sendRealtime(command, type, silent);
}

bool FluidBackend::pause() {
    return m_comm->sendRealtime(FluidProtocol::PAUSE, CommandType::PAUSE);
}

bool FluidBackend::resume() {
    return m_comm->sendRealtime(FluidProtocol::RESUME, CommandType::RESUME);
}

bool FluidBackend::stop() {
    return m_comm->sendRealtime(FluidProtocol::RESET, CommandType::STOP);
}

void FluidBackend::cancelQueued() {
    m_comm->cancelQueued();
}

int FluidBackend::discardUnanswered() {
    return m_comm->discardUnanswered();
}

void FluidBackend::onCommStateChanged(CommState state) {
    emit commStateChanged(state);
}

void FluidBackend::onRobotStateChanged(RobotState state) {
    m_cachedRobotState = state;
    emit robotStateChanged(state);
}

void FluidBackend::onPositionUpdated(double x, double y, double z) {
    m_cachedX = x;
    m_cachedY = y;
    m_cachedZ = z;
    emit positionUpdated(x, y, z);
}

void FluidBackend::onErrorOccurred(const QString& error) {
    emit errorOccurred(error);
}
