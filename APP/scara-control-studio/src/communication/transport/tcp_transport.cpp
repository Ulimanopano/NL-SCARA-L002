#include "tcp_transport.h"

namespace {
int g_liveTcpTransport = 0;
}

TcpTransport::TcpTransport(QObject* parent)
    : ITransport(parent)
    , m_socket(new QTcpSocket(this)) {
    ++g_liveTcpTransport;

    QObject::connect(m_socket, &QTcpSocket::readyRead,
                     this, &TcpTransport::onSocketReadyRead);
    QObject::connect(m_socket, &QTcpSocket::disconnected,
                     this, &TcpTransport::onSocketDisconnected);
    QObject::connect(m_socket, &QAbstractSocket::errorOccurred,
                     this, &TcpTransport::onSocketError);
}

int TcpTransport::liveCount() {
    return g_liveTcpTransport;
}

TcpTransport::~TcpTransport() {
    --g_liveTcpTransport;
    disconnect();
}

bool TcpTransport::connect(const QString& address, int port) {
    if (m_socket->state() != QAbstractSocket::UnconnectedState) {
        disconnect();
    }

    m_socket->connectToHost(address, static_cast<quint16>(port));

    if (m_socket->waitForConnected(3000)) {
        emit connected();
        return true;
    } else {
        emit errorOccurred("Failed to connect to " + address + ": " + m_socket->errorString());
        return false;
    }
}

void TcpTransport::disconnect() {
    if (m_socket->state() != QAbstractSocket::UnconnectedState) {
        m_socket->disconnectFromHost();
        if (m_socket->state() != QAbstractSocket::UnconnectedState) {
            m_socket->waitForDisconnected(1000);
        }
    }
}

bool TcpTransport::isConnected() const {
    return m_socket->state() == QAbstractSocket::ConnectedState;
}

bool TcpTransport::sendData(const QString& data) {
    if (m_socket->state() != QAbstractSocket::ConnectedState) {
        return false;
    }

    QByteArray bytes = data.toUtf8();
    qint64 written = m_socket->write(bytes);
    m_socket->flush();
    return written == bytes.size();
}

QString TcpTransport::readData() {
    QByteArray data = m_socket->readAll();
    return QString::fromUtf8(data);
}

void TcpTransport::onSocketReadyRead() {
    QString data = readData();
    if (!data.isEmpty()) {
        emit dataReceived(data);
    }
}

void TcpTransport::onSocketDisconnected() {
    emit disconnected();
}

void TcpTransport::onSocketError(QAbstractSocket::SocketError error) {
    if (error != QAbstractSocket::RemoteHostClosedError) {
        emit errorOccurred("TCP socket error: " + m_socket->errorString());
    }
}
