#include "serial_transport.h"

namespace {
int g_liveSerialTransport = 0;
}

SerialTransport::SerialTransport(QObject* parent)
    : ITransport(parent)
    , m_serialPort(new QSerialPort(this)) {
    ++g_liveSerialTransport;
    
    QObject::connect(m_serialPort, &QSerialPort::readyRead,
                     this, &SerialTransport::onSerialReadyRead);
    QObject::connect(m_serialPort, QOverload<QSerialPort::SerialPortError>::of(&QSerialPort::errorOccurred),
                     this, &SerialTransport::onSerialError);
}

int SerialTransport::liveCount() {
    return g_liveSerialTransport;
}

SerialTransport::~SerialTransport() {
    --g_liveSerialTransport;
    disconnect();
}

bool SerialTransport::connect(const QString& port, int baudRate) {
    if (m_serialPort->isOpen()) {
        disconnect();
    }
    
    m_serialPort->setPortName(port);
    m_serialPort->setBaudRate(baudRate);
    m_serialPort->setDataBits(QSerialPort::Data8);
    m_serialPort->setParity(QSerialPort::NoParity);
    m_serialPort->setStopBits(QSerialPort::OneStop);
    m_serialPort->setFlowControl(QSerialPort::NoFlowControl);
    
    if (m_serialPort->open(QIODevice::ReadWrite)) {
        emit connected();
        return true;
    } else {
        emit errorOccurred("Failed to open serial port: " + m_serialPort->errorString());
        return false;
    }
}

void SerialTransport::disconnect() {
    if (m_serialPort->isOpen()) {
        // Que salga lo pendiente (p. ej. el reset de PARO) antes de cerrar.
        if (m_serialPort->bytesToWrite() > 0) {
            m_serialPort->waitForBytesWritten(200);
        }
        m_serialPort->close();
        emit disconnected();
    }
}

bool SerialTransport::isConnected() const {
    return m_serialPort->isOpen();
}

bool SerialTransport::sendData(const QString& data) {
    if (!m_serialPort->isOpen()) {
        return false;
    }

    QByteArray bytes = data.toUtf8();
    qint64 written = m_serialPort->write(bytes);
    m_serialPort->flush();
    return written == bytes.size();
}

QString SerialTransport::readData() {
    if (!m_serialPort->isOpen()) {
        return QString();
    }

    QByteArray data = m_serialPort->readAll();
    return QString::fromUtf8(data);
}

void SerialTransport::onSerialReadyRead() {
    QString data = readData();
    if (!data.isEmpty()) {
        emit dataReceived(data);
    }
}

void SerialTransport::onSerialError(QSerialPort::SerialPortError error) {
    if (error != QSerialPort::NoError) {
        emit errorOccurred("Serial port error: " + m_serialPort->errorString());
    }
}