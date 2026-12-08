#pragma once

#include <QSerialPort>
#include "i_transport.h"

/**
 * @brief Transporte serial real para comunicación con ESP32
 */
class SerialTransport : public ITransport {
    Q_OBJECT

public:
    explicit SerialTransport(QObject* parent = nullptr);
    ~SerialTransport();

    // Instancias vivas: las pruebas comprueban que el simulador no crea ninguna
    static int liveCount();

    bool connect(const QString& port, int baudRate = 115200) override;
    void disconnect() override;
    bool isConnected() const override;
    bool sendData(const QString& data) override;

private slots:
    void onSerialReadyRead();
    void onSerialError(QSerialPort::SerialPortError error);

private:
    QString readData();

    QSerialPort* m_serialPort;
};