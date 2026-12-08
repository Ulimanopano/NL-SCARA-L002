#pragma once

#include <QTcpSocket>
#include "i_transport.h"

/**
 * @brief Transporte TCP para comunicación WiFi con FluidNC (telnet raw, puerto 23)
 */
class TcpTransport : public ITransport {
    Q_OBJECT

public:
    explicit TcpTransport(QObject* parent = nullptr);
    ~TcpTransport();

    // Instancias vivas: las pruebas comprueban que el simulador no crea ninguna
    static int liveCount();

    bool connect(const QString& address, int port) override;
    void disconnect() override;
    bool isConnected() const override;
    bool sendData(const QString& data) override;

private slots:
    void onSocketReadyRead();
    void onSocketDisconnected();
    void onSocketError(QAbstractSocket::SocketError error);

private:
    QString readData();

    QTcpSocket* m_socket;
};
