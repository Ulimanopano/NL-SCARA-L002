#pragma once

#include <QObject>
#include <QString>

/**
 * @brief Interfaz de transporte (serial o TCP), para poder inyectar un
 * transporte falso en tests sin abrir un puerto COM o socket real.
 */
class ITransport : public QObject {
    Q_OBJECT

public:
    explicit ITransport(QObject* parent = nullptr) : QObject(parent) {}
    ~ITransport() override = default;

    virtual bool connect(const QString& address, int param) = 0;
    virtual void disconnect() = 0;
    virtual bool isConnected() const = 0;
    virtual bool sendData(const QString& data) = 0;

signals:
    void dataReceived(const QString& data);
    void connected();
    void disconnected();
    void errorOccurred(const QString& error);
};
