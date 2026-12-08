#pragma once

#include "../../src/communication/transport/i_transport.h"
#include <QStringList>

/**
 * @brief Transporte falso que simula el comportamiento de FluidNC para tests:
 * responde "ok" a líneas normales (en orden), responde "<...>" de inmediato
 * a un "?" crudo, y "error:20" a líneas que empiezan por "BAD".
 */
class FakeFluidNCTransport : public ITransport {
    Q_OBJECT

public:
    explicit FakeFluidNCTransport(QObject* parent = nullptr);

    bool connect(const QString& port, int baudRate = 115200) override;
    void disconnect() override;
    bool isConnected() const override;
    bool sendData(const QString& data) override;

    QStringList sentRaw() const { return m_sentRaw; }
    int maxBytesInFlightSeen() const { return m_maxBytesInFlightSeen; }

    // Simula una línea recibida de FluidNC (p. ej. un reporte de estado)
    void emitFrame(const QString& frame);

private:

    bool m_connected;
    int m_bytesAwaitingOk;
    int m_maxBytesInFlightSeen;
    QStringList m_sentRaw;
};
