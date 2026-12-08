#include "fake_fluidnc_transport.h"
#include <QTimer>

FakeFluidNCTransport::FakeFluidNCTransport(QObject* parent)
    : ITransport(parent)
    , m_connected(false)
    , m_bytesAwaitingOk(0)
    , m_maxBytesInFlightSeen(0) {
}

bool FakeFluidNCTransport::connect(const QString&, int) {
    m_connected = true;
    emit connected();
    return true;
}

void FakeFluidNCTransport::disconnect() {
    m_connected = false;
    emit disconnected();
}

bool FakeFluidNCTransport::isConnected() const {
    return m_connected;
}

void FakeFluidNCTransport::emitFrame(const QString& frame) {
    emit dataReceived(frame + "\n");
}

bool FakeFluidNCTransport::sendData(const QString& data) {
    if (!m_connected) return false;

    m_sentRaw.append(data);

    // Comandos de tiempo real: 1 solo byte, sin '\n', FluidNC los procesa aparte.
    if (data == "?") {
        emitFrame("<Idle|MPos:0.000,0.000,0.000|FS:0,0>");
        return true;
    }
    if (data == "!" || data == "~" || data == QString(QChar(0x18))) {
        return true; // FluidNC no responde nada a estos
    }

    QString line = data;
    if (line.endsWith('\n')) {
        line.chop(1);
    }

    int bytes = data.toUtf8().size();
    m_bytesAwaitingOk += bytes;
    if (m_bytesAwaitingOk > m_maxBytesInFlightSeen) {
        m_maxBytesInFlightSeen = m_bytesAwaitingOk;
    }

    if (line.startsWith("BAD")) {
        QTimer::singleShot(0, this, [this, bytes]() {
            m_bytesAwaitingOk -= bytes;
            emitFrame("error:20");
        });
    } else {
        QTimer::singleShot(0, this, [this, bytes]() {
            m_bytesAwaitingOk -= bytes;
            emitFrame("ok");
        });
    }
    return true;
}
