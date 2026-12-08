#pragma once

// Ayudas comunes para las pruebas del FluidNC simulado: reloj manual,
// captura de las líneas que emite y la configuración real de la app.
#include <QStringList>
#include <QtTest>
#include <cmath>
#include <functional>
#include <memory>

#include "communication/virtual/fluid_config.h"
#include "communication/virtual/sim_clock.h"
#include "communication/virtual/virtual_fluidnc.h"

// MPos sale de pasos enteros (System.cpp:43-48): X tiene 169.42 pasos/grado,
// así que un destino puede quedar hasta medio paso (~0.003) del pedido.
inline bool nearStep(double actual, double expected) {
    return std::abs(actual - expected) <= 0.006;
}

class SimHarness {
public:
    using Tweak = std::function<void(FluidConfig&, VirtualFluidNC::Options&)>;

    explicit SimHarness(const Tweak& tweak = {}) : clock(std::make_shared<ManualSimClock>()) {
        const auto loaded = FluidConfig::load(QStringLiteral(APP_FLUID_CONFIG_PATH));
        if (loaded) cfg = *loaded;
        VirtualFluidNC::Options opt;
        opt.autoTick = false;
        if (tweak) tweak(cfg, opt);
        sim = std::make_unique<VirtualFluidNC>(cfg, clock, opt);
        QObject::connect(sim.get(), &ITransport::dataReceived, [this](const QString& data) {
            m_partial += data;
            int nl;
            while ((nl = m_partial.indexOf('\n')) >= 0) {
                received << m_partial.left(nl);
                m_partial.remove(0, nl + 1);
            }
        });
        sim->connect(QString(), 0);
    }

    /// Envía y devuelve lo que llegó como respuesta inmediata.
    QStringList send(const QString& data) {
        received.clear();
        sim->sendData(data);
        sim->pump();
        return received;
    }

    /// Avanza el reloj en pasos de `stepMs` y devuelve todo lo emitido.
    QStringList advance(qint64 ms, qint64 stepMs = 10) {
        received.clear();
        for (qint64 t = 0; t < ms; t += stepMs) {
            clock->advance(std::min(stepMs, ms - t));
            sim->pump();
        }
        return received;
    }

    /// Avanza hasta que aparezca `line` (o hasta `maxMs`). Devuelve lo emitido.
    QStringList advanceUntil(const QString& line, qint64 maxMs = 120000, qint64 stepMs = 10) {
        received.clear();
        QStringList all;
        for (qint64 t = 0; t < maxMs; t += stepMs) {
            clock->advance(stepMs);
            sim->pump();
            all << received;
            const bool found = received.contains(line);
            received.clear();
            if (found) break;
        }
        return all;
    }

    QString status() {
        const auto lines = send("?");
        for (const auto& l : lines) {
            if (l.startsWith('<')) return l;
        }
        return {};
    }

    FluidConfig cfg;
    std::shared_ptr<ManualSimClock> clock;
    std::unique_ptr<VirtualFluidNC> sim;
    QStringList received;

private:
    QString m_partial;
};
