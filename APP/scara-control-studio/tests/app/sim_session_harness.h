#pragma once

// RobotSession sobre FluidBackend + VirtualFluidNC (FluidNC simulado).
// Reloj manual: el tiempo del simulador avanza solo cuando la prueba lo pide,
// y cada 250 ms simulados se pide un reporte de estado, como hace la app.
// Nunca se abre un puerto ni se envía nada a un robot.
#include <QCoreApplication>
#include <QPointF>
#include <QSerialPort>
#include <QAbstractSocket>
#include <QtTest>
#include <cmath>
#include <functional>
#include <memory>

#include "app/robot_session.h"
#include "cam/core/toolpath.h"
#include "communication/deterministic_comm.h"
#include "communication/transport/serial_transport.h"
#include "communication/transport/tcp_transport.h"
#include "communication/virtual/sim_clock.h"
#include "communication/virtual/virtual_fluidnc.h"
#include "motion/robot_spec.h"
#include "motion/scara_kinematics.h"
#include "robot/fluid_backend.h"

// MPos sale de pasos enteros (System.cpp:43-48): X tiene 169.42 pasos/grado,
// así que un destino puede quedar hasta medio paso (~0.003) del pedido.
inline bool nearStep(double actual, double expected) {
    return std::abs(actual - expected) <= 0.006;
}

class SimSession {
public:
    using Tweak = std::function<void(FluidConfig&, VirtualFluidNC::Options&)>;

    explicit SimSession(const Tweak& tweak = {}) : clock(std::make_shared<ManualSimClock>()) {
        FluidConfig cfg = FluidConfig::load(QStringLiteral(APP_FLUID_CONFIG_PATH)).value_or(FluidConfig{});
        VirtualFluidNC::Options opt;
        opt.autoTick = false;
        if (tweak) tweak(cfg, opt);
        sim = new VirtualFluidNC(cfg, clock, opt);
        backend = new FluidBackend(FluidBackend::FixedTransport{sim});
        session = std::make_unique<RobotSession>(spec, backend);
        backend->setParent(session.get());
    }

    /// Avanza `ms` de tiempo simulado (y procesa los eventos de Qt).
    void step(qint64 ms = 50) {
        clock->advance(ms);
        sinceStatus += ms;
        if (sinceStatus >= 250 && session->isConnected()) {
            sinceStatus = 0;
            backend->getComm()->requestStatus();
        }
        sim->pump();
        QCoreApplication::processEvents();
    }

    /// Avanza hasta que `done()` sea cierto o pasen `maxMs` simulados.
    bool runUntil(const std::function<bool()>& done, qint64 maxMs = 60000, qint64 stepMs = 50) {
        for (qint64 t = 0; t < maxMs; t += stepMs) {
            step(stepMs);
            if (done()) return true;
        }
        return done();
    }

    bool connect() {
        if (!session->connectVirtual()) return false;
        return runUntil([this] { return session->positionIsReal() && !session->isMoving(); }, 5000);
    }

    bool home() {
        session->homeAll();
        return runUntil([this] { return !session->isMoving() && session->isHomed(); }, 600000);
    }

    /// Cuadrado de `side` mm alrededor de una pose alcanzable (como en las
    /// pruebas del planificador), con láser.
    Toolpath square(double side = 10.0) const {
        const scara::CartPos c =
            scara::ScaraKinematics(spec).forward({60.0, 200.0, spec.work_z_mm});
        const double h = side / 2.0;
        Contour contour({QPointF(c.x - h, c.y - h), QPointF(c.x + h, c.y - h),
                         QPointF(c.x + h, c.y + h), QPointF(c.x - h, c.y + h)},
                        true);
        Toolpath toolpath;
        toolpath.addContour(contour);
        toolpath.feedrate = 600.0;
        toolpath.laser_power = 120.0;
        return toolpath;
    }

    /// Ningún puerto ni transporte real: bajo la sesión, bajo la app, y vivos.
    bool noPorts() const {
        auto clean = [](QObject* root) {
            if (!root) return true;
            for (QObject* o : root->findChildren<QObject*>()) {
                if (o->inherits("QSerialPort") || o->inherits("QAbstractSocket") ||
                    o->inherits("SerialTransport") || o->inherits("TcpTransport")) {
                    return false;
                }
            }
            return true;
        };
        return clean(session.get()) && clean(QCoreApplication::instance()) &&
               SerialTransport::liveCount() == 0 && TcpTransport::liveCount() == 0;
    }

    scara::RobotSpec spec;
    std::shared_ptr<ManualSimClock> clock;
    VirtualFluidNC* sim = nullptr;
    FluidBackend* backend = nullptr;
    std::unique_ptr<RobotSession> session;
    qint64 sinceStatus = 0;
};
