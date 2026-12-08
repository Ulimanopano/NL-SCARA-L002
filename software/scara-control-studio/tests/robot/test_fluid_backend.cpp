// FluidBackend: transporte fijo (simulador) o fábrica (robot físico).
// Ninguna prueba abre un puerto ni manda nada a un robot.
#include <QAbstractSocket>
#include <QSerialPort>
#include <QSignalSpy>
#include <QtTest>
#include <memory>

#include "app/robot_session.h"
#include "communication/transport/serial_transport.h"
#include "communication/transport/tcp_transport.h"
#include "communication/virtual/sim_clock.h"
#include "communication/virtual/virtual_fluidnc.h"
#include "motion/robot_spec.h"
#include "robot/fluid_backend.h"
#include "../fakes/fake_fluidnc_transport.h"

namespace {
VirtualFluidNC* makeSim(std::shared_ptr<ManualSimClock> clock) {
    const auto cfg = FluidConfig::load(QStringLiteral(APP_FLUID_CONFIG_PATH));
    VirtualFluidNC::Options opt;
    opt.autoTick = false;
    return new VirtualFluidNC(cfg.value_or(FluidConfig{}), clock, opt);
}

// Ningún objeto de puerto o transporte real bajo `root`
bool hasNoPorts(QObject* root) {
    for (QObject* o : root->findChildren<QObject*>()) {
        if (o->inherits("QSerialPort") || o->inherits("QAbstractSocket") ||
            o->inherits("SerialTransport") || o->inherits("TcpTransport")) {
            return false;
        }
    }
    return true;
}
}  // namespace

class FluidBackendTest : public QObject {
    Q_OBJECT

private slots:
    void fixedTransportIsNeverReplaced() {
        auto clock = std::make_shared<ManualSimClock>();
        VirtualFluidNC* sim = makeSim(clock);
        FluidBackend backend(FluidBackend::FixedTransport{sim});
        QVERIFY(backend.hasFixedTransport());
        QCOMPARE(backend.getComm()->transport(), static_cast<ITransport*>(sim));

        backend.setSerialPort("COM3", 115200);
        backend.setWifiTarget("192.168.1.50", 23);
        QVERIFY(backend.connect());
        QCOMPARE(backend.getComm()->transport(), static_cast<ITransport*>(sim));
        QVERIFY(sim->isConnected());
        QCOMPARE(backend.getCommState(), CommState::CONNECTED);
        QVERIFY(hasNoPorts(&backend));

        backend.disconnect();
        QVERIFY(backend.connect());  // reconectar tampoco lo cambia
        QCOMPARE(backend.getComm()->transport(), static_cast<ITransport*>(sim));
        QVERIFY(hasNoPorts(&backend));
    }

    void fixedTransportTalksToTheSimulator() {
        auto clock = std::make_shared<ManualSimClock>();
        VirtualFluidNC* sim = makeSim(clock);
        FluidBackend backend(FluidBackend::FixedTransport{sim});
        QSignalSpy positions(&backend, &RobotBackend::positionUpdated);
        QVERIFY(backend.connect());
        backend.sendRealtime("?", CommandType::STATUS_REQUEST, true);
        QTRY_VERIFY(positions.count() > 0);
        QCOMPARE(backend.getRobotState(), RobotState::IDLE);
    }

    void factoryCreatesTheTransportForTheChosenTarget() {
        QList<FluidBackend::ConnectionMode> requested;
        FluidBackend backend([&requested](FluidBackend::ConnectionMode mode, QObject* parent) {
            requested << mode;
            return static_cast<ITransport*>(new FakeFluidNCTransport(parent));
        });
        QVERIFY(!backend.hasFixedTransport());

        backend.setWifiTarget("192.168.1.50", 23);
        QVERIFY(backend.connect());
        QCOMPARE(requested, (QList<FluidBackend::ConnectionMode>{FluidBackend::ConnectionMode::Wifi}));
        QVERIFY(qobject_cast<FakeFluidNCTransport*>(backend.getComm()->transport()));

        backend.disconnect();
        backend.setSerialPort("COM7", 115200);
        QVERIFY(backend.connect());
        QCOMPARE(requested.size(), 2);
        QCOMPARE(requested.last(), FluidBackend::ConnectionMode::Serial);
    }

    void physicalWithoutTargetDoesNotCreateATransport() {
        int calls = 0;
        FluidBackend backend([&calls](FluidBackend::ConnectionMode, QObject* parent) {
            ++calls;
            return static_cast<ITransport*>(new FakeFluidNCTransport(parent));
        });
        backend.setWifiTarget("", 23);
        QVERIFY(!backend.connect());
        QCOMPARE(calls, 0);
    }

    void sessionOnTheSimulatorRejectsSerialAndWifi() {
        auto clock = std::make_shared<ManualSimClock>();
        VirtualFluidNC* sim = makeSim(clock);
        auto* backend = new FluidBackend(FluidBackend::FixedTransport{sim});
        RobotSession session(scara::RobotSpec{}, backend);
        backend->setParent(&session);

        QVERIFY(!session.connectSerial("COM3", 115200));
        QVERIFY(!session.connectWifi("192.168.1.50", 23));
        QVERIFY(!session.isConnected());
        QCOMPARE(backend->getComm()->transport(), static_cast<ITransport*>(sim));

        QVERIFY(session.connectVirtual());
        QVERIFY(session.isConnected());
        QCOMPARE(session.connectionDetail(), QString("FluidNC simulado"));
        QVERIFY(hasNoPorts(&session));
    }

    void physicalSessionCannotConnectVirtual() {
        RobotSession session(scara::RobotSpec{});
        QVERIFY(!session.connectVirtual());
        QVERIFY(!session.isConnected());
    }
};

QTEST_MAIN(FluidBackendTest)
#include "test_fluid_backend.moc"
