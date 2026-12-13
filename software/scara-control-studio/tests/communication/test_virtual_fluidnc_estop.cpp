// FluidNC simulado: PARO físico (control: estop_pin) de la placa
// SCARA_LASER_1cara. Firmware (solo lectura): Control.cpp:90-96 y 130-150,
// Protocol.cpp:1450-1455 y 736-766, MotionControl.cpp:439-445.
#include "virtual_fluidnc_fixture.h"

namespace {
const QString kReset = QString(QChar(0x18));

SimHarness::Tweak newBoard() {
    return [](FluidConfig& cfg, VirtualFluidNC::Options&) {
        const auto board =
            FluidConfig::load(QStringLiteral(APP_FLUID_CONFIG_DIR "/config_pcb_1cara.yaml"));
        if (board) cfg = *board;
    };
}

const QStringList kHardStop{"[MSG:INFO: Stopped by estop_pin]", "[MSG:INFO: ALARM: Hard Stop]",
                            "ALARM:13", "[MSG:ERR: Reset to continue]"};
}  // namespace

class VirtualFluidNCEstopTest : public QObject {
    Q_OBJECT

private slots:
    void boardWithoutEstopPinIgnoresIt() {
        SimHarness h([](FluidConfig& cfg, VirtualFluidNC::Options&) { cfg.hasEstop = false; });
        h.received.clear();
        QVERIFY(!h.sim->setEstopPressed(true));
        h.sim->pump();
        QVERIFY(h.received.isEmpty());
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Idle);
    }

    void estopInIdleIsAHardStopThatOnlyResetClears() {
        SimHarness h(newBoard());
        h.received.clear();
        QVERIFY(h.sim->setEstopPressed(true));
        h.sim->pump();
        QCOMPARE(h.received, kHardStop);
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Critical);
        const QString report = h.status();
        QVERIFY2(report.startsWith("<Alarm|") && report.contains("|Pn:E"), qPrintable(report));

        // $X no la quita (no es Alarm) y $H está bloqueado mientras siga pulsado
        QCOMPARE(h.send("$X\n"), QStringList{"ok"});
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Critical);
        QCOMPARE(h.send("$H\n"), (QStringList{"error:40", "[MSG:ERR: Check startup pins]"}));

        // Soltarlo no la quita; el reset sí
        h.sim->setEstopPressed(false);
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Critical);
        QVERIFY(!h.status().contains("|Pn:"));
        h.send(kReset);
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Idle);
    }

    void estopDuringAMoveStopsDead() {
        SimHarness h(newBoard());
        h.send("M3 S500\nG0 X100\n");
        h.advance(2000, 50);
        QVERIFY(h.status().contains("|FS:1000,500"));
        h.received.clear();
        h.sim->setEstopPressed(true);
        h.sim->pump();
        QCOMPARE(h.received, kHardStop);
        const double x = h.sim->machinePosition()[0];
        QVERIFY(x > 5.0 && x < 100.0);
        h.advance(3000, 100);
        QCOMPARE(h.sim->machinePosition()[0], x);    // en seco, no sigue
        QVERIFY(h.status().contains("|FS:0,0"));     // off_on_alarm: láser apagado
    }

    void estopDuringHomingEndsItAndTheOkArrives() {
        SimHarness h(newBoard());
        h.send("$H\n");
        h.advance(1000, 50);
        h.received.clear();
        h.sim->setEstopPressed(true);
        h.sim->pump();
        // home() espera mientras el estado sea Home; al pasar a Critical responde ok
        QCOMPARE(h.received, kHardStop + QStringList{"ok"});
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Critical);
    }

    void estopInAlarmOnlyLogs() {
        SimHarness h(newBoard());
        h.send("G0 X50\n");
        h.advance(500, 50);
        h.send(kReset);  // ALARM:3
        h.received.clear();
        h.sim->setEstopPressed(true);
        h.sim->pump();
        QCOMPARE(h.received, QStringList{"[MSG:INFO: Stopped by estop_pin]"});
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Alarm);
    }

    void resetWhileHeldGoesIdleButHomingStaysBlocked() {
        // El pin avisa al activarse: con el PARO aún pulsado, el reset deja Idle
        SimHarness h(newBoard());
        h.sim->setEstopPressed(true);
        h.send(kReset);
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Idle);
        QVERIFY(h.status().contains("|Pn:E"));
        QCOMPARE(h.send("$H\n").value(0), QString("error:40"));
    }

    void restartWithTheEstopHeld() {
        SimHarness h(newBoard());
        h.sim->setEstopPressed(true);
        h.send(kReset);
        h.received.clear();
        h.sim->powerCycle();
        QCOMPARE(h.received.value(0), QString("[MSG:WARN: Input pin(s) active on startup:E]"));
        QCOMPARE(h.received.value(2), VirtualFluidNC::greeting());
        QVERIFY(h.received.contains("ALARM:11"));
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Alarm);
    }
};

QTEST_GUILESS_MAIN(VirtualFluidNCEstopTest)
#include "test_virtual_fluidnc_estop.moc"
