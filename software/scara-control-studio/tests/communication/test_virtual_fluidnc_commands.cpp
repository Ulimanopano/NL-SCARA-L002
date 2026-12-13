// FluidNC simulado: $X, $J, G0, G1, M3, M4, M5, M6 T100, !, ~ y Ctrl-X.
// Cada caso cita el firmware (firmware/, solo lectura).
#include "virtual_fluidnc_fixture.h"

namespace {
const QString kReset = QString(QChar(0x18));
const QString kJogCancel = QString(QChar(0x85));

QStringList alarmLines(int code, const QString& name) {
    return {QString("[MSG:INFO: ALARM: %1]").arg(name), QString("ALARM:%1").arg(code)};
}
QStringList resetTail() {
    return {"", VirtualFluidNC::greeting()};
}
bool contains(const QStringList& lines, const QString& prefix) {
    for (const auto& l : lines) {
        if (l.startsWith(prefix)) return true;
    }
    return false;
}
}  // namespace

class VirtualFluidNCCommandsTest : public QObject {
    Q_OBJECT

private slots:
    // ------------------------------------------------------------- G0 / G1

    void g0IsAcceptedAtOnceAndRunsAtTheAxisMaximum() {
        // El ok llega al entrar al planificador, no al terminar
        SimHarness h;
        QCOMPARE(h.send("G0 X50\n"), QStringList{"ok"});
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Cycle);
        h.advance(2000, 50);
        QVERIFY(h.status().contains("|FS:1000,"));  // max_rate_mm_per_min
        h.advance(10000, 100);
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Idle);
        QVERIFY(nearStep(h.sim->machinePosition()[0], 50.0));
    }

    void mposComesFromWholeSteps() {
        // X: 177.78 pasos/grado. X20 = lroundf(20 * 177.78) = 3556 pasos,
        // MPos = 3556 / 177.78 = 20.00225 (System.cpp:43-48)
        SimHarness h;
        h.send("G0 X20\n");
        h.advance(10000, 100);
        QCOMPARE(h.sim->machinePosition()[0], 3556 / 177.78);
        QVERIFY(h.status().startsWith("<Idle|MPos:20.002,0.000,0.000|"));
        // Y (142.22): 1422 pasos = 9.99859. Z (400) cae justo en un paso
        h.send("G0 Y10 Z10\n");
        h.advance(10000, 100);
        QCOMPARE(h.sim->machinePosition()[1], 1422 / 142.22);
        QCOMPARE(h.sim->machinePosition()[2], 10.0);
    }

    void powerInsideAMoveDoesNotWaitForTheBuffer() {
        // GCode.cpp:1674-1716: S en un G1 con ejes entra al planificador; un
        // "M4 S" suelto espera a que el brazo se detenga
        SimHarness h;
        h.send("M6 T100\n");
        h.advance(100, 10);
        h.send("M4 S100\n");
        h.advance(100, 10);
        h.send("G1 X20 F600\n");
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Cycle);
        QCOMPARE(h.send("G1 X21 F600 S200\n"), QStringList{"ok"});
        QVERIFY(h.send("M4 S300\n").isEmpty());
    }

    void g1UsesTheFeedRate() {
        SimHarness h;
        h.send("G1 X60 F300\n");
        h.advance(3000, 50);
        QVERIFY(h.status().startsWith("<Run|"));
        QVERIFY(h.status().contains("|FS:300,"));
    }

    void g1WithoutFeedIsError22() {
        // GCode.cpp:1402-1405
        SimHarness h;
        QCOMPARE(h.send("G1 X10\n"),
                 (QStringList{"[MSG:ERR: Bad GCode: G1 X10]", "error:22",
                              "[MSG:ERR: Gcode undefined feed rate]"}));
    }

    void relativeMovesAddUp() {
        SimHarness h;
        h.send("G91\n");
        h.send("G1 X5 Y7 F600\n");
        h.send("G1 X5 Y7 F600\n");
        h.advance(10000, 100);
        const Vec3 p = h.sim->machinePosition();
        QVERIFY(nearStep(p[0], 10.0));
        QVERIFY(nearStep(p[1], 14.0));
    }

    void plannerFullDelaysTheOk() {
        // planner_blocks: 16. El bloque en ejecución cuenta.
        SimHarness h;
        h.send("G91\n");
        for (int i = 0; i < 16; ++i) QCOMPARE(h.send("G1 X1 F600\n"), QStringList{"ok"});
        QVERIFY(h.send("G1 X1 F600\n").isEmpty());  // sin lugar
        QCOMPARE(h.sim->plannerBlocks(), 16);
        const auto lines = h.advanceUntil("ok", 5000, 10);
        QVERIFY(lines.contains("ok"));
    }

    void negativeSideIsRejectedWithWarning() {
        // Sin interruptores del lado negativo y soft_limits:
        // false; el simulador rechaza. Borde: mpos_mm - max_travel_mm = 0.
        SimHarness h;
        const auto lines = h.send("G0 X-5\n");
        QCOMPARE(lines.size(), 4);
        QVERIFY(lines[0].startsWith("[MSG:WARN: Simulador: X=-5.000 queda por debajo de 0.000"));
        QCOMPARE(lines[1], QString("[MSG:ERR: Bad GCode: G0 X-5]"));
        QCOMPARE(lines[2], QString("error:15"));
        QCOMPARE(lines[3], QString("[MSG:ERR: Max travel exceeded during jog]"));
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Idle);
        // Dentro de 1/steps_per_mm de margen se acepta (Limit.cpp:146-155)
        QCOMPARE(h.send("G0 Z-0.002\n"), QStringList{"ok"});
    }

    void exporterHeaderRunsLikeAJob() {
        // Lo que emite GCodeExporter (G21, G90, M5, M6 T100, M4 S, G1 F, M5)
        SimHarness h;
        const QStringList job{"; Generated G-code for SCARA robot", "G21 ; mm", "G90 ; absolute",
                              "M5 ; laser off", "M6 T100 ; laser tool", "G0 X10.000 Y10.000",
                              "M4 S120", "G1 X20.000 Y10.000 F300.0", "M5"};
        for (const auto& line : job) {
            h.send(line + "\n");
            if (!h.received.contains("ok")) {
                const auto more = h.advanceUntil("ok", 30000, 10);
                QVERIFY2(more.contains("ok"), qPrintable(line));
            }
        }
        h.advance(20000, 100);
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Idle);
        QVERIFY(nearStep(h.sim->machinePosition()[0], 20.0));
        QCOMPARE(h.sim->toolMode(), VirtualFluidNC::ToolMode::Laser);
        QVERIFY(!h.sim->spindleOn());
    }

    // --------------------------------------------------------------- Límite

    void hardLimitGivesAlarm1AndOnlyResetClearsIt() {
        // Protocol.cpp:1437-1447 y 750-756: ALARM:1 -> Critical,
        // "Reset to continue"; $X no la quita (ProcessSettings.cpp:314-318);
        // Ctrl-X en Critical vuelve a Idle (Protocol.cpp:1463-1468).
        SimHarness h;
        h.send("G0 X200\n");
        const auto lines = h.advanceUntil("ALARM:1", 30000, 10);
        QVERIFY(lines.contains("[MSG:INFO: ALARM: Hard Limit]"));
        QVERIFY(lines.contains("[MSG:ERR: Reset to continue]"));
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Critical);
        QVERIFY(h.status().startsWith("<Alarm|MPos:175.998,0.000,0.000|"));
        QVERIFY(h.status().contains("|Pn:X"));

        QCOMPARE(h.send("$X\n"), QStringList{"ok"});
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Critical);

        QCOMPARE(h.send(kReset), resetTail());  // sin alarma nueva
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Idle);
        QVERIFY(nearStep(h.sim->machinePosition()[0], 176.0));
    }

    // ------------------------------------------------------------------- $X

    void unlockOnlyActsInAlarm() {
        SimHarness h;
        QCOMPARE(h.send("$X\n"), QStringList{"ok"});
        h.send("G0 X50\n");
        h.advance(500, 50);
        h.send(kReset);  // ALARM:3
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Alarm);
        QCOMPARE(h.send("$X\n"), (QStringList{"[MSG:INFO: Caution: Unlocked]", "ok"}));
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Idle);
    }

    void gcodeIsLockedInAlarm() {
        // ProcessSettings.cpp:1390-1392: error:9 sin "Bad GCode"
        SimHarness h;
        h.send("G0 X50\n");
        h.advance(500, 50);
        h.send(kReset);
        QCOMPARE(h.send("G0 X1\n"),
                 (QStringList{"error:9", "[MSG:ERR: GCode cannot be executed in lock or alarm state]"}));
    }

    // ------------------------------------------------------------------- $J

    void jogMovesAndReturnsToIdle() {
        SimHarness h;
        QCOMPARE(h.send("$J=G90 X20 Y10 Z5 F600\n"), QStringList{"ok"});
        QVERIFY(h.status().startsWith("<Jog|"));
        h.advance(10000, 100);
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Idle);
        const Vec3 p = h.sim->machinePosition();
        QVERIFY(nearStep(p[0], 20.0));
        QVERIFY(nearStep(p[1], 10.0));
        QCOMPARE(p[2], 5.0);
    }

    void jogErrors() {
        SimHarness h;
        // Sin F: error:22 (GCode.cpp:1041-1043)
        QCOMPARE(h.send("$J=G91 X1\n"), (QStringList{"error:22", "[MSG:ERR: Gcode undefined feed rate]"}));
        // S o T: error:36 (GCode.cpp:1609-1626)
        QCOMPARE(h.send("$J=G91 X1 S5 F100\n"), (QStringList{"error:36", "[MSG:ERR: Gcode unused words]"}));
        // Otro G: error:16 (GCode.cpp:1640-1648)
        QCOMPARE(h.send("$J=G0 X1 F100\n"), (QStringList{"error:16", "[MSG:ERR: Invalid jog command]"}));
        // Lado negativo: aviso y error:15, sin "Bad GCode"
        const auto neg = h.send("$J=G91 Y-1 F100\n");
        QCOMPARE(neg.size(), 3);
        QVERIFY(neg[0].startsWith("[MSG:WARN: Simulador: Y=-1.000"));
        QCOMPARE(neg[1], QString("error:15"));
        // En Run: error:8 (notIdleOrJog, Settings.cpp:45-47)
        h.send("G0 X50\n");
        QCOMPARE(h.send("$J=G91 X1 F100\n"),
                 (QStringList{"error:8", "[MSG:ERR: Command requires idle state]"}));
        // G-code durante un jog: error:9
        h.advance(20000, 100);
        h.send("$J=G91 X5 F100\n");
        QCOMPARE(h.send("G0 X1\n").value(0), QString("error:9"));
    }

    // ----------------------------------------------------------- ! y ~

    void feedHoldStopsAndResumeFinishes() {
        // Protocol.cpp:837-874 y 1019-1070: Hold:1 mientras frena, Hold:0 detenido
        SimHarness h;
        h.send("G1 X100 F600\n");
        h.advance(3000, 50);
        h.send("!");
        QVERIFY(h.status().startsWith("<Hold:1|"));
        h.advance(1000, 50);
        QVERIFY(h.status().startsWith("<Hold:0|"));
        const double stoppedAt = h.sim->machinePosition()[0];
        QVERIFY(stoppedAt > 20.0 && stoppedAt < 100.0);
        h.advance(2000, 100);
        QVERIFY(nearStep(h.sim->machinePosition()[0], stoppedAt));  // quieto

        h.send("~");
        QVERIFY(h.status().startsWith("<Run|"));
        h.advance(20000, 100);
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Idle);
        QVERIFY(nearStep(h.sim->machinePosition()[0], 100.0));
    }

    void feedHoldInIdleGivesHold0() {
        SimHarness h;
        h.send("!");
        QVERIFY(h.status().startsWith("<Hold:0|"));
        h.send("~");
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Idle);
    }

    void feedHoldCancelsAJog() {
        // En Jog, "!" cancela (Protocol.cpp:867-869): frena, vacía y Idle
        SimHarness h;
        h.send("$J=G90 X50 F600\n");
        h.send("$J=G90 X80 F600\n");
        h.advance(2000, 50);
        h.send("!");
        QVERIFY(h.status().startsWith("<Jog|"));
        h.advance(2000, 50);
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Idle);
        QCOMPARE(h.sim->plannerBlocks(), 0);
        QVERIFY(h.sim->machinePosition()[0] < 50.0);
    }

    void jogCancelCharacterOnlyInJog() {
        SimHarness h;
        h.send("$J=G90 X50 F600\n");
        h.advance(1000, 50);
        h.send(kJogCancel);
        h.advance(2000, 50);
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Idle);
        QVERIFY(h.sim->machinePosition()[0] < 50.0);
        // En Run no hace nada (RealtimeCmd.cpp:28-31)
        h.send("G0 X60\n");
        h.send(kJogCancel);
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Cycle);
    }

    void feedHoldDuringHomingIsIgnored() {
        SimHarness h;
        h.send("$H\n");
        h.advance(500, 50);
        QCOMPARE(h.send("!"),
                 QStringList{"[MSG:INFO: Feedhold ignored while homing; use Reset instead]"});
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Homing);
    }

    // ------------------------------------------------------------- Ctrl-X

    void resetInHomeGivesAlarm6AndNoOk() {
        // Protocol.cpp:1458-1459; el ok de $H no llega (Protocol.cpp:567-571)
        SimHarness h;
        h.send("$H\n");
        h.advance(1000, 50);
        QCOMPARE(h.send(kReset), alarmLines(6, "Homing Fail Reset") + resetTail());
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Alarm);
        QVERIFY(!h.advance(5000, 100).contains("ok"));
    }

    void resetInRunGivesAlarm3() {
        SimHarness h;
        h.send("G0 X100\n");
        h.advance(1500, 50);
        QCOMPARE(h.send(kReset), alarmLines(3, "Abort Cycle") + resetTail());
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Alarm);
        const double x = h.sim->machinePosition()[0];
        h.advance(3000, 100);
        QVERIFY(nearStep(h.sim->machinePosition()[0], x));  // en seco, no sigue
        QCOMPARE(h.sim->plannerBlocks(), 0);
    }

    void resetInJogGivesAlarm3() {
        SimHarness h;
        h.send("$J=G90 X50 F600\n");
        h.advance(1000, 50);
        QCOMPARE(h.send(kReset), alarmLines(3, "Abort Cycle") + resetTail());
    }

    void resetWhileHoldIsBrakingGivesAlarm3() {
        // executeHold todavía activo (Protocol.cpp:1460)
        SimHarness h;
        h.send("G1 X100 F600\n");
        h.advance(3000, 50);
        h.send("!");
        QVERIFY(h.status().startsWith("<Hold:1|"));
        QCOMPARE(h.send(kReset), alarmLines(3, "Abort Cycle") + resetTail());
    }

    void resetAfterHoldCompletedReturnsToIdle() {
        // Hold:0: executeHold ya es false (Protocol.cpp:1125) -> Idle, sin alarma
        SimHarness h;
        h.send("G1 X100 F600\n");
        h.advance(3000, 50);
        h.send("!");
        h.advance(2000, 50);
        QVERIFY(h.status().startsWith("<Hold:0|"));
        QCOMPARE(h.send(kReset), resetTail());
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Idle);
        QCOMPARE(h.sim->plannerBlocks(), 0);
    }

    void resetInAlarmStaysInAlarm() {
        SimHarness h;
        h.send("G0 X50\n");
        h.advance(500, 50);
        h.send(kReset);
        QCOMPARE(h.send(kReset), resetTail());
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Alarm);
    }

    void resetInIdleOnlyGreets() {
        SimHarness h;
        QCOMPARE(h.send(kReset), resetTail());
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Idle);
    }

    void resetDropsTheLineInProgressAndTheInput() {
        // Una línea esperando (M4 espera el movimiento) se pierde sin ok,
        // y lo que estaba en el búfer se descarta.
        SimHarness h;
        h.send("G0 X100\n");
        QVERIFY(h.send("M4 S10\nG21\n").isEmpty());
        QVERIFY(h.sim->isLineInProgress());
        h.send(kReset);
        QVERIFY(!h.sim->isLineInProgress());
        QCOMPARE(h.sim->rxBytesPending(), 0);
        QVERIFY(!h.advance(5000, 100).contains("ok"));
        QVERIFY(!h.sim->spindleOn());
    }

    void resetClearsTheParser() {
        // gc_init (GCode.cpp:64-75): el avance vuelve a cero
        SimHarness h;
        h.send("G1 X1 F600\n");
        h.advance(2000, 100);
        h.send(kReset);
        QCOMPARE(h.send("G1 X2\n").value(1), QString("error:22"));
    }

    // ----------------------------------------------------- M3 / M4 / M5

    void spindleChangeWaitsForMotion() {
        // GCode.cpp:1771-1782: M3/M4/M5 sincronizan si cambia el estado
        SimHarness h;
        h.send("G0 X30\n");
        QVERIFY(h.send("M4 S100\n").isEmpty());  // espera al movimiento
        const auto lines = h.advanceUntil("ok", 20000, 10);
        QVERIFY(lines.contains("ok"));
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Idle);
        QVERIFY(nearStep(h.sim->machinePosition()[0], 30.0));
        QVERIFY(h.sim->spindleOn());
        QVERIFY(h.status().contains("|FS:0,100"));

        // Mismo estado: no espera
        h.send("G0 X60\n");
        QCOMPARE(h.send("M4\n"), QStringList{"ok"});
        // M5 cambia el estado: espera
        QVERIFY(h.send("M5\n").isEmpty());
        QVERIFY(h.advanceUntil("ok", 20000, 10).contains("ok"));
        QVERIFY(!h.sim->spindleOn());
    }

    void speedChangeWithSpindleOnWaitsUnlessLaserMotion() {
        // GCode.cpp:1709-1718
        SimHarness h;
        h.send("M6 T100\n");
        h.advance(100, 10);
        h.send("M4 S100\n");
        h.send("G1 X40 F600\n");
        QVERIFY(h.send("S200\n").isEmpty());  // sin movimiento: espera
        QVERIFY(h.advanceUntil("ok", 20000, 10).contains("ok"));
        // En modo láser, un G1 con S nuevo no espera
        h.send("G1 X50 F600\n");
        QCOMPARE(h.send("G1 X60 S300\n"), QStringList{"ok"});
    }

    void spindleReportShowsDirection() {
        SimHarness h;
        h.send("M3 S50\n");
        h.status();
        const QString report = h.status();  // el siguiente trae Ov y A
        QVERIFY2(report.contains("|Ov:100,100,100|A:S"), qPrintable(report));
    }

    // ------------------------------------------------------------- M6

    void m6T100IsAcceptedWithTheVirtualLaser() {
        // ToolSpindle.cpp:250-270: mide el sensor 50 ms después y enruta
        SimHarness h;
        QCOMPARE(h.send("M6 T100\n"), QStringList{"[MSG:INFO: Current T:-1 Selected T:100]"});
        const auto lines = h.advance(60, 10);
        QCOMPARE(lines, (QStringList{"[MSG:INFO: ToolPWM mode: laser]", "ok"}));
        QCOMPARE(h.sim->toolMode(), VirtualFluidNC::ToolMode::Laser);
        QCOMPARE(h.sim->currentTool(), 100);
        // Misma herramienta: no hace nada
        QCOMPARE(h.send("M6 T100\n"), QStringList{"ok"});
    }

    void m6T100WithoutSensorGivesAlarm17AfterOk() {
        // Sensor que no responde (como el robot hoy): rechazo, ok y luego ALARM:17
        SimHarness h([](FluidConfig&, VirtualFluidNC::Options& o) {
            o.laserSensor = VirtualFluidNC::LaserSensor::NotResponding;
        });
        h.send("M6 T100\n");
        const auto lines = h.advance(60, 10);
        const QStringList expected = QStringList{
            "[MSG:ERR: M6 T100 rechazado: el sensor INA219 'tool' no responde]", "ok"}
            + alarmLines(17, "GCode Error");
        QCOMPARE(lines, expected);
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Alarm);
        QCOMPARE(h.sim->toolMode(), VirtualFluidNC::ToolMode::None);
        QCOMPARE(h.sim->currentTool(), 0);
    }

    void m6LaserNotDetectedIsRejected() {
        SimHarness h([](FluidConfig&, VirtualFluidNC::Options& o) {
            o.laserSensor = VirtualFluidNC::LaserSensor::NoLaser;
        });
        h.send("M6 T100\n");
        const auto lines = h.advance(60, 10);
        QCOMPARE(lines.value(0),
                 QString("[MSG:ERR: M6 T100 rechazado: laser no detectado (0.000 A <= 0.030 A)]"));
        QVERIFY(lines.contains("ALARM:17"));
    }

    void m6WaitsForMotionToFinish() {
        SimHarness h;
        h.send("G0 X20\n");
        QVERIFY(h.send("M6 T100\n").isEmpty());
        const auto lines = h.advanceUntil("ok", 20000, 10);
        QVERIFY(lines.contains("[MSG:INFO: ToolPWM mode: laser]"));
        QVERIFY(nearStep(h.sim->machinePosition()[0], 20.0));
    }

    void alarmTurnsTheSpindleOff() {
        // off_on_alarm: true (Protocol.cpp:738-740)
        SimHarness h;
        h.send("M3 S500\n");
        QVERIFY(h.status().contains("|FS:0,500"));
        h.send("G0 X200\n");
        h.advanceUntil("ALARM:1", 30000, 10);
        QVERIFY(h.status().contains("|FS:0,0"));
    }
};

QTEST_GUILESS_MAIN(VirtualFluidNCCommandsTest)
#include "test_virtual_fluidnc_commands.moc"
