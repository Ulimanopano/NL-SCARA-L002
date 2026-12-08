// FluidNC simulado: protocolo (reportes de estado, ok/error y búfer).
// Cada caso cita el comportamiento del firmware (firmware/, solo lectura).
#include "virtual_fluidnc_fixture.h"

class VirtualFluidNCProtocolTest : public QObject {
    Q_OBJECT

private slots:
    void connectsWithoutPortsAndStartsIdleAtZero() {
        SimHarness h;
        QVERIFY(h.sim->isConnected());
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Idle);
        const Vec3 p = h.sim->machinePosition();
        QCOMPARE(p[0], 0.0);
        QCOMPARE(p[1], 0.0);
        QCOMPARE(p[2], 0.0);
    }

    void statusReportFormatAndRefreshCounters() {
        // Report.cpp:498-618 y Config.h:94-97: WCO en el primer reporte,
        // Ov en el siguiente, luego cada 10 reportes en reposo.
        SimHarness h;
        QCOMPARE(h.status(), QString("<Idle|MPos:0.000,0.000,0.000|FS:0,0|WCO:0.000,0.000,0.000>"));
        QCOMPARE(h.status(), QString("<Idle|MPos:0.000,0.000,0.000|FS:0,0|Ov:100,100,100>"));
        QCOMPARE(h.status(), QString("<Idle|MPos:0.000,0.000,0.000|FS:0,0>"));
        // Reportes 4 a 10 sin WCO; el 11 lo vuelve a traer
        for (int i = 4; i <= 10; ++i) QVERIFY(!h.status().contains("|WCO:"));
        QVERIFY(h.status().contains("|WCO:"));
    }

    void modalLinesAnswerOk() {
        SimHarness h;
        QCOMPARE(h.send("G21\n"), QStringList{"ok"});
        QCOMPARE(h.send("G90 G94\n"), QStringList{"ok"});
        QCOMPARE(h.send("G21 ; mm\n"), QStringList{"ok"});
        QCOMPARE(h.send("; Generated G-code for SCARA robot\n"), QStringList{"ok"});
        QCOMPARE(h.send("(comentario) G91\n"), QStringList{"ok"});
        // Línea vacía: también ok (ProcessSettings.cpp, execute_line)
        QCOMPARE(h.send("\n"), QStringList{"ok"});
    }

    void lineEndingsCrLfAndCrLf() {
        // Channel.cpp:192-222: CR, LF y CR-LF terminan una línea cada uno
        SimHarness h;
        QCOMPARE(h.send("G21\r\nG90\rG91\n"), (QStringList{"ok", "ok", "ok"}));
    }

    void unsupportedGcodeIsVerbose() {
        // ProcessSettings.cpp:1394-1396 y Channel.cpp:449-465 (verbose_errors: true)
        SimHarness h;
        QCOMPARE(h.send("G2 X1\n"), (QStringList{"[MSG:ERR: Bad GCode: G2 X1]", "error:20",
                                                 "[MSG:ERR: Unsupported GCode command]"}));
    }

    void unknownDollarCommandIsInvalidStatement() {
        SimHarness h;
        QCOMPARE(h.send("$NADA\n"),
                 (QStringList{"error:3", "[MSG:ERR: Invalid $ statement]"}));
    }

    void realtimeCharactersAreTakenOutOfTheLine() {
        // Un '?' en medio de una línea se atiende al llegar y no forma parte de ella
        SimHarness h;
        const auto lines = h.send("G9?0\n");
        QCOMPARE(lines.size(), 2);
        QVERIFY(lines[0].startsWith("<Idle|"));
        QCOMPARE(lines[1], QString("ok"));
    }

    void rxBufferWithinLimitHasNoOverflow() {
        SimHarness h;
        QString chunk;
        for (int i = 0; i < 25; ++i) chunk += "G21\n";  // 100 bytes
        const auto lines = h.send(chunk);
        QCOMPARE(lines.count("ok"), 25);
        QCOMPARE(h.sim->rxOverflowCount(), 0);
        QVERIFY(h.sim->maxRxBytesPending() <= 127);
    }

    void rxBufferOverflowIsRecordedAndExcessDropped() {
        // 127 es el límite de la app (deterministic_comm.h:104), no del firmware:
        // se registra y se descarta el exceso, sin inventar un error.
        SimHarness h;
        const QString longText(200, 'X');  // sin fin de línea: se queda pendiente
        const auto lines = h.send(longText);
        QVERIFY(lines.isEmpty());
        QCOMPARE(h.sim->rxOverflowCount(), 1);
        QCOMPARE(h.sim->rxBytesPending(), 127);
        QCOMPARE(h.sim->maxRxBytesPending(), 127);
    }

    void powerCycleSendsGreeting() {
        SimHarness h;
        h.received.clear();
        h.sim->powerCycle();
        QCOMPARE(h.received, (QStringList{"", VirtualFluidNC::greeting()}));
        QVERIFY(VirtualFluidNC::greeting().startsWith("Grbl "));
    }

    void disconnectedRefusesData() {
        SimHarness h;
        h.sim->disconnect();
        QVERIFY(!h.sim->isConnected());
        QVERIFY(!h.sim->sendData("?"));
    }
};

QTEST_GUILESS_MAIN(VirtualFluidNCProtocolTest)
#include "test_virtual_fluidnc_protocol.moc"
