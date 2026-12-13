#include <QtTest/QtTest>
#include <cmath>
#include "../../src/communication/deterministic_comm.h"
#include "../../src/communication/fluid/fluid_protocol.h"
#include "../../src/communication/fluid/fluid_parser.h"
#include "../fakes/fake_fluidnc_transport.h"

class TestDeterministicComm : public QObject {
    Q_OBJECT

private slots:
    void motorCurrentsAreParsed();
    void motorCurrentsAreForwarded();
    void statusPollUsesNoNewline();
    void statusPollDoesNotAcknowledgeGCode();
    void acksArriveInFifoOrderById();
    void pumpNeverExceedsRxBufferLimit();
    void backgroundPollNeverAppearsInLoggingSignals();
    void transportDisconnectClearsInFlightQueue();
    void transportCanBeSwappedBeforeConnect();
    void statusReportSubstatesAreParsed();
    void unknownStatusIsNotIdle();
    void alarmCancelsQueuedLinesWithoutReset();
    void feedbackMessagesAreForwarded();
    void bannerMeansControllerRestarted();
    void discardUnansweredFreesTheWindow();
};

// Si se perdió un ok, las líneas sin respuesta ocupan la ventana para siempre
void TestDeterministicComm::discardUnansweredFreesTheWindow() {
    FakeFluidNCTransport transport;
    DeterministicComm comm(nullptr, &transport);
    QVERIFY(comm.connect("FAKE", 115200));
    for (int i = 0; i < 40; ++i) {
        comm.enqueueCommand(QString("G1 X%1 Y%1 Z%1 F500").arg(i), CommandType::GCODE);
    }
    QVERIFY(comm.queuedCount() > 0);
    const int sent = 40 - comm.queuedCount();
    const int rawBefore = transport.sentRaw().size();

    QCOMPARE(comm.discardUnanswered(), sent);
    QCOMPARE(comm.queuedCount(), 0);
    QCOMPARE(transport.sentRaw().size(), rawBefore);   // no manda nada

    const QString longLine = "G1 X100.000 Y100.000 Z100.000 F1000.0 (" + QString(60, 'x') + ")";
    comm.enqueueCommand(longLine, CommandType::GCODE);
    QCOMPARE(comm.queuedCount(), 0);                   // la ventana está libre
    QCOMPARE(transport.sentRaw().last(), longLine + "\n");
}

// ALARM:n vacía lo que no salió y NO manda Ctrl-X
void TestDeterministicComm::alarmCancelsQueuedLinesWithoutReset() {
    FakeFluidNCTransport transport;
    DeterministicComm comm(nullptr, &transport);
    QVERIFY(comm.connect("FAKE", 115200));
    QSignalSpy alarmSpy(comm.getEvents(), &CommEvents::alarmRaised);

    for (int i = 0; i < 40; ++i) {
        comm.enqueueCommand(QString("G1 X%1 Y%1 Z%1 F500").arg(i), CommandType::GCODE);
    }
    QVERIFY(comm.queuedCount() > 0);   // el búfer de 127 bytes no deja salir todo
    const int sentBefore = transport.sentRaw().size();

    transport.emitFrame("ALARM:1");
    QCOMPARE(alarmSpy.size(), 1);
    QCOMPARE(alarmSpy.first().at(0).toInt(), 1);
    QCOMPARE(comm.queuedCount(), 0);

    QTest::qWait(50);   // llegan los ok de lo que ya estaba en vuelo
    QCOMPARE(transport.sentRaw().size(), sentBefore);
    QVERIFY(!transport.sentRaw().contains(QString(QChar(0x18))));
}

void TestDeterministicComm::feedbackMessagesAreForwarded() {
    FakeFluidNCTransport transport;
    DeterministicComm comm(nullptr, &transport);
    QVERIFY(comm.connect("FAKE", 115200));
    QSignalSpy msgSpy(comm.getEvents(), &CommEvents::feedbackMessage);

    transport.emitFrame("[MSG:Homed:Z]");
    transport.emitFrame("[MSG:INFO: ALARM: Hard Limit]");
    QCOMPARE(msgSpy.size(), 2);
    QCOMPARE(msgSpy.at(0).at(0).toString(), QString("Homed:Z"));
}

void TestDeterministicComm::bannerMeansControllerRestarted() {
    FakeFluidNCTransport transport;
    DeterministicComm comm(nullptr, &transport);
    QVERIFY(comm.connect("FAKE", 115200));
    QSignalSpy restartSpy(comm.getEvents(), &CommEvents::controllerRestarted);

    transport.emitFrame("Grbl 3.9 [FluidNC v3.9.1 (wifi) '$' for help]");
    QCOMPARE(restartSpy.size(), 1);
}

// FluidNC manda "Hold:0" (frenando) o "Door:1": antes caían en IDLE
void TestDeterministicComm::statusReportSubstatesAreParsed() {
    FakeFluidNCTransport transport;
    DeterministicComm comm(nullptr, &transport);
    QVERIFY(comm.connect("FAKE", 115200));
    QSignalSpy stateSpy(comm.getEvents(), &CommEvents::robotStateChanged);

    transport.emitFrame("<Hold:0|MPos:10.000,20.000,30.000|FS:0,0>");
    transport.emitFrame("<Door:1|MPos:10.000,20.000,30.000|FS:0,0>");
    transport.emitFrame("<Jog|MPos:10.000,20.000,30.000|FS:500,0>");
    transport.emitFrame("<Idle|MPos:10.000,20.000,30.000|FS:0,0>");

    QCOMPARE(stateSpy.size(), 4);
    QCOMPARE(stateSpy.at(0).at(0).value<RobotState>(), RobotState::HOLD);
    QCOMPARE(stateSpy.at(1).at(0).value<RobotState>(), RobotState::DOOR);
    QCOMPARE(stateSpy.at(2).at(0).value<RobotState>(), RobotState::JOG);
    QCOMPARE(stateSpy.at(3).at(0).value<RobotState>(), RobotState::IDLE);
}

void TestDeterministicComm::unknownStatusIsNotIdle() {
    QCOMPARE(FluidParser::parseRobotState("Tool"), RobotState::UNKNOWN);
    QCOMPARE(FluidParser::parseRobotState(""), RobotState::UNKNOWN);
    QCOMPARE(FluidParser::parseRobotState("Hold:1"), RobotState::HOLD);
}

void TestDeterministicComm::statusPollUsesNoNewline() {
    FakeFluidNCTransport transport;
    DeterministicComm comm(nullptr, &transport);
    QVERIFY(comm.connect("FAKE", 115200));

    QVERIFY(comm.sendRealtime(FluidProtocol::STATUS_REQUEST, CommandType::STATUS_REQUEST, /*silent=*/true));

    QCOMPARE(transport.sentRaw().size(), 1);
    QCOMPARE(transport.sentRaw().first(), QString("?"));
}

void TestDeterministicComm::statusPollDoesNotAcknowledgeGCode() {
    FakeFluidNCTransport transport;
    DeterministicComm comm(nullptr, &transport);
    QVERIFY(comm.connect("FAKE", 115200));

    QSignalSpy ackSpy(comm.getEvents(), &CommEvents::lineAcknowledged);

    int id = comm.enqueueCommand("G1 X10 F500", CommandType::GCODE);
    QVERIFY(id >= 0);

    // Simula el poll de estado disparándose en medio del envío, como el
    // QTimer real cada 250ms.
    comm.sendRealtime(FluidProtocol::STATUS_REQUEST, CommandType::STATUS_REQUEST, /*silent=*/true);

    QVERIFY(ackSpy.wait(1000));
    QCOMPARE(ackSpy.count(), 1);
    QList<QVariant> ack = ackSpy.takeFirst();
    QCOMPARE(ack.at(0).toInt(), id);
    QCOMPARE(ack.at(1).value<CommandType>(), CommandType::GCODE);
    QCOMPARE(ack.at(2).toBool(), true);
}

void TestDeterministicComm::acksArriveInFifoOrderById() {
    FakeFluidNCTransport transport;
    DeterministicComm comm(nullptr, &transport);
    QVERIFY(comm.connect("FAKE", 115200));

    QSignalSpy ackSpy(comm.getEvents(), &CommEvents::lineAcknowledged);

    int id1 = comm.enqueueCommand("G1 X10 F500", CommandType::GCODE);
    int id2 = comm.enqueueCommand("G1 Y10 F500", CommandType::GCODE);
    int id3 = comm.enqueueCommand("G1 Z10 F500", CommandType::GCODE);

    while (ackSpy.count() < 3) {
        QVERIFY(ackSpy.wait(1000));
    }

    QCOMPARE(ackSpy.at(0).at(0).toInt(), id1);
    QCOMPARE(ackSpy.at(1).at(0).toInt(), id2);
    QCOMPARE(ackSpy.at(2).at(0).toInt(), id3);
}

void TestDeterministicComm::pumpNeverExceedsRxBufferLimit() {
    FakeFluidNCTransport transport;
    DeterministicComm comm(nullptr, &transport);
    QVERIFY(comm.connect("FAKE", 115200));

    QSignalSpy ackSpy(comm.getEvents(), &CommEvents::lineAcknowledged);

    const int lineCount = 40;
    for (int i = 0; i < lineCount; ++i) {
        comm.enqueueCommand(QString("G1 X%1 Y%2 Z%3 F500").arg(i).arg(i).arg(i), CommandType::GCODE);
    }

    while (ackSpy.count() < lineCount) {
        QVERIFY(ackSpy.wait(2000));
    }

    QVERIFY(transport.maxBytesInFlightSeen() <= 127);
}

void TestDeterministicComm::backgroundPollNeverAppearsInLoggingSignals() {
    FakeFluidNCTransport transport;
    DeterministicComm comm(nullptr, &transport);
    QVERIFY(comm.connect("FAKE", 115200)); // arranca el QTimer interno de 250ms

    QSignalSpy sentSpy(&comm, &DeterministicComm::commandSent);
    QSignalSpy responseSpy(&comm, &DeterministicComm::responseReceived);

    QTest::qWait(600); // deja pasar >2 ciclos del poll de 250ms

    QCOMPARE(sentSpy.count(), 0);
    QCOMPARE(responseSpy.count(), 0);
}

void TestDeterministicComm::transportDisconnectClearsInFlightQueue() {
    FakeFluidNCTransport transport;
    DeterministicComm comm(nullptr, &transport);
    QVERIFY(comm.connect("FAKE", 115200));

    int oldId = comm.enqueueCommand("G1 X10 F500", CommandType::GCODE);
    QVERIFY(oldId >= 0);

    QSignalSpy commStateSpy(comm.getEvents(), &CommEvents::commStateChanged);

    // Simula una desconexión espontánea del transporte (p.ej. USB desenchufado),
    // sin pasar por DeterministicComm::disconnect().
    transport.disconnect();

    QCOMPARE(commStateSpy.count(), 1);
    QCOMPARE(comm.getState(), CommState::DISCONNECTED);

    // Reconectar y encolar una línea nueva no debe arrastrar ningún ack mal
    // atribuido de la línea vieja descartada.
    QSignalSpy ackSpy(comm.getEvents(), &CommEvents::lineAcknowledged);
    QVERIFY(comm.connect("FAKE", 115200));
    int newId = comm.enqueueCommand("G1 Y10 F500", CommandType::GCODE);
    QVERIFY(newId >= 0);

    QVERIFY(ackSpy.wait(1000));
    QCOMPARE(ackSpy.count(), 1);
    QCOMPARE(ackSpy.first().at(0).toInt(), newId);
}

void TestDeterministicComm::transportCanBeSwappedBeforeConnect() {
    FakeFluidNCTransport transport1;
    FakeFluidNCTransport transport2;
    DeterministicComm comm(nullptr, &transport1);

    comm.setTransport(&transport2);
    QVERIFY(comm.connect("FAKE", 115200));

    QVERIFY(transport2.isConnected());
    QVERIFY(!transport1.isConnected());

    comm.enqueueCommand("G1 X10 F500", CommandType::GCODE);
    QCOMPARE(transport1.sentRaw().size(), 0);
    QVERIFY(transport2.sentRaw().size() >= 1);
}

QTEST_GUILESS_MAIN(TestDeterministicComm)
void TestDeterministicComm::motorCurrentsAreParsed() {
    // Formato real de la placa: X, Y, Z con lectura; tool (láser) sin responder
    QList<double> amps;
    QVERIFY(FluidParser::parseMotorCurrents(
        "<Idle|MPos:0.000,0.000,0.000|FS:0,0|Imot:-0.18,0.51,1.2,,>", amps));
    QCOMPARE(amps.size(), 3);
    QCOMPARE(amps[0], -0.18);
    QCOMPARE(amps[1], 0.51);
    QCOMPARE(amps[2], 1.2);

    // Un sensor sin lectura en medio queda como NaN
    QVERIFY(FluidParser::parseMotorCurrents("<Idle|Imot:0.10,,0.30,0.05,>", amps));
    QCOMPARE(amps.size(), 4);
    QVERIFY(std::isnan(amps[1]));
    QCOMPARE(amps[3], 0.05);

    // Sin Imot (placa sin INA219 o report_status: false)
    QVERIFY(!FluidParser::parseMotorCurrents("<Idle|MPos:0.000,0.000,0.000|FS:0,0>", amps));

    QList<double> volts;
    QVERIFY(FluidParser::parseMotorVoltages("<Idle|Imot:0.1,,,,|Vmot:12.05,11.98,,,>", volts));
    QCOMPARE(volts, (QList<double>{12.05, 11.98}));
}

void TestDeterministicComm::motorCurrentsAreForwarded() {
    FakeFluidNCTransport transport;
    DeterministicComm comm(nullptr, &transport);
    QVERIFY(comm.connect("FAKE", 115200));
    QSignalSpy spy(comm.getEvents(), &CommEvents::motorCurrentsUpdated);

    transport.emitFrame("<Idle|MPos:1.000,2.000,3.000|FS:0,0|Imot:0.20,0.40,0.60,,|Vmot:12.10,12.08,12.11,,>");
    QCOMPARE(spy.size(), 1);
    const auto amps = spy.at(0).at(0).value<QList<double>>();
    QCOMPARE(amps, (QList<double>{0.20, 0.40, 0.60}));
    const auto volts = spy.at(0).at(1).value<QList<double>>();
    QCOMPARE(volts, (QList<double>{12.10, 12.08, 12.11}));

    // Firmware viejo: Imot sin Vmot sigue funcionando
    transport.emitFrame("<Idle|MPos:1.000,2.000,3.000|FS:0,0|Imot:0.20,,,,>");
    QCOMPARE(spy.size(), 2);
    QVERIFY(spy.at(1).at(1).value<QList<double>>().isEmpty());

    transport.emitFrame("<Idle|MPos:1.000,2.000,3.000|FS:0,0>");
    QCOMPARE(spy.size(), 2);   // sin Imot no se emite nada
}

#include "test_deterministic_comm.moc"
