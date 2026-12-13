// Prueba "sin puertos": la sesión sobre el FluidNC simulado recorre JOG,
// homing y un trabajo, y en ningún momento existe un QSerialPort, un
// QAbstractSocket, un SerialTransport ni un TcpTransport. connectSerial y
// connectWifi se rechazan sin cambiar el transporte.
#include "sim_session_harness.h"

class SimSessionNoPortsTest : public QObject {
    Q_OBJECT

private slots:
    void wholeFlowOpensNoPorts() {
        SimSession s;
        ITransport* const transport = s.backend->getComm()->transport();
        QCOMPARE(transport, static_cast<ITransport*>(s.sim));
        QVERIFY(s.noPorts());

        // Serial y WiFi: rechazados, el transporte no cambia
        QVERIFY(!s.session->connectSerial("COM3", 115200));
        QVERIFY(!s.session->connectWifi("192.168.4.1", 23));
        QCOMPARE(s.backend->getComm()->transport(), transport);
        QVERIFY(!s.session->isConnected());
        QVERIFY(s.noPorts());

        QVERIFY(s.connect());
        QVERIFY(s.noPorts());

        // JOG
        s.session->jogJoint(1, 10.0, 500.0);
        QVERIFY(s.runUntil([&] { return !s.session->isMoving(); }));
        // Y: 142.22 pasos/grado, queda hasta medio paso (~0.0035) del pedido
        QVERIFY(std::abs(s.session->position().j2 - 10.0) <= 0.006);
        QVERIFY(s.noPorts());

        // Homing
        QVERIFY(s.home());
        QVERIFY(s.noPorts());

        // Trabajo
        QVERIFY(s.session->executeToolpath(s.square()));
        QVERIFY(s.runUntil([&] { return !s.session->isJobRunning(); }, 600000));
        QVERIFY(s.noPorts());

        // Intentos tras conectar: tampoco cambian el transporte
        QVERIFY(!s.session->connectSerial("COM3", 115200));
        QVERIFY(!s.session->connectWifi("192.168.4.1", 23));
        QCOMPARE(s.backend->getComm()->transport(), transport);
        QVERIFY(s.session->isConnected());
        QCOMPARE(s.sim->rxOverflowCount(), 0);
        QVERIFY(s.noPorts());
    }
};

QTEST_MAIN(SimSessionNoPortsTest)
#include "test_sim_session_no_ports.moc"
