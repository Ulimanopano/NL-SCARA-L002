#include <QtTest/QtTest>
#include <QTcpServer>
#include <QTcpSocket>
#include <QHostAddress>
#include "../../src/communication/transport/tcp_transport.h"

class TestTcpTransport : public QObject {
    Q_OBJECT

private slots:
    void connectsAndExchangesData();
    void emitsDisconnectedWhenPeerCloses();
};

void TestTcpTransport::connectsAndExchangesData() {
    QTcpServer server;
    QVERIFY(server.listen(QHostAddress::LocalHost));

    TcpTransport transport;
    QSignalSpy connectedSpy(&transport, &TcpTransport::connected);

    QVERIFY(transport.connect(server.serverAddress().toString(), server.serverPort()));
    QVERIFY(server.waitForNewConnection(1000));
    QCOMPARE(connectedSpy.count(), 1);
    QVERIFY(transport.isConnected());

    QTcpSocket* serverSide = server.nextPendingConnection();
    QVERIFY(serverSide != nullptr);

    QSignalSpy dataSpy(&transport, &TcpTransport::dataReceived);
    serverSide->write("ok\n");
    QVERIFY(dataSpy.wait(1000));
    QCOMPARE(dataSpy.first().first().toString(), QString("ok\n"));

    QVERIFY(transport.sendData("G1 X10\n"));
    QVERIFY(serverSide->waitForReadyRead(1000));
    QCOMPARE(QString::fromUtf8(serverSide->readAll()), QString("G1 X10\n"));
}

void TestTcpTransport::emitsDisconnectedWhenPeerCloses() {
    QTcpServer server;
    QVERIFY(server.listen(QHostAddress::LocalHost));

    TcpTransport transport;
    QVERIFY(transport.connect(server.serverAddress().toString(), server.serverPort()));
    QVERIFY(server.waitForNewConnection(1000));

    QTcpSocket* serverSide = server.nextPendingConnection();
    QSignalSpy disconnectedSpy(&transport, &TcpTransport::disconnected);

    serverSide->close();

    QVERIFY(disconnectedSpy.wait(1000));
    QVERIFY(!transport.isConnected());
}

QTEST_GUILESS_MAIN(TestTcpTransport)
#include "test_tcp_transport.moc"
