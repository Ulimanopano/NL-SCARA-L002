#include <QtTest/QtTest>
#include <QTemporaryFile>
#include "../../src/execution/gcode/gcode_streamer.h"
#include "../fakes/fake_robot_backend.h"

class TestGCodeStreamer : public QObject {
    Q_OBJECT

private slots:
    void jobOfNLinesEmitsNProgressEventsAndCompletes();
    void unrecognizedGcodeLinesAreNotDroppedByParser();
    void failedLineStopsTheJobWithError();
    void disconnectMidJobAbortsWithError();
    void stopSendsResetButAbortDoesNot();
    void outOfLimitsJobIsRejectedWithoutSendingAnything();
    void loadingWhileRunningIsRejected();
};

void TestGCodeStreamer::jobOfNLinesEmitsNProgressEventsAndCompletes() {
    QTemporaryFile file;
    QVERIFY(file.open());
    file.write("G1 X10 F500\nG1 Y10 F500\nG1 Z10 F500\n");
    file.close();

    FakeRobotBackend robot;
    GCodeStreamer streamer;
    streamer.setRobotBackend(&robot);
    QVERIFY(streamer.loadFile(file.fileName()));
    QCOMPARE(streamer.getTotalLines(), 3);

    QSignalSpy progressSpy(&streamer, &GCodeStreamer::progressChanged);
    QSignalSpy completedSpy(&streamer, &GCodeStreamer::completed);

    streamer.start();
    QCOMPARE(robot.sentLines().size(), 3); // las 3 líneas se encolaron de una vez

    robot.acknowledge(0, CommandType::GCODE, true);
    robot.acknowledge(1, CommandType::GCODE, true);
    robot.acknowledge(2, CommandType::GCODE, true);

    QCOMPARE(progressSpy.count(), 3);
    QCOMPARE(completedSpy.count(), 1);
    QVERIFY(!streamer.isRunning());
}

void TestGCodeStreamer::unrecognizedGcodeLinesAreNotDroppedByParser() {
    QTemporaryFile file;
    QVERIFY(file.open());
    file.write("G1 X10 F500\nA10 B20\nT1\nS1000\n; comentario\n(otro comentario)\n");
    file.close();

    FakeRobotBackend robot;
    GCodeStreamer streamer;
    streamer.setRobotBackend(&robot);
    QVERIFY(streamer.loadFile(file.fileName()));

    // 4 líneas de comando válidas; las 2 líneas de comentario se descartan.
    QCOMPARE(streamer.getTotalLines(), 4);
}

void TestGCodeStreamer::failedLineStopsTheJobWithError() {
    QTemporaryFile file;
    QVERIFY(file.open());
    file.write("G1 X10 F500\nG1 Y10 F500\n");
    file.close();

    FakeRobotBackend robot;
    GCodeStreamer streamer;
    streamer.setRobotBackend(&robot);
    QVERIFY(streamer.loadFile(file.fileName()));

    QSignalSpy errorSpy(&streamer, &GCodeStreamer::errorOccurred);

    streamer.start();
    robot.acknowledge(0, CommandType::GCODE, false);

    QCOMPARE(errorSpy.count(), 1);
    QVERIFY(!streamer.isRunning());
    // Sin reset: el error: puede venir de una alarma; solo se vacía la cola local
    QCOMPARE(robot.stopCalls(), 0);
    QCOMPARE(robot.cancelQueuedCalls(), 1);
}

void TestGCodeStreamer::disconnectMidJobAbortsWithError() {
    QTemporaryFile file;
    QVERIFY(file.open());
    file.write("G1 X10 F500\nG1 Y10 F500\nG1 Z10 F500\n");
    file.close();

    FakeRobotBackend robot;
    GCodeStreamer streamer;
    streamer.setRobotBackend(&robot);
    QVERIFY(streamer.loadFile(file.fileName()));

    QSignalSpy errorSpy(&streamer, &GCodeStreamer::errorOccurred);

    streamer.start();
    robot.acknowledge(0, CommandType::GCODE, true); // primera línea confirmada, job sigue en curso

    robot.simulateDisconnect();

    QCOMPARE(errorSpy.count(), 1);
    QVERIFY(!streamer.isRunning());
    QCOMPARE(robot.stopCalls(), 0);
}

// stop() es el PARO del usuario (envía reset); abort() nunca envía nada
void TestGCodeStreamer::stopSendsResetButAbortDoesNot() {
    QTemporaryFile file;
    QVERIFY(file.open());
    file.write("G1 X10 F500\nG1 Y10 F500\n");
    file.close();

    FakeRobotBackend robot;
    {
        GCodeStreamer streamer;
        streamer.setRobotBackend(&robot);
        QVERIFY(streamer.loadFile(file.fileName()));
        QVERIFY(streamer.start());
        QSignalSpy errorSpy(&streamer, &GCodeStreamer::errorOccurred);
        streamer.abort("alarma");
        QVERIFY(!streamer.isRunning());
        QCOMPARE(errorSpy.count(), 1);
        QCOMPARE(robot.stopCalls(), 0);
        QCOMPARE(robot.cancelQueuedCalls(), 1);

        QVERIFY(streamer.loadFile(file.fileName()));
        QVERIFY(streamer.start());
        streamer.stop();
        QCOMPARE(robot.stopCalls(), 1);

        QVERIFY(streamer.loadFile(file.fileName()));
        QVERIFY(streamer.start());
    }
    // Destruirlo con un trabajo en curso tampoco envía reset
    QCOMPARE(robot.stopCalls(), 1);
}

void TestGCodeStreamer::outOfLimitsJobIsRejectedWithoutSendingAnything() {
    QTemporaryFile file;
    QVERIFY(file.open());
    file.write("G1 X10 F500\nG1 X999 F500\n");
    file.close();

    FakeRobotBackend robot;
    GCodeStreamer streamer;
    streamer.setRobotBackend(&robot);
    QVERIFY(streamer.loadFile(file.fileName()));

    QSignalSpy errorSpy(&streamer, &GCodeStreamer::errorOccurred);

    QVERIFY(!streamer.start());
    QCOMPARE(robot.sentLines().size(), 0);
    QCOMPARE(errorSpy.count(), 1);
    QVERIFY(!streamer.isRunning());
}

void TestGCodeStreamer::loadingWhileRunningIsRejected() {
    QTemporaryFile file;
    QVERIFY(file.open());
    file.write("G1 X10 F500\n");
    file.close();

    FakeRobotBackend robot;
    GCodeStreamer streamer;
    streamer.setRobotBackend(&robot);
    QVERIFY(streamer.loadFile(file.fileName()));
    QVERIFY(streamer.start());

    QVERIFY(!streamer.loadFile(file.fileName()));
    QVERIFY(streamer.isRunning());
}

QTEST_GUILESS_MAIN(TestGCodeStreamer)
#include "test_gcode_streamer.moc"
