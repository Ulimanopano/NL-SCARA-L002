// RobotSession con un backend FALSO: no se abre ningún puerto ni se manda nada
// a un robot. Los reportes de FluidNC (Idle/Run/Jog...) se simulan.
#include <QDir>
#include <QtTest>
#include <memory>
#include "app/robot_session.h"
#include "app/laser_filter.h"
#include "cam/core/toolpath.h"
#include "motion/path_planner.h"
#include "motion/scara_kinematics.h"
#include "motion/robot_spec.h"
#include "simulation/simulation_controller.h"
#include "../fakes/fake_robot_backend.h"
#include <QSignalSpy>

class RobotSessionTest : public QObject {
    Q_OBJECT

    std::unique_ptr<FakeRobotBackend> backend_;
    std::unique_ptr<RobotSession> session_;

    // Robot "conectado" que ya mandó su primer reporte en reposo
    void connectIdle() {
        backend_->setCommState(CommState::CONNECTED);
        backend_->reportStatus(RobotState::IDLE, 100.0, 200.0, 50.0);
    }

    // Conectado, quieto y con homing completo confirmado por FluidNC
    void connectHomed() {
        connectIdle();
        backend_->reportHomed("XYZ");
        QVERIFY(session_->isHomed());
    }

    // Avisos de la sesión, título + texto, en una sola lista
    static QStringList warningTexts(const QSignalSpy& spy) {
        QStringList texts;
        for (const auto& args : spy) texts << args.at(0).toString() + " | " + args.at(1).toString();
        return texts;
    }

private slots:
    void init() {
        backend_ = std::make_unique<FakeRobotBackend>(nullptr, CommState::DISCONNECTED);
        session_ = std::make_unique<RobotSession>(scara::RobotSpec{}, backend_.get());
    }

    void cleanup() {
        session_.reset();
        backend_.reset();
    }

    // ---------- Sin robot: solo el robot virtual ----------

    void virtualStartsStillAtHome() {
        QVERIFY(!session_->isConnected());
        QVERIFY(!session_->isMoving());
        QVERIFY(session_->jogBlocker().isEmpty());
        QCOMPARE(session_->motionText(), QString("Quieto"));
        QVERIFY(!session_->positionIsReal());
    }

    void virtualJogMovesOnlyTheSimulation() {
        session_->jogJoint(0, -10.0, 500.0);
        QVERIFY(session_->simulation()->is_playing());
        QVERIFY(session_->isMoving());
        QVERIFY(!session_->jogBlocker().isEmpty());
        QVERIFY(backend_->sentCommands().isEmpty());   // nada al robot
        QTRY_VERIFY_WITH_TIMEOUT(!session_->isMoving(), 5000);
    }

    // ---------- Con robot (falso): manda el estado de FluidNC ----------

    // Conectado pero sin reportes: no se sabe si se mueve, no se permite JOG
    void connectedWithoutReportIsNotStill() {
        backend_->setCommState(CommState::CONNECTED);
        QVERIFY(session_->isMoving());
        QVERIFY(!session_->jogBlocker().isEmpty());
        QCOMPARE(session_->motionText(), QString("Sin estado"));
    }

    void idleReportMeansStill() {
        connectIdle();
        QVERIFY(!session_->isMoving());
        QVERIFY(session_->jogBlocker().isEmpty());
        QCOMPARE(session_->motionText(), QString("Quieto"));
        QVERIFY(session_->positionIsReal());
        QCOMPARE(session_->position().j1, 100.0);
    }

    // El caso que faltaba: la simulación ya terminó pero FluidNC sigue moviendo
    void runOrJogReportMeansMoving_data() {
        QTest::addColumn<int>("state");
        QTest::addColumn<QString>("name");
        QTest::newRow("Run") << int(RobotState::RUN) << "Run";
        QTest::newRow("Jog") << int(RobotState::JOG) << "Jog";
        QTest::newRow("Home") << int(RobotState::HOME) << "Home";
    }
    void runOrJogReportMeansMoving() {
        QFETCH(int, state);
        QFETCH(QString, name);
        connectIdle();
        QSignalSpy motion(session_.get(), &RobotSession::motionChanged);

        backend_->reportStatus(static_cast<RobotState>(state), 101.0, 200.0, 50.0);

        QVERIFY(!session_->simulation()->is_playing());
        QVERIFY(session_->isMoving());
        QVERIFY2(session_->jogBlocker().contains(name), qPrintable(session_->jogBlocker()));
        QCOMPARE(session_->motionText(), "En movimiento · " + name);
        QCOMPARE(motion.size(), 1);   // la ventana se entera al momento

        backend_->reportStatus(RobotState::IDLE, 102.0, 200.0, 50.0);
        QVERIFY(!session_->isMoving());
        QVERIFY(session_->jogBlocker().isEmpty());
        QCOMPARE(motion.size(), 2);
    }

    // Un JOG mientras FluidNC reporta Run se rechaza y no se manda nada
    void jogRejectedWhileRobotRuns() {
        connectIdle();
        backend_->reportStatus(RobotState::RUN, 100.0, 200.0, 50.0);
        const int before = backend_->sentCommands().size();
        session_->jogJoint(0, -5.0, 500.0);
        session_->jogCartesian(1.0, 0.0, 0.0, 500.0);
        QCOMPARE(backend_->sentCommands().size(), before);
    }

    // Con Idle sí se manda el JOG; y mientras FluidNC reporta Jog no se manda otro
    void jogSentWhenIdleThenBlockedDuringJog() {
        connectIdle();
        session_->jogJoint(0, -5.0, 500.0);
        QCOMPARE(backend_->sentCommands().size(), 1);
        QVERIFY(backend_->sentCommands().first().startsWith("$J=G90 X95.000"));

        // Con robot no se anima nada: el JOG se ve en los reportes
        QVERIFY(!session_->simulation()->is_playing());
        backend_->reportStatus(RobotState::JOG, 97.0, 200.0, 50.0);
        QVERIFY(session_->isMoving());
        session_->jogJoint(0, -5.0, 500.0);
        QCOMPARE(backend_->sentCommands().size(), 1);

        backend_->reportStatus(RobotState::IDLE, 95.0, 200.0, 50.0);
        session_->jogJoint(0, -5.0, 500.0);
        QCOMPARE(backend_->sentCommands().size(), 2);
    }

    // ---------- Con robot: se envía y se espera el reporte (sin animar) ----------

    void connectedJogOnlySendsAndWaitsForReports() {
        connectIdle();
        session_->jogJoint(0, -5.0, 500.0);
        QCOMPARE(backend_->sentCommands().size(), 1);
        QVERIFY(!session_->simulation()->is_playing());
        // La posición sigue siendo la del último reporte
        QCOMPARE(session_->position().j1, 100.0);
        // Hasta que FluidNC lo confirme se trata como movimiento: no se manda otro
        QVERIFY(session_->isMoving());
        QVERIFY(session_->jogBlocker().contains("Esperando"));
        QCOMPARE(session_->motionText(), QString("En movimiento"));
        session_->jogJoint(0, -5.0, 500.0);
        QCOMPARE(backend_->sentCommands().size(), 1);

        // ok y luego un reporte (un JOG corto que ya terminó): queda quieto
        backend_->acknowledge(0, CommandType::JOG, true);
        QVERIFY(session_->isMoving());
        backend_->reportStatus(RobotState::IDLE, 95.0, 200.0, 50.0);
        QVERIFY(!session_->isMoving());
        QCOMPARE(session_->position().j1, 95.0);
    }

    void rejectedJogDoesNotStayPending() {
        connectIdle();
        session_->jogJoint(0, -5.0, 500.0);
        backend_->acknowledge(0, CommandType::JOG, false);   // error:N
        QVERIFY(!session_->isMoving());
        QVERIFY(session_->jogBlocker().isEmpty());
    }

    void pendingJogEndsWithAlarmOrStop() {
        connectIdle();
        session_->jogJoint(0, -5.0, 500.0);
        backend_->raiseAlarm(1);
        QVERIFY(!session_->jogBlocker().contains("Esperando"));

        backend_->reportStatus(RobotState::IDLE, 100.0, 200.0, 50.0);
        session_->jogJoint(0, -5.0, 500.0);
        session_->stopAll();
        QVERIFY(!session_->jogBlocker().contains("Esperando"));
    }

    void connectedHomingOnlySends() {
        connectIdle();
        session_->homeAll();
        QCOMPARE(backend_->sentCommands(), QStringList{"$H"});
        QVERIFY(!session_->simulation()->is_playing());
        QVERIFY(session_->isMoving());
        QCOMPARE(session_->position().j1, 100.0);
    }

    void connectedWorkPositionOnlySends() {
        connectHomed();
        session_->goToWorkPosition();
        QCOMPARE(backend_->sentCommands().size(), 1);
        QVERIFY(!session_->simulation()->is_playing());
    }

    void simulatingAJobIsRejectedWhileConnected() {
        connectIdle();
        QSignalSpy warnings(session_.get(), &RobotSession::warning);
        QVERIFY(!session_->simulateToolpath(Toolpath{}));
        QVERIFY(!session_->simulation()->is_playing());
        QCOMPARE(warnings.count(), 1);
    }

    void disconnectedHomingStillAnimates() {
        // Sin conexión el robot virtual se sigue animando
        session_->homeAll();
        QVERIFY(backend_->sentCommands().isEmpty());
        QVERIFY(session_->simulation()->is_playing());
        session_->stopAll();
    }

    // Robot físico: un reporte que la app no pidió (alguien movió el robot
    // desde otra terminal, o lo empujó un macro) mueve la posición igual
    void unrequestedReportMovesThePosition() {
        connectIdle();
        QSignalSpy changed(session_.get(), &RobotSession::positionChanged);
        backend_->reportStatus(RobotState::JOG, 120.0, 210.0, 60.0);
        QVERIFY(changed.count() >= 1);
        QVERIFY(session_->positionIsReal());
        QCOMPARE(session_->position().j1, 120.0);
        QCOMPARE(session_->position().j2, 210.0);
        QCOMPARE(session_->position().z, 60.0);
        QVERIFY(session_->isMoving());          // FluidNC dice Jog
        QVERIFY(backend_->sentCommands().isEmpty());
        QVERIFY(!session_->simulation()->is_playing());
    }

    // ---------- "Ir a" y Puntos (moveAlong) ----------

    scara::Plan lineTo(const scara::JointPos& from, const scara::CartPos& target) {
        return scara::PathPlanner(scara::RobotSpec{}).planLinearMove(from, target, 300.0);
    }

    void moveAlongWithoutRobotAnimates() {
        const scara::JointPos from = session_->position();
        const scara::Plan plan = scara::PathPlanner(scara::RobotSpec{})
                                     .planJointMove(from, {{100.0, 200.0, 50.0}}, 1000.0);
        QCOMPARE(session_->moveAlong(plan, "Ir a"), QString());
        QVERIFY(session_->simulation()->is_playing());
        QVERIFY(backend_->sentLines().isEmpty());
        session_->stopAll();
    }

    void moveAlongWithRobotNeedsHomingAndNoAlarm() {
        connectIdle();
        const scara::Plan plan = scara::PathPlanner(scara::RobotSpec{})
                                     .planJointMove({100.0, 200.0, 50.0}, {{110.0, 200.0, 50.0}}, 500.0);
        QVERIFY(session_->moveAlong(plan, "Ir a").contains("homing"));
        QVERIFY(backend_->sentLines().isEmpty());

        backend_->reportHomed("XYZ");
        backend_->reportStatus(RobotState::ALARM, 100.0, 200.0, 50.0);
        QVERIFY(session_->moveAlong(plan, "Ir a").contains("alarma"));
        QVERIFY(backend_->sentLines().isEmpty());
    }

    void moveAlongWithRobotSendsAShortProgramWithoutLaser() {
        connectHomed();
        const scara::JointPos from{100.0, 200.0, 50.0};
        const scara::CartPos start = scara::ScaraKinematics(scara::RobotSpec{}).forward(from);
        const scara::Plan plan = lineTo(from, {start.x + 20.0, start.y, start.z});
        QVERIFY(plan.ok());
        QCOMPARE(session_->moveAlong(plan, "Ir a (recta)"), QString());
        QVERIFY(!session_->simulation()->is_playing());   // no se anima: se envía
        QVERIFY(session_->isJobRunning());
        const QStringList sent = backend_->sentLines();
        QVERIFY2(sent.size() >= 4, qPrintable(sent.join(" | ")));
        QCOMPARE(sent.mid(0, 3), (QStringList{"G21", "G90", "M5"}));
        QVERIFY(sent[3].startsWith("G1 X"));
        for (const QString& line : sent) {
            QVERIFY2(!line.startsWith("M3") && !line.startsWith("M4") && !line.startsWith("M6"),
                     qPrintable(line));
        }
        session_->stopAll();
    }

    void moveAlongUsesALowFixedFeed() {
        // Aunque se pida 1000 °/min, cada G1 va a F200 (kFluidMoveFeed)
        connectHomed();
        const scara::Plan plan = scara::PathPlanner(scara::RobotSpec{})
                                     .planJointMove({100.0, 200.0, 50.0}, {{140.0, 250.0, 80.0}}, 1000.0);
        QCOMPARE(session_->moveAlong(plan, "Ir a"), QString());
        int g1 = 0;
        for (const QString& line : backend_->sentLines()) {
            if (!line.startsWith("G1")) continue;
            ++g1;
            QVERIFY2(line.endsWith(" F200"), qPrintable(line));
        }
        QVERIFY(g1 >= 1);
        session_->stopAll();
    }

    void moveAlongRejectsPointsOutsideTheBoardTravel() {
        // Placa con J1 hasta 150 (más corto que el perfil, 171): manda la placa
        connectHomed();
        session_->setBoardTravel("placa-corta", {0.0, 0.0, 0.0}, {150.0, 291.0, 170.0});
        QCOMPARE(session_->travelMax().j1, 150.0);
        QCOMPARE(session_->travelMax().j2, 291.0);
        const scara::Plan plan = scara::PathPlanner(scara::RobotSpec{})
                                     .planJointMove({100.0, 200.0, 50.0}, {{160.0, 200.0, 50.0}}, 500.0);
        QVERIFY(plan.ok());   // para el perfil sí se puede
        const QString reason = session_->moveAlong(plan, "Ir a");
        QVERIFY2(reason.contains("fuera del recorrido") && reason.contains("J1") &&
                     reason.contains("placa-corta"), qPrintable(reason));
        QVERIFY(backend_->sentLines().isEmpty());
        // Un trabajo con un punto fuera también se rechaza (el streamer valida igual)
        QVERIFY(!session_->executeGCode("G21\nG90\nG1 X160 Y200 Z50 F100\n"));
        QVERIFY(backend_->sentLines().isEmpty());
        // Una placa más amplia que el perfil no amplía nada
        session_->setBoardTravel("placa-larga", {-50.0, -50.0, -50.0}, {500.0, 500.0, 500.0});
        QCOMPARE(session_->travelMax().j1, 171.0);
        QCOMPARE(session_->travelMin().z, 0.0);
    }

    void moveAlongRejectedInHoldAlarmOrWithoutHoming() {
        const scara::Plan plan = scara::PathPlanner(scara::RobotSpec{})
                                     .planJointMove({100.0, 200.0, 50.0}, {{110.0, 200.0, 50.0}}, 500.0);
        connectIdle();
        QVERIFY(session_->moveAlong(plan, "Ir a").contains("homing completo"));
        backend_->reportHomed("XYZ");
        backend_->reportStatus(RobotState::HOLD, 100.0, 200.0, 50.0);
        QVERIFY(session_->moveAlong(plan, "Ir a").contains("pausa (Hold)"));
        backend_->reportStatus(RobotState::ALARM, 100.0, 200.0, 50.0);
        QVERIFY(session_->moveAlong(plan, "Ir a").contains("alarma"));
        QVERIFY(backend_->sentLines().isEmpty());
    }

    void moveAlongRefusesWhileMoving() {
        connectHomed();
        backend_->reportStatus(RobotState::JOG, 100.0, 200.0, 50.0);
        const scara::Plan plan = scara::PathPlanner(scara::RobotSpec{})
                                     .planJointMove({100.0, 200.0, 50.0}, {{110.0, 200.0, 50.0}}, 500.0);
        QVERIFY(!session_->moveAlong(plan, "Ir a").isEmpty());
        QVERIFY(backend_->sentLines().isEmpty());
    }

    void holdAndDoorBlockJog() {
        connectIdle();
        backend_->reportStatus(RobotState::HOLD, 100.0, 200.0, 50.0);
        QVERIFY(session_->isMoving());
        QVERIFY(session_->jogBlocker().contains("Hold"));
        backend_->reportStatus(RobotState::DOOR, 100.0, 200.0, 50.0);
        QVERIFY(session_->jogBlocker().contains("Door"));
        backend_->reportStatus(RobotState::UNKNOWN, 100.0, 200.0, 50.0);
        QVERIFY(session_->isMoving());
        QVERIFY(!session_->jogBlocker().isEmpty());
    }

    // En alarma los motores no se mueven: "Alarma", no "En movimiento"
    void alarmIsStillButFlagged() {
        connectIdle();
        backend_->reportStatus(RobotState::ALARM, 100.0, 200.0, 50.0);
        QVERIFY(!session_->isMoving());
        QVERIFY(session_->isAlarm());
        QCOMPARE(session_->motionText(), QString("Alarma"));
    }

    // Al desconectar se olvida el estado: vuelve el robot virtual quieto
    void disconnectForgetsRobotState() {
        connectIdle();
        backend_->reportStatus(RobotState::RUN, 100.0, 200.0, 50.0);
        backend_->setCommState(CommState::DISCONNECTED);
        QVERIFY(!session_->isMoving());
        QVERIFY(!session_->positionIsReal());
        // Al reconectar no se reutiliza el "Run" viejo ni un "Idle" viejo
        backend_->setCommState(CommState::CONNECTED);
        QVERIFY(!session_->hasRobotState());
        QVERIFY(session_->isMoving());
    }

    // ---------- Ejecutar y homing según el estado de FluidNC ----------

    void executeAcceptedWhenIdle() {
        connectHomed();
        QVERIFY(session_->executeGCode("G1 X100 Y200 Z50 F500"));
        QVERIFY(session_->isJobRunning());
        session_->stopAll();
    }

    // ---------- Sin láser: pruebas de motores ----------

    void laserFilterKeepsMotionAndRemovesLaser() {
        int removed = 0;
        const QString out = LaserFilter::strip(
            "G21\nM5 ; laser off\nM6 T100 ; laser tool\nG0 X10 Y20\nM4 S200\n"
            "G1 X11 Y21 F500 S150\n; comentario\nM3 S10\nM5\n", &removed);
        QCOMPARE(removed, 7);   // T100, M6, M4, S200, S150, M3, S10
        QCOMPARE(out, QString("G21\nM5 ; laser off\nG0 X10 Y20\nG1 X11 Y21 F500\n"
                              "; comentario\nM5\n"));
    }

    void laserDisabledSendsNoLaserCommands() {
        connectHomed();
        session_->setLaserEnabled(false);
        QVERIFY(session_->executeGCode(
            "G21\nG90\nM5\nM6 T100\nG1 X100 Y200 Z50 F500\nM4 S100\nG1 X101 Y200 Z50\nM5\n"));
        const QStringList sent = backend_->sentLines();
        QVERIFY(!sent.isEmpty());
        for (const QString& line : sent) {
            QVERIFY2(!line.contains(QRegularExpression("\\b(M0?[346]|S\\d|T\\d)")),
                     qPrintable(line));
        }
        session_->stopAll();
    }

    void jobLogSaysWhetherTheLaserGoes() {
        connectHomed();
        QSignalSpy logs(session_.get(), &RobotSession::logMessage);
        session_->setLaserEnabled(false);
        QVERIFY(session_->executeGCode("G21\nM6 T100\nM4 S100\nG1 X100 Y200 Z50 F500\nM5\n"));
        QString all;
        for (const auto& args : logs) all += args.at(0).toString() + "\n";
        QVERIFY2(all.contains("Trabajo SIN láser"), qPrintable(all));
        session_->stopAll();
    }

    void laserJobWarnsWhenTheLaserSensorSeesNoCurrent() {
        connectHomed();
        session_->setLaserEnabled(true);
        // X, Y, Z y el INA del láser en 0.00 A: FluidNC rechazaría M6 T100
        emit backend_->motorCurrentsUpdated({0.18, 0.51, 0.16, 0.00}, {12.1, 12.0, 12.1, 12.2});
        QSignalSpy logs(session_.get(), &RobotSession::logMessage);
        QVERIFY(session_->executeGCode("G21\nM6 T100\nM4 S100\nG1 X100 Y200 Z50 F500\nM5\n"));
        QString all;
        for (const auto& args : logs) all += args.at(0).toString() + "\n";
        QVERIFY2(all.contains("Trabajo CON láser"), qPrintable(all));
        QVERIFY2(all.contains("laser no detectado"), qPrintable(all));
        session_->stopAll();

        // Con el láser consumiendo (0.10 A) ya no hay aviso
        emit backend_->motorCurrentsUpdated({0.18, 0.51, 0.16, 0.10}, {});
        QSignalSpy logs2(session_.get(), &RobotSession::logMessage);
        QTRY_VERIFY(!session_->isJobRunning());
        backend_->reportStatus(RobotState::IDLE, 100.0, 200.0, 50.0);
        if (session_->executeGCode("G21\nM6 T100\nM4 S100\nG1 X100 Y200 Z50 F500\nM5\n")) {
            QString all2;
            for (const auto& args : logs2) all2 += args.at(0).toString() + "\n";
            QVERIFY2(!all2.contains("laser no detectado"), qPrintable(all2));
            session_->stopAll();
        }
    }

    // Trabajo CAM: cuadro de 10 mm, con la potencia en % y la Z de corte del panel
    static Toolpath square(double power_percent, double work_z) {
        Toolpath toolpath;
        toolpath.contours.push_back(Contour(
            {QPointF(-5, 195), QPointF(5, 195), QPointF(5, 205), QPointF(-5, 205)}, true));
        toolpath.feedrate = 300.0;
        toolpath.power_percent = power_percent;
        toolpath.work_z = work_z;
        return toolpath;
    }

    static QString lastProgram() {
        QFile file(QDir::temp().filePath("scara_control_studio_job.ngc"));
        return file.open(QIODevice::ReadOnly | QIODevice::Text) ? QString::fromUtf8(file.readAll())
                                                                 : QString();
    }

    void jobUsesThePowerPercentAndTheCutZ() {
        connectHomed();
        QSignalSpy why(session_.get(), &RobotSession::logMessage);
        const bool started = session_->executeToolpath(square(50.0, 1.5));
        QString all;
        for (const auto& args : why) all += args.at(0).toString() + "\n";
        QVERIFY2(started, qPrintable(all));
        const QString program = lastProgram();
        // 50 % = S500 (FluidNC: S1000 = 100 %), nunca más
        QVERIFY2(program.contains("M4 S500"), qPrintable(program.left(400)));
        QVERIFY(!program.contains(QRegularExpression("S(50[1-9]|5[1-9]\\d|[6-9]\\d\\d|\\d{4})")));
        // Corta a Z 1.5 (antes iba fijo a work_z del perfil, 3)
        QVERIFY2(program.contains(QRegularExpression("G1 [^\\n]*Z1\\.500")), qPrintable(program.left(600)));
        session_->stopAll();
    }

    void cutZOutsideTheZTravelIsRejected() {
        connectHomed();
        QVERIFY(!session_->executeToolpath(square(10.0, -5.0)));
        QVERIFY(backend_->sentLines().isEmpty());
    }

    void laserEnabledByDefaultKeepsLaserCommands() {
        connectHomed();
        QVERIFY(session_->laserEnabled());
        QVERIFY(session_->executeGCode("G21\nM4 S100\nG1 X100 Y200 Z50 F500\n"));
        QVERIFY(backend_->sentLines().join('\n').contains("M4 S100"));
        session_->stopAll();
    }

    void executeRejectedWhileRobotMayMove_data() {
        QTest::addColumn<int>("state");
        QTest::newRow("Run") << int(RobotState::RUN);
        QTest::newRow("Jog") << int(RobotState::JOG);
        QTest::newRow("Hold") << int(RobotState::HOLD);
        QTest::newRow("desconocido") << int(RobotState::UNKNOWN);
    }
    void executeRejectedWhileRobotMayMove() {
        QFETCH(int, state);
        connectIdle();
        backend_->reportStatus(static_cast<RobotState>(state), 100.0, 200.0, 50.0);
        QSignalSpy warnings(session_.get(), &RobotSession::warning);
        QVERIFY(!session_->executeGCode("G1 X100 Y200 Z50 F500"));
        QVERIFY(!session_->isJobRunning());
        QVERIFY(backend_->sentLines().isEmpty());
        QCOMPARE(warnings.size(), 1);
    }

    void executeRejectedInAlarm() {
        connectIdle();
        backend_->reportStatus(RobotState::ALARM, 100.0, 200.0, 50.0);
        QSignalSpy warnings(session_.get(), &RobotSession::warning);
        QVERIFY(!session_->executeGCode("G1 X100 Y200 Z50 F500"));
        QVERIFY(backend_->sentLines().isEmpty());
        QVERIFY(warnings.first().at(1).toString().contains("alarma"));
    }

    void homeAllRejectedWhileRobotMayMove() {
        connectIdle();
        backend_->reportStatus(RobotState::JOG, 100.0, 200.0, 50.0);
        session_->homeAll();
        QVERIFY(!backend_->sentCommands().contains("$H"));
        QVERIFY(!session_->simulation()->is_playing());
    }

    // En Alarm el homing es justamente la salida: se permite
    void homeAllAllowedInAlarm() {
        connectIdle();
        backend_->reportStatus(RobotState::ALARM, 100.0, 200.0, 50.0);
        session_->homeAll();
        QVERIFY(backend_->sentCommands().contains("$H"));
        session_->stopAll();
    }

    // ---------- Reportes que dejan de llegar ----------

    // Sin reportes durante más del plazo: "Sin estado", no quieto, todo bloqueado
    void staleStateIsNotStill() {
        session_->setReportTimeoutMs(200);
        connectIdle();
        QCOMPARE(session_->motionText(), QString("Quieto"));
        QSignalSpy motion(session_.get(), &RobotSession::motionChanged);

        // Nadie avisa: la revisión periódica de la sesión lo detecta sola
        QTRY_COMPARE_WITH_TIMEOUT(session_->motionText(), QString("Sin estado"), 2000);
        QVERIFY(motion.size() >= 1);
        QVERIFY(!session_->hasRobotState());
        QVERIFY(session_->isMoving());
        QVERIFY2(session_->jogBlocker().contains("No llegan reportes"),
                 qPrintable(session_->jogBlocker()));

        // JOG, homing completo, homing del codo y trabajos: rechazados sin enviar nada
        const int commands = backend_->sentCommands().size();
        session_->jogJoint(0, -5.0, 500.0);
        session_->homeAll();
        session_->homeElbow();
        QCOMPARE(backend_->sentCommands().size(), commands);
        QVERIFY(!session_->executeGCode("G1 X100 Y200 Z50 F500"));
        QVERIFY(backend_->sentLines().isEmpty());

        // PARO sigue funcionando
        session_->stopAll();
        QCOMPARE(backend_->stopCalls(), 1);

        // Vuelve un reporte: vuelve el estado
        backend_->reportStatus(RobotState::IDLE, 100.0, 200.0, 50.0);
        QCOMPARE(session_->motionText(), QString("Quieto"));
        QVERIFY(session_->jogBlocker().isEmpty());
    }

    // Una alarma vieja tampoco cuenta: sin reportes no se sabe nada
    void staleAlarmIsNotAlarm() {
        session_->setReportTimeoutMs(200);
        connectIdle();
        backend_->reportStatus(RobotState::ALARM, 100.0, 200.0, 50.0);
        QVERIFY(session_->isAlarm());
        QTRY_VERIFY_WITH_TIMEOUT(!session_->isAlarm(), 2000);
        QVERIFY(session_->isMoving());
    }

    void stopAvailableWhileRobotMoves() {
        connectIdle();
        backend_->reportStatus(RobotState::RUN, 100.0, 200.0, 50.0);
        session_->stopAll();
        QCOMPARE(backend_->stopCalls(), 1);
    }

    void stopSendsResetOnlyWhenConnected() {
        session_->stopAll();
        QCOMPARE(backend_->stopCalls(), 0);
        connectIdle();
        session_->stopAll();
        QCOMPARE(backend_->stopCalls(), 1);
    }

    // ---------- Homing confirmado ----------

    // FluidNC responde ok a $H aunque falle: manda el reporte posterior
    void homingOkFollowedByAlarmIsNotHomed() {
        connectIdle();
        QSignalSpy warnings(session_.get(), &RobotSession::warning);
        session_->homeAll();
        QVERIFY(backend_->sentCommands().contains("$H"));
        backend_->acknowledge(0, CommandType::HOME, true);   // ok de $H
        QVERIFY(!session_->isHomed());
        backend_->reportStatus(RobotState::ALARM, 100.0, 200.0, 50.0);
        QVERIFY(!session_->isHomed());
        QVERIFY(warningTexts(warnings).join('\n').contains("Homing fallido"));
        session_->stopAll();
    }

    // Solo [MSG:Homed:<ejes>] cuenta, y hacen falta X, Y y Z
    void homingNeedsHomedMessageForEveryAxis() {
        connectIdle();
        session_->homeAll();
        backend_->reportHomed("Z");
        backend_->reportHomed("Y");
        backend_->acknowledge(0, CommandType::HOME, true);
        backend_->reportStatus(RobotState::IDLE, 171.0, 291.0, 170.0);
        QCOMPARE(session_->homedAxes(), QString("YZ"));
        QVERIFY(!session_->isHomed());
        backend_->reportHomed("X");
        QCOMPARE(session_->homedAxes(), QString("XYZ"));
        QVERIFY(session_->isHomed());
        session_->stopAll();
    }

    // Una transición Home → Idle sin [MSG:Homed] no da homing
    void homeToIdleTransitionIsNotHoming() {
        connectIdle();
        backend_->reportStatus(RobotState::HOME, 100.0, 200.0, 50.0);
        backend_->reportStatus(RobotState::IDLE, 171.0, 291.0, 170.0);
        QVERIFY(!session_->isHomed());
        QVERIFY(session_->homedAxes().isEmpty());
    }

    // Tras $H o $HY la app no manda ningún $J por su cuenta
    void homingNeverMovesToWorkPositionByItself() {
        connectIdle();
        session_->homeAll();
        backend_->reportHomed("XYZ");
        backend_->acknowledge(0, CommandType::HOME, true);
        backend_->reportStatus(RobotState::IDLE, 171.0, 291.0, 170.0);
        QVERIFY(session_->isHomed());
        QCOMPARE(backend_->sentCommands(), QStringList{"$H"});

        // Con robot el homing no se anima
        QVERIFY(!session_->simulation()->is_playing());
        session_->homeElbow();
        QCOMPARE(backend_->sentCommands().last(), QString("$X"));
        backend_->acknowledge(1, CommandType::UNLOCK, true);
        QCOMPARE(backend_->sentCommands().last(), QString("$HY"));
        backend_->reportHomed("Y");
        backend_->acknowledge(2, CommandType::HOME, true);
        backend_->reportStatus(RobotState::IDLE, 171.0, 291.0, 170.0);
        QCOMPARE(backend_->sentCommands(), (QStringList{"$H", "$X", "$HY"}));
        QVERIFY(session_->isHomed());
        QVERIFY(!session_->isMoving());
    }

    // La posición de trabajo la pide el usuario, y solo con homing completo
    void workPositionOnlyOnRequestAndWithHoming() {
        connectIdle();
        session_->goToWorkPosition();
        QVERIFY(backend_->sentCommands().isEmpty());

        backend_->reportHomed("XYZ");
        session_->goToWorkPosition();
        QCOMPARE(backend_->sentCommands().size(), 1);
        QVERIFY2(backend_->sentCommands().first().startsWith("$J=G90 X85.000 Y145.000 Z85.000"),
                 qPrintable(backend_->sentCommands().first()));
        session_->stopAll();
    }

    void workPositionRejectedInAlarmAndDisconnected() {
        session_->goToWorkPosition();                       // sin conexión
        connectHomed();
        backend_->reportStatus(RobotState::ALARM, 100.0, 200.0, 50.0);
        backend_->reportHomed("XYZ");                       // aunque dijera Homed
        session_->goToWorkPosition();
        QVERIFY(backend_->sentCommands().isEmpty());
    }

    // ---------- Homing que se pierde ----------

    void homingClearedOnReconnect() {
        connectHomed();
        backend_->setCommState(CommState::DISCONNECTED);
        QVERIFY(!session_->isHomed());
        connectIdle();
        QVERIFY(!session_->isHomed());
    }

    void homingClearedOnAlarmAndRestart() {
        connectHomed();
        backend_->raiseAlarm(9);
        QVERIFY(!session_->isHomed());

        backend_->reportStatus(RobotState::IDLE, 100.0, 200.0, 50.0);
        backend_->reportHomed("XYZ");
        backend_->restartController();
        QVERIFY(!session_->isHomed());

        // Un reporte Alarm sin ALARM:n también lo borra
        backend_->reportHomed("XYZ");
        backend_->reportStatus(RobotState::ALARM, 100.0, 200.0, 50.0);
        QVERIFY(!session_->isHomed());
    }

    // PARO (reset) con movimiento pierde el homing; quieto no
    void resetClearsHomingOnlyWhileMoving() {
        connectHomed();
        session_->stopAll();
        QCOMPARE(backend_->stopCalls(), 1);
        QVERIFY(session_->isHomed());

        backend_->reportStatus(RobotState::JOG, 100.0, 200.0, 50.0);
        session_->stopAll();
        QVERIFY(!session_->isHomed());

        // Ctrl-X desde la terminal es el mismo PARO
        backend_->reportStatus(RobotState::RUN, 100.0, 200.0, 50.0);
        backend_->reportHomed("XYZ");
        session_->sendTerminalRealtime(QString(QChar(0x18)));
        QVERIFY(!session_->isHomed());
    }

    // Trabajos solo con homing completo
    void executeRequiresHoming() {
        connectIdle();
        backend_->reportHomed("XY");
        QSignalSpy warnings(session_.get(), &RobotSession::warning);
        QVERIFY(!session_->executeGCode("G1 X100 Y200 Z50 F500"));
        QVERIFY(backend_->sentLines().isEmpty());
        QVERIFY(warningTexts(warnings).join('\n').contains("homing completo"));
        backend_->reportHomed("Z");
        QVERIFY(session_->executeGCode("G1 X100 Y200 Z50 F500"));
        session_->stopAll();
    }

    // ---------- Alarmas ----------

    // ALARM:n cancela el trabajo SOLO en la app: nada de reset
    void alarmCancelsJobWithoutReset() {
        connectHomed();
        QVERIFY(session_->executeGCode("G1 X100 Y200 Z50 F500\nG1 X90 Y200 Z50 F500"));
        QSignalSpy warnings(session_.get(), &RobotSession::warning);
        backend_->raiseAlarm(1);
        QVERIFY(!session_->isJobRunning());
        QCOMPARE(backend_->stopCalls(), 0);
        QVERIFY(backend_->sentRealtime().isEmpty());
        QVERIFY(backend_->cancelQueuedCalls() >= 1);
        QCOMPARE(session_->lastAlarm(), 1);
        const QString text = warningTexts(warnings).join('\n');
        QVERIFY2(text.contains("ALARM:1") && text.contains("Límite físico"), qPrintable(text));
        QVERIFY2(text.contains("$X no basta"), qPrintable(text));
    }

    // Un error: que llega ANTES del ALARM:n tampoco dispara el reset
    void errorBeforeAlarmDoesNotReset() {
        connectHomed();
        QVERIFY(session_->executeGCode("G1 X100 Y200 Z50 F500\nG1 X90 Y200 Z50 F500"));
        backend_->acknowledge(0, CommandType::GCODE, false);   // error:
        QVERIFY(!session_->isJobRunning());
        backend_->raiseAlarm(1);
        backend_->reportStatus(RobotState::ALARM, 100.0, 200.0, 50.0);
        QCOMPARE(backend_->stopCalls(), 0);
        QVERIFY(backend_->sentRealtime().isEmpty());
    }

    // Reporte Alarm sin ALARM:n: también cancela, sin reset
    void alarmReportCancelsJobWithoutReset() {
        connectHomed();
        QVERIFY(session_->executeGCode("G1 X100 Y200 Z50 F500"));
        backend_->reportStatus(RobotState::ALARM, 100.0, 200.0, 50.0);
        QVERIFY(!session_->isJobRunning());
        QCOMPARE(backend_->stopCalls(), 0);
    }

    void alarmNamesInSpanish_data() {
        QTest::addColumn<int>("code");
        QTest::addColumn<QString>("name");
        QTest::addColumn<bool>("needsReset");
        QTest::newRow("1") << 1 << "Límite físico" << true;
        QTest::newRow("2") << 2 << "Límite por software" << true;
        QTest::newRow("3") << 3 << "Ciclo abortado" << false;
        QTest::newRow("6") << 6 << "reset durante el homing" << false;
        QTest::newRow("8") << 8 << "retroceso" << false;
        QTest::newRow("9") << 9 << "no encontró el final de carrera" << false;
        QTest::newRow("13") << 13 << "Paro por hardware" << true;
        QTest::newRow("14") << 14 << "sin homing" << false;
        QTest::newRow("19") << 19 << "Sobrecorriente" << false;
        QTest::newRow("99") << 99 << "desconocida" << false;
    }
    void alarmNamesInSpanish() {
        QFETCH(int, code);
        QFETCH(QString, name);
        QFETCH(bool, needsReset);
        connectIdle();
        QSignalSpy warnings(session_.get(), &RobotSession::warning);
        backend_->raiseAlarm(code);
        const QString text = warningTexts(warnings).join('\n');
        QVERIFY2(text.contains(QString("ALARM:%1").arg(code)) && text.contains(name), qPrintable(text));
        QCOMPARE(text.contains("$X no basta"), needsReset);
    }

    // $X tras ALARM:1/2/13 no hace nada en FluidNC: se avisa
    void unlockAfterCriticalAlarmExplainsReset() {
        connectIdle();
        backend_->raiseAlarm(13);
        backend_->reportStatus(RobotState::ALARM, 100.0, 200.0, 50.0);
        QSignalSpy status(session_.get(), &RobotSession::statusMessage);
        session_->unlockAlarm();
        QVERIFY(backend_->sentCommands().contains("$X"));
        QVERIFY(!status.isEmpty());
        QVERIFY2(status.last().first().toString().contains("$X no basta"),
                 qPrintable(status.last().first().toString()));
    }

    // Un ALARM:n durante el homing lo da por fallido
    void alarmDuringHomingEndsIt() {
        connectIdle();
        session_->homeAll();
        backend_->raiseAlarm(9);
        backend_->acknowledge(0, CommandType::HOME, true);   // el ok llega igual
        backend_->reportStatus(RobotState::ALARM, 100.0, 200.0, 50.0);
        QVERIFY(!session_->isHomed());
        session_->stopAll();
        QCOMPARE(backend_->sentCommands(), QStringList{"$H"});
    }

    // ---------- Sin conexión: solo el robot virtual ----------

    // Sin robot (la sesión de Físico-virtual desconectada): JOG, homing e
    // "Ir a" solo animan; un trabajo se rechaza y no sale ninguna línea
    void disconnectedSessionOnlyAnimates() {
        QSignalSpy warnings(session_.get(), &RobotSession::warning);
        session_->jogJoint(0, -5.0, 500.0);
        QVERIFY(session_->simulation()->is_playing());
        session_->stopAll();
        session_->homeAll();
        QVERIFY(session_->simulation()->is_playing());   // el homing anima
        session_->stopAll();
        QVERIFY(!session_->executeGCode("G1 X100 Y200 Z50 F500"));
        QCOMPARE(warnings.count(), 1);
        QVERIFY(backend_->sentLines().isEmpty());
        QCOMPARE(backend_->stopCalls(), 0);              // PARO sin conexión no envía reset
        QVERIFY(!session_->isConnected());
    }
};

QTEST_GUILESS_MAIN(RobotSessionTest)
#include "test_robot_session.moc"
