// De punta a punta sobre el FluidNC simulado: JOG, homing, trabajo con
// láser, pausa, PARO y alarma. La sesión solo envía comandos; todo lo que
// sabe (posición, estado, homing, alarmas) llega de las respuestas.
#include <QSignalSpy>
#include "sim_session_harness.h"
#include "simulation/simulation_controller.h"
#include "motion/path_planner.h"

namespace {
bool anyContains(const QSignalSpy& spy, const QString& text) {
    for (const auto& args : spy) {
        if (args.at(0).toString().contains(text)) return true;
    }
    return false;
}
}  // namespace

class SimSessionE2ETest : public QObject {
    Q_OBJECT

private slots:
    void jogPositionComesFromReports() {
        SimSession s;
        QVERIFY(s.connect());
        QVERIFY(nearStep(s.session->position().j1, 0.0));

        s.session->jogJoint(0, 20.0, 500.0);
        QVERIFY(!s.session->simulation()->is_playing());
        QVERIFY(nearStep(s.session->position().j1, 0.0));  // aún sin reporte nuevo
        QVERIFY(s.session->isMoving());

        bool sawMidway = false;
        QVERIFY(s.runUntil([&] {
            const double j1 = s.session->position().j1;
            if (j1 > 0.5 && j1 < 19.5) sawMidway = true;
            return !s.session->isMoving();
        }));
        QVERIFY(sawMidway);  // la posición avanzó con los reportes
        QVERIFY(nearStep(s.session->position().j1, 20.0));
        QVERIFY(nearStep(s.sim->machinePosition()[0], 20.0));
    }

    void homingIsConfirmedByFluidNC() {
        SimSession s;
        QVERIFY(s.connect());
        QSignalSpy logs(s.session.get(), &RobotSession::logMessage);
        bool sawHome = false;
        s.session->homeAll();
        QVERIFY(s.runUntil([&] {
            if (s.session->robotState() == RobotState::HOME) sawHome = true;
            return !s.session->isMoving();
        }, 600000));
        QVERIFY(sawHome);
        QVERIFY(s.session->isHomed());
        QCOMPARE(s.session->homedAxes(), QString("XYZ"));
        const scara::JointPos p = s.session->position();
        QVERIFY(nearStep(p.j1, s.spec.home.j1));
        QCOMPARE(p.j2, s.spec.home.j2);
        QCOMPARE(p.z, s.spec.home.z);
        QVERIFY(anyContains(logs, "Homing completo ($H) terminado"));
    }

    void homingFromElsewhereJumpsToTheReference() {
        SimSession s([](FluidConfig&, VirtualFluidNC::Options& o) {
            o.startTruePosition = {50, 100, 20};
        });
        QVERIFY(s.connect());
        QCOMPARE(s.session->position().z, 0.0);
        QVERIFY(s.home());
        QVERIFY(nearStep(s.session->position().j1, 171.0));
        QCOMPARE(s.session->position().z, 170.0);
    }

    void laserJobRunsToTheEnd() {
        SimSession s;
        QVERIFY(s.connect());
        QVERIFY(s.home());
        QSignalSpy logs(s.session.get(), &RobotSession::logMessage);

        QVERIFY(s.session->executeToolpath(s.square()));
        bool laserOn = false;
        QVERIFY(s.runUntil([&] {
            if (s.sim->spindleOn()) laserOn = true;
            return !s.session->isJobRunning();
        }, 600000));
        QVERIFY(s.runUntil([&] { return !s.session->isMoving(); }));

        QVERIFY(anyContains(logs, "Ejecución de G-code completada"));
        QVERIFY(laserOn);                                     // M4 encendió el láser
        QCOMPARE(s.sim->toolMode(), VirtualFluidNC::ToolMode::Laser);  // M6 T100
        QVERIFY(!s.sim->spindleOn());                         // termina con M5
        QCOMPARE(s.session->lastAlarm(), 0);
        QVERIFY(s.session->isHomed());
        QCOMPARE(s.session->position().z, s.spec.safe_z_mm);  // sube al terminar
        QCOMPARE(s.sim->rxOverflowCount(), 0);                // respeta los 127 bytes
    }

    void pauseHoldsAndResumeFinishes() {
        SimSession s;
        QVERIFY(s.connect());
        QVERIFY(s.home());
        QVERIFY(s.session->executeToolpath(s.square(20.0)));
        QVERIFY(s.runUntil([&] { return s.session->robotState() == RobotState::RUN; }));
        s.runUntil([] { return false; }, 2000);

        s.session->pause();
        QVERIFY(s.runUntil([&] { return s.sim->stateName() == "Hold:0"; }, 5000));
        QVERIFY(s.runUntil([&] { return s.session->robotState() == RobotState::HOLD; }, 1000));
        const scara::JointPos held = s.session->position();
        s.runUntil([] { return false; }, 2000);
        QVERIFY(nearStep(s.session->position().j1, held.j1));  // quieto en pausa
        QCOMPARE(s.session->position().j2, held.j2);
        QVERIFY(s.session->isJobRunning());

        s.session->resume();
        QVERIFY(s.runUntil([&] { return !s.session->isJobRunning(); }, 600000));
        QCOMPARE(s.session->lastAlarm(), 0);
        QVERIFY(s.session->isHomed());
    }

    void stopDuringAJobGivesAlarm3AndLosesHoming() {
        // PARO = Ctrl-X en movimiento: ALARM:3 (Protocol.cpp:1460-1462)
        SimSession s;
        QVERIFY(s.connect());
        QVERIFY(s.home());
        QVERIFY(s.session->executeToolpath(s.square(20.0)));
        QVERIFY(s.runUntil([&] { return s.session->robotState() == RobotState::RUN; }));

        s.session->stopAll();
        QVERIFY(!s.session->isJobRunning());
        QVERIFY(s.runUntil([&] { return s.session->lastAlarm() == 3; }, 2000));
        QVERIFY(s.runUntil([&] { return s.session->isAlarm(); }, 2000));
        QVERIFY(!s.session->isHomed());
        QCOMPARE(s.sim->plannerBlocks(), 0);
        QVERIFY(!s.sim->spindleOn());

        // $X la quita (ALARM:3 no necesita reset)
        s.session->unlockAlarm();
        QVERIFY(s.runUntil([&] { return s.session->robotState() == RobotState::IDLE; }, 2000));
        QVERIFY(!s.session->isAlarm());
    }

    void hardLimitAlarm1NeedsReset() {
        // Un G0 desde la terminal más allá del interruptor virtual de X (176)
        SimSession s;
        QVERIFY(s.connect());
        QVERIFY(s.home());
        QSignalSpy warnings(s.session.get(), &RobotSession::warning);
        QSignalSpy status(s.session.get(), &RobotSession::statusMessage);

        s.session->sendTerminalCommand("G0 X200");
        QVERIFY(s.runUntil([&] { return s.session->lastAlarm() == 1; }, 30000));
        QVERIFY(s.runUntil([&] { return s.session->isAlarm(); }, 2000));
        QVERIFY(!s.session->isHomed());
        QCOMPARE(warnings.count(), 1);
        QVERIFY(nearStep(s.session->position().j1, 176.0));

        // $X no basta: la sesión lo explica y FluidNC sigue en alarma
        s.session->unlockAlarm();
        s.runUntil([] { return false; }, 1000);
        QVERIFY(s.session->isAlarm());
        QVERIFY(anyContains(status, "$X no basta"));

        // PARO (reset) en Critical: vuelve a Idle sin alarma nueva
        s.session->stopAll();
        QVERIFY(s.runUntil([&] { return s.session->robotState() == RobotState::IDLE; }, 2000));
        QCOMPARE(s.sim->state(), VirtualFluidNC::State::Idle);
    }

    void physicalEstopDuringAJobOnTheNewBoard() {
        // Placa SCARA_LASER_1cara: PARO físico (estop_pin) = ALARM:13, Critical
        SimSession s([](FluidConfig& cfg, VirtualFluidNC::Options&) {
            const auto board =
                FluidConfig::load(QStringLiteral(APP_FLUID_CONFIG_DIR "/config_pcb_1cara.yaml"));
            if (board) cfg = *board;
        });
        QVERIFY(s.sim->config().hasEstop);
        QVERIFY(s.connect());
        QVERIFY(s.home());
        QVERIFY(s.session->executeToolpath(s.square(20.0)));
        QVERIFY(s.runUntil([&] { return s.sim->spindleOn(); }, 600000));
        QSignalSpy status(s.session.get(), &RobotSession::statusMessage);

        QVERIFY(s.sim->setEstopPressed(true));
        QVERIFY(s.runUntil([&] { return s.session->lastAlarm() == 13; }, 2000));
        QVERIFY(s.runUntil([&] { return s.session->isAlarm(); }, 2000));
        QVERIFY(!s.session->isJobRunning());      // cancelado en la app
        QVERIFY(!s.session->isHomed());
        QCOMPARE(s.sim->spindleOutput(), 0.0);   // off_on_alarm: láser apagado
        // La app no manda reset por su cuenta: sigue en Critical
        s.runUntil([] { return false; }, 1000);
        QCOMPARE(s.sim->state(), VirtualFluidNC::State::Critical);

        // $X no basta: se explica; soltar el PARO tampoco la quita
        s.session->unlockAlarm();
        QVERIFY(anyContains(status, "$X no basta"));
        s.sim->setEstopPressed(false);
        s.runUntil([] { return false; }, 1000);
        QVERIFY(s.session->isAlarm());

        // PARO de la app (reset): vuelve a Idle
        s.session->stopAll();
        QVERIFY(s.runUntil([&] { return s.session->robotState() == RobotState::IDLE; }, 2000));
        QCOMPARE(s.sim->state(), VirtualFluidNC::State::Idle);
    }

    void goToLinearOnTheSimulator() {
        // "Ir a" en línea recta: G-code corto por el streamer, posición por reportes
        SimSession s;
        QVERIFY(s.connect());
        QVERIFY(s.home());
        const scara::PathPlanner planner(s.spec);
        const scara::JointPos work{60.0, 200.0, 85.0};   // pose cómoda (planificador)
        QVERIFY(s.runUntil([&] { return !s.session->isMoving(); }));
        // Primero articular a esa pose, luego 15 mm en recta
        QCOMPARE(s.session->moveAlong(planner.planJointMove(s.session->position(), {work}, 1000.0),
                                      "Ir a trabajo"), QString());
        QVERIFY(s.runUntil([&] { return !s.session->isMoving(); }, 600000));
        QVERIFY(nearStep(s.session->position().j1, work.j1));
        const scara::CartPos p = planner.kinematics().forward(s.session->position());
        const scara::CartPos goal{p.x + 15.0, p.y, p.z};
        QCOMPARE(s.session->moveAlong(planner.planLinearMove(s.session->position(), goal, 300.0),
                                      "Ir a (recta)"), QString());
        QVERIFY(s.runUntil([&] { return !s.session->isMoving(); }, 600000));
        const scara::CartPos reached = planner.kinematics().forward(s.session->position());
        QVERIFY2(std::abs(reached.x - goal.x) < 0.1 && std::abs(reached.y - goal.y) < 0.1,
                 qPrintable(QString("%1,%2").arg(reached.x).arg(reached.y)));
        QVERIFY(!s.sim->spindleOn());
        QCOMPARE(s.sim->toolMode(), VirtualFluidNC::ToolMode::None);   // sin M6
        QCOMPARE(s.session->lastAlarm(), 0);
    }

    void jobRequiresHomingOnTheSimulatorToo() {
        SimSession s;
        QVERIFY(s.connect());
        QSignalSpy warnings(s.session.get(), &RobotSession::warning);
        QVERIFY(!s.session->executeToolpath(s.square()));
        QVERIFY(warnings.count() == 1);
        QCOMPARE(s.sim->plannerBlocks(), 0);
    }
};

QTEST_MAIN(SimSessionE2ETest)
#include "test_sim_session_e2e.moc"
