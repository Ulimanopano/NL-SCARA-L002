// El 3D sigue el MPos reportado, suavizado solo en la vista. Los números
// (RobotSession::position) muestran siempre el valor real.
#include <QtTest>
#include <cmath>
#include <memory>
#include <vector>

#include "app/robot_session.h"
#include "gui/widgets/real_pose_follower.h"
#include "motion/robot_spec.h"
#include "simulation/visualization/pose_smoother.h"
#include "../fakes/fake_robot_backend.h"

namespace {
bool inside(const scara::RobotSpec& s, const scara::JointPos& p) {
    return p.j1 >= s.j1.min && p.j1 <= s.j1.max && p.j2 >= s.j2.min && p.j2 <= s.j2.max &&
           p.z >= s.z.min && p.z <= s.z.max;
}
}  // namespace

class PoseFollowTest : public QObject {
    Q_OBJECT

    scara::RobotSpec spec_;

private slots:
    // ------------------------------------------------------- PoseSmoother

    void firstPoseIsDrawnAtOnce() {
        PoseSmoother s(spec_);
        s.setTarget({10, 20, 30}, 0);
        QCOMPARE(s.poseAt(0).j1, 10.0);
        QVERIFY(s.settledAt(0));
    }

    void interpolatesOverTheReportInterval() {
        PoseSmoother s(spec_);
        s.reset({10, 20, 30}, 0);
        s.setTarget({14, 20, 30}, 250);       // intervalo medido: 250 ms
        QCOMPARE(s.poseAt(250).j1, 10.0);
        QCOMPARE(s.poseAt(375).j1, 12.0);
        QCOMPARE(s.poseAt(500).j1, 14.0);
        QVERIFY(!s.settledAt(499));
        QVERIFY(s.settledAt(500));

        // Reportes más seguidos: transición más corta
        PoseSmoother fast(spec_);
        fast.reset({10, 20, 30}, 0);
        fast.setTarget({14, 20, 30}, 100);    // 100 ms después
        QCOMPARE(fast.poseAt(150).j1, 12.0);
        QCOMPARE(fast.poseAt(200).j1, 14.0);
    }

    void newReportStartsFromWhatIsDrawn() {
        PoseSmoother s(spec_);
        s.reset({10, 20, 30}, 0);
        s.setTarget({14, 20, 30}, 250);
        s.setTarget({18, 20, 30}, 375);       // a medio camino (12)
        QCOMPARE(s.poseAt(375).j1, 12.0);     // sin salto hacia atrás ni adelante
    }

    void bigJumpIsDrawnAtOnce() {
        // Al terminar un ciclo de homing el MPos cambia de referencia
        PoseSmoother s(spec_);
        s.reset({20, 20, 153}, 0);
        s.setTarget({20, 20, 170}, 250);      // +17: transición
        QVERIFY(!s.settledAt(250));
        s.reset({20, 20, 100}, 1000);
        s.setTarget({20, 20, 160}, 1250);     // +60: salto
        QCOMPARE(s.poseAt(1250).z, 160.0);
        QVERIFY(s.settledAt(1250));
    }

    void outOfRangeReportsAreDrawnAtTheLimit() {
        // Durante el homing el MPos puede pasar del límite (X 176 > 171)
        PoseSmoother s(spec_);
        s.reset({170, 290, 169}, 0);
        s.setTarget({176, 296, 173}, 250);
        const scara::JointPos p = s.poseAt(1000);
        QCOMPARE(p.j1, spec_.j1.max);
        QCOMPARE(p.j2, spec_.j2.max);
        QCOMPARE(p.z, spec_.z.max);
        s.setTarget({-3, -5, -3}, 1250);
        QVERIFY(inside(spec_, s.poseAt(2000)));
    }

    void everyDrawnPoseIsPossible() {
        PoseSmoother s(spec_);
        s.reset({0, 0, 0}, 0);
        const std::vector<scara::JointPos> reports{
            {5, 5, 5}, {180, 300, 175}, {-10, 3, -4}, {90, 150, 80}, {171, 291, 170}};
        qint64 t = 0;
        for (const auto& r : reports) {
            t += 250;
            s.setTarget(r, t);
            for (qint64 dt = 0; dt <= 300; dt += 10) QVERIFY(inside(spec_, s.poseAt(t + dt)));
        }
    }

    void nonFiniteReportsAreIgnored() {
        PoseSmoother s(spec_);
        s.reset({10, 20, 30}, 0);
        s.setTarget({std::nan(""), 20, 30}, 250);
        s.setTarget({10, std::numeric_limits<double>::infinity(), 30}, 300);
        QCOMPARE(s.poseAt(1000).j1, 10.0);
        QCOMPARE(s.poseAt(1000).j2, 20.0);
    }

    // --------------------------------------------------- RealPoseFollower

    void followsTheRealPositionSmoothly() {
        FakeRobotBackend backend(nullptr, CommState::DISCONNECTED);
        RobotSession session(spec_, &backend);
        qint64 now = 0;
        std::vector<scara::JointPos> drawn;
        RealPoseFollower follower(&session, [&](const scara::JointPos& q) { drawn.push_back(q); },
                                  nullptr, [&now] { return now; });

        backend.setCommState(CommState::CONNECTED);
        QVERIFY(drawn.empty());  // sin posición real todavía
        backend.reportStatus(RobotState::IDLE, 100.0, 200.0, 50.0);
        QVERIFY(follower.isFollowing());
        QCOMPARE(drawn.back().j1, 100.0);  // primer reporte: sin transición

        now = 250;
        backend.reportStatus(RobotState::JOG, 104.0, 200.0, 50.0);
        QCOMPARE(session.position().j1, 104.0);  // los números: el valor real
        QCOMPARE(drawn.back().j1, 100.0);        // el 3D empieza donde estaba
        now = 375;
        follower.tick();
        QCOMPARE(drawn.back().j1, 102.0);
        now = 500;
        follower.tick();
        QCOMPARE(drawn.back().j1, 104.0);
    }

    void homingJumpAndOutOfRangeDoNotBreakThe3D() {
        FakeRobotBackend backend(nullptr, CommState::DISCONNECTED);
        RobotSession session(spec_, &backend);
        qint64 now = 0;
        scara::JointPos last{};
        RealPoseFollower follower(&session, [&](const scara::JointPos& q) { last = q; }, nullptr,
                                  [&now] { return now; });
        backend.setCommState(CommState::CONNECTED);
        backend.reportStatus(RobotState::HOME, 0.0, 0.0, 0.0);

        now = 250;
        backend.reportStatus(RobotState::HOME, 0.0, 0.0, 173.0);  // salto a la referencia
        QCOMPARE(last.z, spec_.z.max);                              // en el límite, ya
        QCOMPARE(session.position().z, 173.0);                      // número real
        QVERIFY(inside(spec_, last));
    }

    void otherNoticesDoNotRestartTheTransition() {
        FakeRobotBackend backend(nullptr, CommState::DISCONNECTED);
        RobotSession session(spec_, &backend);
        qint64 now = 0;
        scara::JointPos last{};
        RealPoseFollower follower(&session, [&](const scara::JointPos& q) { last = q; }, nullptr,
                                  [&now] { return now; });
        backend.setCommState(CommState::CONNECTED);
        backend.reportStatus(RobotState::IDLE, 100.0, 200.0, 50.0);
        now = 250;
        backend.reportStatus(RobotState::JOG, 104.0, 200.0, 50.0);
        now = 375;
        backend.reportHomed("Z");   // positionChanged sin cambio de pose
        follower.tick();
        QCOMPARE(last.j1, 102.0);
    }

    void disconnectedLeavesTheViewToTheSimulation() {
        FakeRobotBackend backend(nullptr, CommState::DISCONNECTED);
        RobotSession session(spec_, &backend);
        int draws = 0;
        RealPoseFollower follower(&session, [&](const scara::JointPos&) { ++draws; });
        backend.setCommState(CommState::CONNECTED);
        backend.reportStatus(RobotState::IDLE, 100.0, 200.0, 50.0);
        QVERIFY(follower.isFollowing());
        const int before = draws;

        backend.setCommState(CommState::DISCONNECTED);
        QVERIFY(!follower.isFollowing());
        session.jogJoint(0, -5.0, 500.0);   // sin conexión: anima la simulación
        QTest::qWait(50);
        QCOMPARE(draws, before);
        session.stopAll();
    }
};

QTEST_MAIN(PoseFollowTest)
#include "test_pose_follow.moc"
