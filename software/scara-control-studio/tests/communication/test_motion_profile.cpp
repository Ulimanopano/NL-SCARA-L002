// Perfil trapezoidal por eje y reloj inyectable del FluidNC simulado.
#include <QtTest>
#include <cmath>
#include "communication/virtual/motion_profile.h"
#include "communication/virtual/sim_clock.h"

namespace {
// Igual que config_pcb_1cara.yaml: 1000 mm/min y 25 mm/s² en los tres ejes.
FluidConfig scaraLike() {
    FluidConfig cfg;
    const char names[3] = {'X', 'Y', 'Z'};
    for (int i = 0; i < 3; ++i) {
        cfg.axes[i].name = names[i];
        cfg.axes[i].present = true;
        cfg.axes[i].maxRateMmPerMin = 1000.0;
        cfg.axes[i].accelMmPerSec2 = 25.0;
    }
    return cfg;
}
bool near(double a, double b, double tol = 1e-6) { return std::abs(a - b) <= tol; }
}  // namespace

class MotionProfileTest : public QObject {
    Q_OBJECT

private slots:
    void longMoveHasAccelCruiseDecel() {
        // 100 mm en X a 1000 mm/min: v = 16.667 mm/s, a = 25 mm/s²
        const auto p = MotionProfile::plan({0, 0, 0}, {100, 0, 0}, 1000.0, scaraLike());
        const double v = 1000.0 / 60.0;
        QVERIFY(near(p.peakSpeed(), v));
        QVERIFY(near(p.accelTime(), v / 25.0));
        QVERIFY(near(p.decelTime(), v / 25.0));
        const double dRamp = v * v / (2 * 25.0);
        QVERIFY(near(p.cruiseTime(), (100.0 - 2 * dRamp) / v));
        QVERIFY(near(p.duration(), 2 * v / 25.0 + (100.0 - 2 * dRamp) / v));

        QVERIFY(near(p.distanceAt(p.accelTime()), dRamp));
        QVERIFY(near(p.speedAt(p.accelTime() + 1.0), v));
        QVERIFY(near(p.end()[0], 100.0));
        QVERIFY(near(p.positionAt(p.duration() + 5)[0], 100.0));
    }

    void shortMoveIsTriangular() {
        // 4 mm: no llega a 16.7 mm/s; pico = sqrt(a·d) = 10 mm/s
        const auto p = MotionProfile::plan({0, 0, 0}, {0, 0, -4}, 1000.0, scaraLike());
        QVERIFY(near(p.peakSpeed(), 10.0));
        QVERIFY(near(p.cruiseTime(), 0.0));
        QVERIFY(near(p.duration(), 0.8));
        QVERIFY(near(p.positionAt(0.4)[2], -2.0));
    }

    void feedBelowAxisLimitIsRespected() {
        const auto p = MotionProfile::plan({0, 0, 0}, {50, 0, 0}, 600.0, scaraLike());
        QVERIFY(near(p.peakSpeed(), 10.0));
    }

    void rapidUsesAxisMaximum() {
        // G0 (feed <= 0): el máximo del eje
        const auto p = MotionProfile::plan({0, 0, 0}, {0, 100, 0}, 0.0, scaraLike());
        QVERIFY(near(p.peakSpeed(), 1000.0 / 60.0));
        // Ni un F mayor pasa del máximo del eje (Planner.cpp:257)
        const auto q = MotionProfile::plan({0, 0, 0}, {0, 100, 0}, 5000.0, scaraLike());
        QVERIFY(near(q.peakSpeed(), 1000.0 / 60.0));
    }

    void diagonalLimitsEachAxis() {
        // X e Y iguales: cada eje puede ir a su máximo, el vector va más rápido
        auto cfg = scaraLike();
        const auto p = MotionProfile::plan({0, 0, 0}, {100, 100, 0}, 0.0, cfg);
        const double u = 1.0 / std::sqrt(2.0);
        QVERIFY(near(p.peakSpeed(), 1000.0 / 60.0 / u));
        QVERIFY(near(p.acceleration(), 25.0 / u));
        // Velocidad de cada eje = velocidad · u_i, nunca sobre su máximo
        QVERIFY(p.peakSpeed() * u <= 1000.0 / 60.0 + 1e-9);

        // Con un eje más lento, ese eje limita al movimiento
        cfg.axes[1].maxRateMmPerMin = 500.0;
        cfg.axes[1].accelMmPerSec2 = 10.0;
        const auto q = MotionProfile::plan({0, 0, 0}, {100, 100, 0}, 0.0, cfg);
        QVERIFY(near(q.peakSpeed(), 500.0 / 60.0 / u));
        QVERIFY(near(q.acceleration(), 10.0 / u));
    }

    void stoppingFromCruiseUsesSameAcceleration() {
        const auto p = MotionProfile::plan({0, 0, 0}, {100, 0, 0}, 1000.0, scaraLike());
        const double t = p.accelTime() + 1.0;  // en crucero
        const auto s = MotionProfile::stopping(p, t);
        const double v = 1000.0 / 60.0;
        QVERIFY(near(s.start()[0], p.positionAt(t)[0]));
        QVERIFY(near(s.length(), v * v / (2 * 25.0)));
        QVERIFY(near(s.duration(), v / 25.0));
        QVERIFY(near(s.speedAt(0), v));
        QVERIFY(near(s.speedAt(s.duration()), 0.0));
        QVERIFY(s.end()[0] < 100.0);

        // Frenar algo ya detenido no mueve nada
        QVERIFY(MotionProfile::stopping(p, p.duration()).isEmpty());
    }

    void timeAtDistanceInvertsDistance() {
        const auto p = MotionProfile::plan({0, 0, 0}, {30, 0, 0}, 1000.0, scaraLike());
        for (double d : {0.5, 5.0, 15.0, 29.9}) {
            QVERIFY(near(p.distanceAt(p.timeAtDistance(d)), d, 1e-6));
        }
        QCOMPARE(p.timeAtDistance(100.0), p.duration());
    }

    void zeroLengthMoveIsEmpty() {
        const auto p = MotionProfile::plan({1, 2, 3}, {1, 2, 3}, 1000.0, scaraLike());
        QVERIFY(p.isEmpty());
        QCOMPARE(p.duration(), 0.0);
        QCOMPARE(p.positionAt(1.0)[1], 2.0);
    }

    void scaledClockSpeedsUpWithoutJumps() {
        qint64 real = 0;
        ScaledSimClock clock([&real] { return real; });
        real = 1000;
        QCOMPARE(clock.nowMs(), 1000);
        clock.setScale(10.0);           // desde aquí, 10 ms simulados por ms real
        QCOMPARE(clock.nowMs(), 1000);  // sin salto al cambiar
        real = 1500;
        QCOMPARE(clock.nowMs(), 6000);
        clock.setScale(1.0);
        QCOMPARE(clock.nowMs(), 6000);
        real = 1600;
        QCOMPARE(clock.nowMs(), 6100);
        clock.setScale(0.0);            // inválida: se ignora
        QCOMPARE(clock.scale(), 1.0);
    }

    void manualClockOnlyMovesForward() {
        ManualSimClock clock;
        QCOMPARE(clock.nowMs(), 0);
        clock.advance(250);
        QCOMPARE(clock.nowMs(), 250);
        clock.advance(-10);
        QCOMPARE(clock.nowMs(), 250);
        clock.set(100);
        QCOMPARE(clock.nowMs(), 250);
        clock.set(1000);
        QCOMPARE(clock.nowMs(), 1000);
    }
};

QTEST_GUILESS_MAIN(MotionProfileTest)
#include "test_motion_profile.moc"
