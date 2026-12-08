// FluidNC simulado: homing ($H, $HY). Sigue Machine/Homing.cpp y
// Kinematics/Cartesian.cpp del firmware (solo lectura).
#include "virtual_fluidnc_fixture.h"

#include <QRegularExpression>

namespace {
struct Sample {
    QString state;
    Vec3 mpos{0, 0, 0};
    QString pins;
};

Sample parseStatus(const QString& report) {
    Sample s;
    static const QRegularExpression re(
        R"(^<([^|>]+)\|MPos:([-\d.]+),([-\d.]+),([-\d.]+)(?:.*\|Pn:([A-Z]+))?)");
    const auto m = re.match(report);
    if (!m.hasMatch()) return s;
    s.state = m.captured(1);
    for (int i = 0; i < 3; ++i) s.mpos[i] = m.captured(2 + i).toDouble();
    s.pins = m.captured(5);
    return s;
}

constexpr qint64 kHomingMaxMs = 600000;  // de sobra para el homing completo
}  // namespace

class VirtualFluidNCHomingTest : public QObject {
    Q_OBJECT

private slots:
    void fullHomingRunsZThenYThenXAndOkComesLast() {
        // Ciclos por homing.cycle de config.yaml: Z=1, Y=2, X=3 (Homing.cpp:376-385)
        SimHarness h;
        QVERIFY(h.send("$H\n").isEmpty());  // sin ok todavía
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Homing);
        QVERIFY(h.status().startsWith("<Home|"));

        const auto lines = h.advanceUntil("ok", kHomingMaxMs, 100);
        const QStringList expected{"[MSG:Homed:Z]", "[MSG:Homed:Y]", "[MSG:Homed:X]", "ok"};
        QCOMPARE(lines, expected);
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Idle);

        // MPos = mpos_mm tras el retroceso (Homing.cpp:293-321)
        const Vec3 p = h.sim->machinePosition();
        QVERIFY(nearStep(p[0], 171.0));
        QCOMPARE(p[1], 291.0);
        QCOMPARE(p[2], 170.0);
        QVERIFY(!h.status().contains("|Pn:"));
    }

    void eachCycleTouchesTwiceAtTheVirtualSwitch() {
        // homing_runs: 2 -> acercamiento rápido, retroceso, segunda pasada
        // lenta y retroceso (Homing.cpp:116-142). El interruptor de Z está en
        // mpos_mm + pulloff_mm = 173.
        SimHarness h;
        h.send("$HZ\n");
        int touches = 0;
        bool pressed = false;
        double maxZ = 0.0;
        bool done = false;
        for (qint64 t = 0; t < kHomingMaxMs && !done; t += 5) {
            h.clock->advance(5);
            h.sim->pump();
            done = h.received.contains("ok");
            h.received.clear();
            const Sample s = parseStatus(h.status());
            maxZ = std::max(maxZ, s.mpos[2]);
            const bool nowPressed = s.pins.contains('Z');
            if (nowPressed && !pressed) ++touches;
            pressed = nowPressed;
        }
        QVERIFY(done);
        QCOMPARE(touches, 2);
        QCOMPARE(maxZ, 173.0);  // se detiene justo en el interruptor
        QCOMPARE(h.sim->machinePosition()[2], 170.0);
    }

    void fastApproachUsesSeekRateAndSecondTouchUsesFeedRate() {
        // Cartesian.cpp:388-399: seek_mm_per_min en el acercamiento rápido,
        // feed_mm_per_min en retrocesos y segunda pasada.
        SimHarness h;
        h.send("$HZ\n");
        h.advance(5000, 100);  // en crucero del acercamiento rápido
        QVERIFY(h.status().contains("|FS:400,"));
        // Hasta el primer toque: ~173 mm a 400 mm/min ≈ 26 s
        h.advance(22000, 100);
        bool sawFeed = false;
        for (int i = 0; i < 400 && !sawFeed; ++i) {
            h.advance(10, 10);
            sawFeed = h.status().contains("|FS:250,");
        }
        QVERIFY(sawFeed);
    }

    void eachBoardUsesItsOwnSeekRate_data() {
        QTest::addColumn<QString>("board");
        QTest::addColumn<int>("seek");
        QTest::newRow("placa actual") << QString("config.yaml") << 200;
        QTest::newRow("placa nueva") << QString("config_pcb_1cara.yaml") << 400;
    }

    void eachBoardUsesItsOwnSeekRate() {
        // homing.seek_mm_per_min de X: 200 en config.yaml, 400 en config_pcb_1cara.yaml
        QFETCH(QString, board);
        QFETCH(int, seek);
        SimHarness h;
        const auto cfg = FluidConfig::load(QStringLiteral(APP_FLUID_CONFIG_DIR "/") + board);
        QVERIFY(cfg.has_value());
        h.sim->setConfig(*cfg);
        h.send("$HX\n");
        h.advance(5000, 100);   // en crucero del acercamiento rápido
        QVERIFY2(h.status().contains(QString("|FS:%1,").arg(seek)), qPrintable(h.status()));
        const auto lines = h.advanceUntil("ok", kHomingMaxMs, 100);
        QCOMPARE(lines, (QStringList{"[MSG:Homed:X]", "ok"}));
        // MPos = mpos_mm en pasos enteros de esa placa
        const double steps = cfg->axes[0].stepsPerMm;
        QCOMPARE(h.sim->machinePosition()[0], double(std::lround(171.0 * steps)) / steps);
    }

    void otherLinesWaitUntilHomingEnds() {
        // Una línea a la vez: lo que llega tras $H espera su ok
        SimHarness h;
        QVERIFY(h.send("$HY\nG21\n").isEmpty());
        const auto lines = h.advanceUntil("ok", kHomingMaxMs, 100);
        QCOMPARE(lines, (QStringList{"[MSG:Homed:Y]", "ok", "ok"}));
    }

    void singleAxisHomingMovesOnlyThatAxis() {
        SimHarness h;
        h.send("$HY\n");
        h.advanceUntil("ok", kHomingMaxMs, 100);
        const Vec3 p = h.sim->machinePosition();
        QVERIFY(nearStep(p[0], 0.0));
        QCOMPARE(p[1], 291.0);
        QCOMPARE(p[2], 0.0);
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Idle);
    }

    void mposJumpsWhenTheBoardStartedElsewhere() {
        // Al encender, MPos es 0,0,0 aunque el brazo esté en otro lado;
        // el homing corrige la referencia con un salto (como en el robot real).
        SimHarness h([](FluidConfig&, VirtualFluidNC::Options& o) {
            o.startTruePosition = {50, 100, 20};
        });
        QCOMPARE(h.sim->machinePosition()[2], 0.0);
        h.send("$HZ\n");
        double seenAtTouch = -1;
        bool done = false;
        for (qint64 t = 0; t < kHomingMaxMs && !done; t += 10) {
            h.clock->advance(10);
            h.sim->pump();
            done = h.received.contains("ok");
            h.received.clear();
            const Sample s = parseStatus(h.status());
            if (s.pins.contains('Z') && seenAtTouch < 0) seenAtTouch = s.mpos[2];
        }
        QVERIFY(done);
        QCOMPARE(seenAtTouch, 153.0);  // 173 - 20: todavía con la referencia vieja
        QCOMPARE(h.sim->machinePosition()[2], 170.0);
    }

    void approachWithoutSwitchGivesAlarm9ThenOk() {
        // Homing.cpp:81-89: si termina el acercamiento sin pisar el
        // interruptor, HomingFailApproach (ALARM:9), un reporte y luego el ok
        // (ProcessSettings.cpp:462-467). No sigue con los demás ciclos.
        SimHarness h([](FluidConfig& c, VirtualFluidNC::Options&) {
            c.axes[2].maxTravelMm = 40;
            c.axes[2].seekScaler = 1.0;
        });
        h.send("$H\n");
        const auto lines = h.advanceUntil("ok", kHomingMaxMs, 100);
        QCOMPARE(lines.size(), 4);
        QCOMPARE(lines[0], QString("[MSG:INFO: ALARM: Homing Fail Approach]"));
        QCOMPARE(lines[1], QString("ALARM:9"));
        QVERIFY(lines[2].startsWith("<Alarm|MPos:0.000,0.000,40.000|"));
        QCOMPARE(lines[3], QString("ok"));
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Alarm);
        QCOMPARE(h.sim->machinePosition()[1], 0.0);  // Y no se movió
    }

    void homingIsAllowedFromAlarm() {
        // allowConfigStates (Settings.cpp:56-58): $H se acepta en Alarm
        SimHarness h([](FluidConfig& c, VirtualFluidNC::Options&) {
            c.axes[2].maxTravelMm = 40;
            c.axes[2].seekScaler = 1.0;
        });
        h.send("$HZ\n");
        h.advanceUntil("ok", kHomingMaxMs, 100);
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Alarm);
        h.send("$HY\n");
        const auto lines = h.advanceUntil("ok", kHomingMaxMs, 100);
        QCOMPARE(lines, (QStringList{"[MSG:Homed:Y]", "ok"}));
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Idle);
    }

    void stuckSwitchFailsPulloffWithAlarm8() {
        // Homing.cpp:99-105: tras retroceder, el interruptor sigue presionado
        SimHarness h;
        h.sim->setSwitchStuck(2, true);
        h.send("$HZ\n");
        const auto lines = h.advanceUntil("ok", kHomingMaxMs, 100);
        QCOMPARE(lines, (QStringList{"[MSG:INFO: ALARM: Homing Fail Pulloff]", "ALARM:8", "ok"}));
        QCOMPARE(h.sim->state(), VirtualFluidNC::State::Alarm);
        // Retrocedió pulloff_mm (3) antes de revisar
        QCOMPARE(h.sim->machinePosition()[2], -3.0);
    }
};

QTEST_GUILESS_MAIN(VirtualFluidNCHomingTest)
#include "test_virtual_fluidnc_homing.moc"
