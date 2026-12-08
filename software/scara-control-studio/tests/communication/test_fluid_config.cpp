// config/fluidnc/config.yaml (copia) y su lector.
// La copia debe ser igual a firmware/config.yaml (solo lectura), ignorando los
// finales de línea; si la carpeta del firmware no está, esa comparación se omite.
#include <QtTest>
#include <QFile>
#include "communication/virtual/fluid_config.h"

namespace {
QByteArray normalizedBytes(const QString& path) {
    QFile f(path);
    if (!f.open(QIODevice::ReadOnly)) return {};
    QByteArray data = f.readAll();
    data.replace("\r\n", "\n");
    data.replace('\r', '\n');
    return data;
}
}  // namespace

class FluidConfigTest : public QObject {
    Q_OBJECT

private slots:
    // Cada copia de config/fluidnc/ contra su original en firmware/. Si el
    // original no está (sin firmware, u otra rama), ese par se omite.
    void copyMatchesFirmwareConfig_data() {
        QTest::addColumn<QString>("name");
        QTest::newRow("placa actual") << QStringLiteral("config.yaml");
        QTest::newRow("placa SCARA_LASER_1cara") << QStringLiteral("config_pcb_1cara.yaml");
    }

    void copyMatchesFirmwareConfig() {
        QFETCH(QString, name);
        const QString original = QStringLiteral(FLUIDNC_DIR "/") + name;
        const QString copy = QStringLiteral(APP_FLUID_CONFIG_DIR "/") + name;
        QVERIFY2(QFile::exists(copy), qPrintable("Falta la copia " + copy));
        if (!QFile::exists(original)) {
            QSKIP(qPrintable("No está " + original + " (sin firmware u otra rama): omitido"));
        }
        const QByteArray firmware = normalizedBytes(original);
        QVERIFY(!firmware.isEmpty());
        QVERIFY2(normalizedBytes(copy) == firmware,
                 qPrintable("config/fluidnc/" + name + " no coincide con firmware/" + name +
                            ": vuelve a copiarlo"));
    }

    void readsTheNewBoard() {
        // config_pcb_1cara.yaml: pasos con 1/16, X con seek 400 y PARO en gpio.32
        QString error;
        const auto cfg = FluidConfig::load(QStringLiteral(APP_FLUID_CONFIG_DIR "/config_pcb_1cara.yaml"),
                                           &error);
        QVERIFY2(cfg.has_value(), qPrintable(error));
        QCOMPARE(cfg->axes[0].stepsPerMm, 177.78);
        QCOMPARE(cfg->axes[1].stepsPerMm, 142.22);
        QCOMPARE(cfg->axes[2].stepsPerMm, 135.0);
        QCOMPARE(cfg->axes[0].seekMmPerMin, 400.0);
        QCOMPARE(cfg->axes[0].switchMposMm(), 176.0);
        QCOMPARE(cfg->axes[1].switchMposMm(), 296.0);
        QCOMPARE(cfg->axes[2].switchMposMm(), 173.0);
        QVERIFY(cfg->hasEstop);
        QVERIFY(cfg->interlock);
        QCOMPARE(cfg->laserToolNum, 100);

        // La placa actual no tiene PARO físico
        const auto old = FluidConfig::load(QStringLiteral(APP_FLUID_CONFIG_PATH));
        QVERIFY(old.has_value());
        QVERIFY(!old->hasEstop);
        QCOMPARE(old->axes[0].seekMmPerMin, 200.0);
    }

    void readsAxesFromCopy() {
        QString error;
        const auto cfg = FluidConfig::load(QStringLiteral(APP_FLUID_CONFIG_PATH), &error);
        QVERIFY2(cfg.has_value(), qPrintable(error));

        const auto& x = cfg->axes[0];
        const auto& y = cfg->axes[1];
        const auto& z = cfg->axes[2];
        QVERIFY(x.present && y.present && z.present);
        QCOMPARE(x.name, 'X');
        QCOMPARE(x.stepsPerMm, 169.42);
        QCOMPARE(x.maxRateMmPerMin, 1000.0);
        QCOMPARE(x.accelMmPerSec2, 25.0);
        QCOMPARE(x.maxTravelMm, 171.0);
        QCOMPARE(y.maxTravelMm, 291.0);
        QCOMPARE(z.maxTravelMm, 170.0);
        QVERIFY(!x.softLimits && !y.softLimits && !z.softLimits);

        // Orden de homing: Z (1), Y (2), X (3)
        QCOMPARE(z.homingCycle, 1);
        QCOMPARE(y.homingCycle, 2);
        QCOMPARE(x.homingCycle, 3);
        QVERIFY(x.positiveDirection && y.positiveDirection && z.positiveDirection);
        QCOMPARE(x.seekMmPerMin, 200.0);
        QCOMPARE(y.seekMmPerMin, 400.0);
        QCOMPARE(x.feedMmPerMin, 250.0);
        QCOMPARE(x.settleMs, 250);
        QCOMPARE(x.seekScaler, 2.5);
        QCOMPARE(x.feedScaler, 2.5);
        QCOMPARE(cfg->homingRuns, 2);

        // Interruptores solo del lado positivo, con hard_limits
        QVERIFY(x.hasPosLimit && !x.hasNegLimit && x.hardLimits);
        QVERIFY(y.hasPosLimit && !y.hasNegLimit && y.hardLimits);
        QVERIFY(z.hasPosLimit && !z.hasNegLimit && z.hardLimits);
    }

    void virtualSwitchesAreMposPlusPulloff() {
        const auto cfg = FluidConfig::load(QStringLiteral(APP_FLUID_CONFIG_PATH));
        QVERIFY(cfg.has_value());
        QCOMPARE(cfg->axes[0].switchMposMm(), 176.0);
        QCOMPARE(cfg->axes[1].switchMposMm(), 296.0);
        QCOMPARE(cfg->axes[2].switchMposMm(), 173.0);
    }

    void readsToolSpindleAndGlobals() {
        const auto cfg = FluidConfig::load(QStringLiteral(APP_FLUID_CONFIG_PATH));
        QVERIFY(cfg.has_value());
        QVERIFY(cfg->hasToolSpindle);
        QVERIFY(cfg->interlock);
        QCOMPARE(cfg->laserToolNum, 100);
        QCOMPARE(cfg->gripperToolNum, 1);
        QCOMPARE(cfg->spindleMaxS, 1000.0);
        QCOMPARE(cfg->laserDetectAmps, 0.05);
        QCOMPARE(cfg->interlockSensor, QString("tool"));
        QVERIFY(cfg->offOnAlarm);
        QCOMPARE(cfg->plannerBlocks, 16);
        QVERIFY(!cfg->mustHome);
        QVERIFY(cfg->verboseErrors);
    }

    void commentedAxisAndCommentsAreIgnored() {
        const QString yaml =
            "axes:\n"
            "  homing_runs: 1   # comentario\n"
            "  x:\n"
            "    max_travel_mm: 50\n"
            "    homing:\n"
            "      mpos_mm: 10\n"
            "    motor0:\n"
            "      limit_neg_pin: gpio.14:pd   # un pin\n"
            "      pulloff_mm: 2\n"
            "  # a:\n"
            "  #   max_travel_mm: 360\n";
        const auto cfg = FluidConfig::parse(yaml);
        QVERIFY(cfg.has_value());
        QCOMPARE(cfg->homingRuns, 1);
        QVERIFY(cfg->axes[0].present);
        QVERIFY(!cfg->axes[1].present);
        QCOMPARE(cfg->axes[0].maxTravelMm, 50.0);
        QVERIFY(cfg->axes[0].hasNegLimit);
        QVERIFY(!cfg->axes[0].hasPosLimit);
        // Valores por defecto del firmware (Machine/Homing.h)
        QCOMPARE(cfg->axes[0].seekMmPerMin, 200.0);
        QCOMPARE(cfg->axes[0].switchMposMm(), 12.0);
    }

    void missingAxesIsAnError() {
        QString error;
        QVERIFY(!FluidConfig::parse("name: nada\n", &error).has_value());
        QVERIFY(!error.isEmpty());
    }
};

QTEST_GUILESS_MAIN(FluidConfigTest)
#include "test_fluid_config.moc"
