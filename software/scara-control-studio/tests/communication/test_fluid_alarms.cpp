// La tabla de alarmas de la app contra firmware/FluidNC/src/Alarm.h (solo lectura).
// Si la carpeta del firmware no está junto a la app, la comparación se omite.
#include <QtTest>
#include <QFile>
#include <QRegularExpression>
#include "communication/fluid/fluid_alarms.h"

class FluidAlarmsTest : public QObject {
    Q_OBJECT

private slots:
    void everyFirmwareAlarmHasASpanishName() {
        QFile header(QStringLiteral(FLUIDNC_SRC_DIR "/Alarm.h"));
        if (!header.exists()) {
            QSKIP("No está la carpeta del firmware FluidNC: comparación omitida");
        }
        QVERIFY(header.open(QIODevice::ReadOnly | QIODevice::Text));
        const QString text = QString::fromUtf8(header.readAll());

        // "    HardLimit             = 1,"
        const QRegularExpression entry(R"(^\s*(\w+)\s*=\s*(\d+)\s*,)",
                                       QRegularExpression::MultilineOption);
        int highest = 0;
        int count = 0;
        for (auto it = entry.globalMatch(text); it.hasNext();) {
            const auto match = it.next();
            const int code = match.captured(2).toInt();
            if (code == 0) continue;   // None
            ++count;
            highest = std::max(highest, code);
            QVERIFY2(FluidAlarms::spanishName(code) != "Alarma desconocida",
                     qPrintable(QString("ALARM:%1 (%2) sin nombre en español")
                                    .arg(code).arg(match.captured(1))));
        }
        QVERIFY(count > 0);
        QCOMPARE(highest, FluidAlarms::kLastKnown);
    }

    void criticalAlarmsNeedReset() {
        for (int code = 0; code <= FluidAlarms::kLastKnown + 1; ++code) {
            QCOMPARE(FluidAlarms::needsReset(code), code == 1 || code == 2 || code == 13);
        }
        QVERIFY(FluidAlarms::advice(1).contains("$X no basta"));
        QVERIFY(!FluidAlarms::advice(9).contains("$X no basta"));
    }
};

QTEST_GUILESS_MAIN(FluidAlarmsTest)
#include "test_fluid_alarms.moc"
