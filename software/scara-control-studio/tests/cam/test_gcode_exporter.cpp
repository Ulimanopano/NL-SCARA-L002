#include <QtTest/QtTest>
#include <QRegularExpression>
#include "../../src/cam/exporters/gcode_exporter.h"
#include "../../src/cam/core/toolpath_types.h"
#include "../../src/cam/exporters/plan_toolpath.h"
#include "../../src/control/safety/gcode_validator.h"

namespace {
ToolPathPoint makePoint(double theta1, double theta2, double z, double feedrate, bool cutting, int power) {
    ToolPathPoint p;
    p.x = theta1; p.y = theta2; p.z = z;
    p.theta1 = theta1; p.theta2 = theta2;
    p.feedrate = feedrate;
    p.is_cutting = cutting;
    p.laser_power = power;
    return p;
}
}

class TestGCodeExporter : public QObject {
    Q_OBJECT

private slots:
    void constantPowerWithinCutEmitsSinglePowerCommand();
    void powerChangeWithinCutTravelsInsideTheMove();
    void generatedJobPassesTheValidator();
    void headerSelectsLaserToolWithLaserOff();
    void plannedJobKeepsHeightWhileApproachingAndEndsRetracted();
};

void TestGCodeExporter::constantPowerWithinCutEmitsSinglePowerCommand() {
    ToolPath toolpath;
    toolpath.add_point(makePoint(10, 20, 3, 800, true, 200));
    toolpath.add_point(makePoint(15, 20, 3, 800, true, 200));
    toolpath.add_point(makePoint(20, 20, 3, 800, true, 200));

    GCodeExporter exporter;
    QString gcode = exporter.generate_gcode(toolpath, GCodeConfig());

    QCOMPARE(gcode.count("M4 S200"), 1);
    QCOMPARE(gcode.count("M5"), 2); // header + footer únicamente: el láser no se apaga entre puntos
}

void TestGCodeExporter::powerChangeWithinCutTravelsInsideTheMove() {
    ToolPath toolpath;
    toolpath.add_point(makePoint(10, 20, 3, 800, true, 100));
    toolpath.add_point(makePoint(15, 20, 3, 800, true, 200)); // cambia la potencia, sigue cortando
    toolpath.add_point(makePoint(20, 20, 3, 800, true, 200)); // misma potencia que el anterior

    GCodeExporter exporter;
    QString gcode = exporter.generate_gcode(toolpath, GCodeConfig());

    QCOMPARE(gcode.count("M4 S100"), 1);
    // Un "M4 S200" suelto haría que FluidNC vaciara el planificador y el brazo
    // frenara en cada cambio de tono: la potencia va en la misma línea del G1
    QCOMPARE(gcode.count("M4"), 1);
    QVERIFY2(gcode.contains("G1 X15.000 Y20.000 Z3.000 F800.0 S200\n"), qPrintable(gcode));
    QVERIFY2(gcode.contains("G1 X20.000 Y20.000 Z3.000 F800.0\n"), qPrintable(gcode));
    QCOMPARE(gcode.count("M5"), 2); // header + footer: el láser nunca se apaga entre puntos de corte
}

// El trabajo elige la herramienta láser (T100) una vez, con el láser ya apagado
// y antes de cualquier movimiento o potencia
void TestGCodeExporter::headerSelectsLaserToolWithLaserOff() {
    ToolPath toolpath;
    toolpath.add_point(makePoint(10, 200, 3, 800, false, 0));
    toolpath.add_point(makePoint(15, 200, 3, 800, true, 200));

    const QString gcode = GCodeExporter().generate_gcode(toolpath, GCodeConfig());

    QCOMPARE(gcode.count("M6"), 1);
    const int m6 = gcode.indexOf(QRegularExpression("^M6 T100\\b", QRegularExpression::MultilineOption));
    QVERIFY(m6 >= 0);
    QVERIFY(gcode.indexOf("M5") < m6);
    QVERIFY(m6 < gcode.indexOf("G0 X10"));
    QVERIFY(m6 < gcode.indexOf("M4 S200"));
}

void TestGCodeExporter::generatedJobPassesTheValidator() {
    ToolPath toolpath;
    toolpath.add_point(makePoint(10, 200, 3, 800, false, 0)); // viaje inicial, láser apagado
    toolpath.add_point(makePoint(15, 200, 3, 800, true, 200));

    GCodeExporter exporter;
    QString gcode = exporter.generate_gcode(toolpath, GCodeConfig());

    // El primer movimiento va con el láser apagado
    QVERIFY(gcode.indexOf("G0 X10") < gcode.indexOf("M4 S200"));

    std::vector<std::string> lines;
    for (const QString& line : gcode.split('\n')) {
        lines.push_back(line.toStdString());
    }
    const auto result = GCodeValidator().validate(lines);
    QVERIFY2(result.ok, result.message.c_str());
}

void TestGCodeExporter::plannedJobKeepsHeightWhileApproachingAndEndsRetracted() {
    const scara::RobotSpec spec;
    const scara::PathPlanner planner(spec);
    const auto center = planner.kinematics().forward({60, 200, spec.work_z_mm});

    scara::Stroke stroke;
    stroke.points = {{center.x - 10, center.y}, {center.x + 10, center.y}};
    stroke.power = {0, 150};
    const scara::Plan plan = planner.planJob({stroke}, 800.0, spec.home);
    QVERIFY2(plan.ok(), plan.error.c_str());

    const QString gcode = GCodeExporter().generate_gcode(toToolPath(plan), GCodeConfig());
    const QStringList lines = gcode.split('\n', Qt::SkipEmptyParts);
    const QStringList moves = lines.filter(QRegularExpression("^G[01] "));

    QVERIFY(moves.size() > 20);                 // la recta va partida en tramos
    QVERIFY(moves.first().startsWith("G0 X"));  // colocarse sin cambiar la altura
    QVERIFY(!moves.first().contains('Z'));
    QCOMPARE(moves.last(), QString("G0 Z10.000"));
    QCOMPARE(gcode.count("M4 S150"), 1);
    QVERIFY(gcode.indexOf("M4 S150") < gcode.indexOf("G1 "));

    std::vector<std::string> job;
    for (const QString& line : lines) {
        job.push_back(line.toStdString());
    }
    const auto result = GCodeValidator().validate(job);
    QVERIFY2(result.ok, result.message.c_str());
}

QTEST_GUILESS_MAIN(TestGCodeExporter)
#include "test_gcode_exporter.moc"
