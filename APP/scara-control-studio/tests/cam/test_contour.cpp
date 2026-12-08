#include <QtTest/QtTest>
#include "../../src/cam/core/contour.h"

class TestContour : public QObject {
    Q_OBJECT

private slots:
    void laserPowerAtUsesUniformFallbackWhenEmpty();
    void laserPowerAtScalesPerPointIntensity();
    void laserPowerAtScalesByMaxPowerCeiling();
    void laserPowerAtClampsOutOfRangeIntensity();
};

void TestContour::laserPowerAtUsesUniformFallbackWhenEmpty() {
    Contour contour({QPointF(0, 0), QPointF(1, 0)});
    // point_power vacío -> modo vectorial: la potencia es la misma en todo el contorno.
    QCOMPARE(contour.laserPowerAt(0, 200.0), 200);
    QCOMPARE(contour.laserPowerAt(1, 200.0), 200);
}

void TestContour::laserPowerAtScalesPerPointIntensity() {
    Contour contour({QPointF(0, 0), QPointF(1, 0), QPointF(2, 0)});
    contour.point_power = {0.0, 0.5, 1.0};

    QCOMPARE(contour.laserPowerAt(0, 255.0), 0);
    QCOMPARE(contour.laserPowerAt(1, 255.0), 127); // 0.5 * 255 = 127.5 -> truncado a 127
    QCOMPARE(contour.laserPowerAt(2, 255.0), 255);
}

void TestContour::laserPowerAtScalesByMaxPowerCeiling() {
    Contour contour({QPointF(0, 0)});
    contour.point_power = {1.0};

    // El techo de potencia (segundo argumento) es el que define el máximo,
    // no siempre 255 - lo fija RasterGenerator::setMaxLaserPower.
    QCOMPARE(contour.laserPowerAt(0, 100.0), 100);
}

void TestContour::laserPowerAtClampsOutOfRangeIntensity() {
    Contour contour({QPointF(0, 0), QPointF(1, 0)});
    contour.point_power = {1.5, -0.2}; // fuera de rango, no debería pasar en la práctica

    QCOMPARE(contour.laserPowerAt(0, 255.0), 255);
    QCOMPARE(contour.laserPowerAt(1, 255.0), 0);
}

QTEST_GUILESS_MAIN(TestContour)
#include "test_contour.moc"
