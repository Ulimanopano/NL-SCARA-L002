#include <QtTest/QtTest>
#include "../../src/cam/generators/raster_generator.h"
#include "../../src/common/constants.h"

namespace {
ImageData makeImageData(const QImage& img) {
    ImageData data;
    data.original_image = img;
    data.processed_image = img;
    data.image_size_px = img.size();
    data.setPhysicalSize(QSizeF(img.width(), img.height())); // escala 1:1, mm == px
    return data;
}
}

class TestRasterGenerator : public QObject {
    Q_OBJECT

private slots:
    void detailLevelsMapToExpectedTargets();
    void generateRasterReturnsEmptyForInvalidImage();
    void generateRasterReturnsEmptyForTooSmallImage();
    void generateRasterClampsToImagePixelSize();
    void generateRasterAlternatesDirectionZigzag();
    void generateRasterMapsDarkToHighPowerByDefault();
    void generateRasterInvertPowerFlipsMapping();
};

void TestRasterGenerator::detailLevelsMapToExpectedTargets() {
    RasterGenerator gen;

    gen.setDetail(RasterDetail::Low);
    QCOMPARE(gen.targetLineCountForDetail(), 100);
    QCOMPARE(gen.targetColumnCountForDetail(), 80);

    gen.setDetail(RasterDetail::Medium);
    QCOMPARE(gen.targetLineCountForDetail(), 250);
    QCOMPARE(gen.targetColumnCountForDetail(), 180);

    gen.setDetail(RasterDetail::High);
    QCOMPARE(gen.targetLineCountForDetail(), RobotConstants::MAX_RASTER_LINES);
    QCOMPARE(gen.targetColumnCountForDetail(), RobotConstants::MAX_RASTER_WIDTH);
}

void TestRasterGenerator::generateRasterReturnsEmptyForInvalidImage() {
    RasterGenerator gen;
    ImageData invalid; // original_image nula -> isValid() == false

    Toolpath toolpath = gen.generateRaster(invalid);

    QVERIFY(toolpath.contours.empty());
    QCOMPARE(gen.lastLineCount(), 0);
    QCOMPARE(gen.lastColumnCount(), 0);
}

void TestRasterGenerator::generateRasterReturnsEmptyForTooSmallImage() {
    QImage img(1, 1, QImage::Format_Grayscale8);
    img.fill(Qt::black);

    RasterGenerator gen;
    Toolpath toolpath = gen.generateRaster(makeImageData(img));

    QVERIFY(toolpath.contours.empty());
}

void TestRasterGenerator::generateRasterClampsToImagePixelSize() {
    // Imagen de 4x4: incluso con detalle Alto (objetivo 500x300 líneas/columnas),
    // no tiene sentido muestrear más líneas/columnas que píxeles reales tiene la imagen.
    QImage img(4, 4, QImage::Format_Grayscale8);
    img.fill(Qt::gray);

    RasterGenerator gen;
    gen.setDetail(RasterDetail::High);
    Toolpath toolpath = gen.generateRaster(makeImageData(img));

    QCOMPARE(gen.lastLineCount(), 4);
    QCOMPARE(gen.lastColumnCount(), 4);
    QCOMPARE(toolpath.contours.size(), size_t(4));
    for (const Contour& c : toolpath.contours) {
        QCOMPARE(c.points.size(), size_t(4));
        QCOMPARE(c.point_power.size(), size_t(4));
        QVERIFY(!c.is_closed);
    }
}

void TestRasterGenerator::generateRasterAlternatesDirectionZigzag() {
    QImage img(4, 4, QImage::Format_Grayscale8);
    img.fill(Qt::gray);

    RasterGenerator gen;
    Toolpath toolpath = gen.generateRaster(makeImageData(img));

    QCOMPARE(toolpath.contours.size(), size_t(4));

    // Línea 0 (par): izquierda a derecha -> X creciente.
    const Contour& line0 = toolpath.contours[0];
    QVERIFY(line0.points.front().x() < line0.points.back().x());

    // Línea 1 (impar): derecha a izquierda -> X decreciente.
    const Contour& line1 = toolpath.contours[1];
    QVERIFY(line1.points.front().x() > line1.points.back().x());
}

void TestRasterGenerator::generateRasterMapsDarkToHighPowerByDefault() {
    // Imagen 2x2: mitad izquierda negra, mitad derecha blanca.
    QImage img(2, 2, QImage::Format_Grayscale8);
    img.setPixel(0, 0, qRgb(0, 0, 0));
    img.setPixel(1, 0, qRgb(255, 255, 255));
    img.setPixel(0, 1, qRgb(0, 0, 0));
    img.setPixel(1, 1, qRgb(255, 255, 255));

    RasterGenerator gen; // invert_power_ = false por defecto
    Toolpath toolpath = gen.generateRaster(makeImageData(img));

    QCOMPARE(toolpath.contours.size(), size_t(2));
    const Contour& line0 = toolpath.contours[0]; // izquierda a derecha: negro, blanco
    QCOMPARE(line0.point_power.size(), size_t(2));
    QVERIFY(line0.point_power[0] > 0.9);  // negro -> potencia alta
    QVERIFY(line0.point_power[1] < 0.1);  // blanco -> potencia baja
}

void TestRasterGenerator::generateRasterInvertPowerFlipsMapping() {
    QImage img(2, 2, QImage::Format_Grayscale8);
    img.setPixel(0, 0, qRgb(0, 0, 0));
    img.setPixel(1, 0, qRgb(255, 255, 255));
    img.setPixel(0, 1, qRgb(0, 0, 0));
    img.setPixel(1, 1, qRgb(255, 255, 255));

    RasterGenerator gen;
    gen.setInvertPower(true);
    Toolpath toolpath = gen.generateRaster(makeImageData(img));

    const Contour& line0 = toolpath.contours[0];
    QVERIFY(line0.point_power[0] < 0.1);  // negro -> potencia baja (invertido)
    QVERIFY(line0.point_power[1] > 0.9);  // blanco -> potencia alta (invertido)
}

QTEST_GUILESS_MAIN(TestRasterGenerator)
#include "test_raster_generator.moc"
