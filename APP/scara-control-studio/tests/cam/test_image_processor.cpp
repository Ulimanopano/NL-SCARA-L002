#include <QtTest/QtTest>
#include <cmath>
#include "../../src/cam/processors/image_processor.h"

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

class TestImageProcessor : public QObject {
    Q_OBJECT

private slots:
    void addCellSegmentsInterpolatesDiagonalCorner();
    void addCellSegmentsResolvesSaddleCaseCorrectly();
    void extractContoursTracesSolidSquare();
    void extractContoursTracesShapeWithHole();
    void detectCornersFindsSquareCorners();
    void detectCornersIgnoresSmoothCircle();
    void chaikinOpenKeepsEndpointsFixed();
    void smoothContoursKeepsSquareCornersSharp();
    void smoothContoursRoundsCircleEvenly();
    void stitchSegmentsDoesNotDuplicateClosingPoint();
};

void TestImageProcessor::addCellSegmentsInterpolatesDiagonalCorner() {
    // Celda 2x2: TL oscuro (50), TR/BR/BL claros (200). Umbral default 100.
    QImage img(2, 2, QImage::Format_Grayscale8);
    img.setPixel(0, 0, qRgb(50, 50, 50));   // TL
    img.setPixel(1, 0, qRgb(200, 200, 200)); // TR
    img.setPixel(1, 1, qRgb(200, 200, 200)); // BR
    img.setPixel(0, 1, qRgb(200, 200, 200)); // BL

    ImageProcessor processor;
    QCOMPARE(processor.getThreshold(), 100);

    std::vector<std::pair<QPointF, QPointF>> segments;
    processor.addCellSegments(img, 0, 0, segments);

    QCOMPARE(segments.size(), size_t(1));

    // t = (100 - 50) / (200 - 50) = 1/3
    const double expected_t = 1.0 / 3.0;
    QPointF a = segments[0].first;
    QPointF b = segments[0].second;

    // El segmento debe conectar el punto interpolado del lado superior
    // (aprox (0.333, 0)) con el del lado izquierdo (aprox (0, 0.333)),
    // en cualquier orden.
    bool matches =
        (qAbs(a.x() - expected_t) < 1e-6 && qAbs(a.y()) < 1e-6 &&
         qAbs(b.x()) < 1e-6 && qAbs(b.y() - expected_t) < 1e-6) ||
        (qAbs(b.x() - expected_t) < 1e-6 && qAbs(b.y()) < 1e-6 &&
         qAbs(a.x()) < 1e-6 && qAbs(a.y() - expected_t) < 1e-6);

    QVERIFY(matches);
}

void TestImageProcessor::addCellSegmentsResolvesSaddleCaseCorrectly() {
    // Celda 2x2 en patrón "silla de montar" (tablero de ajedrez):
    // TL/BR oscuros (0), TR/BL claros (255). Umbral default 100.
    //
    // center = (0 + 255 + 0 + 255) / 4 = 127.5
    // (center < threshold_) == false; iTL == true (0 < 100) -> no coinciden,
    // por lo que el centro comparte clase con TR/BL (ambos "false"), y el
    // límite debe aislar las esquinas TL y BR: (top,left) y (bottom,right).
    QImage img(2, 2, QImage::Format_Grayscale8);
    img.setPixel(0, 0, qRgb(0, 0, 0));       // TL oscuro
    img.setPixel(1, 0, qRgb(255, 255, 255)); // TR claro
    img.setPixel(1, 1, qRgb(0, 0, 0));       // BR oscuro
    img.setPixel(0, 1, qRgb(255, 255, 255)); // BL claro

    ImageProcessor processor;
    QCOMPARE(processor.getThreshold(), 100);

    std::vector<std::pair<QPointF, QPointF>> segments;
    processor.addCellSegments(img, 0, 0, segments);

    QCOMPARE(segments.size(), size_t(2));

    // topPoint: t = (100-0)/(255-0) sobre el lado superior (TL->TR)
    const double t_top_left = 100.0 / 255.0;   // ~0.392157, en el lado superior e izquierdo
    // bottomPoint/rightPoint: t = (100-255)/(0-255) sobre lados que van de claro a oscuro
    const double t_bottom_right = 155.0 / 255.0; // ~0.607843
    const double eps = 1e-4;

    QPointF topPoint(t_top_left, 0.0);
    QPointF leftPoint(0.0, t_top_left);
    QPointF bottomPoint(t_bottom_right, 1.0);
    QPointF rightPoint(1.0, t_bottom_right);

    auto pointsMatch = [eps](const QPointF& a, const QPointF& b) {
        return qAbs(a.x() - b.x()) < eps && qAbs(a.y() - b.y()) < eps;
    };
    auto segmentMatches = [&](const std::pair<QPointF, QPointF>& seg,
                              const QPointF& p1, const QPointF& p2) {
        return (pointsMatch(seg.first, p1) && pointsMatch(seg.second, p2)) ||
               (pointsMatch(seg.first, p2) && pointsMatch(seg.second, p1));
    };

    // Se espera un segmento que conecte top-left (aislando TL) y otro que
    // conecte bottom-right (aislando BR). La versión invertida (previa al
    // arreglo) habría producido top-right y bottom-left en su lugar.
    bool hasTopLeftSegment =
        segmentMatches(segments[0], topPoint, leftPoint) ||
        segmentMatches(segments[1], topPoint, leftPoint);
    bool hasBottomRightSegment =
        segmentMatches(segments[0], bottomPoint, rightPoint) ||
        segmentMatches(segments[1], bottomPoint, rightPoint);

    QVERIFY(hasTopLeftSegment);
    QVERIFY(hasBottomRightSegment);

    // Verificar explícitamente que NO se produjo el emparejamiento invertido
    // (top-right / bottom-left), que es lo que generaba el código previo al
    // arreglo para este mismo caso.
    bool hasInvertedTopRightSegment =
        segmentMatches(segments[0], topPoint, rightPoint) ||
        segmentMatches(segments[1], topPoint, rightPoint);
    bool hasInvertedBottomLeftSegment =
        segmentMatches(segments[0], bottomPoint, leftPoint) ||
        segmentMatches(segments[1], bottomPoint, leftPoint);

    QVERIFY(!hasInvertedTopRightSegment);
    QVERIFY(!hasInvertedBottomLeftSegment);
}

void TestImageProcessor::extractContoursTracesSolidSquare() {
    // Imagen 10x10 blanca con un cuadrado negro sólido de 4x4 en el centro.
    QImage img(10, 10, QImage::Format_Grayscale8);
    img.fill(Qt::white);
    for (int y = 3; y < 7; ++y) {
        for (int x = 3; x < 7; ++x) {
            img.setPixel(x, y, qRgb(0, 0, 0));
        }
    }

    ImageProcessor processor;
    ImageData data = makeImageData(img);
    std::vector<Contour> contours = processor.extractContours(data);

    QCOMPARE(contours.size(), size_t(1));
    QVERIFY(contours[0].points.size() >= 4);

    // Todos los vértices deben caer cerca del borde real del cuadrado (x/y
    // entre 3 y 7), no en los centros de los píxeles internos/externos (que
    // serían enteros 3..6, como producía el trazador Moore-Neighbor viejo).
    //
    // NOTA: con threshold_ default = 100 (no 127.5, el punto medio del rango
    // 0-255), la interpolación lineal de addCellSegments entre un vértice
    // blanco (255) y uno negro (0) no cruza exactamente en el límite "ingenuo"
    // x=3/x=7 entre columnas de píxeles: cruza en threshold_/255 = 0.392 de
    // distancia hacia el lado oscuro, dando ~2.608 y ~6.392 (verificado
    // numéricamente). El margen 2.5-6.6 acota la región donde deben caer los
    // vértices sin sobreajustar al valor exacto del threshold_ actual.
    //
    // Ese rango por sí solo NO basta: [2.5, 6.6] contiene los enteros
    // {3,4,5,6}, que es justo lo que producía el trazador viejo (centro de
    // píxel). Por eso se agrega una segunda comprobación explícita: ningún
    // vértice puede caer exactamente (ni muy cerca) de una coordenada entera,
    // lo que sí detectaría una regresión a ese trazado por centro de píxel.
    for (const QPointF& p : contours[0].points) {
        QVERIFY(p.x() >= 2.5 && p.x() <= 6.6);
        QVERIFY(p.y() >= 2.5 && p.y() <= 6.6);

        // Precisión subpíxel real: ningún vértice debe caer exactamente en un
        // píxel entero (eso sería el trazador viejo por centro de píxel).
        double distFromIntegerX = qAbs(p.x() - std::round(p.x()));
        double distFromIntegerY = qAbs(p.y() - std::round(p.y()));
        QVERIFY(distFromIntegerX > 0.1 || distFromIntegerY > 0.1);
    }
}

void TestImageProcessor::extractContoursTracesShapeWithHole() {
    // Anillo: cuadrado negro de 8x8 con un hueco blanco de 2x2 en el centro.
    QImage img(12, 12, QImage::Format_Grayscale8);
    img.fill(Qt::white);
    for (int y = 2; y < 10; ++y) {
        for (int x = 2; x < 10; ++x) {
            img.setPixel(x, y, qRgb(0, 0, 0));
        }
    }
    for (int y = 5; y < 7; ++y) {
        for (int x = 5; x < 7; ++x) {
            img.setPixel(x, y, qRgb(255, 255, 255));
        }
    }

    ImageProcessor processor;
    ImageData data = makeImageData(img);
    std::vector<Contour> contours = processor.extractContours(data);

    QCOMPARE(contours.size(), size_t(2)); // exterior + interior (hueco)
}

void TestImageProcessor::detectCornersFindsSquareCorners() {
    std::vector<QPointF> square = {
        QPointF(0, 0), QPointF(10, 0), QPointF(10, 10), QPointF(0, 10)
    };

    ImageProcessor processor;
    std::vector<bool> corners = processor.detectCorners(square, 30.0);

    QCOMPARE(corners.size(), size_t(4));
    for (bool isCorner : corners) {
        QVERIFY(isCorner);
    }
}

void TestImageProcessor::detectCornersIgnoresSmoothCircle() {
    std::vector<QPointF> circle;
    const int kNumPoints = 36;
    const double kRadius = 10.0;
    for (int i = 0; i < kNumPoints; ++i) {
        double angle = (2.0 * 3.14159265358979323846 * i) / kNumPoints;
        circle.emplace_back(kRadius * std::cos(angle), kRadius * std::sin(angle));
    }

    ImageProcessor processor;
    std::vector<bool> corners = processor.detectCorners(circle, 30.0);

    QCOMPARE(corners.size(), size_t(kNumPoints));
    for (bool isCorner : corners) {
        QVERIFY(!isCorner);
    }
}

void TestImageProcessor::chaikinOpenKeepsEndpointsFixed() {
    std::vector<QPointF> bend = { QPointF(0, 0), QPointF(10, 0), QPointF(10, 10) };

    ImageProcessor processor;
    std::vector<QPointF> smoothed = processor.chaikinOpen(bend, 1);

    QCOMPARE(smoothed.size(), size_t(6));
    QCOMPARE(smoothed.front(), QPointF(0, 0));
    QCOMPARE(smoothed.back(), QPointF(10, 10));

    QVERIFY(qAbs(smoothed[1].x() - 2.5) < 1e-9 && qAbs(smoothed[1].y()) < 1e-9);
    QVERIFY(qAbs(smoothed[2].x() - 7.5) < 1e-9 && qAbs(smoothed[2].y()) < 1e-9);
    QVERIFY(qAbs(smoothed[3].x() - 10.0) < 1e-9 && qAbs(smoothed[3].y() - 2.5) < 1e-9);
    QVERIFY(qAbs(smoothed[4].x() - 10.0) < 1e-9 && qAbs(smoothed[4].y() - 7.5) < 1e-9);
}

void TestImageProcessor::smoothContoursKeepsSquareCornersSharp() {
    std::vector<Contour> contours;
    contours.emplace_back(std::vector<QPointF>{
        QPointF(0, 0), QPointF(10, 0), QPointF(10, 10), QPointF(0, 10)
    }, true, 1.0);

    ImageProcessor processor;
    processor.smoothContours(contours);

    // Un cuadrado descrito solo por sus 4 esquinas no tiene nada que
    // suavizar entre esquina y esquina (son lados rectos): debe quedar
    // igual.
    QCOMPARE(contours[0].points.size(), size_t(4));
}

void TestImageProcessor::smoothContoursRoundsCircleEvenly() {
    std::vector<QPointF> circle;
    const int kNumPoints = 36;
    const double kRadius = 10.0;
    for (int i = 0; i < kNumPoints; ++i) {
        double angle = (2.0 * 3.14159265358979323846 * i) / kNumPoints;
        circle.emplace_back(kRadius * std::cos(angle), kRadius * std::sin(angle));
    }

    std::vector<Contour> contours;
    contours.emplace_back(circle, true, 1.0);

    ImageProcessor processor;
    processor.smoothContours(contours);

    // Sin esquinas detectadas, Chaikin se aplicó al lazo completo: más
    // puntos que el original, y ninguno se convierte en esquina real.
    QVERIFY(contours[0].points.size() > circle.size());
    std::vector<bool> corners = processor.detectCorners(contours[0].points, 30.0);
    for (bool isCorner : corners) {
        QVERIFY(!isCorner);
    }
}

void TestImageProcessor::stitchSegmentsDoesNotDuplicateClosingPoint() {
    // Un lazo cerrado armado a mano con 4 segmentos (un "diamante"),
    // simulando lo que addCellSegments produciría para un blob pequeño.
    QPointF a(0.5, 0.0);
    QPointF b(1.0, 0.5);
    QPointF c(0.5, 1.0);
    QPointF d(0.0, 0.5);

    std::vector<std::pair<QPointF, QPointF>> segments = {
        {a, b}, {b, c}, {c, d}, {d, a}
    };

    ImageProcessor processor;
    std::vector<std::vector<QPointF>> polylines = processor.stitchSegments(segments);

    QCOMPARE(polylines.size(), size_t(1));
    // 4 puntos únicos, NO 5: el punto de cierre no debe duplicarse, porque
    // un punto repetido rompe douglasPeucker (mide distancias respecto a
    // una "línea" de longitud cero entre el primer y el último punto, lo
    // que puede colapsar el contorno completo a ese único punto).
    QCOMPARE(polylines[0].size(), size_t(4));
    QVERIFY(polylines[0].front() != polylines[0].back());
}

QTEST_GUILESS_MAIN(TestImageProcessor)
#include "test_image_processor.moc"
