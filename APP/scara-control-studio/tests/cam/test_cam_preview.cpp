// Vista previa del CAM: mismo marco para imagen y trayectoria, encuadre
// automático y zoom con la rueda. Solo dibujo: no hay robot de por medio.
#include <QtTest>
#include <QWheelEvent>
#include "cam/preview/cam_preview_widget.h"

namespace {
    // Imagen de 200x100 px que mide 50x25 mm (0.25 mm/px)
    ImageData makeImage() {
        ImageData image;
        image.original_image = QImage(200, 100, QImage::Format_RGB32);
        image.original_image.fill(Qt::white);
        image.image_size_px = image.original_image.size();
        image.setPhysicalSize(QSizeF(50.0, 25.0));
        return image;
    }

    // Trayectoria como la genera el CAM: pixelToMm + posición de grabado
    Toolpath makeToolpath(const ImageData& image, const QPointF& placement) {
        std::vector<QPointF> points;
        for (QPointF px : {QPointF(0, 0), QPointF(200, 0), QPointF(200, 100), QPointF(0, 100)}) {
            points.push_back(image.pixelToMm(px) + placement);
        }
        Toolpath toolpath;
        toolpath.addContour(Contour(points, true, 1.0));
        toolpath.feedrate = 1000.0;
        return toolpath;
    }

    bool insideWidget(const QWidget& widget, const QPointF& p) {
        return p.x() >= -0.5 && p.y() >= -0.5 &&
               p.x() <= widget.width() + 0.5 && p.y() <= widget.height() + 0.5;
    }

    bool near(const QPointF& a, const QPointF& b, double tolerance = 0.01) {
        return std::abs(a.x() - b.x()) < tolerance && std::abs(a.y() - b.y()) < tolerance;
    }

    void wheel(QWidget& widget, const QPointF& at, int delta) {
        QWheelEvent event(at, widget.mapToGlobal(at), QPoint(), QPoint(0, delta),
                          Qt::NoButton, Qt::NoModifier, Qt::NoScrollPhase, false);
        QApplication::sendEvent(&widget, &event);
    }
}

class CamPreviewTest : public QObject {
    Q_OBJECT

    std::unique_ptr<CamPreviewWidget> preview_;
    const QPointF placement_{-50.0, 200.0};   // la posición de grabado por defecto

private slots:
    void init() {
        preview_ = std::make_unique<CamPreviewWidget>();
        preview_->resize(400, 300);
        preview_->show();
        QVERIFY(QTest::qWaitForWindowExposed(preview_.get()));
    }

    void cleanup() { preview_.reset(); }

    // 1. La imagen está donde caen los puntos que se generan con ella
    void imageAndToolpathShareFrame() {
        const ImageData image = makeImage();
        preview_->setPlacement(placement_);
        preview_->setImage(image);
        const Toolpath toolpath = makeToolpath(image, placement_);
        preview_->setToolpath(toolpath);

        QCOMPARE(preview_->imageRectMm(), QRectF(placement_, QSizeF(50.0, 25.0)));
        // Las esquinas de la trayectoria coinciden con las de la imagen en pantalla
        const QRectF mm = preview_->imageRectMm();
        const auto& corners = toolpath.contours.front().points;
        QVERIFY(near(preview_->camToView(corners[0]), preview_->camToView(mm.topLeft())));
        QVERIFY(near(preview_->camToView(corners[2]), preview_->camToView(mm.bottomRight())));
        QCOMPARE(preview_->contentRectMm(), mm);
    }

    // Mover la posición de grabado mueve la imagen igual que la trayectoria
    void placementMovesImage() {
        preview_->setImage(makeImage());
        preview_->setPlacement(QPointF(10.0, 20.0));
        QCOMPARE(preview_->imageRectMm().topLeft(), QPointF(10.0, 20.0));
    }

    // La vista previa nunca toca la trayectoria que se simula o ejecuta
    void previewDoesNotChangeToolpath() {
        const ImageData image = makeImage();
        Toolpath toolpath = makeToolpath(image, placement_);
        const std::vector<QPointF> before = toolpath.contours.front().points;
        preview_->setImage(image);
        preview_->setToolpath(toolpath);
        wheel(*preview_, QPointF(100, 100), 240);
        preview_->resize(500, 350);
        preview_->fitToView();
        QCOMPARE(toolpath.contours.front().points, before);
    }

    // 2. Al cargar y al generar se ve todo
    void fitShowsEverythingOnLoadAndGenerate() {
        const ImageData image = makeImage();
        preview_->setPlacement(placement_);
        preview_->setImage(image);
        QRectF mm = preview_->imageRectMm();
        QVERIFY(insideWidget(*preview_, preview_->camToView(mm.topLeft())));
        QVERIFY(insideWidget(*preview_, preview_->camToView(mm.bottomRight())));

        // Una trayectoria más grande que la imagen también entra completa
        Toolpath toolpath = makeToolpath(image, placement_);
        toolpath.addContour(Contour({placement_ + QPointF(-30, -10), placement_ + QPointF(90, 60)},
                                    false, 1.0));
        preview_->setToolpath(toolpath);
        mm = preview_->contentRectMm();
        QVERIFY(insideWidget(*preview_, preview_->camToView(mm.topLeft())));
        QVERIFY(insideWidget(*preview_, preview_->camToView(mm.bottomRight())));
    }

    // 2. Al cambiar el tamaño sigue viéndose todo
    void resizeRefits() {
        preview_->setPlacement(placement_);
        preview_->setImage(makeImage());
        const double zoom_before = preview_->zoom();
        preview_->resize(800, 600);
        QVERIFY(preview_->zoom() > zoom_before);   // aprovecha el espacio nuevo
        const QRectF mm = preview_->imageRectMm();
        QVERIFY(insideWidget(*preview_, preview_->camToView(mm.topLeft())));
        QVERIFY(insideWidget(*preview_, preview_->camToView(mm.bottomRight())));
    }

    // 2. Doble clic reajusta después de hacer zoom a mano
    void doubleClickRefits() {
        preview_->setPlacement(placement_);
        preview_->setImage(makeImage());
        const double fitted = preview_->zoom();
        wheel(*preview_, QPointF(50, 50), 600);
        QVERIFY(preview_->zoom() > fitted);
        QTest::mouseDClick(preview_.get(), Qt::LeftButton, Qt::NoModifier, QPoint(200, 150));
        QVERIFY(qFuzzyCompare(preview_->zoom(), fitted));
    }

    // 3. Un paso de rueda aplica el zoom UNA vez y deja fijo el punto bajo el ratón
    void wheelZoomsOnceAroundMouse() {
        preview_->setPlacement(placement_);
        preview_->setImage(makeImage());
        const double zoom_before = preview_->zoom();
        const QPointF mouse(120.0, 90.0);
        const QPointF under_mouse = preview_->viewToCam(mouse);

        wheel(*preview_, mouse, 120);   // un paso de rueda = ×1.1
        QVERIFY(qFuzzyCompare(preview_->zoom(), zoom_before * 1.1));   // no ×1.21
        QVERIFY(near(preview_->viewToCam(mouse), under_mouse, 1e-6));

        wheel(*preview_, mouse, -120);
        QVERIFY(near(preview_->viewToCam(mouse), under_mouse, 1e-6));
    }
};

QTEST_MAIN(CamPreviewTest)
#include "test_cam_preview.moc"
