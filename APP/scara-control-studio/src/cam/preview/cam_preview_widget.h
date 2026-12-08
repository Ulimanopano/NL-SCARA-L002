#pragma once
#include <QWidget>
#include <QImage>
#include <QPainter>
#include <QMouseEvent>
#include <QWheelEvent>
#include "../core/image_data.h"
#include "../core/toolpath.h"
#include "../core/contour.h"

// Vista previa 2D del CAM. Imagen y trayectoria se dibujan en el MISMO marco
// (mm, el de la trayectoria): la imagen ocupa desde la posición de grabado
// X/Y hasta X+ancho, Y+alto, igual que los puntos que genera el CAM.
// Solo dibuja: no cambia las coordenadas de la trayectoria.
class CamPreviewWidget : public QWidget {
    Q_OBJECT

public:
    CamPreviewWidget(QWidget* parent = nullptr);
    ~CamPreviewWidget() = default;

    // Data setting
    void setImage(const ImageData& image);
    void setToolpath(const Toolpath& toolpath);
    void clearToolpath();   // la trayectoria mostrada ya no vale
    void clear();
    // Posición de grabado (mm): dónde cae la esquina de la imagen en la mesa
    void setPlacement(const QPointF& placement_mm);

    bool hasImage() const { return current_image_.isValid(); }
    bool hasToolpath() const { return current_toolpath_.isValid(); }

    // View controls
    void zoomIn();
    void zoomOut();
    // Encuadra imagen y trayectoria (también con doble clic)
    void fitToView();
    void resetView();

    // Geometría de la vista (mm del CAM ↔ píxeles del widget)
    QRectF imageRectMm() const;      // rectángulo de la imagen en mm
    QRectF contentRectMm() const;    // imagen ∪ trayectoria, en mm
    QPointF camToView(const QPointF& cam_point) const;
    QPointF viewToCam(const QPointF& view_point) const;
    double zoom() const { return zoom_factor_; }   // píxeles por mm

signals:
    void imageClicked(const QPointF& cam_coords);

protected:
    void paintEvent(QPaintEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseDoubleClickEvent(QMouseEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;
    void resizeEvent(QResizeEvent* event) override;

private:
    // Data
    ImageData current_image_;
    Toolpath current_toolpath_;
    ToolpathStyle style_;
    QPointF placement_mm_;

    // Vista: zoom (px/mm) y punto del CAM que queda en el centro del widget
    double zoom_factor_;
    QPointF view_center_;
    // true mientras el usuario no haya movido la vista a mano: al cambiar el
    // tamaño se vuelve a encuadrar. El doble clic lo reactiva.
    bool auto_fit_ = true;
    QPointF last_pan_pos_;

    // Drawing
    void drawImage(QPainter& painter);
    void drawToolpath(QPainter& painter);
    void drawGrid(QPainter& painter);
};
