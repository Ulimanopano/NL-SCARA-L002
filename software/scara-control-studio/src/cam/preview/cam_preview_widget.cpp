#include "cam_preview_widget.h"
#include <QPaintEvent>
#include <QPainter>
#include <QPen>
#include <QBrush>
#include <QDebug>
#include <algorithm>
#include <cmath>

namespace {
QColor powerToColor(double power_0_1) {
    double t = std::clamp(power_0_1, 0.0, 1.0);
    // Potencia baja: rojo tenue; potencia alta: rojo intenso.
    int g = static_cast<int>(180 - 160 * t);
    int b = static_cast<int>(180 - 160 * t);
    return QColor(255, g, b);
}
}

namespace {
    // Margen al encuadrar (fracción del widget que ocupa el contenido)
    constexpr double kFitFill = 0.9;
}

CamPreviewWidget::CamPreviewWidget(QWidget* parent)
    : QWidget(parent), zoom_factor_(1.0), view_center_(0, 0) {

    setMinimumSize(220, 200);   // la ventana debe caber en 1366 px de ancho
    setMouseTracking(true);

    // Default style - más preciso y fino
    style_.cut_color = Qt::red;
    style_.travel_color = Qt::gray;
    style_.line_width = 1.0;  // Más fino para precisión
    style_.show_travel = false;  // No mostrar movimientos de viaje
}

void CamPreviewWidget::setImage(const ImageData& image) {
    current_image_ = image;
    fitToView();   // al cargar se ve todo
    update();
}

void CamPreviewWidget::setToolpath(const Toolpath& toolpath) {
    current_toolpath_ = toolpath;
    fitToView();   // al generar se ve todo
    update();
}

void CamPreviewWidget::clearToolpath() {
    current_toolpath_ = Toolpath();
    update();
}

void CamPreviewWidget::clear() {
    current_image_ = ImageData();
    current_toolpath_ = Toolpath();
    update();
}

void CamPreviewWidget::setPlacement(const QPointF& placement_mm) {
    placement_mm_ = placement_mm;
    if (auto_fit_) {
        fitToView();   // la imagen se movió: que siga a la vista
    }
    update();
}

void CamPreviewWidget::zoomIn() {
    zoom_factor_ *= 1.2;
    auto_fit_ = false;
    update();
}

void CamPreviewWidget::zoomOut() {
    zoom_factor_ *= 0.8;
    auto_fit_ = false;
    update();
}

QRectF CamPreviewWidget::imageRectMm() const {
    if (!current_image_.isValid()) return QRectF();
    // Mismo marco que pixelToMm() + la posición de grabado que suma el CAM
    return QRectF(current_image_.origin_offset_mm + placement_mm_,
                  current_image_.physical_size_mm);
}

QRectF CamPreviewWidget::contentRectMm() const {
    // Caja de imagen y trayectoria. A mano: QRectF::united ignora los puntos
    // (rectángulos de tamaño cero).
    bool any = false;
    double min_x = 0, min_y = 0, max_x = 0, max_y = 0;
    auto add = [&](const QPointF& p) {
        if (!any) { min_x = max_x = p.x(); min_y = max_y = p.y(); any = true; return; }
        min_x = std::min(min_x, p.x()); max_x = std::max(max_x, p.x());
        min_y = std::min(min_y, p.y()); max_y = std::max(max_y, p.y());
    };
    if (const QRectF image = imageRectMm(); !image.isNull()) {
        add(image.topLeft());
        add(image.bottomRight());
    }
    for (const Contour& contour : current_toolpath_.contours) {
        for (const QPointF& point : contour.points) add(point);
    }
    return any ? QRectF(QPointF(min_x, min_y), QPointF(max_x, max_y)) : QRectF();
}

void CamPreviewWidget::fitToView() {
    auto_fit_ = true;
    const QRectF content = contentRectMm();
    if (content.isNull() || width() <= 0 || height() <= 0) return;

    // Un contenido sin ancho o sin alto (una sola línea) no da zoom infinito
    const double content_w = std::max(content.width(), 1.0);
    const double content_h = std::max(content.height(), 1.0);
    zoom_factor_ = std::min(width() / content_w, height() / content_h) * kFitFill;
    view_center_ = content.center();
    update();
}

void CamPreviewWidget::resetView() {
    fitToView();
}

void CamPreviewWidget::paintEvent(QPaintEvent* event) {
    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing);

    // Fill background
    painter.fillRect(rect(), QColor(30, 30, 30));

    // Draw grid
    drawGrid(painter);

    // Draw image
    drawImage(painter);

    // Draw toolpath
    drawToolpath(painter);
}

void CamPreviewWidget::drawImage(QPainter& painter) {
    if (!current_image_.isValid()) {
        painter.setPen(Qt::white);
        painter.drawText(rect(), Qt::AlignCenter, "Sin imagen: usa «Cargar imagen» a la izquierda");
        return;
    }

    // La imagen ocupa en mm lo mismo que los puntos que se generan con ella
    const QRectF mm = imageRectMm();
    const QRectF image_rect(camToView(mm.topLeft()), camToView(mm.bottomRight()));

    // Draw the image
    painter.drawImage(image_rect, current_image_.original_image);

    // Draw border
    painter.setPen(QPen(Qt::white, 1));
    painter.setBrush(Qt::NoBrush);
    painter.drawRect(image_rect);
}

void CamPreviewWidget::drawToolpath(QPainter& painter) {
    if (!current_toolpath_.isValid()) return;

    // Set up high-quality pen for laser cutting paths
    QPen laser_pen(style_.cut_color, style_.line_width);
    laser_pen.setCapStyle(Qt::RoundCap);
    laser_pen.setJoinStyle(Qt::RoundJoin);
    laser_pen.setCosmetic(true); // Line width independent of zoom

    // Draw ONLY the cutting paths (contours) - no travel moves
    for (const Contour& contour : current_toolpath_.contours) {
        if (contour.points.size() < 2) continue;

        // Convert points to view space
        QVector<QPointF> view_points;
        for (const QPointF& cam_point : contour.points) {
            view_points.append(camToView(cam_point));
        }

        if (!contour.point_power.empty()) {
            // Modo raster: cada segmento se dibuja con un color según su
            // potencia (más oscuro/intenso = más potencia), en vez del color
            // uniforme del modo vectorial.
            for (int i = 1; i < view_points.size(); ++i) {
                double power = (i < static_cast<int>(contour.point_power.size()))
                                   ? contour.point_power[i] : 0.0;
                QPen segment_pen(powerToColor(power), style_.line_width);
                segment_pen.setCapStyle(Qt::RoundCap);
                segment_pen.setCosmetic(true);
                painter.setPen(segment_pen);
                painter.drawLine(view_points[i - 1], view_points[i]);
            }
            continue;
        }

        painter.setPen(laser_pen);

        // Draw continuous path segments
        if (view_points.size() >= 2) {
            // Draw as a single path for better quality
            painter.drawPolyline(view_points.data(), view_points.size());

            // Close contour if needed (for filled shapes)
            if (contour.is_closed && view_points.size() > 2) {
                painter.drawLine(view_points.last(), view_points.first());
            }
        }
    }

    // No travel moves shown - only cutting paths
}

void CamPreviewWidget::drawGrid(QPainter& painter) {
    painter.setPen(QPen(QColor(60, 60, 60), 1, Qt::DotLine));

    // Draw grid in CAM space (every 10mm)
    const double grid_spacing = 10.0; // mm

    // Calculate visible area in CAM space
    QPointF top_left = viewToCam(QPointF(0, 0));
    QPointF bottom_right = viewToCam(QPointF(width(), height()));

    // Vertical lines
    double x = std::floor(top_left.x() / grid_spacing) * grid_spacing;
    while (x <= bottom_right.x()) {
        QPointF p1 = camToView(QPointF(x, top_left.y()));
        QPointF p2 = camToView(QPointF(x, bottom_right.y()));
        painter.drawLine(p1, p2);
        x += grid_spacing;
    }

    // Horizontal lines
    double y = std::floor(top_left.y() / grid_spacing) * grid_spacing;
    while (y <= bottom_right.y()) {
        QPointF p1 = camToView(QPointF(top_left.x(), y));
        QPointF p2 = camToView(QPointF(bottom_right.x(), y));
        painter.drawLine(p1, p2);
        y += grid_spacing;
    }
}

QPointF CamPreviewWidget::camToView(const QPointF& cam_point) const {
    // mm del CAM → píxeles: view_center_ queda en el centro del widget
    const QPointF centered = cam_point - view_center_;
    return QPointF(centered.x() * zoom_factor_ + width() / 2.0,
                   centered.y() * zoom_factor_ + height() / 2.0);
}

QPointF CamPreviewWidget::viewToCam(const QPointF& view_point) const {
    return QPointF((view_point.x() - width() / 2.0) / zoom_factor_ + view_center_.x(),
                   (view_point.y() - height() / 2.0) / zoom_factor_ + view_center_.y());
}

void CamPreviewWidget::mousePressEvent(QMouseEvent* event) {
    last_pan_pos_ = event->position();
    if (event->button() == Qt::LeftButton) {
        // Emit click position in CAM coordinates
        emit imageClicked(viewToCam(event->position()));
    }
}

void CamPreviewWidget::mouseMoveEvent(QMouseEvent* event) {
    // Desplazar con el botón central
    if (event->buttons() & Qt::MiddleButton) {
        const QPointF delta = event->position() - last_pan_pos_;
        view_center_ -= delta / zoom_factor_;
        last_pan_pos_ = event->position();
        auto_fit_ = false;
        update();
    }
}

void CamPreviewWidget::mouseDoubleClickEvent(QMouseEvent* event) {
    Q_UNUSED(event);
    fitToView();
}

void CamPreviewWidget::wheelEvent(QWheelEvent* event) {
    // El punto del CAM bajo el ratón no se mueve; el zoom se aplica UNA vez
    const QPointF mouse = event->position();
    const QPointF under_mouse = viewToCam(mouse);

    const double factor = 1.0 + event->angleDelta().y() / 1200.0;
    if (factor <= 0.0) return;
    zoom_factor_ *= factor;

    view_center_ = under_mouse - QPointF((mouse.x() - width() / 2.0) / zoom_factor_,
                                         (mouse.y() - height() / 2.0) / zoom_factor_);
    auto_fit_ = false;
    event->accept();
    update();
}

void CamPreviewWidget::resizeEvent(QResizeEvent* event) {
    QWidget::resizeEvent(event);
    if (auto_fit_) {
        fitToView();   // al cambiar el tamaño se sigue viendo todo
    }
}
