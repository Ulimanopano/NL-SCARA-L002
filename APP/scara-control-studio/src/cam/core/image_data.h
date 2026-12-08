#pragma once
#include <QImage>
#include <QSize>
#include <QSizeF>
#include <QPointF>

struct ImageData {
    QImage original_image;
    QImage processed_image;

    // Coordinate spaces
    QSize image_size_px;        // IMAGE SPACE: pixels
    QSizeF physical_size_mm;    // CAM SPACE: real dimensions
    double px_to_mm_scale = 1.0; // Conversion factor: mm per pixel
    QPointF origin_offset_mm;   // CAM SPACE: offset from image origin

    ImageData() = default;

    bool isValid() const {
        return !original_image.isNull();
    }

    void setPhysicalSize(const QSizeF& size_mm) {
        physical_size_mm = size_mm;
        if (image_size_px.width() > 0 && image_size_px.height() > 0) {
            px_to_mm_scale = physical_size_mm.width() / image_size_px.width();
        }
    }

    // Convert IMAGE SPACE (pixels) to CAM SPACE (mm)
    QPointF pixelToMm(const QPointF& pixel_point) const {
        return QPointF(
            pixel_point.x() * px_to_mm_scale + origin_offset_mm.x(),
            pixel_point.y() * px_to_mm_scale + origin_offset_mm.y()
        );
    }

    // Convert CAM SPACE (mm) to IMAGE SPACE (pixels)
    QPointF mmToPixel(const QPointF& mm_point) const {
        return QPointF(
            (mm_point.x() - origin_offset_mm.x()) / px_to_mm_scale,
            (mm_point.y() - origin_offset_mm.y()) / px_to_mm_scale
        );
    }
};