#include "design_loader.h"
#include <QImage>
#include <QFileInfo>
#include <QDebug>

ImageData DesignLoader::loadImage(const QString& file_path) {
    if (!QFileInfo::exists(file_path)) {
        qDebug() << "File does not exist:" << file_path;
        return ImageData();
    }

    QString extension = QFileInfo(file_path).suffix().toLower();

    if (extension == "svg") {
        return loadSvgImage(file_path);
    } else {
        return loadRasterImage(file_path);
    }
}

bool DesignLoader::supportsFormat(const QString& file_path) const {
    QString extension = QFileInfo(file_path).suffix().toLower();
    return supportedFormats().contains(extension);
}

QStringList DesignLoader::supportedFormats() const {
    return {"png", "jpg", "jpeg", "bmp", "svg"};
}

void DesignLoader::setDefaultPhysicalSize(const QSizeF& size_mm) {
    default_physical_size_ = size_mm;
}

ImageData DesignLoader::loadRasterImage(const QString& file_path) {
    ImageData data;

    QImage image(file_path);
    if (image.isNull()) {
        qDebug() << "Failed to load image:" << file_path;
        return data;
    }

    // Check image size limits to prevent memory issues
    const int MAX_WIDTH = 4096;
    const int MAX_HEIGHT = 4096;
    const int MAX_PIXELS = 16 * 1024 * 1024; // 16MP limit

    if (image.width() > MAX_WIDTH || image.height() > MAX_HEIGHT) {
        qDebug() << "Image too large:" << image.size() << "Max allowed:" << QSize(MAX_WIDTH, MAX_HEIGHT);
        return data; // Return invalid data
    }

    if (image.width() * image.height() > MAX_PIXELS) {
        qDebug() << "Image too large in pixels:" << (image.width() * image.height()) << "Max allowed:" << MAX_PIXELS;
        return data; // Return invalid data
    }

    // Convert to grayscale for processing
    data.original_image = image.convertToFormat(QImage::Format_Grayscale8);
    data.processed_image = data.original_image;

    // Set image dimensions
    data.image_size_px = image.size();

    // Set physical size preserving aspect ratio
    double aspect = (double)image.height() / image.width();
    QSizeF corrected_size(default_physical_size_.width(), default_physical_size_.width() * aspect);
    data.setPhysicalSize(corrected_size);

    qDebug() << "Loaded raster image:" << file_path
             << "Size:" << data.image_size_px
             << "Physical:" << data.physical_size_mm
             << "Scale:" << data.px_to_mm_scale << "mm/px";

    return data;
}

ImageData DesignLoader::loadSvgImage(const QString& file_path) {
    // For now, treat SVG as raster by rendering it
    // TODO: Implement proper SVG vector loading
    ImageData data;

    QImage image(file_path);
    if (image.isNull()) {
        qDebug() << "Failed to load SVG:" << file_path;
        return data;
    }

    data.original_image = image.convertToFormat(QImage::Format_Grayscale8);
    data.processed_image = data.original_image;
    data.image_size_px = image.size();
    double aspect_svg = (double)image.height() / image.width();
    QSizeF corrected_svg(default_physical_size_.width(), default_physical_size_.width() * aspect_svg);
    data.setPhysicalSize(corrected_svg);

    qDebug() << "Loaded SVG as raster:" << file_path;
    return data;
}

void DesignLoader::calculateScaling(ImageData& data) {
    if (data.image_size_px.width() > 0 && data.image_size_px.height() > 0) {
        data.px_to_mm_scale = data.physical_size_mm.width() / data.image_size_px.width();
    }
}
