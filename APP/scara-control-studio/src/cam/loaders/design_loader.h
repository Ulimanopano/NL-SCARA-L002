#pragma once
#include "../core/image_data.h"
#include <QString>
#include <QStringList>

class DesignLoader {
public:
    DesignLoader() = default;
    ~DesignLoader() = default;

    // Load image from file
    ImageData loadImage(const QString& file_path);

    // Check if file format is supported
    bool supportsFormat(const QString& file_path) const;

    // Get supported formats
    QStringList supportedFormats() const;

    // Set default physical size for loaded images
    void setDefaultPhysicalSize(const QSizeF& size_mm);

private:
    QSizeF default_physical_size_ = QSizeF(100.0, 100.0); // 100x100mm default

    // Load different image formats
    ImageData loadRasterImage(const QString& file_path);
    ImageData loadSvgImage(const QString& file_path);

    // Calculate scaling factor
    void calculateScaling(ImageData& data);
};
