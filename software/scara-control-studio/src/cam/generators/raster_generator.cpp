#include "raster_generator.h"
#include "../../common/constants.h"
#include <QColor>
#include <algorithm>
#include <cmath>

RasterGenerator::RasterGenerator()
    : detail_(RasterDetail::Medium), invert_power_(false),
      feedrate_(1000.0), max_power_(255),
      last_line_count_(0), last_column_count_(0) {
}

void RasterGenerator::setFeedrate(double mm_per_min) {
    feedrate_ = std::max(mm_per_min, 1.0);
}

void RasterGenerator::setMaxLaserPower(int power_0_255) {
    max_power_ = std::clamp(power_0_255, 0, 255);
}

int RasterGenerator::targetLineCountForDetail() const {
    switch (detail_) {
        case RasterDetail::Low: return 100;
        case RasterDetail::Medium: return 250;
        case RasterDetail::High: return RobotConstants::MAX_RASTER_LINES;
    }
    return 250;
}

int RasterGenerator::targetColumnCountForDetail() const {
    switch (detail_) {
        case RasterDetail::Low: return 80;
        case RasterDetail::Medium: return 180;
        case RasterDetail::High: return RobotConstants::MAX_RASTER_WIDTH;
    }
    return 180;
}

double RasterGenerator::sampleGray(const QImage& img, int x, int y) const {
    if (x < 0 || x >= img.width() || y < 0 || y >= img.height()) {
        return 255.0; // Fuera de la imagen se trata como blanco (fondo)
    }
    return static_cast<double>(qGray(img.pixel(x, y)));
}

double RasterGenerator::grayToPower(double gray) const {
    double normalized = std::clamp(gray, 0.0, 255.0) / 255.0; // 0=negro, 1=blanco
    double power = invert_power_ ? normalized : (1.0 - normalized);
    return std::clamp(power, 0.0, 1.0);
}

Toolpath RasterGenerator::generateRaster(const ImageData& image_data) {
    Toolpath toolpath;
    toolpath.feedrate = feedrate_;
    toolpath.laser_power = max_power_;
    last_line_count_ = 0;
    last_column_count_ = 0;

    if (!image_data.isValid()) {
        return toolpath;
    }

    const QImage& img = image_data.original_image;
    int width_px = image_data.image_size_px.width();
    int height_px = image_data.image_size_px.height();

    if (width_px < 2 || height_px < 2) {
        return toolpath;
    }

    int line_count = std::clamp(std::min(targetLineCountForDetail(), height_px),
                                 2, RobotConstants::MAX_RASTER_LINES);
    int column_count = std::clamp(std::min(targetColumnCountForDetail(), width_px),
                                   2, RobotConstants::MAX_RASTER_WIDTH);

    last_line_count_ = line_count;
    last_column_count_ = column_count;

    for (int line = 0; line < line_count; ++line) {
        int py = static_cast<int>(std::llround(
            static_cast<double>(line) * (height_px - 1) / (line_count - 1)));

        bool left_to_right = (line % 2 == 0);

        std::vector<QPointF> mm_points;
        std::vector<double> intensities;
        mm_points.reserve(column_count);
        intensities.reserve(column_count);

        for (int col = 0; col < column_count; ++col) {
            int sample_col = left_to_right ? col : (column_count - 1 - col);
            int px = static_cast<int>(std::llround(
                static_cast<double>(sample_col) * (width_px - 1) / (column_count - 1)));

            double gray = sampleGray(img, px, py);
            intensities.push_back(grayToPower(gray));
            mm_points.push_back(image_data.pixelToMm(QPointF(px, py)));
        }

        Contour line_contour(mm_points, false, 1.0);
        line_contour.point_power = intensities;
        toolpath.addContour(line_contour);
    }

    return toolpath;
}
