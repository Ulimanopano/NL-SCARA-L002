#pragma once
#include "../core/image_data.h"
#include "../core/contour.h"
#include <vector>
#include <utility>

class ImageProcessor {
public:
    ImageProcessor();
    ~ImageProcessor() = default;

    // Main processing function
    std::vector<Contour> processImage(const ImageData& image_data);

    // Configuration
    void setThreshold(int threshold);  // 0-255, default 128
    void setMinContourArea(double area_mm2);  // Minimum contour area in mm²
    void setSimplifyTolerance(double tolerance_mm);  // Douglas-Peucker tolerance

    // Get current settings
    int getThreshold() const { return threshold_; }
    double getMinContourArea() const { return min_contour_area_mm2_; }
    double getSimplifyTolerance() const { return simplify_tolerance_mm_; }

    // Marching squares (precisión subpíxel)
    double sampleGray(const QImage& img, int x, int y) const;
    void addCellSegments(const QImage& img, int cx, int cy,
                          std::vector<std::pair<QPointF, QPointF>>& segments) const;
    std::vector<Contour> extractContours(const ImageData& image_data);
    std::vector<std::vector<QPointF>> stitchSegments(
        const std::vector<std::pair<QPointF, QPointF>>& segments) const;

    // Corner detection
    std::vector<bool> detectCorners(const std::vector<QPointF>& points, double angle_threshold_deg) const;

    // Chaikin corner-cutting for open polylines
    std::vector<QPointF> chaikinOpen(const std::vector<QPointF>& points, int iterations) const;

    // Suaviza cada contorno con Chaikin entre esquinas detectadas, dejando las esquinas intactas
    void smoothContours(std::vector<Contour>& contours);

private:
    int threshold_;
    double min_contour_area_mm2_;
    double simplify_tolerance_mm_;

    // Processing steps
    void preprocessImage(ImageData& image_data);
    void filterContours(std::vector<Contour>& contours);
    void simplifyContours(std::vector<Contour>& contours, double tolerance_mm);

    // Helper functions
    Contour pixelsToContour(const std::vector<QPointF>& pixels, const ImageData& image_data);
    std::vector<QPointF> douglasPeucker(const std::vector<QPointF>& points, double tolerance);
    double perpendicularDistance(const QPointF& point, const QPointF& line_start, const QPointF& line_end) const;
};