#include "image_processor.h"
#include <QImage>
#include <QColor>
#include <QtMath>
#include <algorithm>
#include <utility>
#include <map>
#include <cmath>

ImageProcessor::ImageProcessor()
    : threshold_(100), min_contour_area_mm2_(0.1), simplify_tolerance_mm_(0.05) {
}

std::vector<Contour> ImageProcessor::processImage(const ImageData& image_data) {
    if (!image_data.isValid()) {
        return {};
    }

    // Create a working copy
    ImageData processed_data = image_data;

    // Step 1: Preprocess image (convert to binary)
    preprocessImage(processed_data);

    // Step 2: Extract contours from binary image
    std::vector<Contour> contours = extractContours(processed_data);

    // Step 3: Filter out small contours
    filterContours(contours);

    // Step 4: Simplificación ligera (quita puntos casi colineales del trazado por celdas)
    simplifyContours(contours, simplify_tolerance_mm_);

    // Step 5: Suavizar curvas reales manteniendo esquinas filosas
    smoothContours(contours);

    return contours;
}

void ImageProcessor::setThreshold(int threshold) {
    threshold_ = std::clamp(threshold, 0, 255);
}

void ImageProcessor::setMinContourArea(double area_mm2) {
    min_contour_area_mm2_ = std::max(area_mm2, 0.01); // Mínimo 0.01 mm²
}

void ImageProcessor::setSimplifyTolerance(double tolerance_mm) {
    simplify_tolerance_mm_ = std::max(tolerance_mm, 0.05); // Mínimo 0.05mm para mejor precisión
}

void ImageProcessor::preprocessImage(ImageData& image_data) {
    QImage& img = image_data.processed_image;

    if (img.format() != QImage::Format_Grayscale8) {
        img = img.convertToFormat(QImage::Format_Grayscale8);
    }
    // Ya no se binariza a blanco/negro puro: extractContours (marching
    // squares) necesita los valores de gris originales para interpolar el
    // borde con precisión subpíxel usando threshold_ como referencia.
}

namespace {
std::pair<long long, long long> quantize(const QPointF& p) {
    constexpr double kScale = 1e6;
    return {static_cast<long long>(std::llround(p.x() * kScale)),
            static_cast<long long>(std::llround(p.y() * kScale))};
}
}

std::vector<Contour> ImageProcessor::extractContours(const ImageData& image_data) {
    const QImage& img = image_data.processed_image;

    std::vector<std::pair<QPointF, QPointF>> segments;

    // Se recorren celdas desde -1 hasta width/height: sampleGray trata todo
    // lo fuera de la imagen como blanco, así una forma que toca el borde
    // también cierra correctamente.
    for (int cy = -1; cy < img.height(); ++cy) {
        for (int cx = -1; cx < img.width(); ++cx) {
            addCellSegments(img, cx, cy, segments);
        }
    }

    std::vector<std::vector<QPointF>> polylines = stitchSegments(segments);

    std::vector<Contour> contours;
    for (const auto& polyline : polylines) {
        if (polyline.size() < 3) continue;
        contours.push_back(pixelsToContour(polyline, image_data));
    }

    return contours;
}

std::vector<std::vector<QPointF>> ImageProcessor::stitchSegments(
    const std::vector<std::pair<QPointF, QPointF>>& segments) const {

    std::map<std::pair<long long, long long>, std::vector<std::pair<size_t, int>>> pointToSegments;

    for (size_t i = 0; i < segments.size(); ++i) {
        pointToSegments[quantize(segments[i].first)].push_back({i, 0});
        pointToSegments[quantize(segments[i].second)].push_back({i, 1});
    }

    std::vector<bool> used(segments.size(), false);
    std::vector<std::vector<QPointF>> polylines;

    for (size_t start = 0; start < segments.size(); ++start) {
        if (used[start]) continue;

        std::vector<QPointF> polyline;
        polyline.push_back(segments[start].first);
        polyline.push_back(segments[start].second);
        used[start] = true;

        auto loopKey = quantize(segments[start].first);

        while (true) {
            QPointF tip = polyline.back();

            auto it = pointToSegments.find(quantize(tip));
            if (it == pointToSegments.end()) break;

            size_t nextSeg = segments.size();
            int nextEnd = -1;
            for (const auto& entry : it->second) {
                if (!used[entry.first]) {
                    nextSeg = entry.first;
                    nextEnd = entry.second;
                    break;
                }
            }

            if (nextSeg == segments.size()) break; // No hay continuación

            used[nextSeg] = true;
            const QPointF& nextPoint = (nextEnd == 0) ? segments[nextSeg].second : segments[nextSeg].first;

            if (quantize(nextPoint) == loopKey) {
                // Se cerró el lazo: no duplicar el punto inicial. El cierre
                // queda implícito (igual que el resto del código asume para
                // un Contour con is_closed=true), no como un punto repetido
                // al final — un punto repetido rompe Douglas-Peucker (mide
                // distancias respecto a una "línea" de longitud cero entre
                // el primer y el último punto, y puede colapsar todo el
                // contorno a ese único punto).
                break;
            }

            polyline.push_back(nextPoint);
        }

        polylines.push_back(polyline);
    }

    return polylines;
}

Contour ImageProcessor::pixelsToContour(const std::vector<QPointF>& pixels, const ImageData& image_data) {
    std::vector<QPointF> mm_points;

    for (const QPointF& pixel : pixels) {
        // Convert pixel coordinates to millimeters
        QPointF mm_point = image_data.pixelToMm(pixel);
        mm_points.push_back(mm_point);
    }

    return Contour(mm_points, true, 1.0); // Closed contour with full depth
}

void ImageProcessor::filterContours(std::vector<Contour>& contours) {
    // Área real del polígono (Shoelace), no el rectángulo envolvente: una mancha
    // de ruido delgada o diagonal puede tener un bounding box grande con área
    // real mínima y se escapaba del filtro de tamaño mínimo.
    contours.erase(
        std::remove_if(contours.begin(), contours.end(),
            [this](const Contour& c) {
                return c.area() < min_contour_area_mm2_;
            }),
        contours.end()
    );
}

void ImageProcessor::simplifyContours(std::vector<Contour>& contours, double tolerance) {
    for (Contour& contour : contours) {
        if (contour.points.size() > 2) {
            contour.points = douglasPeucker(contour.points, tolerance);
        }
    }
}

std::vector<QPointF> ImageProcessor::douglasPeucker(const std::vector<QPointF>& points, double tolerance) {
    if (points.size() <= 2) return points;

    // Find point with maximum distance
    double max_distance = 0.0;
    size_t max_index = 0;

    for (size_t i = 1; i < points.size() - 1; ++i) {
        double dist = perpendicularDistance(points[i], points[0], points.back());
        if (dist > max_distance) {
            max_distance = dist;
            max_index = i;
        }
    }

    std::vector<QPointF> result;

    if (max_distance > tolerance) {
        // Recursively simplify both parts
        auto left = douglasPeucker(std::vector<QPointF>(points.begin(), points.begin() + max_index + 1), tolerance);
        auto right = douglasPeucker(std::vector<QPointF>(points.begin() + max_index, points.end()), tolerance);

        // Combine results
        result.insert(result.end(), left.begin(), left.end() - 1);
        result.insert(result.end(), right.begin(), right.end());
    } else {
        // No significant points, just keep endpoints
        result = {points[0], points.back()};
    }

    return result;
}

double ImageProcessor::perpendicularDistance(const QPointF& point, const QPointF& line_start, const QPointF& line_end) const {
    QPointF line_vec = line_end - line_start;
    QPointF point_vec = point - line_start;

    double line_length = std::sqrt(line_vec.x() * line_vec.x() + line_vec.y() * line_vec.y());
    if (line_length == 0.0) return 0.0;

    // Cross product for distance
    double cross = line_vec.x() * point_vec.y() - line_vec.y() * point_vec.x();
    return std::abs(cross) / line_length;
}

namespace {
QPointF interpolateEdge(double x0, double y0, double v0,
                        double x1, double y1, double v1,
                        double threshold) {
    double denom = v1 - v0;
    double t = (std::abs(denom) < 1e-9) ? 0.5 : (threshold - v0) / denom;
    t = std::clamp(t, 0.0, 1.0);
    return QPointF(x0 + t * (x1 - x0), y0 + t * (y1 - y0));
}
}

double ImageProcessor::sampleGray(const QImage& img, int x, int y) const {
    if (x < 0 || x >= img.width() || y < 0 || y >= img.height()) {
        return 255.0; // Fuera de la imagen se trata como blanco (fondo)
    }
    return static_cast<double>(qGray(img.pixel(x, y)));
}

void ImageProcessor::addCellSegments(const QImage& img, int cx, int cy,
                                     std::vector<std::pair<QPointF, QPointF>>& segments) const {
    double vTL = sampleGray(img, cx, cy);
    double vTR = sampleGray(img, cx + 1, cy);
    double vBR = sampleGray(img, cx + 1, cy + 1);
    double vBL = sampleGray(img, cx, cy + 1);

    bool iTL = vTL < threshold_;
    bool iTR = vTR < threshold_;
    bool iBR = vBR < threshold_;
    bool iBL = vBL < threshold_;

    bool topCrossed = (iTL != iTR);
    bool rightCrossed = (iTR != iBR);
    bool bottomCrossed = (iBL != iBR);
    bool leftCrossed = (iTL != iBL);

    int crossedCount = (topCrossed ? 1 : 0) + (rightCrossed ? 1 : 0) +
                       (bottomCrossed ? 1 : 0) + (leftCrossed ? 1 : 0);

    if (crossedCount == 0) {
        return;
    }

    QPointF topPoint, rightPoint, bottomPoint, leftPoint;
    if (topCrossed) {
        topPoint = interpolateEdge(cx, cy, vTL, cx + 1, cy, vTR, threshold_);
    }
    if (rightCrossed) {
        rightPoint = interpolateEdge(cx + 1, cy, vTR, cx + 1, cy + 1, vBR, threshold_);
    }
    if (bottomCrossed) {
        bottomPoint = interpolateEdge(cx, cy + 1, vBL, cx + 1, cy + 1, vBR, threshold_);
    }
    if (leftCrossed) {
        leftPoint = interpolateEdge(cx, cy, vTL, cx, cy + 1, vBL, threshold_);
    }

    if (crossedCount == 2) {
        // Exactamente dos lados cruzados: conectarlos directamente.
        std::vector<QPointF> pts;
        if (topCrossed) pts.push_back(topPoint);
        if (rightCrossed) pts.push_back(rightPoint);
        if (bottomCrossed) pts.push_back(bottomPoint);
        if (leftCrossed) pts.push_back(leftPoint);
        segments.emplace_back(pts[0], pts[1]);
    } else if (crossedCount == 4) {
        // Caso ambiguo (silla de montar): TL/BR de un lado del umbral,
        // TR/BL del otro. Se resuelve con el promedio del centro de la celda.
        double center = (vTL + vTR + vBR + vBL) / 4.0;
        if ((center < threshold_) == iTL) {
            segments.emplace_back(topPoint, rightPoint);
            segments.emplace_back(bottomPoint, leftPoint);
        } else {
            segments.emplace_back(topPoint, leftPoint);
            segments.emplace_back(bottomPoint, rightPoint);
        }
    }
}

std::vector<bool> ImageProcessor::detectCorners(const std::vector<QPointF>& points, double angle_threshold_deg) const {
    size_t n = points.size();
    std::vector<bool> isCorner(n, false);
    if (n < 3) return isCorner;

    for (size_t i = 0; i < n; ++i) {
        const QPointF& prev = points[(i + n - 1) % n];
        const QPointF& curr = points[i];
        const QPointF& next = points[(i + 1) % n];

        QPointF v1 = curr - prev;
        QPointF v2 = next - curr;

        double len1 = std::sqrt(v1.x() * v1.x() + v1.y() * v1.y());
        double len2 = std::sqrt(v2.x() * v2.x() + v2.y() * v2.y());
        if (len1 < 1e-9 || len2 < 1e-9) continue;

        double dot = (v1.x() * v2.x() + v1.y() * v2.y()) / (len1 * len2);
        dot = std::clamp(dot, -1.0, 1.0);
        double angle_deg = std::acos(dot) * 180.0 / 3.14159265358979323846;

        if (angle_deg > angle_threshold_deg) {
            isCorner[i] = true;
        }
    }

    return isCorner;
}

std::vector<QPointF> ImageProcessor::chaikinOpen(const std::vector<QPointF>& points, int iterations) const {
    if (points.size() < 3) return points;

    std::vector<QPointF> current = points;

    for (int iter = 0; iter < iterations; ++iter) {
        std::vector<QPointF> next;
        next.push_back(current.front()); // Extremo fijo

        for (size_t i = 0; i + 1 < current.size(); ++i) {
            const QPointF& p0 = current[i];
            const QPointF& p1 = current[i + 1];
            next.push_back(p0 + 0.25 * (p1 - p0));
            next.push_back(p0 + 0.75 * (p1 - p0));
        }

        next.push_back(current.back()); // Extremo fijo
        current = next;
    }

    return current;
}

void ImageProcessor::smoothContours(std::vector<Contour>& contours) {
    constexpr double kCornerAngleThresholdDeg = 30.0;
    constexpr int kChaikinIterations = 2;

    for (Contour& contour : contours) {
        if (contour.points.size() < 4) continue; // Muy pocos puntos para suavizar

        std::vector<bool> isCorner = detectCorners(contour.points, kCornerAngleThresholdDeg);

        std::vector<size_t> cornerIndices;
        for (size_t i = 0; i < isCorner.size(); ++i) {
            if (isCorner[i]) cornerIndices.push_back(i);
        }

        std::vector<QPointF> smoothed;
        size_t n = contour.points.size();

        if (cornerIndices.empty()) {
            // Sin esquinas: suavizar el contorno cerrado completo, tratado
            // como un tramo abierto que empieza y termina en el mismo punto.
            std::vector<QPointF> closedLoop = contour.points;
            closedLoop.push_back(contour.points.front());
            smoothed = chaikinOpen(closedLoop, kChaikinIterations);
            smoothed.pop_back(); // Quitar el punto de cierre duplicado
        } else {
            size_t numCorners = cornerIndices.size();

            for (size_t c = 0; c < numCorners; ++c) {
                size_t startIdx = cornerIndices[c];
                size_t endIdx = cornerIndices[(c + 1) % numCorners];

                std::vector<QPointF> segment;
                size_t i = startIdx;
                segment.push_back(contour.points[i]);
                do {
                    i = (i + 1) % n;
                    segment.push_back(contour.points[i]);
                } while (i != endIdx);

                std::vector<QPointF> smoothedSegment = chaikinOpen(segment, kChaikinIterations);

                // Evitar duplicar el punto de esquina que ya puso el tramo anterior.
                size_t insertFrom = smoothed.empty() ? 0 : 1;
                smoothed.insert(smoothed.end(), smoothedSegment.begin() + insertFrom, smoothedSegment.end());
            }

            // El último tramo cierra el lazo volviendo a cornerIndices[0], cuyo
            // punto ya quedó puesto como smoothed.front() por el primer tramo:
            // sin este pop_back quedaría duplicado (contour.points no repite el
            // punto de cierre, igual que el caso sin esquinas de arriba).
            smoothed.pop_back();
        }

        contour.points = smoothed;
    }
}