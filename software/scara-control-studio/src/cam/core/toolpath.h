#pragma once
#include <limits>
#include "contour.h"
#include <vector>
#include <QPointF>
#include <QColor>

struct ToolpathStyle {
    QColor cut_color = Qt::red;
    QColor travel_color = Qt::gray;
    double line_width = 1.5;
    bool show_travel = false;
};

struct Toolpath {
    std::vector<Contour> contours;
    std::vector<QPointF> travel_moves;  // CAM SPACE: non-cutting moves in mm
    double feedrate = 1000.0;  // mm/min
    double laser_power = 255.0;  // 0-255: intensidad relativa (el raster la varía por punto)

    // Potencia máxima del trabajo en % de la del láser: 255 relativo = este %.
    // FluidNC mapea S0..S1000 a 0..100 % (speed_map), así que S = % × 10.
    // 25.5 % = el S255 de antes, para lo que no lo elige.
    double power_percent = 25.5;
    // Altura de corte (Z, mm). NaN = la del perfil (motion.work_z).
    double work_z = std::numeric_limits<double>::quiet_NaN();

    Toolpath() = default;

    bool isValid() const {
        return !contours.empty();
    }

    double totalLength() const {
        double total = 0.0;
        for (const auto& contour : contours) {
            total += contour.length();
        }
        return total;
    }

    size_t contourCount() const {
        return contours.size();
    }

    QRectF boundingRect() const {
        if (contours.empty()) return QRectF();

        QRectF rect = contours[0].boundingRect();
        for (size_t i = 1; i < contours.size(); ++i) {
            rect = rect.united(contours[i].boundingRect());
        }
        return rect;
    }

    void addContour(const Contour& contour) {
        contours.push_back(contour);
    }

    void clear() {
        contours.clear();
        travel_moves.clear();
    }
};
