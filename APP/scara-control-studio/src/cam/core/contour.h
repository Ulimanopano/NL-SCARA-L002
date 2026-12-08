#pragma once
#include <vector>
#include <algorithm>
#include <QPointF>
#include <QRectF>

struct Contour {
    std::vector<QPointF> points;  // CAM SPACE: physical coordinates in mm
    bool is_closed = true;
    double depth = 1.0;  // Laser intensity factor (0.0-1.0)
    std::vector<double> point_power;  // 0.0-1.0 por punto, paralelo a `points`.
                                       // Vacío => potencia uniforme (modo vectorial/contorneado).

    Contour() = default;
    Contour(const std::vector<QPointF>& pts, bool closed = true, double d = 1.0)
        : points(pts), is_closed(closed), depth(d) {}

    bool isValid() const {
        return points.size() >= 2;
    }

    // Potencia de láser (0-255) Tipo PWM, (Opcion futura cambio de materia adaptabale)
    // `max_power_0_255`. Si no hay potencia por punto (point_power vacío),
    // devuelve max_power_0_255 directamente (comportamiento uniforme,
    // modo vectorial/contorneado, sin cambios respecto a hoy).
    int laserPowerAt(size_t index, double max_power_0_255) const {
        double power = (index < point_power.size())
                            ? point_power[index] * max_power_0_255
                            : max_power_0_255;
        return static_cast<int>(std::clamp(power, 0.0, 255.0));
    }

    QRectF boundingRect() const {
        if (points.empty()) return QRectF();

        QPointF min = points[0];
        QPointF max = points[0];

        for (const auto& p : points) {
            min.setX(std::min(min.x(), p.x()));
            min.setY(std::min(min.y(), p.y()));
            max.setX(std::max(max.x(), p.x()));
            max.setY(std::max(max.y(), p.y()));
        }

        return QRectF(min, max);
    }

    double area() const {
        if (points.size() < 3) return 0.0;

        double signed_area2 = 0.0;
        for (size_t i = 0; i < points.size(); ++i) {
            const QPointF& p1 = points[i];
            const QPointF& p2 = points[(i + 1) % points.size()];
            signed_area2 += p1.x() * p2.y() - p2.x() * p1.y();
        }
        return std::abs(signed_area2) / 2.0;
    }

    double length() const {
        if (points.size() < 2) return 0.0;

        double total = 0.0;
        for (size_t i = 1; i < points.size(); ++i) {
            QPointF diff = points[i] - points[i-1];
            total += std::sqrt(diff.x() * diff.x() + diff.y() * diff.y());
        }

        // Add closing segment if closed
        if (is_closed && points.size() > 2) {
            QPointF diff = points[0] - points.back();
            total += std::sqrt(diff.x() * diff.x() + diff.y() * diff.y());
        }

        return total;
    }

    size_t pointCount() const {
        return points.size();
    }
};