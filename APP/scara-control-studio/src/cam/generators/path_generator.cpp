#include "path_generator.h"
#include <algorithm>
#include <cmath>

PathGenerator::PathGenerator()
    : feedrate_(1000.0), laser_power_(255), travel_feedrate_(2000.0) {
}

Toolpath PathGenerator::generatePath(const std::vector<Contour>& contours) {
    Toolpath toolpath;
    toolpath.feedrate = feedrate_;
    toolpath.laser_power = laser_power_;

    if (contours.empty()) {
        return toolpath;
    }

    // Simple nearest neighbor optimization for contour ordering
    std::vector<Contour> ordered_contours = contours;
    std::vector<bool> used(contours.size(), false);

    // Start from first contour
    toolpath.addContour(ordered_contours[0]);
    used[0] = true;

    QPointF current_end = ordered_contours[0].points.back();

    // Add remaining contours in nearest neighbor order
    for (size_t i = 1; i < ordered_contours.size(); ++i) {
        double min_distance = std::numeric_limits<double>::max();
        size_t best_index = 0;

        // Find nearest unused contour
        for (size_t j = 0; j < ordered_contours.size(); ++j) {
            if (!used[j]) {
                QPointF start = ordered_contours[j].points.front();
                double dist = distance(current_end, start);
                if (dist < min_distance) {
                    min_distance = dist;
                    best_index = j;
                }
            }
        }

        // Add travel move to start of next contour
        QPointF next_start = ordered_contours[best_index].points.front();
        toolpath.travel_moves.push_back(next_start);

        // Add the contour
        toolpath.addContour(ordered_contours[best_index]);
        used[best_index] = true;

        current_end = ordered_contours[best_index].points.back();
    }

    return toolpath;
}

void PathGenerator::setFeedrate(double mm_per_min) {
    feedrate_ = std::max(mm_per_min, 1.0);
}

void PathGenerator::setLaserPower(int power_0_255) {
    laser_power_ = std::clamp(power_0_255, 0, 255);
}

void PathGenerator::setTravelFeedrate(double mm_per_min) {
    travel_feedrate_ = std::max(mm_per_min, 1.0);
}

void PathGenerator::addContourToToolpath(Toolpath& toolpath, const Contour& contour) {
    toolpath.contours.push_back(contour);
}

void PathGenerator::optimizeTravelMoves(Toolpath& toolpath) {
    // For now, travel moves are already optimized in generatePath
    // Future: implement more sophisticated TSP-like optimization
}

QPointF PathGenerator::findNearestPoint(const QPointF& current, const std::vector<Contour>& remaining_contours) const {
    if (remaining_contours.empty()) {
        return current;
    }

    double min_dist = std::numeric_limits<double>::max();
    QPointF nearest = remaining_contours[0].points.front();

    for (const Contour& contour : remaining_contours) {
        for (const QPointF& point : contour.points) {
            double dist = distance(current, point);
            if (dist < min_dist) {
                min_dist = dist;
                nearest = point;
            }
        }
    }

    return nearest;
}

double PathGenerator::distance(const QPointF& p1, const QPointF& p2) const {
    double dx = p2.x() - p1.x();
    double dy = p2.y() - p1.y();
    return std::sqrt(dx * dx + dy * dy);
}
