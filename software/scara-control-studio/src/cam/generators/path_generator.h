#pragma once
#include "../core/contour.h"
#include "../core/toolpath.h"
#include <vector>

class PathGenerator {
public:
    PathGenerator();
    ~PathGenerator() = default;

    // Main generation function
    Toolpath generatePath(const std::vector<Contour>& contours);

    // Configuration
    void setFeedrate(double mm_per_min);
    void setLaserPower(int power_0_255);
    void setTravelFeedrate(double mm_per_min);

    // Get current settings
    double getFeedrate() const { return feedrate_; }
    int getLaserPower() const { return laser_power_; }
    double getTravelFeedrate() const { return travel_feedrate_; }

private:
    double feedrate_;      // Cutting feedrate (mm/min)
    int laser_power_;      // Laser power (0-255)
    double travel_feedrate_; // Travel feedrate (mm/min)

    // Helper functions
    void addContourToToolpath(Toolpath& toolpath, const Contour& contour);
    void optimizeTravelMoves(Toolpath& toolpath);
    QPointF findNearestPoint(const QPointF& current, const std::vector<Contour>& remaining_contours) const;
    double distance(const QPointF& p1, const QPointF& p2) const;
};
