#include "simulation_trajectory.h"
#include <algorithm>

namespace Simulation {
    TrajectoryPoint Trajectory::sample(double time) const {
        if (points.empty()) {
            return {0.0, 0.0, 0.0, 0.0, false};
        }

        // Encontrar el punto más cercano en el tiempo
        auto it = std::lower_bound(points.begin(), points.end(), time,
            [](const TrajectoryPoint& p, double t) { return p.t < t; });

        if (it == points.begin()) {
            return *it;
        } else if (it == points.end()) {
            return points.back();
        } else {
            // Interpolar entre dos puntos
            const TrajectoryPoint& p1 = *(it - 1);
            const TrajectoryPoint& p2 = *it;

            double ratio = (time - p1.t) / (p2.t - p1.t);
            if (ratio > 1.0) ratio = 1.0;
            if (ratio < 0.0) ratio = 0.0;

            TrajectoryPoint interpolated;
            interpolated.t = time;
            interpolated.x = p1.x + (p2.x - p1.x) * ratio;
            interpolated.y = p1.y + (p2.y - p1.y) * ratio;
            interpolated.z = p1.z + (p2.z - p1.z) * ratio;
            interpolated.laser_on = p1.laser_on; // No interpolar estado del láser

            return interpolated;
        }
    }
}