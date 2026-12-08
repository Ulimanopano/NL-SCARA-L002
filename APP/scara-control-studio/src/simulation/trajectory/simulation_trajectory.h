#pragma once
#include <cstddef>
#include <vector>

namespace Simulation {
    // Estructura para simulación 3D (cartesiana, con tiempo)
    struct TrajectoryPoint {
        double t;            // tiempo (s)
        double x, y, z;      // posición cartesiana (mm)
        bool laser_on;       // estado del láser
        int laser_power = 0; // potencia del láser (0-255); por-punto en modo raster
        // Ángulos precalculados (opcional, para evitar IK)
        double theta1 = 0.0;
        double theta2 = 0.0;
        bool has_angles = false;
    };

    struct Trajectory {
        std::vector<TrajectoryPoint> points;
        double total_time;   // duración total en segundos
        
        TrajectoryPoint sample(double time) const;
        bool isValid() const { return !points.empty(); }
        bool empty() const { return points.empty(); }
        size_t size() const { return points.size(); }
    };
}