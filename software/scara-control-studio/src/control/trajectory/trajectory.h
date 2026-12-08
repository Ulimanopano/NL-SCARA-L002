#pragma once

#include "trajectory_point.h"
#include <algorithm>
#include <vector>
#include <memory>
#include <string>

/**
 * @brief Trayectoria completa de movimiento
 *
 * Contiene una secuencia ordenada de puntos que definen el movimiento
 * completo del robot desde un estado inicial a un estado final.
 *
 * Esta es la unidad fundamental que consume la simulación.
 */
class Trajectory {
public:
    /**
     * @brief Constructor
     */
    Trajectory() = default;

    /**
     * @brief Destructor
     */
    ~Trajectory() = default;

    /**
     * @brief Agrega un punto a la trayectoria
     */
    void addPoint(const TrajectoryPoint& point) {
        points_.push_back(point);
    }

    /**
     * @brief Obtiene todos los puntos de la trayectoria
     */
    const std::vector<TrajectoryPoint>& getPoints() const {
        return points_;
    }

    /**
     * @brief Obtiene un punto específico por índice
     */
    const TrajectoryPoint& getPoint(size_t index) const {
        return points_.at(index);
    }

    /**
     * @brief Número de puntos en la trayectoria
     */
    size_t size() const {
        return points_.size();
    }

    /**
     * @brief Verifica si la trayectoria está vacía
     */
    bool empty() const {
        return points_.empty();
    }

    /**
     * @brief Duración total de la trayectoria en segundos
     */
    double getDuration() const {
        if (points_.empty()) return 0.0;
        return points_.back().time - points_.front().time;
    }

    /**
     * @brief Duración total de la trayectoria (alias para compatibilidad)
     */
    double get_total_time() const {
        return getDuration();
    }

    /**
     * @brief Interpola un punto en el tiempo especificado
     */
    TrajectoryPoint interpolate_at_time(double time) const {
        if (points_.empty()) {
            return TrajectoryPoint();
        }

        if (points_.size() == 1) {
            return points_.front();
        }

        // Búsqueda binaria del tramo (un trabajo puede tener miles de puntos)
        auto next = std::lower_bound(points_.begin(), points_.end(), time,
            [](const TrajectoryPoint& p, double t) { return p.time < t; });
        if (next == points_.end()) {
            return points_.back();
        }
        if (next == points_.begin()) {
            ++next;
        }
        const auto& p1 = *(next - 1);
        const auto& p2 = *next;

        // Interpolar linealmente (en articulaciones, como FluidNC)
        const double dt = p2.time - p1.time;
        const double t = dt > 0.0 ? std::clamp((time - p1.time) / dt, 0.0, 1.0) : 1.0;
        TrajectoryPoint result;
        result.theta1 = p1.theta1 + t * (p2.theta1 - p1.theta1);
        result.theta2 = p1.theta2 + t * (p2.theta2 - p1.theta2);
        result.z = p1.z + t * (p2.z - p1.z);
        result.x = p1.x + t * (p2.x - p1.x);
        result.y = p1.y + t * (p2.y - p1.y);
        result.time = time;
        // El láser de un tramo lo define el punto de LLEGADA
        result.laser_on = p2.laser_on;
        result.laser_power = p2.laser_power;
        return result;
    }

    /**
     * @brief Punto inicial de la trayectoria
     */
    const TrajectoryPoint& getStartPoint() const {
        return points_.front();
    }

    /**
     * @brief Punto final de la trayectoria
     */
    const TrajectoryPoint& getEndPoint() const {
        return points_.back();
    }

    /**
     * @brief Limpia todos los puntos
     */
    void clear() {
        points_.clear();
    }

private:
    std::vector<TrajectoryPoint> points_;
};

/**
 * @brief Resultado de la construcción de una trayectoria
 */
struct TrajectoryResult {
    std::unique_ptr<Trajectory> trajectory;
    bool success;
    std::string error_message;

    /**
     * @brief Constructor para éxito
     */
    static TrajectoryResult createSuccess(std::unique_ptr<Trajectory> traj) {
        TrajectoryResult result;
        result.trajectory = std::move(traj);
        result.success = true;
        result.error_message = "";
        return result;
    }

    /**
     * @brief Constructor para error
     */
    static TrajectoryResult createError(const std::string& message) {
        TrajectoryResult result;
        result.trajectory = nullptr;
        result.success = false;
        result.error_message = message;
        return result;
    }
};