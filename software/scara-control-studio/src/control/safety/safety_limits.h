#pragma once

/**
 * @brief Definición de límites de seguridad para el robot
 *
 * Contiene todos los límites físicos y de seguridad que debe respetar
 * el sistema de control. Los usa GCodeValidator (a través de GCodeStreamer)
 * para rechazar un trabajo antes de enviarlo si alguna línea los viola.
 */
struct SafetyLimits {
    // Límites articulares (grados)
    struct JointLimits {
        double theta1_min;
        double theta1_max;
        double theta2_min;
        double theta2_max;
        double z_min;
        double z_max;

        JointLimits()
            : theta1_min(0.0), theta1_max(171.0),
              theta2_min(0.0), theta2_max(291.0),
              z_min(0.0), z_max(170.0) {}
    };

    // Límites cartesianos (mm)
    struct CartesianLimits {
        double x_min;
        double x_max;
        double y_min;
        double y_max;
        double workspace_radius;
        double dead_zone_radius;

        CartesianLimits()
            : x_min(-450.0), x_max(450.0),
              y_min(-450.0), y_max(450.0),
              workspace_radius(450.0),
              dead_zone_radius(50.0) {}
    };

    // Límites de velocidad (mm/min o deg/min)
    struct VelocityLimits {
        double max_linear_velocity;      // mm/min
        double max_angular_velocity;     // deg/min
        double max_acceleration;         // mm/min²

        VelocityLimits()
            : max_linear_velocity(20000.0),
              max_angular_velocity(5000.0),
              max_acceleration(50000.0) {}
    };

    // Límites del láser
    struct LaserLimits {
        int power_min;
        int power_max;
        double max_duty_cycle;

        LaserLimits()
            : power_min(0), power_max(1000), max_duty_cycle(1.0) {}   // S de FluidNC: speed_map 0..1000
    };

    // Instancias de límites
    JointLimits joint_limits;
    CartesianLimits cartesian_limits;
    VelocityLimits velocity_limits;
    LaserLimits laser_limits;

    /**
     * @brief Constructor con valores por defecto para SCARA
     */
    SafetyLimits() = default;

    /**
     * @brief Configura límites para un robot SCARA específico
     */
    void configureForSCARA(double link1, double link2, double z_max = 170.0) {
        // Configurar workspace basado en longitudes de eslabones
        cartesian_limits.workspace_radius = link1 + link2;
        cartesian_limits.x_min = -cartesian_limits.workspace_radius;
        cartesian_limits.x_max = cartesian_limits.workspace_radius;
        cartesian_limits.y_min = -cartesian_limits.workspace_radius;
        cartesian_limits.y_max = cartesian_limits.workspace_radius;

        // Configurar límites Z
        joint_limits.z_max = z_max;
        cartesian_limits.dead_zone_radius = 50.0; // Zona muerta típica
    }
};