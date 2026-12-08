#pragma once

/**
 * @brief Punto individual en una trayectoria
 *
 * Representa el estado del robot en un punto específico del tiempo
 * durante la ejecución de una trayectoria.
 */
struct TrajectoryPoint {
    // Estado articular (ángulos en grados)
    double theta1;      // Ángulo articulación 1
    double theta2;      // Ángulo articulación 2
    double z;           // Posición Z en mm

    // Estado cartesiano (opcional, calculado)
    double x;           // Posición X en mm
    double y;           // Posición Y en mm

    // Información temporal
    double time;        // Tiempo desde el inicio de la trayectoria (segundos)

    // Estado de la herramienta
    bool laser_on;      // Estado del láser
    int laser_power;    // Potencia del láser (0-255)

    /**
     * @brief Constructor por defecto
     */
    TrajectoryPoint()
        : theta1(0.0), theta2(0.0), z(0.0),
          x(0.0), y(0.0), time(0.0),
          laser_on(false), laser_power(0) {}

    /**
     * @brief Constructor con parámetros articulares
     */
    TrajectoryPoint(double t1, double t2, double z_pos, double t = 0.0, bool laser = false, int power = 0)
        : theta1(t1), theta2(t2), z(z_pos),
          x(0.0), y(0.0), time(t),
          laser_on(laser), laser_power(power) {}

    /**
     * @brief Constructor completo
     */
    TrajectoryPoint(double t1, double t2, double z_pos,
                   double x_pos, double y_pos,
                   double t = 0.0, bool laser = false, int power = 0)
        : theta1(t1), theta2(t2), z(z_pos),
          x(x_pos), y(y_pos), time(t),
          laser_on(laser), laser_power(power) {}
};