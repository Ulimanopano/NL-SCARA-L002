#pragma once
#include <string>

namespace scara {

/** Posición articular en el marco del controlador (FluidNC): X = J1, Y = J2, Z. */
struct JointPos {
    double j1 = 0.0;  // hombro (grados)
    double j2 = 0.0;  // codo (grados)
    double z = 0.0;   // altura de la herramienta (mm)
};

/** Posición de la herramienta en el marco de la base (mm). */
struct CartPos {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

struct JointSpec {
    double min;
    double max;
    double max_velocity;  // unidades por minuto (grados en J1/J2, mm en Z)
};

/**
 * Ficha única del robot. Los valores por defecto son los del robot real
 * (config_pcb_1cara.yaml); el perfil JSON los sobreescribe.
 * Cinemática, límites, JOG y trayectorias leen de aquí.
 */
struct RobotSpec {
    double l1_mm = 228.0;
    double l2_mm = 136.5;

    // ángulo físico = ángulo matemático + offset
    double offset_j1 = 0.0;
    double offset_j2 = 55.5;

    JointSpec j1{0.0, 171.0, 1000.0};
    JointSpec j2{0.0, 291.0, 1000.0};
    JointSpec z{0.0, 170.0, 1000.0};

    JointPos home{171.0, 291.0, 170.0};
    JointPos work_position{85.0, 145.0, 85.0};  // tras el homing físico

    double work_z_mm = 3.0;    // altura de corte
    double safe_z_mm = 10.0;   // altura mínima para desplazarse al empezar y terminar
    double segment_mm = 1.0;   // las rectas se parten en tramos de este largo

    /** Cadena vacía si la ficha es coherente. */
    std::string validate() const {
        if (!(l1_mm > 0.0) || !(l2_mm > 0.0)) return "las longitudes de los eslabones deben ser positivas";
        const JointSpec* joints[] = {&j1, &j2, &z};
        for (const JointSpec* joint : joints) {
            if (!(joint->min < joint->max)) return "un límite articular tiene min >= max";
            if (!(joint->max_velocity > 0.0)) return "la velocidad máxima de un eje debe ser positiva";
        }
        auto inside = [](const JointSpec& s, double v) { return v >= s.min && v <= s.max; };
        if (!inside(j1, home.j1) || !inside(j2, home.j2) || !inside(z, home.z))
            return "la posición home está fuera de límites";
        if (!inside(j1, work_position.j1) || !inside(j2, work_position.j2) ||
            !inside(z, work_position.z))
            return "la posición de trabajo está fuera de límites";
        if (!inside(z, work_z_mm) || !inside(z, safe_z_mm)) return "work_z o safe_z fuera de límites";
        if (!(segment_mm > 0.0)) return "el largo de segmento debe ser positivo";
        return "";
    }
};

} // namespace scara
