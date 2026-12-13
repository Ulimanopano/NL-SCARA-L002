#include "gcode_exporter.h"
#include <QFile>
#include <QTextStream>
#include <algorithm>
#include <cmath>
#define _USE_MATH_DEFINES
#include <math.h>

bool GCodeExporter::export_to_file(const ToolPath& toolpath,
                                   const QString& filepath,
                                   const GCodeConfig& config) {
    QString gcode = generate_gcode(toolpath, config);

    QFile file(filepath);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) {
        return false;
    }

    QTextStream out(&file);
    out << gcode;
    file.close();

    return true;
}

QString GCodeExporter::generate_gcode(const ToolPath& toolpath,
                                      const GCodeConfig& config) {
    QString gcode;
    QTextStream stream(&gcode);

    // Header
    stream << "; Generated G-code for SCARA robot\n";
    stream << "G21 ; mm\n";
    stream << "G90 ; absolute\n";
    stream << "M5 ; laser off\n";
    // Herramienta láser de ToolPWM (laser_tool_num: 100), con el láser apagado
    stream << "M6 T100 ; laser tool\n\n";

    const auto& points = toolpath.get_points();
    const ToolPathPoint* prev = nullptr;

    for (const auto& point : points) {
        QString cmd = generate_move_command(point, prev, config);
        if (!cmd.isEmpty()) {
            stream << cmd << "\n";
        }
        prev = &point;
    }

    // El trabajo siempre termina con el láser apagado. La subida a la altura
    // segura ya viene en la trayectoria (la pone el planificador).
    stream << "M5\n";

    return gcode;
}

QString GCodeExporter::format_number(double value, int precision) {
    return QString::number(value, 'f', precision);
}

QString GCodeExporter::generate_move_command(const ToolPathPoint& point,
                                             const ToolPathPoint* prev_point,
                                             const GCodeConfig& config) {
    QString cmd;

    // Estado de láser del punto anterior; si no hay anterior (primer punto),
    // el header ya emitió M5, así que se asume apagado.
    const bool prev_cutting = prev_point ? prev_point->is_cutting : false;
    const int prev_power = prev_point ? prev_point->laser_power : 0;

    if (point.is_cutting && !prev_cutting) {
        // false→true: inicia corte. M4 (potencia dinámica) ANTES del G1.
        cmd += "M4 S" + QString::number(point.laser_power) + "\n";
    } else if (!point.is_cutting && prev_cutting) {
        // true→false: termina corte. M5 ANTES del G0 de reposicionamiento.
        cmd += "M5\n";
    }
    // Corte continuo (mismo trazo) con cambio de potencia: el modo raster modula
    // la potencia punto a punto. La S va en la misma línea del G1: un "M4 S{n}"
    // suelto hace que FluidNC vacíe el planificador y el brazo frena en cada cambio.
    const bool power_change = point.is_cutting && prev_cutting && point.laser_power != prev_power;

    cmd += point.is_cutting ? "G1" : "G0";
    if (point.move_xy) {
        cmd += " X" + format_number(point.theta1, 3);
        cmd += " Y" + format_number(point.theta2, 3);
    }
    if (point.move_z) {
        cmd += " Z" + format_number(point.z, 3);
    }
    if (point.is_cutting) {
        // F = distancia articular por minuto; nunca puede redondear a cero
        cmd += " F" + format_number(std::max(point.feedrate, 0.1), 1);
        if (power_change) {
            cmd += " S" + QString::number(point.laser_power);
        }
    }

    return cmd;
}

QString GCodeExporter::generate_arc_command() {
    return QString();
}
