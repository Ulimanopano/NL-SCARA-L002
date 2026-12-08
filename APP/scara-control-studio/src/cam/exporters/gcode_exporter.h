#pragma once
#include "../core/toolpath_types.h"
#include "../../simulation/kinematics/inverse_kinematics.h"
#include <QString>
#include <memory>
#include <QSharedPointer>

class GCodeExporter {
public:
    GCodeExporter(InverseKinematics* ik = nullptr) : inverse_kinematics_(ik) {}

    bool export_to_file(const ToolPath& toolpath,
                        const QString& filepath,
                        const GCodeConfig& config = GCodeConfig());

    QString generate_gcode(const ToolPath& toolpath,
                           const GCodeConfig& config = GCodeConfig());

private:
    InverseKinematics* inverse_kinematics_;

private:
    static QString format_number(double value, int precision);
    QString generate_move_command(const ToolPathPoint& point,
                                 const ToolPathPoint* prev_point,
                                 const GCodeConfig& config);
    static QString generate_arc_command();
};
