#include "fluid_protocol.h"

QString FluidProtocol::buildJogCommand(double dx, double dy, double dz, double feedrate) {
    return QString("$J=G91 X%1 Y%2 Z%3 F%4")
            .arg(dx, 0, 'f', 3)
            .arg(dy, 0, 'f', 3)
            .arg(dz, 0, 'f', 3)
            .arg(feedrate, 0, 'f', 0);
}

QString FluidProtocol::buildAbsoluteMoveCommand(double theta1, double theta2, double z, double feedrate) {
    return QString("$J=G90 X%1 Y%2 Z%3 F%4")
            .arg(theta1, 0, 'f', 3)
            .arg(theta2, 0, 'f', 3)
            .arg(z, 0, 'f', 3)
            .arg(feedrate, 0, 'f', 0);
}

QString FluidProtocol::buildGCodeCommand(const QString& gcode) {
    return gcode.trimmed();
}