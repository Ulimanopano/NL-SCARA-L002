#include "fluid_parser.h"
#include <limits>
#include "fluid_protocol.h"
#include <QStringList>

bool FluidParser::parseStatusReport(const QString& report,
                                    RobotState& state,
                                    double& x, double& y, double& z) {
    // Remover < >
    QString cleanReport = report;
    if (cleanReport.startsWith('<') && cleanReport.endsWith('>')) {
        cleanReport = cleanReport.mid(1, cleanReport.length() - 2);
    }

    // Dividir por |
    QStringList fields = cleanReport.split('|');
    if (fields.isEmpty()) return false;

    // Primer campo es el estado
    state = parseRobotState(fields[0]);

    // Buscar MPos
    for (const QString& field : fields) {
        if (field.startsWith("MPos:")) {
            return parsePosition(field.mid(5), x, y, z);
        }
    }

    return false;
}

RobotState FluidParser::parseRobotState(const QString& stateStr) {
    // FluidNC añade un subestado con ':' (Hold:0 = detenido, Hold:1 = frenando,
    // Door:0..3). Se compara solo el nombre; antes "Hold:0" caía en IDLE.
    const QString name = stateStr.section(':', 0, 0);
    if (name == FluidProtocol::STATE_IDLE) return RobotState::IDLE;
    if (name == FluidProtocol::STATE_RUN) return RobotState::RUN;
    if (name == FluidProtocol::STATE_HOLD) return RobotState::HOLD;
    if (name == FluidProtocol::STATE_JOG) return RobotState::JOG;
    if (name == FluidProtocol::STATE_ALARM) return RobotState::ALARM;
    if (name == FluidProtocol::STATE_DOOR) return RobotState::DOOR;
    if (name == FluidProtocol::STATE_CHECK) return RobotState::CHECK;
    if (name == FluidProtocol::STATE_HOME) return RobotState::HOME;
    if (name == FluidProtocol::STATE_SLEEP) return RobotState::SLEEP;
    // Nunca "Idle" por defecto: un estado desconocido no se da por quieto
    return RobotState::UNKNOWN;
}

bool FluidParser::parsePosition(const QString& posStr, double& x, double& y, double& z) {
    QStringList coords = posStr.split(',');
    if (coords.size() >= 3) {
        x = coords[0].toDouble();
        y = coords[1].toDouble();
        z = coords[2].toDouble();
        return true;
    }
    return false;
}
bool FluidParser::parseMotorCurrents(const QString& report, QList<double>& amps) {
    return parseSensorList(report, "Imot:", amps);
}

bool FluidParser::parseMotorVoltages(const QString& report, QList<double>& volts) {
    return parseSensorList(report, "Vmot:", volts);
}

bool FluidParser::parseSensorList(const QString& report, const QString& name, QList<double>& amps) {
    QString body = report.trimmed();
    if (body.startsWith('<')) body.remove(0, 1);
    if (body.endsWith('>')) body.chop(1);
    for (const QString& field : body.split('|')) {
        if (!field.startsWith(name)) continue;
        amps.clear();
        QStringList values = field.mid(name.size()).split(',');
        // FluidNC siempre manda los 5 lugares: se recortan los vacíos del final
        while (!values.isEmpty() && values.last().trimmed().isEmpty()) values.removeLast();
        for (const QString& value : values) {
            bool ok = false;
            const double a = value.trimmed().toDouble(&ok);
            amps.append(ok ? a : std::numeric_limits<double>::quiet_NaN());
        }
        return true;
    }
    return false;
}
