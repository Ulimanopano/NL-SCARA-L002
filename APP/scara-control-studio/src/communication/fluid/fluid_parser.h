#pragma once

#include <QString>
#include "comm_types.h"

/**
 * @brief Parser para reportes de estado de FluidNC
 */
class FluidParser {
public:
    /**
     * @brief Parsea un reporte de estado completo
     * Formato: <Idle|MPos:0.000,0.000,0.000|FS:0,0|WCO:0.000,0.000,0.000>
     */
    static bool parseStatusReport(const QString& report,
                                  RobotState& state,
                                  double& x, double& y, double& z);

    /**
     * @brief Parsea solo el estado del robot
     */
    static RobotState parseRobotState(const QString& stateStr);

    /**
     * @brief Parsea posición MPos
     */
    static bool parsePosition(const QString& posStr, double& x, double& y, double& z);

private:
    static QString extractField(const QString& report, const QString& fieldName);
};