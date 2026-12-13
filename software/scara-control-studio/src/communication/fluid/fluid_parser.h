#pragma once

#include <QList>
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

    /**
     * @brief Corrientes de los INA219: campo "Imot:a0,a1,..." del reporte
     *
     * Un valor por sensor en el orden del config (sensor0, sensor1...), en
     * amperes. Un campo vacío (sensor que no responde) queda como NaN.
     * Devuelve false si el reporte no trae Imot.
     */
    static bool parseMotorCurrents(const QString& report, QList<double>& amps);

    /// Voltaje de bus de los INA219: campo "Vmot:v0,v1,..." (mismo formato que Imot)
    static bool parseMotorVoltages(const QString& report, QList<double>& volts);

private:
    static bool parseSensorList(const QString& report, const QString& field, QList<double>& out);
public:

private:
    static QString extractField(const QString& report, const QString& fieldName);
};