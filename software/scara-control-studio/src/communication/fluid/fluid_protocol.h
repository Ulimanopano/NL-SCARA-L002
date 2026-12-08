#pragma once

#include <QString>

/**
 * @brief Protocolo FluidNC - constantes y comandos
 */
namespace FluidProtocol {

    // Comandos básicos
    const QString JOG_COMMAND = "$J=";
    const QString HOME_COMMAND = "$H";
    const QString UNLOCK_COMMAND = "$X";
    const QString STATUS_REQUEST = "?";
    const QString RESET = "\x18";  // Ctrl+X
    const QString PAUSE = "!";
    const QString RESUME = "~";

    // Estados del robot (de reportes de estado)
    const QString STATE_IDLE = "Idle";
    const QString STATE_RUN = "Run";
    const QString STATE_HOLD = "Hold";
    const QString STATE_JOG = "Jog";
    const QString STATE_ALARM = "Alarm";
    const QString STATE_DOOR = "Door";
    const QString STATE_CHECK = "Check";
    const QString STATE_HOME = "Home";
    const QString STATE_SLEEP = "Sleep";

    // Respuestas
    const QString OK_RESPONSE = "ok";
    const QString ERROR_RESPONSE = "error:";
    const QString ALARM_PREFIX = "ALARM:";
    // Saludo de arranque: "Grbl 3.x [FluidNC v... (wifi) '$' for help]"
    const QString BANNER_PREFIX = "Grbl ";

    /**
     * @brief Construye comando JOG cartesiano
     */
    QString buildJogCommand(double dx, double dy, double dz, double feedrate);

    /**
     * @brief Construye comando de movimiento absoluto a posiciones angulares
     */
    QString buildAbsoluteMoveCommand(double theta1, double theta2, double z, double feedrate);

    /**
     * @brief Construye comando G-code
     */
    QString buildGCodeCommand(const QString& gcode);

};