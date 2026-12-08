#pragma once

/**
 * @brief Estados de comunicación con el ESP32
 */
enum class CommState {
    DISCONNECTED,
    CONNECTING,
    CONNECTED,
    ERROR
};

/**
 * @brief Estados del robot reportados por FluidNC
 */
enum class RobotState {
    IDLE,
    RUN,
    HOLD,
    JOG,
    ALARM,
    DOOR,
    CHECK,
    HOME,
    SLEEP,
    UNKNOWN   // estado que no se reconoce: se trata como "puede estar moviéndose"
};

/**
 * @brief Tipos de comandos que se pueden enviar
 */
enum class CommandType {
    JOG,
    GCODE,
    HOME,
    UNLOCK,
    STATUS_REQUEST,
    RESET,
    PAUSE,
    RESUME,
    STOP
};

#include <QMetaType>

Q_DECLARE_METATYPE(CommState)
Q_DECLARE_METATYPE(RobotState)
Q_DECLARE_METATYPE(CommandType)