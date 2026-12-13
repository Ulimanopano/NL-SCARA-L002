#pragma once

#include <QHash>
#include <QString>
#include <array>
#include <optional>

/**
 * @brief Datos de config/fluidnc/config_pcb_1cara.yaml que usa el FluidNC simulado.
 *
 * Es una copia de firmware/config_pcb_1cara.yaml (la prueba FluidConfigTests comprueba
 * que coinciden). Los valores por defecto son los del firmware cuando la
 * clave no aparece:
 *  - Machine/Axis.h:33-37  (steps_per_mm 80, max_rate 1000, accel 25, travel 1000)
 *  - Machine/Motor.h:27-29 (pulloff_mm 1, hard_limits false)
 *  - Machine/Homing.h:56-63 (feed 50, seek 200, settle 250, scalers 1.1)
 *  - Machine/Axes.cpp:36    (homing_runs 2)
 */
struct FluidAxisConfig {
    char name = 'X';
    bool present = false;

    double stepsPerMm = 80.0;
    double maxRateMmPerMin = 1000.0;
    double accelMmPerSec2 = 25.0;
    double maxTravelMm = 1000.0;
    bool softLimits = false;

    // homing:
    bool hasHoming = false;
    int homingCycle = 0;
    bool positiveDirection = true;
    double homingMposMm = 0.0;
    double feedMmPerMin = 50.0;
    double seekMmPerMin = 200.0;
    int settleMs = 250;
    double seekScaler = 1.1;
    double feedScaler = 1.1;
    bool allowSingleAxis = true;

    // motor0:
    double pulloffMm = 1.0;
    bool hardLimits = false;
    bool hasPosLimit = false;
    bool hasNegLimit = false;

    /// MPos del interruptor. Homing::set_mpos (Machine/Homing.cpp:293-321)
    /// asigna mpos_mm DESPUÉS del retroceso, así que el interruptor queda
    /// pulloff_mm más allá en la dirección del homing.
    double switchMposMm() const {
        return positiveDirection ? homingMposMm + pulloffMm : homingMposMm - pulloffMm;
    }

    /// Recorrido del eje en MPos (Limit.cpp:136-155): [mpos_mm − max_travel,
    /// mpos_mm] si el homing es positivo; [mpos_mm, mpos_mm + max_travel] si no.
    double travelMin() const { return positiveDirection ? homingMposMm - maxTravelMm : homingMposMm; }
    double travelMax() const { return positiveDirection ? homingMposMm : homingMposMm + maxTravelMm; }
};

struct FluidConfig {
    std::array<FluidAxisConfig, 3> axes;  // X, Y, Z
    int homingRuns = 2;
    int plannerBlocks = 16;
    bool mustHome = false;
    bool verboseErrors = false;

    // ToolPWM (firmware/FluidNC/esp32/ToolSpindle.cpp)
    bool hasToolSpindle = false;
    bool interlock = true;
    int gripperToolNum = 1;
    int laserToolNum = 100;
    double spindleMaxS = 1000.0;  // S que corresponde al 100 % en speed_map
    QString interlockSensor = "tool";
    double laserDetectAmps = 0.05;  // ToolSpindle.cpp:64
    bool offOnAlarm = false;        // Spindles/Spindle.h:103

    // control: estop_pin (Control.cpp:90-96): PARO físico
    bool hasEstop = false;

    /// Lee el texto YAML. Devuelve nullopt si falta la sección axes.
    static std::optional<FluidConfig> parse(const QString& yaml, QString* error = nullptr);
    /// Lee un archivo (p. ej. config/fluidnc/config_pcb_1cara.yaml).
    static std::optional<FluidConfig> load(const QString& path, QString* error = nullptr);

    /// YAML aplanado: "axes/x/homing/mpos_mm" -> "171". Solo mapas y escalares,
    /// que es lo que usa la configuración de FluidNC. Sin dependencias.
    static QHash<QString, QString> flatten(const QString& yaml);
};
