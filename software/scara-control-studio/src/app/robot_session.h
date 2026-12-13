#pragma once
#include <QElapsedTimer>
#include <QObject>
#include <QString>
#include <memory>
#include "../communication/comm_types.h"
#include "../motion/path_planner.h"
#include "../motion/robot_spec.h"

class DeterministicComm;
class ForwardKinematics;
class GCodeStreamer;
class InverseKinematics;
class QTimer;
class RobotBackend;
class SimulationController;
struct Toolpath;

// Pasos de las secuencias de homing
enum class CalibrationStep {
    NONE,
    HOME_SENT,           // $H enviado, esperando ok (FluidNC lo da al terminar, aunque falle)
    HOME_CONFIRMING,     // ok de $H recibido, esperando un reporte de estado posterior
    HOME_B_SENT,         // $HY enviado, esperando ok
    HOME_B_CONFIRMING,   // ok de $HY recibido, esperando un reporte de estado posterior
    CALIBRATE_B_X_SENT,  // $X enviado (homing del codo), esperando ok
    COMPLETED
};

// Todo lo que la app hace con el robot, sin nada de ventana:
// conexión, posición (virtual y real), JOG, homing, PARO/pausa/reanudar,
// estado de movimiento y ejecución de trabajos.
//
// La ventana solo llama a estos métodos y muestra lo que avisan las señales.
// Las pruebas lo usan con un RobotBackend falso, sin abrir ningún puerto.
class RobotSession : public QObject {
    Q_OBJECT

public:
    // backend == nullptr: se crea el backend real (FluidBackend), que no abre
    // ningún puerto hasta que se llama a connectSerial()/connectWifi().
    explicit RobotSession(const scara::RobotSpec& spec, RobotBackend* backend = nullptr,
                          QObject* parent = nullptr);
    ~RobotSession() override;

    const scara::RobotSpec& spec() const { return spec_; }
    SimulationController* simulation() const { return simulation_; }
    ForwardKinematics* forwardKinematics() const { return forward_kinematics_.get(); }
    RobotBackend* backend() const { return backend_; }
    // Canal de FluidNC para la terminal; nullptr si el backend no es el ESP32
    DeterministicComm* comm() const;

    // --- Conexión ---
    bool isConnected() const;
    QString connectionDetail() const { return connection_detail_; }

    // --- Posición (J1/J2 en grados, marco físico) ---
    // La real si hay robot y ya llegó un reporte; si no, la del robot virtual
    scara::JointPos position() const;
    scara::CartPos toolPosition() const;
    bool positionIsReal() const;

    // --- Movimiento ---
    // Estado reportado por FluidNC. hasRobotState() = llegó un reporte hace
    // menos de reportTimeoutMs(); si no, el estado se trata como "Sin estado".
    bool hasRobotState() const;
    RobotState robotState() const { return robot_state_; }
    // Plazo sin reportes tras el cual el estado caduca (la app pide uno cada 250 ms)
    int reportTimeoutMs() const { return report_timeout_ms_; }
    void setReportTimeoutMs(int ms) { report_timeout_ms_ = ms; }   // para pruebas
    // Simulación, trabajo, homing o FluidNC (Run/Jog/Home/Hold/Door/desconocido)
    bool isMoving() const;
    // Motivo por el que ahora no se puede iniciar un JOG; vacío si se puede
    QString jogBlocker() const;
    // Texto corto para la tarjeta de posición ("Quieto", "En movimiento · Jog"...)
    QString motionText() const;
    bool isAlarm() const;
    // Última alarma (ALARM:n) de esta conexión; 0 si no hubo
    int lastAlarm() const { return last_alarm_; }
    bool isJobRunning() const;

    // Homing confirmado por FluidNC con "[MSG:Homed:<ejes>]". Se borra al
    // conectar, con una alarma, con un reset durante un movimiento y cuando la
    // placa se reinicia. Sin homing completo la posición no es confiable.
    QString homedAxes() const { return homed_axes_; }
    bool isHomed() const;
    // Motivo por el que ahora NO se debe abrir nada que pueda bloquear PARO/Esc
    // (el selector nativo de archivos): simulación, trabajo, homing o un robot
    // conectado que puede estar moviéndose (incluido "Sin estado"). Vacío si no hay.
    QString busyReason() const;

    // "Ir a" y Puntos en cualquier sesión. Devuelve vacío si empezó; si no, el motivo.
    //  - Sin conexión: anima el robot virtual.
    //  - Con FluidNC (robot o simulado): exige homing completo y sin alarma, y
    //    envía el plan como un G-code corto sin láser (G21, G90, M5 y un G1 por
    //    tramo) por el mismo streamer de los trabajos: se valida contra los
    //    límites y se puede pausar, reanudar y parar. Sin M6: no toca la herramienta.
    QString moveAlong(const scara::Plan& plan, const QString& description);

    // Avance fijo de los G1 de "Ir a" y Puntos con FluidNC (°/min en J1 y J2,
    // mm/min en Z). La velocidad del usuario solo cambia la animación sin robot.
    static constexpr double kFluidMoveFeed = 200.0;

    // Recorrido permitido: el más restrictivo entre el perfil y la placa
    // (config de FluidNC: [mpos_mm − max_travel, mpos_mm] por eje). La placa
    // tiene soft_limits: false, así que lo hace la app: "Ir a", Puntos y los
    // trabajos se rechazan si algún punto queda fuera.
    void setBoardTravel(const QString& board, const scara::JointPos& min,
                        const scara::JointPos& max);
    scara::JointPos travelMin() const { return travel_min_; }
    scara::JointPos travelMax() const { return travel_max_; }
    QString travelBoard() const { return travel_board_; }
    // Vacío si q está dentro del recorrido; si no, el motivo
    QString checkTravel(const scara::JointPos& q) const;

    // Trayectoria de un trabajo CAM, desde la posición actual
    scara::Plan planToolpath(const Toolpath& toolpath) const;

    // Láser conectado. Si no, todo programa (trabajos y G-code) se envía sin
    // M3/M4/M6/S/T: solo se mueven los motores y FluidNC no pide el sensor del
    // láser (sin ALARM:17). Por defecto sí; Físico-virtual empieza sin láser.
    void setLaserEnabled(bool enabled);
    bool laserEnabled() const { return laser_enabled_; }

    // Corriente mínima del INA del láser (sensor 4, "tool") para que FluidNC
    // acepte M6 T100 con interlock. Igual que laser_detect_amps del config.
    static constexpr double kLaserDetectAmps = 0.03;
    // S de FluidNC al 100 % de potencia (speed_map: 0=0% 1000=100%)
    static constexpr double kFluidSpindleMax = 1000.0;
    static constexpr int kLaserSensorIndex = 3;

public slots:
    // Backend con transporte fijo (FluidNC simulado): conecta ese transporte.
    // En esa sesión connectSerial/connectWifi se rechazan sin tocar el transporte.
    bool connectVirtual();
    bool connectSerial(const QString& port, int baud_rate);
    bool connectWifi(const QString& ip, int port);
    void disconnectRobot();

    // axis: 0 = J1, 1 = J2. delta en grados, speed en grados/min
    void jogJoint(int axis, double delta, double speed);
    // delta en mm, speed en mm/min
    void jogCartesian(double dx, double dy, double dz, double speed);

    void homeAll();     // homing completo ($H); sin robot solo anima
    void homeElbow();   // homing del codo J2 ($X, $HY); requiere robot
    void unlockAlarm(); // $X; requiere robot
    // Lleva el robot a la posición de trabajo (ya no se hace solo tras el homing).
    // Con robot requiere homing completo; sin robot solo anima.
    void goToWorkPosition();

    void stopAll();     // PARO: reset de FluidNC y aborta todo
    void pause();       // feed hold (!)
    void resume();      // reanudar (~)

    bool simulateToolpath(const Toolpath& toolpath);
    bool executeToolpath(const Toolpath& toolpath);
    bool executeGCode(const QString& gcode);

    // Terminal FluidNC
    void sendTerminalCommand(const QString& command);
    void sendTerminalRealtime(const QString& command);

    // Al cerrar la app (después del PARO): suelta la conexión sin más avisos
    void releaseConnection();

signals:
    void logMessage(const QString& message);
    void statusMessage(const QString& message, int timeout_ms);
    // Aviso para el usuario (la ventana lo muestra NO modal)
    void warning(const QString& title, const QString& text);
    void connectionChanged(bool connected);
    void positionChanged();
    // Cambió isMoving(), jogBlocker() o motionText()
    void motionChanged();
    // Corriente (A) y voltaje (V) de los INA219, NaN = sin lectura. Listas
    // vacías = no hay lectura (sin conexión, o la placa no manda Imot/Vmot).
    void motorCurrentsChanged(const QList<double>& amps, const QList<double>& volts);

private:
    void log(const QString& message) { emit logMessage(message); }
    void rejectMotion(const QString& reason);
    void runJog(const scara::Plan& plan);
    bool playOnSimulation(const scara::Plan& plan);
    // Valida y empieza a enviar un G-code; devuelve vacío o el motivo
    QString startProgram(const QString& gcode);
    void applyTravelLimits();
    void onCommStateChanged(CommState state);
    void onRobotStateChanged(RobotState state);
    void onMachinePosition(double j1, double j2, double z);
    void onVirtualPosition(double j1, double j2, double z, bool laser_on);
    void onCalibrationCommandCompleted(int id, CommandType type, bool success);
    void onAlarm(int code);
    void onFeedbackMessage(const QString& message);
    void onControllerRestarted();
    // Homing terminado (bien o mal) según el primer reporte después del ok
    void confirmHoming(RobotState state);
    void endCalibration();
    void clearHomed(const QString& reason);
    // FluidNC dice (o no sabemos) que el robot puede estar moviéndose
    bool robotMayBeMoving() const;
    // Por qué el robot puede estar moviéndose; vacío si FluidNC dice que está quieto
    QString robotMotionReason() const;
    // Emite motionChanged() solo si algo cambió
    void refreshMotion();

    scara::RobotSpec spec_;
    RobotBackend* backend_ = nullptr;
    GCodeStreamer* streamer_ = nullptr;
    SimulationController* simulation_ = nullptr;
    std::unique_ptr<ForwardKinematics> forward_kinematics_;
    std::unique_ptr<InverseKinematics> inverse_kinematics_;
    QTimer* motion_timer_ = nullptr;

    QString connection_detail_;          // "COM5 · 115200 baudios" o "WiFi ip:puerto"
    QString last_job_error_;

    scara::JointPos virtual_position_;   // robot de la simulación
    scara::JointPos machine_position_;   // última posición leída de FluidNC
    bool machine_position_valid_ = false;
    RobotState robot_state_ = RobotState::UNKNOWN;
    bool robot_state_valid_ = false;     // llegó al menos un reporte en esta conexión
    QElapsedTimer last_report_;          // desde el último reporte
    int report_timeout_ms_ = 2000;

    QString homed_axes_;                 // ejes confirmados con [MSG:Homed:...]
    int last_alarm_ = 0;

    scara::JointPos travel_min_;
    scara::JointPos travel_max_;
    QString travel_board_;
    bool laser_enabled_ = true;
    QList<double> last_amps_;            // última lectura Imot (vacía sin conexión)

    bool calibration_in_progress_ = false;
    CalibrationStep calibration_step_ = CalibrationStep::NONE;

    // Con robot, un JOG solo se envía (no se anima). Hasta que FluidNC lo
    // muestre (un reporte Jog/Run, o el ok y luego un reporte) se trata como
    // movimiento, para no mandar otro encima.
    enum class PendingMotion { None, Sent, Acked };
    PendingMotion pending_motion_ = PendingMotion::None;
    void onLineAcknowledged(int id, CommandType type, bool success);

    // Último estado avisado con motionChanged()
    bool last_moving_ = false;
    QString last_blocker_;
    QString last_motion_text_;
};
