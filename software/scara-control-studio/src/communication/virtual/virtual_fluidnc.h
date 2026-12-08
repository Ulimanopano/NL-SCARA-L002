#pragma once

#include "communication/transport/i_transport.h"
#include "fluid_config.h"
#include "motion_profile.h"
#include "sim_clock.h"

#include <QByteArray>
#include <QHash>
#include <QString>
#include <QTimer>
#include <deque>
#include <functional>
#include <memory>
#include <optional>

/**
 * @brief FluidNC simulado como ITransport (sección "Solo virtual").
 *
 * Responde como el firmware de la placa (firmware/, solo lectura): estados,
 * reportes "<...>", "ok"/"error:N", alarmas y mensajes [MSG:...]. No abre
 * puertos ni sockets: todo ocurre en memoria.
 *
 * Tiempo: un SimClock inyectable. pump() avanza la simulación hasta "ahora",
 * procesa la entrada y emite la salida acumulada por dataReceived. En la app
 * un QTimer llama a pump(); en las pruebas se usa ManualSimClock y se llama a
 * pump() a mano.
 *
 * Entrada (como esta versión de FluidNC, Protocol.cpp:567-571): se procesa
 * una línea a la vez y la siguiente no se lee hasta responder la anterior.
 * Los caracteres de tiempo real (?, !, ~, Ctrl-X, 0x85) se atienden al llegar.
 *
 * Búfer de 127 bytes: NO es del firmware (Channel.h:197 informa 256); es el
 * límite que respeta la app (deterministic_comm.h:104). El simulador lo vigila:
 * si los bytes pendientes de respuesta pasan de 127, lo cuenta en
 * rxOverflowCount() y descarta el exceso, sin inventar un error que el
 * firmware no da.
 */
class VirtualFluidNC : public ITransport {
    Q_OBJECT

public:
    enum class State { Idle, Cycle, Hold, Jog, Homing, Alarm, Critical };

    /// Sensor INA219 'tool' del interlock de M6 (ToolSpindle.cpp:134-155).
    /// Por defecto el láser virtual está conectado y se detecta, así que
    /// M6 T100 se acepta. Las otras opciones dan el rechazo real (ALARM:17).
    enum class LaserSensor { LaserDetected, NoLaser, NotResponding };
    enum class ToolMode { None, Gripper, Laser };

    struct Options {
        int rxBufferLimit = 127;   // vigilancia (límite de la app)
        int tickIntervalMs = 10;   // cada cuánto avanza solo (app)
        bool autoTick = true;      // false en pruebas: se llama a pump() a mano
        /// Posición física al encender, en el marco del homing. El MPos
        /// arranca en 0,0,0, como la placa al encender; con otro valor, el homing produce
        /// un salto de MPos como en el robot real.
        Vec3 startTruePosition{0, 0, 0};
        LaserSensor laserSensor = LaserSensor::LaserDetected;
    };

    explicit VirtualFluidNC(const FluidConfig& config,
                            std::shared_ptr<SimClock> clock = nullptr,
                            Options options = Options(),
                            QObject* parent = nullptr);
    ~VirtualFluidNC() override;

    // ITransport. connect() no abre nada: la dirección se ignora.
    bool connect(const QString& address, int param) override;
    void disconnect() override;
    bool isConnected() const override;
    bool sendData(const QString& data) override;

    /// Avanza hasta el reloj, procesa la entrada y emite la salida.
    void pump();

    /// "Reiniciar": como apagar y encender la placa. MPos 0,0,0 e Idle,
    /// se pierde todo lo pendiente y se envía el saludo de arranque.
    void powerCycle();

    /// Otra placa (otro config.yaml): cambia la config y reinicia la placa.
    void setConfig(const FluidConfig& config);

    /// PARO físico (control: estop_pin). Al pulsarlo: parada en seco y
    /// ALARM:13 (Critical, solo se limpia con reset). Mientras sigue pulsado,
    /// "E" en |Pn: y $H se rechaza. Devuelve false si la placa no tiene PARO.
    bool setEstopPressed(bool pressed);
    bool isEstopPressed() const { return m_estop; }

    // Consulta (pruebas e interfaz)
    State state() const { return m_state; }
    QString stateName() const;
    Vec3 machinePosition() const;
    const FluidConfig& config() const { return m_cfg; }
    int rxBytesPending() const;
    int maxRxBytesPending() const { return m_maxRxPending; }
    int rxOverflowCount() const { return m_rxOverflows; }
    bool isLineInProgress() const { return m_job.has_value(); }

    /// Final de carrera virtual presionado (MPos del homing + pulloff).
    bool isSwitchPressed(int axis) const;
    /// Falla simulada: el interruptor queda presionado (para ALARM:8).
    void setSwitchStuck(int axis, bool stuck);
    void setLaserSensor(LaserSensor sensor) { m_opt.laserSensor = sensor; }

    int plannerBlocks() const { return int(m_queue.size()); }
    ToolMode toolMode() const { return m_toolMode; }
    int currentTool() const { return m_currentTool; }
    bool spindleOn() const { return m_spindle != Spindle::Off; }
    // Salida real del láser/husillo (la que se reporta en FS); 0 = apagado
    double spindleOutput() const { return m_outputSpeed; }

    static QString greeting();

protected:
    enum Err {
        ErrOk = 0,
        ErrBadNumberFormat = 2,
        ErrInvalidStatement = 3,
        ErrIdleError = 8,
        ErrSystemGcLock = 9,
        ErrTravelExceeded = 15,
        ErrInvalidJogCommand = 16,
        ErrSingleAxisHoming = 19,
        ErrUnsupportedCommand = 20,
        ErrUndefinedFeedRate = 22,
        ErrCheckStartupPins = 40,
    };
    static QString errorText(int code);

    // Una línea en proceso: pasos que se reintentan hasta que terminan.
    // Un paso que no puede seguir (esperar el planificador, el fin del
    // movimiento o el homing) devuelve false y la línea queda bloqueada.
    using Step = std::function<bool()>;
    struct LineJob {
        QString line;
        int bytes = 0;
        std::deque<Step> steps;
    };

    // Salida
    void emitLine(const QString& line);
    void emitMsg(const QString& text) { emitLine("[MSG:" + text + "]"); }
    void emitInfo(const QString& text) { emitMsg("INFO: " + text); }
    void emitWarn(const QString& text) { emitMsg("WARN: " + text); }
    void emitError(const QString& text) { emitMsg("ERR: " + text); }
    void ack(int error);
    void flushOutput();
    void reportStatus();

    // Entrada
    void receive(const QByteArray& bytes);
    void handleRealtime(char c);
    void processInput();
    bool takeLine(QString& line, int& bytes);
    void startLine(const QString& line, int bytes);
    void runJob();

    // Tiempo
    void advanceTo(qint64 nowMs);
    qint64 nextEventMs() const;
    void handleEventsAt(qint64 ms);

    // Comandos
    int compileGcode(const QString& line, LineJob& job);
    int compileDollar(const QString& line, LineJob& job);

    bool isBusyState() const;

    // Movimiento: un perfil activo en el marco físico
    enum class MotionKind { Homing, Program };
    struct ActiveMotion {
        MotionProfile profile;
        qint64 startMs = 0;
        MotionKind kind = MotionKind::Homing;
        qint64 endMs = 0;
        qint64 switchMs = -1;  // instante en que pisa un interruptor (-1: no)
        double switchT = 0.0;  // el mismo instante en segundos del perfil
        int switchAxis = -1;
    };
    void startMotion(const MotionProfile& profile, MotionKind kind);
    void stopMotionAt(qint64 ms);   // detención inmediata (Stepper::reset)
    Vec3 truePosition() const;
    double realtimeRateMmPerMin() const;
    void onMotionSwitch();
    void onMotionEnd();

    // Temporizador único (asentamiento del homing, esperas)
    void startTimer(qint64 delayMs, std::function<void()> action);
    void cancelTimer();

    // Alarmas (Protocol.cpp:736-766)
    void raiseAlarm(int code);

    // Homing (Machine/Homing.cpp y Kinematics/Cartesian.cpp)
    enum class HomePhase { None, PrePulloff, FastApproach, Pulloff0, SlowApproach,
                           Pulloff1, Pulloff2, CycleDone };
    int compileHoming(int axisMask, LineJob& job);
    void homingRunCycles(int axisMask);
    void homingNextCycle();
    void homingRunPhase();
    void homingNextPhase();
    void homingMove(int axisMask);
    void homingCycleStop();
    void homingLimitReached(int axis);
    void homingSetMpos();
    void homingDone();
    void homingFail(int alarm);
    bool homingApproach() const {
        return m_homePhase == HomePhase::FastApproach || m_homePhase == HomePhase::SlowApproach;
    }

    std::optional<ActiveMotion> m_motion;
    qint64 m_timerMs = -1;
    std::function<void()> m_timerAction;
    std::array<bool, 3> m_switchStuck{false, false, false};

    std::deque<int> m_homeCycles;
    int m_cycleAxes = 0;
    int m_phaseAxes = 0;
    HomePhase m_homePhase = HomePhase::None;
    int m_homeRuns = 0;
    int m_homeSettleMs = 0;
    int m_lastAlarm = 0;
    int m_pendingAlarm = 0;  // send_alarm(): se atiende después del ok
    bool m_estop = false;    // estop_pin activo

    // Programa: cola del planificador (planner_blocks) en MPos
    struct Block {
        Vec3 target{0, 0, 0};
        double feedMmPerMin = 0.0;  // <= 0: rápido (G0)
        bool jog = false;
    };
    std::deque<Block> m_queue;
    Vec3 m_parserPos{0, 0, 0};     // gc_state.position
    bool m_decelerating = false;   // sys.step_control.executeHold

    void autoCycleStart();
    void initiateCycle();
    void startNextBlock();
    void beginHold();
    void beginJogCancel();
    void onHoldStopped();
    void realtimeReset();
    void feedHold();
    void cycleStart();
    void syncParserPosition() { m_parserPos = machinePosition(); }
    void resetParser();
    bool plannerHasRoom() const { return int(m_queue.size()) < std::max(1, m_cfg.plannerBlocks); }
    bool bufferSynchronized() const {
        return m_queue.empty() && !m_motion && m_state != State::Cycle;
    }
    /// Devuelve false (y avisa) si el destino sale por el lado negativo.
    bool checkNegativeSide(const Vec3& target);
    void queueBlock(const Block& block);

    int compileJog(const QString& words, LineJob& job);
    int compileUnlock(LineJob& job);

    // Husillo / herramienta (GCode.cpp:1700-1783, ToolSpindle.cpp)
    enum class Spindle { Off, Cw, Ccw };
    Spindle m_spindle = Spindle::Off;     // gc_state.modal.spindle
    double m_spindleS = 0.0;              // gc_state.spindle_speed
    double m_outputSpeed = 0.0;           // sys.spindle_speed (reporte FS)
    int m_motionMode = 0;                 // 0 = G0, 1 = G1
    int m_selectedTool = 0;
    int m_currentTool = -1;
    ToolMode m_toolMode = ToolMode::None; // el ruteo de ToolPWM no se reinicia
    void setSpindleState(Spindle state, double speed);
    void stopSpindleOutput();
    void addToolChangeSteps(LineJob& job, int tool);

    FluidConfig m_cfg;
    std::shared_ptr<SimClock> m_clock;
    Options m_opt;
    QTimer m_tickTimer;
    bool m_connected = false;
    bool m_flushScheduled = false;

    qint64 m_simMs = 0;
    State m_state = State::Idle;
    bool m_holdComplete = false;
    bool m_jogCancel = false;

    Vec3 m_truePos{0, 0, 0};    // posición física (marco del homing)
    Vec3 m_mposOffset{0, 0, 0}; // MPos = física + offset

    // Parser de G-code (modal)
    bool m_absolute = true;
    double m_unitScale = 1.0;   // G21 = 1, G20 = 25.4
    double m_feed = 0.0;        // mm/min; 0 = sin definir

    // Entrada
    QByteArray m_rx;
    std::optional<LineJob> m_job;
    int m_maxRxPending = 0;
    int m_rxOverflows = 0;

    // Reporte de estado (Report.cpp:543-581)
    int m_wcoCounter = 0;
    int m_ovrCounter = 0;

    QString m_out;
};
