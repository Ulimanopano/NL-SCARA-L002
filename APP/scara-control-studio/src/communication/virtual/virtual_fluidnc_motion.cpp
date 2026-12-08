// Movimiento programado, pausa (!), reanudar (~) y reset (Ctrl-X) del
// FluidNC simulado. Sigue Protocol.cpp del firmware (solo lectura).
#include "virtual_fluidnc.h"

#include <cmath>

// ------------------------------------------------------------ Cola y ciclo

void VirtualFluidNC::queueBlock(const Block& block) {
    m_queue.push_back(block);
    m_parserPos = block.target;  // gc_state.position (GCode.cpp:1656)
}

void VirtualFluidNC::autoCycleStart() {
    // Protocol.cpp:623-627: hay bloques y no está en Cycle ni Hold; el
    // arranque (1019-1070) solo actúa desde Idle.
    if (!m_queue.empty() && !m_motion && m_state == State::Idle) initiateCycle();
}

void VirtualFluidNC::initiateCycle() {
    // Protocol.cpp:985-1004
    m_holdComplete = false;
    m_decelerating = false;
    if (!m_queue.empty()) {
        m_state = m_queue.front().jog ? State::Jog : State::Cycle;
        startNextBlock();
    } else {
        m_state = State::Idle;
    }
}

void VirtualFluidNC::startNextBlock() {
    const Block& b = m_queue.front();
    // Cada bloque arranca desde el reposo (no se unen segmentos)
    Vec3 target{b.target[0] - m_mposOffset[0], b.target[1] - m_mposOffset[1],
                b.target[2] - m_mposOffset[2]};
    startMotion(MotionProfile::plan(truePosition(), target, b.feedMmPerMin, m_cfg),
                MotionKind::Program);
}

bool VirtualFluidNC::checkNegativeSide(const Vec3& target) {
    // config.yaml no tiene interruptores del lado
    // negativo y soft_limits es false, así que el robot real no se detendría.
    // El simulador rechaza el movimiento con un aviso. El borde es el de
    // limitsMinPosition (Limit.cpp:146-155): mpos_mm - max_travel_mm.
    for (int i = 0; i < 3; ++i) {
        const auto& a = m_cfg.axes[i];
        if (!a.present || !a.hasHoming) continue;
        const double min = a.positiveDirection ? a.homingMposMm - a.maxTravelMm : a.homingMposMm;
        const double slop = 1.0 / a.stepsPerMm;
        if (target[i] < min - slop) {
            emitWarn(QString("Simulador: %1=%2 queda por debajo de %3, del lado sin final de "
                             "carrera; movimiento rechazado")
                         .arg(QChar(a.name))
                         .arg(target[i], 0, 'f', 3)
                         .arg(min, 0, 'f', 3));
            return false;
        }
    }
    return true;
}

// ------------------------------------------------------------- Pausa (!)

void VirtualFluidNC::beginHold() {
    // protocol_start_holding (Protocol.cpp:768-774): frena con la aceleración
    m_state = State::Hold;
    m_holdComplete = false;
    if (m_motion && m_motion->kind == MotionKind::Program) {
        const double t = (m_simMs - m_motion->startMs) / 1000.0;
        const MotionProfile stop = MotionProfile::stopping(m_motion->profile, t);
        m_decelerating = true;
        startMotion(stop, MotionKind::Program);
    } else {
        m_decelerating = false;
        m_holdComplete = true;
    }
}

void VirtualFluidNC::beginJogCancel() {
    // protocol_cancel_jogging (Protocol.cpp:776-785): el estado sigue en Jog
    if (m_motion && m_motion->kind == MotionKind::Program) {
        const double t = (m_simMs - m_motion->startMs) / 1000.0;
        const MotionProfile stop = MotionProfile::stopping(m_motion->profile, t);
        m_decelerating = true;
        m_jogCancel = true;
        startMotion(stop, MotionKind::Program);
    } else {
        m_queue.clear();
        syncParserPosition();
        m_state = State::Idle;
    }
}

void VirtualFluidNC::onHoldStopped() {
    // Protocol.cpp:1110-1150 (cycle stop)
    m_decelerating = false;
    if (m_jogCancel) {
        // Cancelación de jog: vacía la cola, sincroniza y vuelve a Idle
        m_jogCancel = false;
        m_queue.clear();
        syncParserPosition();
        m_state = State::Idle;
        return;
    }
    m_holdComplete = true;  // Hold:0, listo para reanudar
}

void VirtualFluidNC::feedHold() {
    // protocol_do_feedhold (Protocol.cpp:837-874)
    switch (m_state) {
        case State::Alarm:
            return;
        case State::Homing:
            emitInfo("Feedhold ignored while homing; use Reset instead");
            return;
        case State::Hold:
            return;
        case State::Idle:
            m_holdComplete = true;  // protocol_hold_complete
            m_state = State::Hold;
            return;
        case State::Cycle:
            beginHold();
            return;
        case State::Jog:
            beginJogCancel();
            return;
        case State::Critical:
            // default: set_state(Hold), sin hold_complete
            m_state = State::Hold;
            m_holdComplete = false;
            return;
    }
}

// ---------------------------------------------------------- Reanudar (~)

void VirtualFluidNC::cycleStart() {
    // protocol_do_cycle_start (Protocol.cpp:1019-1070)
    switch (m_state) {
        case State::Idle:
            initiateCycle();
            break;
        case State::Hold:
            // Reanuda cuando terminó de frenar, o si no había nada que frenar
            if (m_holdComplete || (m_queue.empty() && !m_decelerating)) initiateCycle();
            break;
        default:
            break;
    }
}

// ------------------------------------------------------------ Reset (Ctrl-X)

void VirtualFluidNC::realtimeReset() {
    // protocol_do_rt_reset (Protocol.cpp:1457-1477)
    switch (m_state) {
        case State::Homing:
            homingFail(6);  // HomingFailReset
            break;
        case State::Cycle:
        case State::Jog:
            stopMotionAt(m_simMs);  // en seco, puede perder posición
            raiseAlarm(3);          // AbortCycle
            break;
        case State::Critical:
            m_state = State::Idle;  // must_home: false, sin ejes sin homing
            break;
        case State::Alarm:
            break;  // sigue en alarma
        case State::Hold:
            if (m_decelerating) {   // executeHold: todavía frenando (Hold:1)
                stopMotionAt(m_simMs);
                raiseAlarm(3);
            } else {
                m_state = State::Idle;  // Hold:0: ya detenido
            }
            break;
        case State::Idle:
            m_state = State::Idle;
            break;
    }

    // protocol_do_late_reset (Protocol.cpp:1176-1190): husillo apagado,
    // cola vacía; la línea en curso se pierde sin ok (Protocol.cpp:567-571)
    // y se descarta lo recibido (flushRx, Channel.h:199-201).
    stopMotionAt(m_simMs);
    cancelTimer();
    m_queue.clear();
    m_decelerating = false;
    m_jogCancel = false;
    m_holdComplete = false;
    m_homeCycles.clear();
    m_homePhase = HomePhase::None;
    m_pendingAlarm = 0;
    m_job.reset();
    m_rx.clear();
    stopSpindleOutput();

    // protocol_do_soft_restart (Protocol.cpp:656-705): gc_init y saludo
    resetParser();
    syncParserPosition();
    m_ovrCounter = 0;
    emitLine("");
    emitLine(greeting());
}

void VirtualFluidNC::resetParser() {
    // gc_init (GCode.cpp:64-75): todo en cero, current_tool = -1
    m_absolute = true;
    m_unitScale = 1.0;
    m_feed = 0.0;
    m_motionMode = 0;
    m_spindle = Spindle::Off;
    m_spindleS = 0.0;
    m_selectedTool = 0;
    m_currentTool = -1;
}

// ------------------------------------------------------------------ Husillo

void VirtualFluidNC::setSpindleState(Spindle state, double speed) {
    m_outputSpeed = state == Spindle::Off ? 0.0 : speed;
    m_ovrCounter = 0;  // gc_ovr_changed (GCode.cpp:252-257)
}

void VirtualFluidNC::stopSpindleOutput() {
    m_outputSpeed = 0.0;
}
