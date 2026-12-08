// Homing del FluidNC simulado. Sigue Machine/Homing.cpp y
// Kinematics/Cartesian.cpp (axesVector y homing_move) del firmware.
#include "virtual_fluidnc.h"

#include <algorithm>
#include <cmath>

int VirtualFluidNC::compileHoming(int axisMask, LineJob& job) {
    // pins_block_unlock (ProcessSettings.cpp:432-436, Control.cpp:142-150)
    if (m_estop) return ErrCheckStartupPins;
    // allowConfigStates (Settings.cpp:56-58): solo en Idle, Alarm o Critical
    if (m_state != State::Idle && m_state != State::Alarm && m_state != State::Critical) {
        return ErrIdleError;
    }
    // $H<eje> (ProcessSettings.cpp:437-448)
    for (int i = 0; i < 3; ++i) {
        if (!(axisMask & (1 << i))) continue;
        const auto& a = m_cfg.axes[i];
        if (!a.present || !a.hasHoming || !a.allowSingleAxis) return ErrSingleAxisHoming;
    }

    // home() espera a que termine el homing y devuelve Ok aunque falle
    // (ProcessSettings.cpp:462-467): el ok llega al terminar.
    job.steps.push_back([this, axisMask] {
        homingRunCycles(axisMask);
        return true;
    });
    job.steps.push_back([this] { return m_state != State::Homing; });
    return ErrOk;
}

void VirtualFluidNC::homingRunCycles(int axisMask) {
    // Homing.cpp:340-396
    m_homeCycles.clear();
    if (axisMask != 0) {
        m_homeCycles.push_back(axisMask);
    } else {
        for (int cycle = 1; cycle <= 6; ++cycle) {
            int mask = 0;
            for (int i = 0; i < 3; ++i) {
                const auto& a = m_cfg.axes[i];
                if (a.present && a.hasHoming && a.homingCycle == cycle) mask |= 1 << i;
            }
            if (mask) m_homeCycles.push_back(mask);
        }
    }
    if (m_homeCycles.empty()) {
        emitError("No homing cycles defined");
        m_state = State::Alarm;
        return;
    }
    m_state = State::Homing;
    homingNextCycle();
}

void VirtualFluidNC::homingNextCycle() {
    // Homing.cpp:228-251
    if (m_state == State::Alarm) {
        m_homeCycles.clear();
        return;
    }
    if (m_homeCycles.empty()) {
        homingDone();
        return;
    }
    m_cycleAxes = m_homeCycles.front();
    m_homeCycles.pop_front();
    m_homePhase = HomePhase::PrePulloff;
    m_homeRuns = m_cfg.homingRuns;
    homingRunPhase();
}

void VirtualFluidNC::homingRunPhase() {
    // Homing.cpp:144-166
    m_phaseAxes = m_cycleAxes;
    if (!m_phaseAxes) {
        m_homePhase = HomePhase::Pulloff2;  // CycleDone - 1
        homingNextPhase();
        return;
    }
    if (m_homePhase == HomePhase::PrePulloff) {
        bool limited = false;
        for (int i = 0; i < 3; ++i) {
            if ((m_phaseAxes & (1 << i)) && isSwitchPressed(i)) limited = true;
        }
        if (!limited) {
            homingNextPhase();  // no hace falta retroceder antes
            return;
        }
    }
    homingMove(m_phaseAxes);
}

void VirtualFluidNC::homingNextPhase() {
    // Homing.cpp:116-142
    m_homePhase = static_cast<HomePhase>(static_cast<int>(m_homePhase) + 1);
    if (m_homePhase == HomePhase::SlowApproach && m_homeRuns == 1) {
        m_homePhase = HomePhase::Pulloff2;
    } else if (m_homePhase == HomePhase::Pulloff2 && --m_homeRuns > 1) {
        m_homePhase = HomePhase::SlowApproach;
    }
    // Un motor por eje: nunca hace falta Pulloff2 (needsPulloff2 = false)
    if (m_homePhase == HomePhase::CycleDone || m_homePhase == HomePhase::Pulloff2) {
        homingSetMpos();
        homingNextCycle();
    } else {
        homingRunPhase();
    }
}

void VirtualFluidNC::homingMove(int axisMask) {
    // Cartesian.cpp:331-491 (axesVector) y 493-513 (homing_move)
    const Vec3 start = truePosition();
    Vec3 target = start;
    double rates[3] = {0, 0, 0};
    double distance[3] = {0, 0, 0};
    double maxSeekTime = 0.0;
    double ratesq = 0.0;
    int settle = 0;

    const bool seeking = m_homePhase == HomePhase::FastApproach;
    const bool approach = homingApproach();

    for (int i = 0; i < 3; ++i) {
        if (!(axisMask & (1 << i))) continue;
        const auto& a = m_cfg.axes[i];
        settle = std::max(settle, a.settleMs);

        double rate = 1.0;
        double travel = 0.0;
        switch (m_homePhase) {
            case HomePhase::FastApproach:
                rate = a.seekMmPerMin;
                travel = a.maxTravelMm;
                break;
            case HomePhase::PrePulloff:
            case HomePhase::SlowApproach:
            case HomePhase::Pulloff0:
            case HomePhase::Pulloff1:
                rate = a.feedMmPerMin;
                travel = a.pulloffMm;
                break;
            default:  // Pulloff2: un solo motor, sin pulloff extra
                rate = a.feedMmPerMin;
                travel = 0.0;
                break;
        }

        switch (m_homePhase) {
            case HomePhase::PrePulloff:
                // Se aleja del interruptor que está presionado
                if (isSwitchPressed(i)) distance[i] = a.positiveDirection ? -travel : travel;
                break;
            case HomePhase::FastApproach:
            case HomePhase::SlowApproach:
                distance[i] = a.positiveDirection ? travel : -travel;
                break;
            default:  // retrocesos
                distance[i] = a.positiveDirection ? -travel : travel;
                break;
        }

        ratesq += rate * rate;
        rates[i] = rate;
        maxSeekTime = std::max(maxSeekTime, travel / rate);
    }

    for (int i = 0; i < 3; ++i) {
        if (!(axisMask & (1 << i))) continue;
        const auto& a = m_cfg.axes[i];
        if (seeking) {
            const double abs = maxSeekTime * rates[i];
            distance[i] = distance[i] >= 0 ? abs : -abs;
        }
        const double scaler = approach ? (seeking ? a.seekScaler : a.feedScaler) : 1.0;
        target[i] += distance[i] * scaler;
    }

    m_homeSettleMs = settle;
    const double rate = std::sqrt(ratesq);  // magnitud del vector de velocidades
    startMotion(MotionProfile::plan(start, target, rate, m_cfg), MotionKind::Homing);
}

void VirtualFluidNC::homingLimitReached(int axis) {
    // Homing.cpp:168-203: se detiene en seco al pisar el interruptor
    if (!homingApproach()) return;
    stopMotionAt(m_simMs);
    m_phaseAxes &= ~(1 << axis);
    if (m_phaseAxes) {
        homingMove(m_phaseAxes);  // faltan ejes: replanifica con ellos
    } else {
        startTimer(m_homeSettleMs, [this] { homingNextPhase(); });
    }
}

void VirtualFluidNC::homingCycleStop() {
    // Homing.cpp:81-114: el movimiento terminó sin pisar el interruptor
    if (homingApproach()) {
        homingFail(9);   // HomingFailApproach
        reportStatus();  // Homing.cpp:87
        return;
    }
    // Retroceso terminado: mc_dwell(10) y revisar que se soltó
    startTimer(10, [this] {
        for (int i = 0; i < 3; ++i) {
            if ((m_cycleAxes & (1 << i)) && isSwitchPressed(i)) {
                homingFail(8);  // HomingFailPulloff
                return;
            }
        }
        startTimer(m_homeSettleMs, [this] { homingNextPhase(); });
    });
}

void VirtualFluidNC::homingSetMpos() {
    // Homing.cpp:293-321: MPos = mpos_mm DESPUÉS del retroceso
    const Vec3 p = truePosition();
    QString homed;
    for (int i = 0; i < 3; ++i) {
        if (!(m_cycleAxes & (1 << i))) continue;
        const auto& a = m_cfg.axes[i];
        if (!a.hasHoming) continue;
        m_mposOffset[i] = a.homingMposMm - p[i];
        homed += QChar(a.name);
    }
    emitMsg("Homed:" + homed);
}

void VirtualFluidNC::homingDone() {
    // Homing.cpp:205-226. Con must_home: false no quedan ejes sin homing.
    m_homePhase = HomePhase::None;
    syncParserPosition();  // gc_sync_position (Homing.cpp:214)
    m_state = State::Idle;
}

void VirtualFluidNC::homingFail(int alarm) {
    // Homing.cpp:253-268
    stopMotionAt(m_simMs);
    cancelTimer();
    m_homeCycles.clear();
    m_homePhase = HomePhase::None;
    raiseAlarm(alarm);
}
