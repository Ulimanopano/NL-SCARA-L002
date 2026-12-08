#pragma once

#include <QElapsedTimer>
#include <QtGlobal>
#include <functional>

/**
 * @brief Reloj del FluidNC simulado, inyectable.
 *
 * La app usa SteadySimClock (tiempo real). Las pruebas usan ManualSimClock y
 * avanzan el tiempo a mano, sin esperas ni temporizadores.
 */
class SimClock {
public:
    virtual ~SimClock() = default;
    /// Milisegundos desde un origen fijo; nunca retrocede.
    virtual qint64 nowMs() const = 0;
};

class SteadySimClock : public SimClock {
public:
    SteadySimClock() { m_timer.start(); }
    qint64 nowMs() const override { return m_timer.elapsed(); }

private:
    QElapsedTimer m_timer;
};

/**
 * @brief Reloj real con velocidad ajustable (×1 fiel al robot, ×10 para
 * practicar). Cambiar la velocidad no hace saltar el tiempo: nunca retrocede.
 * `realMs` reemplaza al reloj del sistema en las pruebas.
 */
class ScaledSimClock : public SimClock {
public:
    explicit ScaledSimClock(std::function<qint64()> realMs = {}) : m_realMs(std::move(realMs)) {
        m_timer.start();
        m_baseReal = real();
    }
    qint64 nowMs() const override {
        return qint64(m_baseSim + double(real() - m_baseReal) * m_scale);
    }
    double scale() const { return m_scale; }
    void setScale(double scale) {
        if (!(scale > 0.0)) return;
        m_baseSim = m_baseSim + double(real() - m_baseReal) * m_scale;
        m_baseReal = real();
        m_scale = scale;
    }

private:
    qint64 real() const { return m_realMs ? m_realMs() : m_timer.elapsed(); }

    std::function<qint64()> m_realMs;
    QElapsedTimer m_timer;
    qint64 m_baseReal = 0;
    double m_baseSim = 0.0;
    double m_scale = 1.0;
};

class ManualSimClock : public SimClock {
public:
    qint64 nowMs() const override { return m_now; }
    void advance(qint64 ms) { if (ms > 0) m_now += ms; }
    void set(qint64 ms) { if (ms > m_now) m_now = ms; }

private:
    qint64 m_now = 0;
};
