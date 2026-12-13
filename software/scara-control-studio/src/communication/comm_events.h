#pragma once

#include <QList>
#include <QObject>
#include "comm_types.h"

/**
 * @brief Eventos de comunicación - señales para Qt
 */
class CommEvents : public QObject {
    Q_OBJECT

public:
    explicit CommEvents(QObject* parent = nullptr) : QObject(parent) {}

signals:
    void commStateChanged(CommState newState);
    void robotStateChanged(RobotState newState);
    void positionUpdated(double x, double y, double z);
    void errorOccurred(const QString& error);
    void lineAcknowledged(int id, CommandType type, bool success);
    // "ALARM:n" de FluidNC (ya se vació la cola local de líneas sin enviar)
    void alarmRaised(int code);
    // Contenido de un "[MSG:...]" de FluidNC, sin corchetes (p. ej. "Homed:Z")
    void feedbackMessage(const QString& message);
    // Llegó el saludo de arranque de FluidNC: la placa se reinició
    void controllerRestarted();
    // "Imot:" y "Vmot:" del reporte de estado: amperes y voltios por sensor
    // INA219 (NaN = sin lectura; volts vacío si la placa no manda Vmot)
    void motorCurrentsUpdated(const QList<double>& amps, const QList<double>& volts);
};