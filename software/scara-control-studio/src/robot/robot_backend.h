#pragma once

#include <QList>
#include <QObject>
#include "../communication/comm_types.h"

/**
 * @brief Interfaz común para backends de robot
 *
 * Define las operaciones que cualquier backend debe implementar.
 */
class RobotBackend : public QObject {
    Q_OBJECT

public:
    explicit RobotBackend(QObject* parent = nullptr) : QObject(parent) {}
    virtual ~RobotBackend() {}

    // true: el transporte se fijó al crear el backend (FluidNC simulado) y
    // nunca cambia; setSerialPort/setWifiTarget no hacen nada
    virtual bool hasFixedTransport() const { return false; }

    // Destino de la conexión (se aplica en el próximo connect())
    virtual void setSerialPort(const QString& port, int baudRate) { Q_UNUSED(port); Q_UNUSED(baudRate); }
    virtual void setWifiTarget(const QString& ip, int port) { Q_UNUSED(ip); Q_UNUSED(port); }

    // Conexión
    virtual bool connect() = 0;
    virtual void disconnect() = 0;
    virtual CommState getCommState() const = 0;

    // Estado
    virtual RobotState getRobotState() const = 0;
    virtual void getPosition(double& x, double& y, double& z) const = 0;

    // Movimiento
    virtual bool jogCartesian(double dx, double dy, double dz, double feedrate = 1000.0) = 0;
    virtual bool home() = 0;

    // Encola una línea de G-code y devuelve su id (>=0), o -1 si no hay conexión.
    virtual int executeGCode(const QString& gcode) = 0;

    // Comando de una línea ($H, $X, $J=...) y comando de tiempo real (?, !, ~)
    virtual bool sendCommand(const QString& command, CommandType type) = 0;
    virtual bool sendRealtime(const QString& command, CommandType type, bool silent = false) = 0;

    // Control
    virtual bool pause() = 0;
    virtual bool resume() = 0;
    virtual bool stop() = 0;

    // Descarta lo que aún no salió hacia el robot, SIN enviarle nada (ni reset)
    virtual void cancelQueued() {}

    // Además olvida las líneas ya enviadas que no tuvieron respuesta, SIN enviar
    // nada. Solo con el robot quieto (Idle) y sin ok pendientes de llegar.
    // Devuelve cuántas líneas enviadas se olvidaron.
    virtual int discardUnanswered() { return 0; }

signals:
    void commStateChanged(CommState state);
    void robotStateChanged(RobotState state);
    void positionUpdated(double x, double y, double z);
    void errorOccurred(const QString& error);
    void operationCompleted(bool success);
    void lineAcknowledged(int id, CommandType type, bool success);
    // "ALARM:n" de FluidNC
    void alarmRaised(int code);
    // "[MSG:...]" de FluidNC sin corchetes (p. ej. "Homed:Z")
    void feedbackMessage(const QString& message);
    // La placa se reinició (llegó el saludo de arranque)
    void controllerRestarted();
    // Corriente y voltaje de cada INA219 (NaN = sin lectura), campos Imot y Vmot
    void motorCurrentsUpdated(const QList<double>& amps, const QList<double>& volts);
};
