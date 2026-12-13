#pragma once

#include <functional>
#include "robot_backend.h"
#include "../communication/deterministic_comm.h"

class ITransport;

/**
 * @brief Backend de FluidNC: el mismo para el robot físico y el simulado.
 *
 * El transporte se inyecta al crearse:
 *  - Físico (A): una fábrica que crea el transporte Serial o TCP en connect(),
 *    según el destino que eligió el usuario (setSerialPort / setWifiTarget).
 *  - Fijo (B): un transporte que nunca cambia (VirtualFluidNC). Con él,
 *    setSerialPort, setWifiTarget y connect() nunca crean ni cambian el
 *    transporte: no se abre ningún puerto.
 */
class FluidBackend : public RobotBackend {
    Q_OBJECT

public:
    enum class ConnectionMode { Serial, Wifi };
    using TransportFactory = std::function<ITransport*(ConnectionMode mode, QObject* parent)>;

    /// Transporte fijo (B). El backend se queda con él.
    struct FixedTransport {
        ITransport* transport;
    };

    /// Robot físico con los transportes reales (SerialTransport / TcpTransport).
    explicit FluidBackend(QObject* parent = nullptr);
    /// Robot físico con una fábrica propia (pruebas).
    explicit FluidBackend(TransportFactory factory, QObject* parent = nullptr);
    /// Transporte fijo (simulador).
    explicit FluidBackend(FixedTransport fixed, QObject* parent = nullptr);
    ~FluidBackend() override;

    static TransportFactory realTransports();

    bool hasFixedTransport() const override { return m_fixed; }

    // RobotBackend interface
    bool connect() override;
    void disconnect() override;
    CommState getCommState() const override;

    RobotState getRobotState() const override;
    void getPosition(double& x, double& y, double& z) const override;

    bool jogCartesian(double dx, double dy, double dz, double feedrate = 1000.0) override;
    bool moveToAngles(double theta1, double theta2, double z, double feedrate = 1000.0);
    bool home() override;
    int executeGCode(const QString& gcode) override;

    bool sendCommand(const QString& command, CommandType type) override;
    bool sendRealtime(const QString& command, CommandType type, bool silent = false) override;

    bool pause() override;
    bool resume() override;
    bool stop() override;
    void cancelQueued() override;
    int discardUnanswered() override;

    // Destino del robot físico. Con transporte fijo no hacen nada.
    void setSerialPort(const QString& port, int baudRate = 115200) override;
    void setWifiTarget(const QString& ip, int port = 23) override;
    DeterministicComm* getComm() const { return m_comm; }

private slots:
    void onCommStateChanged(CommState state);
    void onRobotStateChanged(RobotState state);
    void onPositionUpdated(double x, double y, double z);
    void onErrorOccurred(const QString& error);

private:
    void wireComm();

    DeterministicComm* m_comm = nullptr;
    TransportFactory m_factory;
    bool m_fixed = false;
    ConnectionMode m_mode = ConnectionMode::Serial;
    QString m_port;
    int m_baudRate = 115200;
    QString m_wifiIp;
    int m_wifiPort = 23;

    // Estado cacheado
    RobotState m_cachedRobotState = RobotState::IDLE;
    double m_cachedX = 0, m_cachedY = 0, m_cachedZ = 0;
};
