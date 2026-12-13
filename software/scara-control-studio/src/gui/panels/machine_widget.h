#pragma once
#include <QWidget>
#include "connection_widget.h"

class QCheckBox;
class QComboBox;
class QPushButton;

// Pestaña "Máquina": conexión, homing y desbloqueo de alarma.
class MachineWidget : public QWidget {
    Q_OBJECT

public:
    // Physical: conexión Serial/WiFi. Simulated: el FluidNC simulado (sin
    // puertos), con su velocidad y "Reiniciar placa"; connection() es nullptr.
    enum class Mode { Physical, Simulated };

    explicit MachineWidget(const ConnectionWidget::Defaults& defaults, QWidget* parent = nullptr,
                           Mode mode = Mode::Physical);

    Mode mode() const { return mode_; }
    ConnectionWidget* connection() const { return connection_; }
    void setConnected(bool connected);

    // Solo en Simulated: placa elegida (sin avisar) y si tiene PARO físico
    void setSimBoard(const QString& file);
    void setEstopAvailable(bool available);

signals:
    void homeAllRequested();     // $H: Z, luego J2, luego J1
    void homeElbowRequested();   // $HY: solo el codo (J2)
    void workPositionRequested(); // $J a la posición de trabajo (lo pide el usuario)
    void unlockRequested();      // $X
    // Solo en Physical: el láser está conectado (si no, trabajos sin láser)
    void laserEnabledChanged(bool enabled);
    // Solo en Simulated
    void simSpeedChanged(double scale);   // 1 = como el robot, 10 = práctica
    void simRestartRequested();           // como apagar y encender la placa
    void simBoardChanged(const QString& file);   // otra placa (otro YAML)
    void simEstopToggled(bool pressed);          // PARO físico simulado

private:
    Mode mode_;
    ConnectionWidget* connection_ = nullptr;
    QComboBox* sim_speed_ = nullptr;
    QComboBox* sim_board_ = nullptr;
    QPushButton* sim_estop_ = nullptr;
    QCheckBox* laser_enabled_ = nullptr;
    QPushButton* home_elbow_button_;
    QPushButton* work_position_button_;
    QPushButton* unlock_button_;
};
