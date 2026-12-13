#pragma once
#include <QWidget>
#include "connection_widget.h"
#include "machine_widget.h"

class JogWidget;
class MachineWidget;
class PositionCard;
class CurrentCard;
class QTabWidget;

// Panel izquierdo: tarjetas de posición y de corriente (siempre visibles) y pestañas
// "Mover" (JOG) y "Máquina" (conexión, homing, alarma).
// Solo arma la vista: las señales se conectan a los widgets que expone.
class ControlPanel : public QWidget {
    Q_OBJECT

public:
    explicit ControlPanel(const ConnectionWidget::Defaults& connection_defaults,
                          QWidget* parent = nullptr,
                          MachineWidget::Mode mode = MachineWidget::Mode::Physical);

    // Agrega una pestaña (con su propio scroll) después de Mover y Máquina
    void addTab(QWidget* page, const QString& title);

    PositionCard* position() const { return position_; }
    CurrentCard* currents() const { return currents_; }
    JogWidget* jog() const { return jog_; }
    MachineWidget* machine() const { return machine_; }

private:
    PositionCard* position_;
    CurrentCard* currents_;
    QTabWidget* tabs_;
    JogWidget* jog_;
    MachineWidget* machine_;
};
