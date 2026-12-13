#include "machine_widget.h"
#include "../../communication/virtual/sim_boards.h"
#include <QCheckBox>
#include <QComboBox>
#include <QSignalBlocker>
#include <QGroupBox>
#include <QLabel>
#include <QPushButton>
#include <QVBoxLayout>

MachineWidget::MachineWidget(const ConnectionWidget::Defaults& defaults, QWidget* parent,
                             Mode mode)
    : QWidget(parent), mode_(mode) {
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(8, 8, 8, 8);
    layout->setSpacing(6);

    if (mode_ == Mode::Physical) {
        auto* connection_group = new QGroupBox("Conexión");
        auto* connection_layout = new QVBoxLayout(connection_group);
        connection_ = new ConnectionWidget(defaults);
        connection_layout->addWidget(connection_);
        layout->addWidget(connection_group);

        // Pruebas de motores con el láser desconectado: apagado al abrir la app
        auto* laser_group = new QGroupBox("Láser");
        auto* laser_layout = new QVBoxLayout(laser_group);
        laser_enabled_ = new QCheckBox("Láser conectado");
        laser_enabled_->setObjectName("laserEnabled");
        laser_enabled_->setChecked(false);
        laser_enabled_->setToolTip(
            "Desmarcado: los trabajos y el G-code se envían sin M3/M4/M6/S/T.\n"
            "Solo se mueven los motores X, Y, Z y FluidNC no pide el sensor\n"
            "del láser (sin ALARM:17). Márcalo solo con el láser instalado.");
        auto* laser_note = new QLabel("Desmarcado: solo motores, sin comandos del láser.");
        laser_note->setWordWrap(true);
        connect(laser_enabled_, &QCheckBox::toggled, this, [this, laser_note](bool on) {
            laser_note->setText(on ? "⚠ Los trabajos encienden el láser. Usa lentes de protección."
                                   : "Desmarcado: solo motores, sin comandos del láser.");
            emit laserEnabledChanged(on);
        });
        laser_layout->addWidget(laser_enabled_);
        laser_layout->addWidget(laser_note);
        layout->addWidget(laser_group);
    } else {
        // Sin Serial ni WiFi: el FluidNC simulado vive dentro de la app
        auto* sim_group = new QGroupBox("FluidNC simulado");
        auto* sim_layout = new QVBoxLayout(sim_group);
        auto* note = new QLabel("No abre puertos ni mueve el robot físico. Responde como "
                                "FluidNC: estados, homing, alarmas y trabajos.");
        note->setWordWrap(true);
        sim_layout->addWidget(note);
        sim_board_ = new QComboBox();
        sim_board_->setObjectName("simBoard");
        for (const SimBoards::Board& board : SimBoards::all()) {
            sim_board_->addItem(board.label, board.file);
        }
        sim_board_->setToolTip("Qué placa simula: sus pasos por grado, velocidades y homing.\n"
                               "Cambiarla reinicia la placa simulada.");
        connect(sim_board_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this]() {
            emit simBoardChanged(sim_board_->currentData().toString());
        });
        sim_layout->addWidget(sim_board_);
        sim_speed_ = new QComboBox();
        sim_speed_->setObjectName("simSpeed");
        sim_speed_->addItem("Velocidad ×1 (como el robot)", 1.0);
        sim_speed_->addItem("Velocidad ×10 (práctica)", 10.0);
        sim_speed_->setToolTip("×1 tarda lo mismo que el robot (el homing, unos minutos).\n"
                               "×10 acelera solo el reloj del simulador.");
        connect(sim_speed_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this]() {
            emit simSpeedChanged(sim_speed_->currentData().toDouble());
        });
        sim_layout->addWidget(sim_speed_);
        auto* restart = new QPushButton("Reiniciar placa");
        restart->setObjectName("simRestart");
        restart->setToolTip("Como apagar y encender la placa: MPos vuelve a 0,0,0 y se\n"
                            "pierde el homing. No afecta al robot físico.");
        connect(restart, &QPushButton::clicked, this, &MachineWidget::simRestartRequested);
        sim_layout->addWidget(restart);
        sim_estop_ = new QPushButton("PARO físico (simulado)");
        sim_estop_->setObjectName("simEstop");
        sim_estop_->setCheckable(true);
        sim_estop_->setProperty("role", "caution");
        sim_estop_->setToolTip("Pulsa o suelta el PARO físico de la placa simulada (estop_pin).\n"
                               "Da ALARM:13: solo se limpia con un reset (PARO de la app).");
        connect(sim_estop_, &QPushButton::toggled, this, &MachineWidget::simEstopToggled);
        sim_estop_->setVisible(false);
        sim_layout->addWidget(sim_estop_);
        layout->addWidget(sim_group);
    }

    // Homing
    auto* homing_group = new QGroupBox("Homing");
    auto* homing_layout = new QVBoxLayout(homing_group);
    homing_layout->setSpacing(6);

    auto* home_all_button = new QPushButton("Homing completo  ($H)");
    home_all_button->setProperty("role", "primary");
    home_all_button->setToolTip(
        "Lleva los tres ejes a sus finales de carrera en orden Z → J2 → J1.\n"
        "Se da por bueno solo si FluidNC no queda en alarma y confirma los tres ejes.\n"
        "No va sola a la posición de trabajo.\n"
        "Sin robot conectado solo se mueve el robot virtual.  Atajo: Ctrl+H");
    connect(home_all_button, &QPushButton::clicked, this, &MachineWidget::homeAllRequested);
    homing_layout->addWidget(home_all_button);

    home_elbow_button_ = new QPushButton("Homing del codo J2  ($HY)");
    home_elbow_button_->setToolTip(
        "Desbloquea ($X) y lleva solo el codo (J2) a su final de carrera.\n"
        "No va sola a la posición de trabajo. Requiere el robot conectado.");
    connect(home_elbow_button_, &QPushButton::clicked, this, &MachineWidget::homeElbowRequested);
    homing_layout->addWidget(home_elbow_button_);

    work_position_button_ = new QPushButton("Ir a posición de trabajo");
    work_position_button_->setToolTip(
        "Mueve el robot a la posición de trabajo del perfil.\n"
        "Requiere el robot conectado, sin alarma y con homing completo.");
    connect(work_position_button_, &QPushButton::clicked,
            this, &MachineWidget::workPositionRequested);
    homing_layout->addWidget(work_position_button_);
    layout->addWidget(homing_group);

    // Alarma: separada y con otro aspecto que los botones de movimiento
    auto* alarm_group = new QGroupBox("Alarma");
    auto* alarm_layout = new QVBoxLayout(alarm_group);
    unlock_button_ = new QPushButton("⚠ Desbloquear alarma  ($X)");
    unlock_button_->setProperty("role", "caution");
    unlock_button_->setToolTip("Envía $X a FluidNC para limpiar una alarma.\n"
                               "Verifica primero que la causa esté resuelta.  Atajo: Ctrl+X");
    connect(unlock_button_, &QPushButton::clicked, this, &MachineWidget::unlockRequested);
    alarm_layout->addWidget(unlock_button_);
    layout->addWidget(alarm_group);

    layout->addStretch();
    setConnected(false);
}

void MachineWidget::setSimBoard(const QString& file) {
    if (!sim_board_) return;
    const int index = sim_board_->findData(file);
    if (index < 0) return;
    const QSignalBlocker block(sim_board_);
    sim_board_->setCurrentIndex(index);
}

void MachineWidget::setEstopAvailable(bool available) {
    if (!sim_estop_) return;
    if (!available) {
        const QSignalBlocker block(sim_estop_);
        sim_estop_->setChecked(false);
    }
    sim_estop_->setVisible(available);
}

void MachineWidget::setConnected(bool connected) {
    if (connection_) connection_->setConnected(connected);
    // Sin robot no hay a quién mandar $HY ni $X
    home_elbow_button_->setEnabled(connected);
    work_position_button_->setEnabled(connected);
    unlock_button_->setEnabled(connected);
}
