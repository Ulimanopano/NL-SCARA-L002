#include "main_window.h"
#include <QAction>
#include <QApplication>
#include <QCloseEvent>
#include <QHBoxLayout>
#include <QKeyEvent>
#include <QMenuBar>
#include <QMessageBox>
#include <QStackedWidget>
#include <QSettings>
#include <QStatusBar>
#include "command_monitor_dialog.h"
#include "log_panel.h"
#include "notice.h"
#include "real_pose_follower.h"
#include "safety_bar.h"
#include "visualization_widget.h"
#include "../panels/control_panel.h"
#include "../panels/machine_widget.h"
#include "../panels/jog_widget.h"
#include "../panels/machine_widget.h"
#include "../panels/position_card.h"
#include "../sections/control_section.h"
#include "../../app/robot_session.h"
#include "../../communication/virtual/fluid_config.h"
#include "../../communication/virtual/sim_boards.h"
#include "../../communication/virtual/sim_clock.h"
#include "../../communication/virtual/virtual_fluidnc.h"
#include "../../robot/fluid_backend.h"
#include "../../communication/deterministic_comm.h"
#include "../../profiles/profile_manager.h"
#include "../../simulation/simulation_controller.h"
#include "../../simulation/visualization/visualizer_3d.h"

MainWindow::MainWindow(ProfileManager* profile_manager, const QString& profile_name,
                       RobotBackend* backend, QWidget* parent)
    : QMainWindow(parent) {

    // El log se crea primero para no perder ningún mensaje del arranque
    log_panel_ = new LogPanel(this);
    addDockWidget(Qt::BottomDockWidgetArea, log_panel_);

    // Medidas, límites, home y velocidades salen de una sola ficha
    scara::RobotSpec spec = profile_manager->robotSpec();
    QString profile_error;
    if (const std::string error = spec.validate(); !error.empty()) {
        profile_error = QString::fromStdString(error);
        spec = scara::RobotSpec{};
    }

    // Toda la lógica del robot vive en la sesión.
    // Se crea antes que los widgets: al cerrar se destruye primero (ver ~MainWindow).
    session_ = new RobotSession(spec, backend, this);
    connect(session_, &RobotSession::logMessage, this, &MainWindow::log);
    connect(session_, &RobotSession::statusMessage, this, [this](const QString& text, int ms) {
        statusBar()->showMessage(text, ms);
    });
    connect(session_, &RobotSession::warning, this, [this](const QString& title, const QString& text) {
        notice::warn(this, title, text);   // nunca modal: no debe tapar PARO
    });
    connect(session_, &RobotSession::connectionChanged, this, &MainWindow::showConnection);

    command_monitor_ = new CommandMonitorDialog(this);

    setWindowTitle(QString("SCARA Control Studio — %1").arg(profile_name));
    resize(1280, 760);

    // Dos secciones: "Físico-virtual" (página 0) y "Solo virtual" (página 1)
    sections_ = new QStackedWidget();
    setCentralWidget(sections_);
    // Panel izquierdo (posición + Mover / Máquina) y centro (3D + CAM)
    ConnectionWidget::Defaults connection_defaults;
    connection_defaults.serial_port = profile_manager->getSerialPort();
    connection_defaults.baud_rate = profile_manager->getBaudrate();
    connection_defaults.wifi_ip = profile_manager->getWifiIP();
    connection_defaults.wifi_port = profile_manager->getWifiPort();
    control_ = new ControlSection(session_, spec, connection_defaults);
    control_->setObjectName("controlSection");
    sections_->addWidget(control_);

    setupSimulatedSection(spec);

    setupTerminal();
    setupSafetyControls();
    setupViewMenu();
    setupMachineMenu();

    showConnection(session_->isConnected());

    // "Solo virtual" queda conectado a su FluidNC simulado desde el arranque
    sim_session_->connectVirtual();

    log(QString("✅ %1 listo · robot virtual en home (J1 %2°, J2 %3°, Z %4 mm)")
        .arg(profile_name).arg(spec.home.j1).arg(spec.home.j2).arg(spec.home.z));
    if (!profile_error.isEmpty()) {
        log("⚠️ Perfil inválido (" + profile_error + "). Se usan los datos por defecto del robot.");
    }
}

MainWindow::~MainWindow() {
    // Las sesiones se borran mientras la ventana sigue entera: al detenerse avisan
    // a la vista, y la simulación suelta la vista 3D antes de que esta se destruya.
    delete session_;
    session_ = nullptr;
    delete sim_session_;
    sim_session_ = nullptr;
}

void MainWindow::setupSimulatedSection(const scara::RobotSpec& spec) {
    // FluidNC simulado con la copia del config de la placa elegida (recurso de la app)
    sim_clock_ = std::make_shared<ScaledSimClock>();
    simulator_ = new VirtualFluidNC(FluidConfig{}, sim_clock_);
    auto* backend = new FluidBackend(FluidBackend::FixedTransport{simulator_});
    sim_session_ = new RobotSession(spec, backend, this);
    backend->setParent(sim_session_);

    connect(sim_session_, &RobotSession::logMessage, this, [this](const QString& text) {
        log("[Solo virtual] " + text);
    });
    connect(sim_session_, &RobotSession::statusMessage, this, [this](const QString& text, int ms) {
        showVirtualStatus("[Solo virtual] " + text, ms);
    });
    connect(sim_session_, &RobotSession::warning, this,
            [this](const QString& title, const QString& text) {
                notice::warn(this, "Solo virtual · " + title, text);
            });

    sim_ = new ControlSection(sim_session_, spec, ConnectionWidget::Defaults{}, nullptr,
                              ControlSection::Kind::Simulated);
    sim_->setObjectName("simulatedSection");
    sections_->addWidget(sim_);

    // La placa elegida la última vez (la actual por defecto)
    selectSimBoard(QSettings().value(SimBoards::settingsKey(), SimBoards::defaultBoard()).toString(),
                   /*restart=*/false);
    connect(sim_, &ControlSection::simBoardChanged, this, [this](const QString& file) {
        selectSimBoard(file, /*restart=*/true);
    });
    connect(sim_, &ControlSection::simEstopToggled, this, [this](bool pressed) {
        if (!simulator_->setEstopPressed(pressed)) return;
        log(pressed ? "[Solo virtual] 🛑 PARO físico simulado pulsado"
                    : "[Solo virtual] PARO físico simulado suelto (la alarma sigue hasta un reset)");
    });
    connect(sim_, &ControlSection::simSpeedChanged, this, [this](double scale) {
        sim_clock_->setScale(scale);
        log(QString("[Solo virtual] ⏱ Velocidad del simulador: ×%1").arg(scale));
    });
    connect(sim_, &ControlSection::simRestartRequested, this, [this]() {
        // Como apagar y encender la placa: también detiene lo que estuviera en curso
        sim_session_->stopAll();
        simulator_->powerCycle();
        log("[Solo virtual] 🔄 Placa simulada reiniciada: MPos 0,0,0, sin homing");
    });

    // "Solo virtual" en el CAM de Físico-virtual: el trabajo se prueba en B
    connect(control_, &ControlSection::sendToVirtualRequested, this,
            [this](const Toolpath& toolpath) {
                sim_->adoptToolpath(toolpath);
                showSection(Section::Simulated);
                log("🧪 Trabajo llevado a \"Solo virtual\" (no se envió nada al robot)");
            });
}

void MainWindow::selectSimBoard(const QString& requested, bool restart) {
    QString file = requested;
    QString error;
    std::optional<FluidConfig> config = FluidConfig::load(SimBoards::resourcePath(file), &error);
    if (!config) {
        log(QString("⚠️ Solo virtual: no se pudo leer %1 (%2); se usa %3")
                .arg(file, error, SimBoards::defaultBoard()));
        file = SimBoards::defaultBoard();
        config = FluidConfig::load(SimBoards::resourcePath(file), &error);
    }
    sim_board_ = file;
    QSettings().setValue(SimBoards::settingsKey(), file);
    MachineWidget* machine = sim_->controlPanel()->machine();
    machine->setSimBoard(file);
    machine->setEstopAvailable(config && config->hasEstop);

    if (restart) {
        // Otra placa = otra config y reinicio: se detiene lo que estuviera en curso
        sim_session_->stopAll();
        simulator_->setEstopPressed(false);
    }
    simulator_->setConfig(config.value_or(FluidConfig{}));

    // La placa elegida es "la placa" de las dos secciones: Solo virtual la
    // simula y las dos validan su recorrido (perfil ∩ placa)
    const FluidConfig board = config.value_or(FluidConfig{});
    const scara::JointPos min{board.axes[0].travelMin(), board.axes[1].travelMin(),
                              board.axes[2].travelMin()};
    const scara::JointPos max{board.axes[0].travelMax(), board.axes[1].travelMax(),
                              board.axes[2].travelMax()};
    session_->setBoardTravel(file, min, max);
    sim_session_->setBoardTravel(file, min, max);
    if (restart) {
        log(QString("[Solo virtual] 🔁 Placa simulada: %1 (reiniciada: MPos 0,0,0, sin homing)")
                .arg(file));
    }
}

RobotSession* MainWindow::activeSession() const {
    return section_ == Section::Simulated ? sim_session_ : session_;
}

void MainWindow::log(const QString& message) {
    if (log_panel_) {
        log_panel_->append(message);
    }
    qDebug() << message;
}

// ============================================================================
// Lo que se muestra
// ============================================================================
void MainWindow::showConnection(bool connected) {
    // Paneles, posición y JOG los actualiza la sección; aquí lo de la ventana
    if (safety_bar_) {
        safety_bar_->setConnection(connected, session_->connectionDetail());
    }
    command_monitor_->setConnected(connected);
}

// ============================================================================
// Terminal FluidNC
// ============================================================================
void MainWindow::setupTerminal() {
    connect(command_monitor_, &CommandMonitorDialog::commandEntered,
            session_, &RobotSession::sendTerminalCommand);
    connect(command_monitor_, &CommandMonitorDialog::realtimeRequested,
            session_, &RobotSession::sendTerminalRealtime);

    // Tráfico real con FluidNC (solo existe con el backend del ESP32)
    if (DeterministicComm* comm = session_->comm()) {
        connect(comm, &DeterministicComm::commandSent,
                command_monitor_, &CommandMonitorDialog::logCommand);
        connect(comm, &DeterministicComm::responseReceived,
                command_monitor_, &CommandMonitorDialog::logResponse);
        connect(comm, &DeterministicComm::connectionEvent,
                command_monitor_, &CommandMonitorDialog::logInfo);
    }
}

void MainWindow::toggleCommandMonitor() {
    // La terminal habla con el robot real: solo en "Control del robot"
    if (!command_monitor_ || section_ != Section::Control) return;
    if (command_monitor_->isVisible()) {
        command_monitor_->hide();
    } else {
        command_monitor_->show();
        command_monitor_->raise();
        command_monitor_->activateWindow();
    }
}

// ============================================================================
// Seguridad: PARO, pausa y cierre
// ============================================================================
void MainWindow::setupSafetyControls() {
    // Barra propia de la ventana: siempre visible, sin importar la pestaña
    safety_bar_ = new SafetyBar(this);
    addToolBar(Qt::TopToolBarArea, safety_bar_);
    setContextMenuPolicy(Qt::NoContextMenu);

    connect(safety_bar_, &SafetyBar::stopRequested, this, &MainWindow::stopAll);
    connect(safety_bar_, &SafetyBar::pauseRequested, this, &MainWindow::pauseAll);
    connect(safety_bar_, &SafetyBar::resumeRequested, this, &MainWindow::resumeVisible);
    connect(safety_bar_, &SafetyBar::terminalRequested, this, &MainWindow::toggleCommandMonitor);
    connect(safety_bar_, &SafetyBar::sectionRequested, this, [this](int section) {
        showSection(static_cast<Section>(section));
    });

    // Esc = PARO. No se usa un QShortcut: Qt bloquea los atajos (incluso los
    // ApplicationShortcut) mientras hay un diálogo modal abierto. El filtro de la
    // aplicación recibe la tecla antes que cualquier ventana de Qt, también si es
    // modal. Lo que no puede atrapar son los diálogos NATIVOS del sistema: la única
    // excepción es el selector de imagen, que solo se abre sin nada en movimiento
    // (ver notice.h y CamPanel::requestImage).
    qApp->installEventFilter(this);
}

bool MainWindow::eventFilter(QObject* watched, QEvent* event) {
    if (event->type() == QEvent::KeyPress && session_) {
        auto* key = static_cast<QKeyEvent*>(event);
        if (key->key() == Qt::Key_Escape && key->modifiers() == Qt::NoModifier) {
            // Se consume: Esc está reservada para PARO y no cierra diálogos.
            // Así además no se repite al propagarse la tecla por los widgets.
            if (!key->isAutoRepeat()) {
                stopAll();
            }
            return true;
        }
    }
    return QMainWindow::eventFilter(watched, event);
}

void MainWindow::setupViewMenu() {
    auto* view_menu = menuBar()->addMenu("&Ver");

    // Ctrl+L funciona aunque el panel esté oculto: la acción vive en la ventana
    QAction* log_action = log_panel_->toggleViewAction();
    log_action->setText("Log del sistema");
    log_action->setShortcut(QKeySequence(Qt::CTRL | Qt::Key_L));
    view_menu->addAction(log_action);
    addAction(log_action);

    monitor_action_ = view_menu->addAction("Terminal FluidNC");
    monitor_action_->setShortcut(QKeySequence(Qt::CTRL | Qt::Key_M));
    connect(monitor_action_, &QAction::triggered, this, &MainWindow::toggleCommandMonitor);
    addAction(monitor_action_);
}

void MainWindow::setupMachineMenu() {
    machine_menu_ = menuBar()->addMenu("&Máquina");

    // Los atajos usan la misma secuencia que los botones: nunca mandan comandos sueltos
    home_action_ = machine_menu_->addAction("Homing completo ($H)");
    home_action_->setShortcut(QKeySequence(Qt::CTRL | Qt::Key_H));
    connect(home_action_, &QAction::triggered, this, [this]() {
        if (RobotSession* session = activeSession()) session->homeAll();
    });
    addAction(home_action_);

    machine_menu_->addSeparator();
    unlock_action_ = machine_menu_->addAction("Desbloquear alarma ($X)");
    unlock_action_->setShortcut(QKeySequence(Qt::CTRL | Qt::Key_X));
    connect(unlock_action_, &QAction::triggered, this, [this]() {
        if (RobotSession* session = activeSession()) session->unlockAlarm();
    });
    addAction(unlock_action_);
}

// ============================================================================
// Secciones
// ============================================================================
void MainWindow::showSection(Section section) {
    section_ = section;
    const bool control = (section == Section::Control);
    sections_->setCurrentIndex(static_cast<int>(section));
    safety_bar_->setSection(static_cast<int>(section));

    // La terminal habla con el robot real: solo en "Físico-virtual"
    monitor_action_->setEnabled(control);
    safety_bar_->setTerminalEnabled(control);
    if (!control && command_monitor_->isVisible()) {
        command_monitor_->hide();
    }
}

void MainWindow::stopAll() {
    session_->stopAll();   // primero el robot real
    if (sim_session_) sim_session_->stopAll();
}

void MainWindow::pauseAll() {
    session_->pause();     // pausar siempre alcanza al robot real
    // "Solo virtual" solo si se está moviendo: quieto no hay nada que anotar
    if (sim_session_ && sim_session_->isMoving()) sim_session_->pause();
}

void MainWindow::resumeVisible() {
    if (section_ == Section::Control) {
        session_->resume();
    } else if (sim_session_) {
        sim_session_->resume();   // nunca reanuda el robot real
    }
}

void MainWindow::showVirtualStatus(const QString& text, int ms) {
    // Solo ocupa la barra si está libre o si lo que hay es otro mensaje virtual:
    // un aviso del robot real (PARO, Pausa...) se queda hasta que caduque
    const QString current = statusBar()->currentMessage();
    if (!current.isEmpty() && current != virtual_status_) return;
    virtual_status_ = text;
    statusBar()->showMessage(text, ms);
}

void MainWindow::showEvent(QShowEvent* event) {
    QMainWindow::showEvent(event);
    if (!sized_log_) {
        // El log toma ~1/7 de la altura: en 1366x768 deja sitio al JOG sin scroll
        sized_log_ = true;
        resizeDocks({log_panel_}, {qBound(90, height() / 7, 180)}, Qt::Vertical);
    }
}

bool MainWindow::isJobRunning() const {
    return session_ && session_->isJobRunning();
}

void MainWindow::closeEvent(QCloseEvent* event) {
    // Confirmación NO modal: mientras se decide, el trabajo sigue y PARO/Esc responden
    if (!close_confirmed_ && isJobRunning()) {
        event->ignore();
        if (close_prompt_) {
            close_prompt_->raise();
            close_prompt_->activateWindow();
            return;
        }
        close_prompt_ = notice::ask(
            this, "Trabajo en curso",
            "Hay un trabajo en curso. ¿Detenerlo y cerrar?\n"
            "Mientras decides, PARO y Esc siguen funcionando.",
            "Detener y cerrar", [this]() {
                close_confirmed_ = true;
                close();
            });
        return;
    }
    // Aunque el trabajo ya se haya enviado completo, el robot puede seguir moviéndose
    if (isJobRunning() || session_->isConnected()) {
        session_->stopAll();
    }
    session_->releaseConnection();
    event->accept();
}
