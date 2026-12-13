#include "control_section.h"

#include <QButtonGroup>
#include <QFrame>
#include <QHBoxLayout>
#include <QStackedWidget>
#include <QVBoxLayout>
#include "explore_panel.h"
#include <QLabel>
#include <QPushButton>
#include "../panels/goto_points_widget.h"
#include "../../app/motion_tools.h"
#include "../panels/control_panel.h"
#include "../panels/jog_widget.h"
#include "../panels/machine_widget.h"
#include "../panels/position_card.h"
#include "../panels/current_card.h"
#include "../widgets/real_pose_follower.h"
#include "../widgets/visualization_widget.h"
#include "../../app/robot_session.h"
#include "../../communication/fluid/fluid_alarms.h"
#include "../../simulation/simulation_controller.h"
#include "../../simulation/visualization/visualizer_3d.h"

const char* const ControlSection::kGoToTab = "Ir a · Puntos";

ControlSection::ControlSection(RobotSession* session, const scara::RobotSpec& spec,
                               const ConnectionWidget::Defaults& connection_defaults,
                               QWidget* parent, Kind kind)
    : QWidget(parent), kind_(kind), session_(session) {
    auto* layout = new QHBoxLayout(this);
    layout->setContentsMargins(5, 5, 5, 5);
    layout->setSpacing(5);

    // Panel izquierdo: posición + pestañas Mover / Máquina / Ir a / Puntos
    control_panel_ = new ControlPanel(connection_defaults, nullptr,
                                      kind_ == Kind::Simulated ? MachineWidget::Mode::Simulated
                                                               : MachineWidget::Mode::Physical);
    QWidget* left = control_panel_;
    if (kind_ == Kind::Simulated) {
        // Aviso fijo y selector Mover | Explorar (el panel de Explorar se
        // agrega cuando existe el visor)
        left = new QWidget();
        left->setObjectName("simulatedPanel");
        // Mismo ancho que el panel de Físico-virtual: la ventana cabe en 1366x768
        left->setMinimumWidth(310);
        left->setMaximumWidth(430);
        auto* left_layout = new QVBoxLayout(left);
        left_layout->setContentsMargins(0, 0, 0, 0);
        left_layout->setSpacing(5);
        auto* banner = new QFrame();
        banner->setObjectName("simulationBanner");
        auto* banner_layout = new QVBoxLayout(banner);
        banner_layout->setContentsMargins(10, 5, 10, 5);
        auto* banner_text = new QLabel("🧪 Simulación: no mueve el robot real");
        banner_text->setObjectName("simulationBannerText");
        banner_text->setWordWrap(true);
        banner_layout->addWidget(banner_text);
        left_layout->addWidget(banner);

        auto* mode_row = new QHBoxLayout();
        mode_row->setSpacing(0);
        modes_group_ = new QButtonGroup(this);
        int mode_id = 0;
        for (const char* name : {"Mover", "Explorar"}) {
            auto* button = new QPushButton(name);
            button->setObjectName("modeButton");
            button->setCheckable(true);
            button->setFocusPolicy(Qt::NoFocus);
            modes_group_->addButton(button, mode_id++);
            mode_row->addWidget(button, 1);
        }
        modes_group_->button(0)->setChecked(true);
        modes_group_->button(0)->setToolTip("Mover el robot simulado");
        modes_group_->button(1)->setToolTip("Ver el robot por piezas (explosionado). "
                                            "No cambia la posición del robot simulado.");
        connect(modes_group_, &QButtonGroup::idClicked, this,
                [this](int id) { showExplore(id == 1); });
        left_layout->addLayout(mode_row);

        modes_ = new QStackedWidget();
        modes_->addWidget(control_panel_);
        left_layout->addWidget(modes_, 1);
    }
    layout->addWidget(left);

    // Centro: vista 3D y CAM
    visualizer_ = new Visualizer3D();
    visualizer_->set_robot_parameters(spec.l1_mm, spec.l2_mm);
    visualizer_->set_forward_kinematics(session_->forwardKinematics());
    visualizer_->set_angle_offset(spec.offset_j1, spec.offset_j2);
    visualizer_->set_model_z_reference(spec.home.z);
    visualizer_->update_robot_pose(spec.home.j1, spec.home.j2, spec.home.z, false);
    session_->simulation()->set_visualizer(visualizer_);
    // Con posición real el 3D sigue el MPos reportado, suavizado solo en la vista
    Visualizer3D* visualizer = visualizer_;
    new RealPoseFollower(session_, [visualizer](const scara::JointPos& q) {
        visualizer->update_robot_pose(q.j1, q.j2, q.z, false);
    }, visualizer_);

    visualization_ = new VisualizationWidget(visualizer_, session_);
    visualization_->setCamTarget(kind_ == Kind::Simulated ? CamPanel::Target::Simulator
                                                          : CamPanel::Target::Robot);
    connect(visualization_, &VisualizationWidget::sendToVirtualRequested,
            this, &ControlSection::sendToVirtualRequested);
    layout->addWidget(visualization_);

    // "Ir a", Puntos y rastro (los mismos de Robot virtual, sobre esta sesión)
    mover_ = new MotionTools(session_, this);
    goto_ = new GoToPointsWidget(session_, mover_, this);
    // Una sola pestaña: "Ir a" arriba y "Puntos" abajo (cuatro pestañas no
    // caben en el panel a 1366 px)
    auto* goto_tab = new QWidget();
    goto_tab->setObjectName("goToPointsTab");
    auto* goto_layout = new QVBoxLayout(goto_tab);
    goto_layout->setContentsMargins(0, 0, 0, 0);
    goto_layout->setSpacing(4);
    auto* goto_title = new QLabel("Ir a");
    goto_title->setObjectName("cardTitle");
    goto_layout->addWidget(goto_title);
    goto_layout->addWidget(goto_->goToPage());
    auto* points_title = new QLabel("Puntos");
    points_title->setObjectName("cardTitle");
    goto_layout->addWidget(points_title);
    goto_layout->addWidget(goto_->pointsPage(), 1);
    control_panel_->addTab(goto_tab, kGoToTab);
    auto* trail_bar = new QWidget();
    trail_bar->setObjectName("trailBar");
    auto* trail_row = new QHBoxLayout(trail_bar);
    trail_row->setContentsMargins(0, 0, 0, 0);
    auto* legend = new QLabel("Rastro en amarillo · destino en magenta");
    legend->setObjectName("hint");
    legend->setWordWrap(true);
    legend->setToolTip(kind_ == Kind::Physical
        ? "Con el robot conectado, el rastro sale de las posiciones que reporta FluidNC."
        : "El rastro sale de las posiciones que reporta el FluidNC simulado.");
    auto* clear = new QPushButton("🧹 Limpiar rastro");
    clear->setFocusPolicy(Qt::NoFocus);
    clear->setToolTip("Borra el rastro de la herramienta y el marcador del destino");
    connect(clear, &QPushButton::clicked, mover_, &MotionTools::clearTrail);
    trail_row->addWidget(legend, 1);
    trail_row->addWidget(clear);
    visualization_->add3DFooter(trail_bar);
    trail_bar_ = trail_bar;

    // Explorar usa el visor de esta sección
    if (modes_) {
        explore_ = new ExplorePanel(visualizer_);
        modes_->addWidget(explore_);
    }
    connect(mover_, &MotionTools::trailChanged, this, &ControlSection::showTrail);
    connect(mover_, &MotionTools::targetChanged, this, &ControlSection::showTarget);

    // Conexión (pestaña Máquina)
    MachineWidget* machine = control_panel_->machine();
    if (ConnectionWidget* connection = machine->connection()) {
        connect(connection, &ConnectionWidget::connectSerialRequested,
                session_, &RobotSession::connectSerial);
        connect(connection, &ConnectionWidget::connectWifiRequested,
                session_, &RobotSession::connectWifi);
        connect(connection, &ConnectionWidget::disconnectRequested,
                session_, &RobotSession::disconnectRobot);
        // Físico-virtual empieza sin láser (casilla desmarcada)
        session_->setLaserEnabled(false);
        connect(machine, &MachineWidget::laserEnabledChanged,
                session_, &RobotSession::setLaserEnabled);
    }

    connect(machine, &MachineWidget::simSpeedChanged, this, &ControlSection::simSpeedChanged);
    connect(machine, &MachineWidget::simRestartRequested,
            this, &ControlSection::simRestartRequested);
    connect(machine, &MachineWidget::simBoardChanged, this, &ControlSection::simBoardChanged);
    connect(machine, &MachineWidget::simEstopToggled, this, &ControlSection::simEstopToggled);

    // Homing y alarma
    connect(machine, &MachineWidget::homeAllRequested, session_, &RobotSession::homeAll);
    connect(machine, &MachineWidget::homeElbowRequested, session_, &RobotSession::homeElbow);
    connect(machine, &MachineWidget::workPositionRequested,
            session_, &RobotSession::goToWorkPosition);
    connect(machine, &MachineWidget::unlockRequested, session_, &RobotSession::unlockAlarm);

    // JOG: el planificador respeta límites; simulación y robot reciben el mismo destino
    connect(control_panel_->jog(), &JogWidget::jointJogRequested,
            session_, &RobotSession::jogJoint);
    connect(control_panel_->jog(), &JogWidget::cartesianJogRequested,
            session_, &RobotSession::jogCartesian);

    connect(session_, &RobotSession::positionChanged, this, &ControlSection::showPosition);
    connect(session_, &RobotSession::motorCurrentsChanged,
            control_panel_->currents(), &CurrentCard::setCurrents);
    connect(session_, &RobotSession::motionChanged, this, &ControlSection::showMotion);
    connect(session_, &RobotSession::connectionChanged, this, &ControlSection::showConnection);
    refresh();
}

void ControlSection::refresh() {
    showConnection(session_->isConnected());
}

void ControlSection::adoptToolpath(const Toolpath& toolpath) {
    visualization_->adoptToolpath(toolpath, "Físico-virtual");
}

void ControlSection::showExplore(bool explore) {
    if (!explore_ || explore == exploring_) return;
    exploring_ = explore;
    modes_group_->button(explore ? 1 : 0)->setChecked(true);
    modes_->setCurrentIndex(explore ? 1 : 0);
    // En Explorar no se ven rastro, destino ni trayectoria (el visor los
    // conserva) ni su botón; al volver aparecen como estaban
    trail_bar_->setVisible(!explore);
    if (explore) {
        explore_->enter();
    } else {
        explore_->exit();
    }
}

void ControlSection::showTrail() {
    std::vector<QVector3D> points;
    points.reserve(mover_->trail().size());
    for (const scara::CartPos& p : mover_->trail()) points.emplace_back(p.x, p.y, p.z);
    visualizer_->set_tool_trail(points);
}

void ControlSection::showTarget() {
    const auto target = mover_->target();
    visualizer_->set_target_marker(target.has_value(),
                                   target ? QVector3D(target->x, target->y, target->z) : QVector3D());
}

void ControlSection::showIndicators() {
    // Comunes a las dos secciones con FluidNC: ejes con homing y alarma explicada
    PositionCard* card = control_panel_->position();
    card->setHoming(session_->homedAxes(), session_->isConnected());
    QString alarm;
    if (session_->isAlarm()) {
        const int code = session_->lastAlarm();
        alarm = code ? FluidAlarms::describe(code) + ". " + FluidAlarms::advice(code)
                     : QString("FluidNC está en alarma. ") + FluidAlarms::advice(0);
    }
    card->setAlarm(alarm);
}

void ControlSection::showPosition() {
    const scara::JointPos q = session_->position();
    const scara::CartPos p = session_->toolPosition();
    PositionCard* card = control_panel_->position();
    card->setPosition(q.j1, q.j2, q.z, p.x, p.y);
    card->setSource(session_->positionIsReal(), kind_ == Kind::Simulated);
    showIndicators();
}

void ControlSection::showMotion() {
    // Bloqueo VISUAL del JOG; la sesión vuelve a comprobar jogBlocker() antes de mover
    const QString blocker = session_->jogBlocker();
    control_panel_->jog()->setLocked(!blocker.isEmpty(), blocker);
    if (goto_) goto_->setFree(blocker.isEmpty());
    const char* state = session_->isAlarm() ? "error" : session_->isMoving() ? "busy" : "idle";
    control_panel_->position()->setMotion(session_->motionText(), state);
    showIndicators();
}

void ControlSection::showConnection(bool connected) {
    control_panel_->machine()->setConnected(connected);
    showPosition();
    showMotion();
}
