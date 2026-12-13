// Pruebas de la ventana principal con el robot VIRTUAL.
// Nunca se conecta nada: el backend solo abre un puerto al pulsar Conectar.
#include <QtTest>
#include "communication/virtual/sim_clock.h"
#include "communication/virtual/virtual_fluidnc.h"
#include "gui/panels/connection_widget.h"
#include "robot/robot_backend.h"
#include <QCheckBox>
#include <limits>
#include <QComboBox>
#include <QDialog>
#include <QSettings>
#include <QStandardPaths>
#include <QImage>
#include <QFontMetricsF>
#include <QPainter>
#include <QSlider>
#include <QTemporaryDir>
#include <QGroupBox>
#include <QTabBar>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSplitter>
#include "cam/preview/cam_preview_widget.h"
#include "gui/panels/cam_panel.h"
#include <QLabel>
#include "gui/widgets/main_window.h"
#include "profiles/profile_manager.h"
#include "app/robot_session.h"
#include "simulation/simulation_controller.h"
#include <QDoubleSpinBox>
#include "../fakes/fake_robot_backend.h"
#include "gui/widgets/log_panel.h"
#include "gui/widgets/safety_bar.h"
#include "gui/style/app_style.h"
#include <QScopeGuard>
#include "gui/panels/position_card.h"
#include "gui/widgets/command_monitor_dialog.h"
#include "gui/sections/control_section.h"
#include "gui/sections/explore_panel.h"
#include "app/motion_tools.h"
#include <QListWidget>
#include "gui/sections/explore_panel.h"
#include "simulation/visualization/scara_explode.h"
#include <QWheelEvent>
#include "app/motion_tools.h"
#include <QListWidget>
#include <QSet>
#include "simulation/visualization/visualizer_3d.h"
#include <QMenuBar>
#include <QSignalSpy>
#include <QStatusBar>

// Simula un trabajo en curso sin conectar ningún robot
// Las pruebas de Explorar necesitan las mallas STL del brazo, que no vienen en el
// repositorio (ver assets/models/scara/parts/README.md).
#define SKIP_WITHOUT_MESHES()                                                        \
    if (scara_parts::sharedModel().triangleCount() == 0)                              \
    QSKIP("Faltan las mallas STL del brazo (no vienen en el repositorio): ver assets/models/scara/parts/README.md")

class JobRunningWindow : public MainWindow {
public:
    using MainWindow::MainWindow;
protected:
    bool isJobRunning() const override { return true; }
};

class MainWindowTest : public QObject {
    Q_OBJECT

    ProfileManager* profiles_ = nullptr;
    QTemporaryDir settings_dir_;
    MainWindow* window_ = nullptr;

    QString logText() const {
        auto* panel = window_->findChild<LogPanel*>();
        auto* text = panel ? panel->findChild<QPlainTextEdit*>() : nullptr;
        return text ? text->toPlainText() : QString();
    }

    // Selector de imagen falso (el real es el Explorador nativo, que bloquearía)
    QStringList chooser_dirs_;    // carpeta inicial de cada vez que se "abrió"
    QString next_choice_;         // lo que "elige" el usuario

    void useFakeChooser() {
        chooser_dirs_.clear();
        cam()->setFileChooser([this](const QString& start_dir) {
            chooser_dirs_ << start_dir;
            return next_choice_;
        });
    }

    QPushButton* loadButton() const { return button("🖼️ Cargar imagen"); }

    // Botón de "Físico-virtual" o de la barra superior (no de "Solo virtual",
    // que tiene sus propios controles)
    QPushButton* button(const QString& text) const {
        QWidget* sim_section = simSection();
        for (auto* b : window_->findChildren<QPushButton*>()) {
            if (b->text() != text) continue;
            if (sim_section && sim_section->isAncestorOf(b)) continue;
            return b;
        }
        return nullptr;
    }
    // Botón de "Solo virtual"
    QPushButton* sbutton(const QString& text) const {
        for (auto* b : simSection()->findChildren<QPushButton*>()) {
            if (b->text() == text) return b;
        }
        return nullptr;
    }
    QWidget* simSection() const { return window_->findChild<QWidget*>("simulatedSection"); }

    // ---------- Ayudas para "Robot virtual" ----------
    QWidget* controlSection() const { return window_->findChild<QWidget*>("controlSection"); }
    // Las pruebas de Mover/Ir a/Puntos/rastro sin robot usan "Físico-virtual"
    // (anima el robot virtual, como el antiguo "Robot virtual"); las de
    // Explorar usan "Solo virtual", donde vive Explorar.
    bool target_sim_ = false;
    QWidget* virtualSection() const { return target_sim_ ? simSection() : controlSection(); }
    ControlSection* targetView() const { return target_sim_ ? window_->simView() : window_->controlView(); }
    RobotSession* vsession() const { return targetView()->session(); }

    QPushButton* vbutton(const QString& text) const {
        for (auto* b : virtualSection()->findChildren<QPushButton*>()) {
            if (b->text() == text) return b;
        }
        return nullptr;
    }

    QPushButton* sectionButton(const QString& text) const {
        for (auto* b : window_->findChildren<QPushButton*>("sectionButton")) {
            if (b->text() == text) return b;
        }
        return nullptr;
    }

    // Físico-virtual sin robot: el robot virtual se anima (4 veces más rápido)
    void goVirtual() {
        target_sim_ = false;
        window_->session()->simulation()->set_speed_multiplier(4.0);
        QTest::mouseClick(sectionButton("Físico-virtual"), Qt::LeftButton);
        QCOMPARE(window_->section(), MainWindow::Section::Control);
    }

    // Solo virtual, con la posición del FluidNC simulado ya leída
    void goExplore() {
        target_sim_ = true;
        QTest::mouseClick(sectionButton("Solo virtual"), Qt::LeftButton);
        QCOMPARE(window_->section(), MainWindow::Section::Simulated);
        QTRY_VERIFY_WITH_TIMEOUT(window_->simSession()->positionIsReal(), 3000);
    }

    void goControl() {
        QTest::mouseClick(sectionButton("Físico-virtual"), Qt::LeftButton);
        QCOMPARE(window_->section(), MainWindow::Section::Control);
    }

    // Robot FALSO conectado en la sesión real y en reposo
    FakeRobotBackend* fake_ = nullptr;
    void openWithRobot() {
        delete window_;
        fake_ = new FakeRobotBackend(nullptr, CommState::DISCONNECTED);
        window_ = new MainWindow(profiles_, "scara_custom_v1", fake_);
        fake_->setParent(window_);
        window_->show();
        QVERIFY(QTest::qWaitForWindowActive(window_));
        useFakeChooser();
        fake_->setCommState(CommState::CONNECTED);
        reportIdle();
    }
    void reportIdle() { fake_->reportStatus(RobotState::IDLE, 100.0, 200.0, 50.0); }

    // Todo lo que le ha llegado al robot falso
    QString received() const {
        return QString("comandos[%1] tiempo-real[%2] lineas[%3] paro=%4 pausa=%5 reanudar=%6")
            .arg(fake_->sentCommands().join(", "), fake_->sentRealtime().join(", "),
                 fake_->sentLines().join(", "))
            .arg(fake_->stopCalls()).arg(fake_->pauseCalls()).arg(fake_->resumeCalls());
    }

    QAction* machineMenu() const {
        for (QAction* action : window_->menuBar()->actions()) {
            if (action->text() == "&Máquina") return action;
        }
        return nullptr;
    }

    // Esperar a que el robot virtual termine su movimiento
    void waitVirtualStill() {
        QTRY_VERIFY_WITH_TIMEOUT(!vsession()->isMoving(), 30000);
    }

    MotionTools* mover() const {
        return targetView()->mover();
    }

    // Lleva el robot virtual a q (articular, rápido) y espera a que llegue
    void moveVirtualTo(const scara::JointPos& q) {
        const QString reason = mover()->goToJoints(q, MotionTools::Move::Joint, 1000.0);
        QVERIFY2(reason.isEmpty() || reason == "Ya está en ese destino.", qPrintable(reason));
        waitVirtualStill();
    }

    // JOG articular en Solo virtual (no necesita homing) y espera a que llegue
    void jogSimTo(int axis, double delta) {
        RobotSession* sim = window_->simSession();
        QTRY_VERIFY_WITH_TIMEOUT(sim->jogBlocker().isEmpty(), 3000);
        const double before = axis == 0 ? sim->position().j1 : sim->position().j2;
        sim->jogJoint(axis, delta, 1000.0);
        QTRY_VERIFY_WITH_TIMEOUT(!sim->isMoving(), 10000);
        const double after = axis == 0 ? sim->position().j1 : sim->position().j2;
        QVERIFY(std::abs(after - (before + delta)) < 0.01);
    }

    void selectVirtualTab(const QString& name) {
        auto* tabs = virtualSection()->findChild<QTabWidget*>("controlTabs");
        for (int i = 0; i < tabs->count(); ++i) {
            if (tabs->tabText(i) == name) tabs->setCurrentIndex(i);
        }
        QCOMPARE(tabs->tabText(tabs->currentIndex()), name);
    }

    QLabel* vlabel(const char* name) const { return virtualSection()->findChild<QLabel*>(name); }

    // Campos de "Ir a": [0..2] valores, y los combos de destino y movimiento
    QList<QDoubleSpinBox*> goToValues() const {
        return virtualSection()->findChild<QWidget*>("goToPage")->findChildren<QDoubleSpinBox*>();
    }
    QComboBox* comboWith(const QString& item) const {
        for (auto* combo : virtualSection()->findChildren<QComboBox*>()) {
            if (combo->findText(item) >= 0) return combo;
        }
        return nullptr;
    }
    void setGoTo(bool joint, double a, double b, double z, bool linear = false) {
        comboWith("Articulaciones (J1, J2, Z)")->setCurrentIndex(joint ? 0 : 1);
        const auto values = goToValues();
        QCOMPARE(values.size(), 3);
        values[0]->setValue(a);
        values[1]->setValue(b);
        values[2]->setValue(z);
        virtualSection()->findChild<QComboBox*>("goToMove")->setCurrentIndex(linear ? 1 : 0);
    }
    // ---------- Ayudas para Explorar ----------
    Visualizer3D* viewer() const { return targetView()->visualizer(); }
    ExplorePanel* explore() const { return window_->simView()->explore(); }
    const scara_parts::Catalog& catalog() const { return scara_parts::sharedModel().catalog; }

    int partIndex(const QString& id) const {
        for (std::size_t i = 0; i < catalog().parts.size(); ++i)
            if (catalog().parts[i].id == id) return static_cast<int>(i);
        return -1;
    }

    // Punto en pantalla de un triángulo real de la pieza (en Explorar)
    QPoint screenPointOf(int part) const {
        const auto& mesh = scara_parts::sharedModel().meshes[static_cast<std::size_t>(part)];
        const auto& tri = mesh[mesh.size() / 2];
        const scara_explode::Vec3 local{(tri.v[0][0] + tri.v[1][0] + tri.v[2][0]) / 3.0,
                                        (tri.v[0][1] + tri.v[1][1] + tri.v[2][1]) / 3.0,
                                        (tri.v[0][2] + tri.v[1][2] + tri.v[2][2]) / 3.0};
        const auto world = scara_explode::toWorld(
            catalog().parts[part],
            scara_explode::partOffset(catalog(), part, viewer()->explode_scene()), local);
        return viewer()->project(QVector3D(float(world[0]), float(world[1]), float(world[2]))).toPoint();
    }

    void openGroup(const QString& group_id, int percent = 100) {
        vbutton(catalog().group(group_id)->name)->click();
        explore()->setFactorPercent(percent);
        explore()->finishAnimation();
        QCOMPARE(viewer()->explode_scene().group, group_id);
    }

    void drag(QWidget* widget, QPoint from, QPoint to) {
        QMouseEvent press(QEvent::MouseButtonPress, from, widget->mapToGlobal(from),
                          Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
        QApplication::sendEvent(widget, &press);
        for (int k = 1; k <= 4; ++k) {
            const QPoint at = from + (to - from) * k / 4;
            QMouseEvent move(QEvent::MouseMove, at, widget->mapToGlobal(at),
                             Qt::NoButton, Qt::LeftButton, Qt::NoModifier);
            QApplication::sendEvent(widget, &move);
        }
        QMouseEvent release(QEvent::MouseButtonRelease, to, widget->mapToGlobal(to),
                            Qt::LeftButton, Qt::NoButton, Qt::NoModifier);
        QApplication::sendEvent(widget, &release);
    }

    void wheel(QWidget* widget, int delta) {
        const QPointF at(widget->width() / 2.0, widget->height() / 2.0);
        QWheelEvent event(at, widget->mapToGlobal(at), QPoint(), QPoint(0, delta), Qt::NoButton,
                          Qt::NoModifier, Qt::NoScrollPhase, false);
        QApplication::sendEvent(widget, &event);
    }

    static bool sameCamera(const scara_explode::Camera& a, const scara_explode::Camera& b) {
        return a.angle_h == b.angle_h && a.angle_v == b.angle_v && a.ortho == b.ortho &&
               a.pan_x == b.pan_x && a.pan_y == b.pan_y && a.center == b.center;
    }

    static bool samePose(const scara_model::Pose& a, const scara_model::Pose& b) {
        return std::abs(a.yaw_deg - b.yaw_deg) < 1e-6 && std::abs(a.x - b.x) < 1e-6 &&
               std::abs(a.y - b.y) < 1e-6 && std::abs(a.z - b.z) < 1e-6;
    }

    // La pose con la que DEBE dibujarse un cuerpo para la posición del robot virtual
    scara_model::Pose poseFor(scara_model::Body body) const {
        RobotSession* simulation = vsession();
        const scara::JointPos q = simulation->position();
        const scara::RobotSpec& spec = simulation->spec();
        return scara_model::body_pose(body, q.j1 - spec.offset_j1, q.j2 - spec.offset_j2,
                                      scara_model::z_travel(q.z, spec.home.z));
    }

    static bool near(const scara::JointPos& a, const scara::JointPos& b) {
        return std::abs(a.j1 - b.j1) < 0.01 && std::abs(a.j2 - b.j2) < 0.01 &&
               std::abs(a.z - b.z) < 0.01;
    }

    static constexpr const char* kStopLine = "PARO: sin conexión";

    int stopCount() const { return logText().count(kStopLine); }

    QPushButton* stopButton() const { return button("⛔ PARO (Esc)"); }

    // ---------- Ayudas para CAM ----------
    QTemporaryDir images_;

    // Imagen blanca con una figura negra (cuadrado o círculo)
    QString makeImage(const QString& name, bool circle) {
        QImage image(200, 200, QImage::Format_RGB32);
        image.fill(Qt::white);
        QPainter painter(&image);
        painter.setPen(Qt::NoPen);
        painter.setBrush(Qt::black);
        if (circle) painter.drawEllipse(50, 50, 100, 100);
        else painter.drawRect(60, 60, 80, 80);
        painter.end();
        const QString path = images_.filePath(name);
        image.save(path);
        return path;
    }

    CamPanel* cam() const { return controlSection()->findChild<CamPanel*>(); }
    CamPreviewWidget* preview() const { return controlSection()->findChild<CamPreviewWidget*>(); }
    CamPanel* simCam() const { return simSection()->findChild<CamPanel*>(); }
    QPushButton* simulateButton() const { return button("🧪 Solo virtual"); }
    QPushButton* executeButton() const { return button("Ejecutar en robot"); }

    void selectMode(const QString& mode) {
        for (auto* combo : cam()->findChildren<QComboBox*>()) {
            const int index = combo->findData(mode);
            if (index >= 0) combo->setCurrentIndex(index);
        }
    }

    // Cargar + Procesar + Generar, como lo haría el usuario
    void makeToolpath(const QString& image_path) {
        cam()->loadImageFile(image_path);
        button("🔍 Procesar imagen")->click();
        button("🔄 Generar trayectoria")->click();
    }

    bool actionsEnabled() const {
        return simulateButton()->isEnabled() || executeButton()->isEnabled();
    }

    void press(int key, Qt::KeyboardModifiers modifiers = Qt::NoModifier) {
        QTest::keyClick(window_, static_cast<Qt::Key>(key), modifiers);
        QCoreApplication::processEvents();
    }

private slots:
    void initTestCase() {
        // Ajustes (última carpeta de imágenes) en una carpeta temporal, no en el registro
        QCoreApplication::setOrganizationName("SCARA-pruebas");
        QCoreApplication::setApplicationName("MainWindowTests");
        QSettings::setDefaultFormat(QSettings::IniFormat);
        QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, settings_dir_.path());
        profiles_ = new ProfileManager(SCARA_PROFILES_DIR);
        QVERIFY(profiles_->load_profile("scara_custom_v1"));
    }

    void init() {
        window_ = new MainWindow(profiles_, "scara_custom_v1");
        window_->show();
        QVERIFY(QTest::qWaitForWindowActive(window_));
        QSettings().clear();
        next_choice_.clear();
        useFakeChooser();
    }

    void cleanup() {
        QSettings().clear();   // la placa elegida no pasa a la prueba siguiente
        delete window_;
        window_ = nullptr;
        fake_ = nullptr;   // era hijo de la ventana
    }

    void cleanupTestCase() { delete profiles_; }

    // ---------- Físico-virtual / Solo virtual ----------

    void selectorHasTheThreeSections() {
        QVERIFY(sectionButton("Físico-virtual"));
        QVERIFY(sectionButton("Solo virtual"));
        QVERIFY(!sectionButton("Robot virtual"));   // sus herramientas pasaron a las otras dos
        QVERIFY(sectionButton("Físico-virtual")->isChecked());
        QTest::mouseClick(sectionButton("Solo virtual"), Qt::LeftButton);
        QCOMPARE(window_->section(), MainWindow::Section::Simulated);
        QVERIFY(simSection()->isVisible());
        goControl();
    }

    void soloVirtualHasNoSerialNorWifi() {
        QVERIFY(simSection());
        QVERIFY(!simSection()->findChild<ConnectionWidget*>());
        QVERIFY(controlSection()->findChild<ConnectionWidget*>());
        QVERIFY(simSection()->findChild<QComboBox*>("simSpeed"));
        QVERIFY(simSection()->findChild<QPushButton*>("simRestart"));
        // Conectado a su FluidNC simulado desde el arranque, sin puertos
        QVERIFY(window_->simSession()->isConnected());
        QVERIFY(window_->simSession()->backend()->hasFixedTransport());
        for (QObject* o : window_->simSession()->findChildren<QObject*>()) {
            QVERIFY2(!o->inherits("QSerialPort") && !o->inherits("QAbstractSocket") &&
                         !o->inherits("SerialTransport") && !o->inherits("TcpTransport"),
                     o->metaObject()->className());
        }
        QVERIFY(!window_->simSession()->connectSerial("COM3", 115200));
    }

    void camButtonIsSoloVirtualAndCarriesTheJob() {
        openWithRobot();
        QVERIFY(!button("🎬 Simular en 3D"));
        QPushButton* solo = simulateButton();
        QVERIFY(solo);
        makeToolpath(makeImage("cuadrado.png", false));
        QVERIFY(solo->isEnabled());

        solo->click();
        QCOMPARE(window_->section(), MainWindow::Section::Simulated);
        QVERIFY(simCam()->hasToolpath());
        QCOMPARE(simCam()->target(), CamPanel::Target::Simulator);
        QPushButton* run = sbutton("Ejecutar en simulador");
        QVERIFY(run && run->isEnabled());
        QVERIFY(!sbutton("🧪 Solo virtual") || !sbutton("🧪 Solo virtual")->isVisible());
        QVERIFY2(fake_->sentCommands().isEmpty() && fake_->sentLines().isEmpty(),
                 qPrintable(received()));   // nada al robot físico
        QVERIFY(!window_->session()->simulation()->is_playing());
    }

    void jobWithoutHomingStartsInNeitherSection() {
        openWithRobot();
        makeToolpath(makeImage("cuadrado.png", false));
        executeButton()->click();
        QVERIFY2(fake_->sentLines().isEmpty(), qPrintable(received()));
        QVERIFY(!window_->session()->isJobRunning());

        simulateButton()->click();
        QTRY_VERIFY_WITH_TIMEOUT(window_->simSession()->positionIsReal(), 3000);
        sbutton("Ejecutar en simulador")->click();
        QVERIFY(!window_->simSession()->isJobRunning());
        QCOMPARE(window_->simulator()->plannerBlocks(), 0);
        QVERIFY(logText().contains("[Solo virtual] ⛔ Haz homing completo"));
    }

    void homingAndAlarmIndicatorsInBothSections() {
        auto homingLine = [](QWidget* section) {
            return section->findChild<QLabel*>("homingLine");
        };
        // Sin robot, Físico-virtual no muestra la línea de homing
        QVERIFY(!homingLine(controlSection())->isVisible());
        window_->showSection(MainWindow::Section::Simulated);
        QTRY_VERIFY(homingLine(simSection())->isVisible());
        QVERIFY(homingLine(simSection())->text().contains("X —"));

        // Una alarma del simulador se ve con su explicación
        window_->simSession()->sendTerminalCommand("G0 X200");
        window_->simClock()->setScale(50.0);
        QTRY_VERIFY_WITH_TIMEOUT(window_->simSession()->isAlarm(), 15000);
        auto* alarm = simSection()->findChild<QLabel*>("alarmLine");
        QTRY_VERIFY(alarm->isVisible());
        QVERIFY2(alarm->text().contains("$X no basta"), qPrintable(alarm->text()));
    }

    void machineMenuActsOnTheVisibleSection() {
        openWithRobot();
        window_->showSection(MainWindow::Section::Simulated);
        QTRY_VERIFY_WITH_TIMEOUT(window_->simSession()->positionIsReal(), 3000);
        QVERIFY(machineMenu()->isEnabled());
        press(Qt::Key_H, Qt::ControlModifier);
        QVERIFY(window_->simSession()->isMoving());          // homing en el simulador
        QVERIFY2(fake_->sentCommands().isEmpty(), qPrintable(received()));
        // PARO alcanza a las dos
        press(Qt::Key_Escape);
        QCOMPARE(fake_->stopCalls(), 1);
        QVERIFY(logText().contains("[Solo virtual] ⛔ PARO"));

    }

    void boardChoiceIsRememberedAndEverySectionKeepsWorking() {
        auto* board = simSection()->findChild<QComboBox*>("simBoard");
        QVERIFY(board);
        // Por defecto, la placa en uso (SCARA_LASER_1cara)
        QCOMPARE(board->currentData().toString(), QString("config_pcb_1cara.yaml"));
        QCOMPARE(window_->simulator()->config().axes[0].stepsPerMm, 177.78);
        auto* estop = simSection()->findChild<QPushButton*>("simEstop");
        QVERIFY(estop);
        QCOMPARE(window_->simBoard(), QString("config_pcb_1cara.yaml"));
        QCOMPARE(window_->simulator()->config().axes[0].stepsPerMm, 177.78);
        QCOMPARE(window_->simulator()->config().axes[0].seekMmPerMin, 400.0);
        QVERIFY(window_->simulator()->config().hasEstop);
        QVERIFY(!estop->isHidden());

        // Solo virtual sigue funcionando con la placa nueva
        window_->showSection(MainWindow::Section::Simulated);
        QTRY_VERIFY_WITH_TIMEOUT(window_->simSession()->jogBlocker().isEmpty(), 3000);
        window_->simSession()->jogJoint(0, 5.0, 500.0);
        QTRY_VERIFY_WITH_TIMEOUT(window_->simulator()->machinePosition()[0] > 4.9, 10000);

        // Físico-virtual intacta: sin robot, el JOG sigue animando su 3D
        goControl();
        QVERIFY(!window_->session()->backend()->hasFixedTransport());
        button("J1 −")->click();
        QVERIFY(window_->session()->simulation()->is_playing());
        window_->session()->stopAll();

        // Quien tenía guardada la placa vieja (ya no existe) arranca con la oficial
        QSettings().setValue("soloVirtual/board", "config.yaml");
        delete window_;
        window_ = new MainWindow(profiles_, "scara_custom_v1");
        window_->show();
        QVERIFY(QTest::qWaitForWindowActive(window_));
        QCOMPARE(window_->simBoard(), QString("config_pcb_1cara.yaml"));
        QCOMPARE(simSection()->findChild<QComboBox*>("simBoard")->currentData().toString(),
                 QString("config_pcb_1cara.yaml"));
        QCOMPARE(window_->simulator()->config().axes[0].stepsPerMm, 177.78);
        QCOMPARE(QSettings().value("soloVirtual/board").toString(),
                 QString("config_pcb_1cara.yaml"));   // se corrige lo guardado
        QTRY_VERIFY_WITH_TIMEOUT(window_->simSession()->positionIsReal(), 3000);
        QSettings().clear();
    }

    void theChosenBoardSetsTheTravelOfBothSections() {
        QCOMPARE(window_->session()->travelBoard(), QString("config_pcb_1cara.yaml"));
        QCOMPARE(window_->simSession()->travelBoard(), QString("config_pcb_1cara.yaml"));
        // [mpos_mm − max_travel, mpos_mm]: 0–171, 0–291, 0–170
        QCOMPARE(window_->session()->travelMax().j1, 171.0);
        QCOMPARE(window_->session()->travelMax().j2, 291.0);
        QCOMPARE(window_->session()->travelMax().z, 170.0);
        QCOMPARE(window_->session()->travelMin().j1, 0.0);
        QSettings().clear();
    }

    void currentCardIsAlwaysVisibleAndShowsImot() {
        // Fija fuera de las pestañas: se ve en Mover y en Máquina
        auto* card = controlSection()->findChild<QFrame*>("currentCard");
        QVERIFY(card);
        QVERIFY(card->isVisible());
        QList<QLabel*> values, volts;
        for (auto* label : card->findChildren<QLabel*>("positionValue")) {
            (label->property("sensor").toString() == "volts" ? volts : values) << label;
        }
        QVERIFY(values.size() >= 4 && volts.size() >= 4);
        QCOMPARE(values[0]->text(), QString("—"));   // sin conexión, sin lectura

        const double nan = std::numeric_limits<double>::quiet_NaN();
        emit window_->session()->motorCurrentsChanged({-0.18, 0.51, 1.20, nan},
                                                      {12.10, 12.05, 11.98, nan});
        QCOMPARE(values[0]->text(), QString("-0.18 A"));
        QCOMPARE(values[1]->text(), QString("0.51 A"));
        QCOMPARE(values[2]->text(), QString("1.20 A"));
        QCOMPARE(values[3]->text(), QString("no responde"));   // láser sin instalar
        QCOMPARE(volts[0]->text(), QString("12.10 V"));
        QCOMPARE(volts[2]->text(), QString("11.98 V"));
        QCOMPARE(volts[3]->text(), QString("—"));

        emit window_->session()->motorCurrentsChanged({}, {});
        QCOMPARE(values[0]->text(), QString("—"));
        QCOMPARE(volts[0]->text(), QString("—"));
    }

    void physicalStartsWithoutLaserAndSimulationKeepsIt() {
        // Pruebas de motores: Físico-virtual arranca sin láser; Solo virtual con láser
        auto* laser = window_->findChild<QCheckBox*>("laserEnabled");
        QVERIFY(laser);
        QVERIFY(!laser->isChecked());
        QVERIFY(!window_->session()->laserEnabled());
        QVERIFY(window_->simSession()->laserEnabled());
        laser->setChecked(true);
        QVERIFY(window_->session()->laserEnabled());
        laser->setChecked(false);
        QVERIFY(!window_->session()->laserEnabled());
    }

    void physicalEstopButtonOnTheNewBoard() {
        auto* board = simSection()->findChild<QComboBox*>("simBoard");
        board->setCurrentIndex(board->findData("config_pcb_1cara.yaml"));
        window_->showSection(MainWindow::Section::Simulated);
        QTRY_VERIFY_WITH_TIMEOUT(window_->simSession()->positionIsReal(), 3000);

        auto* estop = simSection()->findChild<QPushButton*>("simEstop");
        estop->click();
        QVERIFY(window_->simulator()->isEstopPressed());
        QTRY_COMPARE_WITH_TIMEOUT(window_->simSession()->lastAlarm(), 13, 3000);
        QTRY_VERIFY_WITH_TIMEOUT(window_->simSession()->isAlarm(), 3000);
        auto* alarm = simSection()->findChild<QLabel*>("alarmLine");
        QTRY_VERIFY(alarm->isVisible());
        QVERIFY2(alarm->text().contains("$X no basta"), qPrintable(alarm->text()));
        QCOMPARE(window_->session()->lastAlarm(), 0);   // el robot físico no se entera

        estop->click();                                  // soltarlo no la quita
        QVERIFY(!window_->simulator()->isEstopPressed());
        QCOMPARE(window_->simulator()->state(), VirtualFluidNC::State::Critical);
        press(Qt::Key_Escape);                           // PARO = reset
        QTRY_COMPARE_WITH_TIMEOUT(window_->simulator()->state(), VirtualFluidNC::State::Idle, 3000);
        QSettings().clear();
    }

    // ---------- Ir a, Puntos y rastro en Físico-virtual y Solo virtual ----------

    QPushButton* buttonIn(QWidget* section, const QString& text) const {
        for (auto* b : section->findChildren<QPushButton*>()) {
            if (b->text() == text) return b;
        }
        return nullptr;
    }
    QDoubleSpinBox* goToField(QWidget* section, int index) const {
        auto* page = section->findChild<QWidget*>("goToPage");
        return page ? page->findChildren<QDoubleSpinBox*>().value(index) : nullptr;
    }
    QLabel* goToReason(QWidget* section) const { return section->findChild<QLabel*>("goToReason"); }

    void goToAndPointsTabsInBothSections() {
        for (QWidget* section : {controlSection(), simSection()}) {
            QStringList tabs;
            for (auto* bar : section->findChildren<QTabBar*>())
                for (int i = 0; i < bar->count(); ++i) tabs << bar->tabText(i);
            QVERIFY2(tabs.contains("Ir a · Puntos"), qPrintable(tabs.join(" | ")));
            QVERIFY(section->findChild<QWidget*>("trailBar"));
            QVERIFY(section->findChild<MotionTools*>());
        }
    }

    void goToWithoutRobotAnimatesFisicoVirtual() {
        buttonIn(controlSection(), "Usar posición actual")->click();
        goToField(controlSection(), 0)->setValue(150.0);
        buttonIn(controlSection(), "▶ Ir")->click();
        QVERIFY2(goToReason(controlSection())->isHidden(), qPrintable(goToReason(controlSection())->text()));
        QVERIFY(window_->session()->simulation()->is_playing());
        QTRY_VERIFY_WITH_TIMEOUT(!window_->session()->isMoving(), 10000);
        QCOMPARE(window_->session()->position().j1, 150.0);
        // El rastro creció y el destino quedó marcado
        auto* mover = controlSection()->findChild<MotionTools*>();
        QVERIFY(mover->trail().size() > 1);
        QVERIFY(mover->target().has_value());
    }

    void goToWithRobotNeedsHomingThenSendsAProgram() {
        openWithRobot();
        buttonIn(controlSection(), "Usar posición actual")->click();
        goToField(controlSection(), 0)->setValue(110.0);
        buttonIn(controlSection(), "▶ Ir")->click();
        QVERIFY(!goToReason(controlSection())->isHidden());
        QVERIFY2(goToReason(controlSection())->text().contains("homing"),
                 qPrintable(goToReason(controlSection())->text()));
        QVERIFY2(fake_->sentLines().isEmpty(), qPrintable(received()));

        fake_->reportHomed("XYZ");
        buttonIn(controlSection(), "▶ Ir")->click();
        QVERIFY2(goToReason(controlSection())->isHidden(), qPrintable(goToReason(controlSection())->text()));
        QVERIFY2(fake_->sentLines().mid(0, 3) == (QStringList{"G21", "G90", "M5"}), qPrintable(received()));
        QVERIFY(fake_->sentLines().value(3).startsWith("G1 X110.000"));
        QVERIFY(!window_->session()->simulation()->is_playing());   // no se anima
        press(Qt::Key_Escape);
    }

    void goToPointsAndTrailInSoloVirtual() {
        window_->showSection(MainWindow::Section::Simulated);
        window_->simClock()->setScale(100.0);   // el homing simulado tarda minutos a x1
        QTRY_VERIFY_WITH_TIMEOUT(window_->simSession()->jogBlocker().isEmpty(), 3000);
        press(Qt::Key_H, Qt::ControlModifier);
        QTRY_VERIFY_WITH_TIMEOUT(window_->simSession()->isHomed() &&
                                     !window_->simSession()->isMoving(), 30000);

        // Ir a J1 150 en el FluidNC simulado
        buttonIn(simSection(), "Usar posición actual")->click();
        goToField(simSection(), 0)->setValue(150.0);
        buttonIn(simSection(), "▶ Ir")->click();
        QVERIFY2(goToReason(simSection())->isHidden(), qPrintable(goToReason(simSection())->text()));
        QTRY_VERIFY_WITH_TIMEOUT(std::abs(window_->simulator()->machinePosition()[0] - 150.0) < 0.01, 20000);
        QTRY_VERIFY_WITH_TIMEOUT(!window_->simSession()->isMoving(), 5000);
        auto* mover = simSection()->findChild<MotionTools*>();
        QVERIFY(mover->trail().size() > 1);   // el rastro sale de los reportes

        // Puntos: guardar aquí, mover, guardar otro y reproducir la secuencia
        buttonIn(simSection(), "💾 Guardar")->click();
        goToField(simSection(), 0)->setValue(140.0);
        buttonIn(simSection(), "▶ Ir")->click();
        QTRY_VERIFY_WITH_TIMEOUT(std::abs(window_->simulator()->machinePosition()[0] - 140.0) < 0.01, 20000);
        QTRY_VERIFY_WITH_TIMEOUT(!window_->simSession()->isMoving(), 5000);
        buttonIn(simSection(), "💾 Guardar")->click();
        QCOMPARE(simSection()->findChild<QListWidget*>("pointsList")->count(), 2);
        buttonIn(simSection(), "▶ Reproducir secuencia")->click();
        QVERIFY(simSection()->findChild<QLabel*>("pointsReason")->isHidden());
        QTRY_VERIFY_WITH_TIMEOUT(window_->simSession()->isMoving(), 3000);
        QTRY_VERIFY_WITH_TIMEOUT(!window_->simSession()->isMoving(), 20000);
        QVERIFY(std::abs(window_->simulator()->machinePosition()[0] - 140.0) < 0.01);
        QCOMPARE(window_->simSession()->lastAlarm(), 0);

        buttonIn(simSection(), "🧹 Limpiar rastro")->click();
        QCOMPARE(mover->trail().size(), size_t(1));
        QVERIFY(!mover->target().has_value());
    }

    void speedAndRestartOfTheSimulator() {
        auto* speed = simSection()->findChild<QComboBox*>("simSpeed");
        speed->setCurrentIndex(1);
        QCOMPARE(window_->simClock()->scale(), 10.0);
        speed->setCurrentIndex(0);
        QCOMPARE(window_->simClock()->scale(), 1.0);

        window_->showSection(MainWindow::Section::Simulated);
        QTRY_VERIFY_WITH_TIMEOUT(window_->simSession()->jogBlocker().isEmpty(), 3000);
        window_->simSession()->jogJoint(0, 5.0, 500.0);
        QTRY_VERIFY_WITH_TIMEOUT(window_->simulator()->machinePosition()[0] > 0.0, 5000);
        simSection()->findChild<QPushButton*>("simRestart")->click();
        QCOMPARE(window_->simulator()->machinePosition()[0], 0.0);
        QTRY_VERIFY(logText().contains("FluidNC se reinició"));
    }

    void startsAsVirtualRobot() {
        auto* chip = window_->findChild<QLabel*>("connectionChip");
        QVERIFY(chip);
        QVERIFY(chip->text().contains("VIRTUAL"));
        QVERIFY(logText().contains("robot virtual en home"));
    }

    // Ctrl+H usa la misma secuencia que el botón de homing: en virtual solo anima
    void ctrlHRunsHomingSequenceInVirtual() {
        QPushButton* jog = button("J1 −");
        QVERIFY(jog);
        jog->click();
        QVERIFY(logText().contains("JOG →"));

        press(Qt::Key_H, Qt::ControlModifier);
        const QString log = logText();
        QVERIFY2(log.contains("solo simulación"), qPrintable(log));
        QVERIFY2(log.contains("Moviendo a home"), qPrintable(log));
        QVERIFY2(!log.contains("📤"), "No se debe enviar nada sin robot");
    }

    void ctrlXSendsNothingWithoutRobot() {
        press(Qt::Key_X, Qt::ControlModifier);
        const QString log = logText();
        QVERIFY2(log.contains("no se envió nada"), qPrintable(log));
        QVERIFY(!log.contains("📤"));
    }

    // Ctrl+J mandaba un "$J" vacío: ya no hace nada
    void ctrlJDoesNothing() {
        const QString before = logText();
        press(Qt::Key_J, Qt::ControlModifier);
        QCOMPARE(logText(), before);
    }

    void escapeIsStop() {
        press(Qt::Key_Escape);
        QVERIFY2(logText().contains("PARO: sin conexión"), qPrintable(logText()));
    }

    // ---------- Panel izquierdo ----------

    // Una sola tarjeta de posición, con el robot virtual en home
    void positionCardShowsVirtualHome() {
        const auto cards = controlSection()->findChildren<PositionCard*>();
        QCOMPARE(cards.size(), 1);
        QStringList texts;
        for (auto* label : cards.first()->findChildren<QLabel*>()) texts << label->text();
        QVERIFY2(texts.contains("171.0 °"), qPrintable(texts.join(" | ")));   // J1
        QVERIFY(texts.contains("291.0 °"));                                    // J2
        QVERIFY(texts.contains("170.0 mm"));                                   // Z
        QVERIFY(texts.contains("VIRTUAL"));
        QVERIFY(texts.contains("Quieto"));
    }

    // Mientras el robot virtual se mueve, el JOG se ve bloqueado y luego se libera
    void jogLockedWhileMoving() {
        QPushButton* jog = button("J1 −");
        QVERIFY(jog);
        jog->click();
        QTRY_VERIFY_WITH_TIMEOUT(!jog->isEnabled(), 1000);
        QTRY_VERIFY_WITH_TIMEOUT(jog->isEnabled(), 5000);   // 10° a 500 °/min ≈ 1.2 s
        QVERIFY(logText().contains("J1 161.00°"));
    }

    // Sin robot, homing del codo y desbloqueo no tienen a quién mandar nada
    void machineButtonsNeedRobot() {
        QPushButton* elbow = button("Homing del codo J2  ($HY)");
        QPushButton* unlock = button("⚠ Desbloquear alarma  ($X)");
        QPushButton* home = button("Homing completo  ($H)");
        QVERIFY(elbow && unlock && home);
        QVERIFY(!elbow->isEnabled());
        QVERIFY(!unlock->isEnabled());
        QVERIFY(home->isEnabled());   // en virtual anima el homing
    }

    // El puerto del perfil aparece en la lista (antes un findText mal usado lo impedía)
    void profilePortIsListed() {
        bool found = false;
        for (auto* combo : window_->findChildren<QComboBox*>()) {
            if (combo->findText("COM3") >= 0) found = true;
        }
        QVERIFY(found);
    }

    // Nombres unificados: J1, J2, Z, X, Y; nada de θ, T1 o "Calibrar"
    void noOldNamesInTheInterface() {
        QStringList texts;
        for (auto* w : window_->findChildren<QLabel*>()) texts << w->text();
        for (auto* w : window_->findChildren<QPushButton*>()) texts << w->text();
        for (auto* w : window_->findChildren<QGroupBox*>()) texts << w->title();
        for (auto* bar : window_->findChildren<QTabBar*>())
            for (int i = 0; i < bar->count(); ++i) texts << bar->tabText(i);
        for (const QString& text : texts) {
            QVERIFY2(!text.contains(QChar(0x03B8)), qPrintable(text));   // θ
            QVERIFY2(!text.contains("T1") && !text.contains("T2"), qPrintable(text));
            QVERIFY2(!text.contains("Calibrar"), qPrintable(text));
        }
    }

    // ---------- Zona central ----------

    // La vista previa vive dentro de CAM, junto a sus controles
    void camPreviewIsInsideCamTab() {
        QStringList tabs;
        for (auto* bar : window_->findChildren<QTabBar*>())
            for (int i = 0; i < bar->count(); ++i) tabs << bar->tabText(i);
        QVERIFY2(!tabs.join("|").contains("Preview"), qPrintable(tabs.join(" | ")));

        auto* splitter = window_->findChild<QSplitter*>("camSplitter");
        QVERIFY(splitter);
        QVERIFY(splitter->findChild<CamPreviewWidget*>());
        QVERIFY(splitter->findChild<CamPanel*>());
    }

    // Nada obliga a la ventana a ser más grande que una pantalla 1366x768
    // (≈ 1366x690 útiles tras la barra de tareas y el título), en las dos secciones
    // Las pestañas del panel izquierdo caben sin flechas a 1366x768
    void controlTabsFitWithoutScrollButtons() {
        // Sin fuentes reales (offscreen) los textos miden otra cosa: esta prueba
        // se corre con la plataforma de Windows (QT_QPA_PLATFORM=windows)
        if (QGuiApplication::platformName() == "offscreen") {
            QSKIP("Medir pestañas necesita fuentes reales: correr con QT_QPA_PLATFORM=windows");
        }
        // Con la hoja de estilos real (la app la aplica en main())
        QVERIFY(app_style::apply(*qApp));
        auto restore = qScopeGuard([] { qApp->setStyleSheet(QString()); });
        window_->resize(1366, 690);
        for (auto section : {MainWindow::Section::Control, MainWindow::Section::Simulated}) {
            window_->showSection(section);
            QApplication::processEvents();
            QWidget* view = section == MainWindow::Section::Control ? controlSection() : simSection();
            auto* tabs = view->findChild<QTabWidget*>("controlTabs");
            QVERIFY(tabs);
            QStringList names;
            for (int i = 0; i < tabs->count(); ++i) names << tabs->tabText(i);
            QCOMPARE(names, (QStringList{"Mover", "Máquina", "Ir a · Puntos"}));
            const int needed = tabs->tabBar()->sizeHint().width();
            QVERIFY2(needed <= tabs->width(),
                     qPrintable(QString("pestañas %1 px en %2 px").arg(needed).arg(tabs->width())));
            // Sin flechas: las pestañas visibles caben enteras en la barra
            for (int i = 0; i < tabs->count(); ++i) {
                QVERIFY(tabs->tabBar()->tabRect(i).right() <= tabs->tabBar()->width());
            }
        }
    }

    void windowFitsSmallScreen() {
        for (auto section : {MainWindow::Section::Control, MainWindow::Section::Simulated}) {
            window_->showSection(section);
            const QSize minimum = window_->minimumSizeHint();
            QVERIFY2(minimum.width() <= 1366 && minimum.height() <= 690,
                     qPrintable(QString("%1x%2").arg(minimum.width()).arg(minimum.height())));
        }
    }

    // ---------- CAM: nunca se simula ni ejecuta un diseño viejo ----------

    void camActionsNeedAToolpath() {
        QVERIFY(simulateButton() && executeButton());
        QVERIFY(!cam()->hasToolpath());
        QVERIFY(!actionsEnabled());

        makeToolpath(makeImage("cuadrado.png", false));
        QVERIFY(cam()->hasToolpath());
        QVERIFY(simulateButton()->isEnabled());
        QVERIFY(executeButton()->isEnabled());
        QVERIFY(preview()->hasToolpath());
    }

    // Con una imagen real: la trayectoria cae dentro de la imagen de la vista previa
    // (antes la imagen se dibujaba centrada en 0,0, lejos de la trayectoria)
    void camPreviewImageMatchesToolpath() {
        makeToolpath(makeImage("cuadrado.png", false));
        QVERIFY(cam()->hasToolpath());
        const QRectF image = preview()->imageRectMm();
        QCOMPARE(image.topLeft(), cam()->placement());
        const QRectF content = preview()->contentRectMm();
        QVERIFY2(image.adjusted(-0.5, -0.5, 0.5, 0.5).contains(content),
                 qPrintable(QString("imagen %1,%2 %3x%4 / trayectoria %5,%6 %7x%8")
                     .arg(image.x()).arg(image.y()).arg(image.width()).arg(image.height())
                     .arg(content.x()).arg(content.y()).arg(content.width()).arg(content.height())));
    }

    // Al cargar otra imagen el diseño anterior (contornos y trayectoria) se descarta
    void loadingAnotherImageInvalidates() {
        makeToolpath(makeImage("cuadrado.png", false));
        QVERIFY(cam()->hasToolpath());

        cam()->loadImageFile(makeImage("circulo.png", true));
        QVERIFY(!cam()->hasToolpath());
        QVERIFY(!actionsEnabled());
        QVERIFY(!preview()->hasToolpath());
        QVERIFY(preview()->hasImage());   // se ve la imagen nueva

        // Los contornos del cuadrado tampoco sobreviven: mover la posición
        // de grabado no puede regenerar una trayectoria con ellos
        auto* x_spin = cam()->findChildren<QDoubleSpinBox*>().first();
        for (auto* spin : cam()->findChildren<QDoubleSpinBox*>()) {
            if (spin->value() == -50.0) x_spin = spin;   // X de la posición de grabado
        }
        x_spin->setValue(-40.0);
        QVERIFY(!cam()->hasToolpath());
        QVERIFY(!actionsEnabled());

        // Con la imagen nueva sí se puede volver a generar
        button("🔍 Procesar imagen")->click();
        button("🔄 Generar trayectoria")->click();
        QVERIFY(cam()->hasToolpath());
        QVERIFY(actionsEnabled());
    }

    // Si la carga falla también se descarta el diseño anterior
    void failedLoadInvalidates() {
        makeToolpath(makeImage("cuadrado.png", false));
        QVERIFY(cam()->hasToolpath());

        const QString bad = images_.filePath("no_es_imagen.png");
        QFile file(bad);
        QVERIFY(file.open(QIODevice::WriteOnly));
        file.write("esto no es una imagen");
        file.close();

        cam()->loadImageFile(bad);
        QVERIFY(!cam()->hasToolpath());
        QVERIFY(!actionsEnabled());
        QVERIFY(!preview()->hasToolpath());
        QVERIFY(!preview()->hasImage());
    }

    // Un cambio de parámetros que no deja contornos invalida la trayectoria
    void parameterChangeWithoutContoursInvalidates() {
        makeToolpath(makeImage("cuadrado.png", false));
        QVERIFY(cam()->hasToolpath());

        // Umbral 0: ningún píxel cuenta como figura
        cam()->findChild<QSlider*>()->setValue(0);
        QVERIFY(!cam()->hasToolpath());
        QVERIFY(!actionsEnabled());
        QVERIFY(!preview()->hasToolpath());
    }

    // Un cambio de modo que no puede generar trayectoria invalida la anterior
    void modeChangeWithoutToolpathInvalidates() {
        cam()->loadImageFile(makeImage("cuadrado.png", false));
        selectMode("raster");                // raster genera directo de la imagen
        QVERIFY(cam()->hasToolpath());
        QVERIFY(actionsEnabled());

        selectMode("vectorial");             // sin "Procesar" no hay contornos
        QVERIFY(!cam()->hasToolpath());
        QVERIFY(!actionsEnabled());
        QVERIFY(!preview()->hasToolpath());
    }

    QDoubleSpinBox* feedrateSpin() const {
        for (auto* spin : cam()->findChildren<QDoubleSpinBox*>()) {
            if (spin->suffix() == " mm/min") return spin;   // Velocidad de grabado
        }
        return nullptr;
    }

    // Cambiar la velocidad después de generar: la trayectoria vigente usa la nueva
    void feedrateChangeRegeneratesToolpath_data() {
        QTest::addColumn<QString>("mode");
        QTest::newRow("vectorial") << "vectorial";
        QTest::newRow("raster") << "raster";
    }
    void feedrateChangeRegeneratesToolpath() {
        QFETCH(QString, mode);
        QDoubleSpinBox* feedrate = feedrateSpin();
        QVERIFY(feedrate);
        selectMode(mode);
        makeToolpath(makeImage("cuadrado.png", false));
        QVERIFY(cam()->hasToolpath());
        QCOMPARE(cam()->currentToolpath().feedrate, 1000.0);

        feedrate->setValue(450.0);
        QVERIFY(cam()->hasToolpath());
        QCOMPARE(cam()->currentToolpath().feedrate, 450.0);
        QVERIFY(actionsEnabled());
    }

    // Si no se puede regenerar, la velocidad nueva invalida la trayectoria anterior
    void feedrateChangeWithoutDesignInvalidates() {
        makeToolpath(makeImage("cuadrado.png", false));
        cam()->findChild<QSlider*>()->setValue(0);      // sin contornos
        QVERIFY(!cam()->hasToolpath());
        feedrateSpin()->setValue(450.0);
        QVERIFY(!cam()->hasToolpath());
        QVERIFY(!actionsEnabled());
    }

    // Con los botones deshabilitados no se simula nada
    void disabledSimulateDoesNothing() {
        QVERIFY(!simulateButton()->isEnabled());
        simulateButton()->click();
        QVERIFY(!logText().contains("Simulando"));
        QVERIFY(!window_->session()->simulation()->is_playing());
    }

    // ---------- Cargar imagen con el Explorador nativo ----------

    // Primera vez en Descargas; después en la última carpeta usada; carga directa
    void loadImageStartsInDownloadsThenRemembersFolder() {
        QVERIFY(loadButton()->isEnabled());
        next_choice_ = makeImage("cuadrado.png", false);
        loadButton()->click();
        QCOMPARE(chooser_dirs_.size(), 1);
        QCOMPARE(chooser_dirs_.first(),
                 QStandardPaths::writableLocation(QStandardPaths::DownloadLocation));
        QVERIFY(preview()->hasImage());       // se cargó sin más pasos

        loadButton()->click();
        QCOMPARE(chooser_dirs_.size(), 2);
        QCOMPARE(chooser_dirs_.last(), images_.path());

        // Cancelar no cambia nada
        next_choice_.clear();
        loadButton()->click();
        QVERIFY(preview()->hasImage());
    }

    // Robot virtual en movimiento: no se puede abrir el selector, y se dice por qué
    void loadImageLockedWhileVirtualMoves() {
        QPushButton* jog = button("J1 −");
        jog->click();
        QVERIFY(!loadButton()->isEnabled());
        auto* reason = cam()->findChild<QLabel*>("lockReason");
        QVERIFY(reason && reason->isVisibleTo(cam()));   // la pestaña CAM puede estar oculta
        QVERIFY2(reason->text().contains("movimiento"), qPrintable(reason->text()));
        QVERIFY(loadButton()->toolTip().contains("No se puede abrir"));

        QTRY_VERIFY_WITH_TIMEOUT(loadButton()->isEnabled(), 5000);
        QVERIFY(!reason->isVisibleTo(cam()));
        QVERIFY(chooser_dirs_.isEmpty());
    }

    // Homing virtual (anima): también bloquea
    void loadImageLockedDuringVirtualHoming() {
        button("J1 −")->click();
        QTRY_VERIFY_WITH_TIMEOUT(loadButton()->isEnabled(), 5000);
        press(Qt::Key_H, Qt::ControlModifier);
        QVERIFY(!loadButton()->isEnabled());
        QTRY_VERIFY_WITH_TIMEOUT(loadButton()->isEnabled(), 5000);
    }

    // Aunque el botón siga habilitado, se vuelve a comprobar justo antes de abrir
    void loadImageRechecksRightBeforeOpening() {
        next_choice_ = makeImage("cuadrado.png", false);
        window_->session()->jogJoint(0, -10.0, 500.0);   // empieza un movimiento
        cam()->requestImage();                            // como si se pulsara ya
        QVERIFY(chooser_dirs_.isEmpty());                 // no se abrió
        QVERIFY(!preview()->hasImage());
        window_->session()->stopAll();
    }

    // Robot (falso) conectado: Sin estado, Run, Jog, Hold, trabajo y estado
    // caducado bloquean; Idle y Alarm no
    void loadImageLockedByFluidncState() {
        delete window_;
        auto* fake = new FakeRobotBackend(nullptr, CommState::DISCONNECTED);
        window_ = new MainWindow(profiles_, "scara_custom_v1", fake);
        fake->setParent(window_);
        window_->show();
        QVERIFY(QTest::qWaitForWindowActive(window_));
        useFakeChooser();
        RobotSession* session = window_->session();

        QVERIFY(loadButton()->isEnabled());              // virtual y quieto

        fake->setCommState(CommState::CONNECTED);         // aún sin reportes
        QVERIFY(!loadButton()->isEnabled());

        fake->reportStatus(RobotState::IDLE, 100.0, 200.0, 50.0);
        QVERIFY(loadButton()->isEnabled());

        for (RobotState moving : {RobotState::RUN, RobotState::JOG, RobotState::HOLD}) {
            fake->reportStatus(moving, 100.0, 200.0, 50.0);
            QVERIFY(!loadButton()->isEnabled());
            cam()->requestImage();
            QVERIFY(chooser_dirs_.isEmpty());
        }

        fake->reportStatus(RobotState::ALARM, 100.0, 200.0, 50.0);
        QVERIFY(loadButton()->isEnabled());              // en alarma no se mueve

        fake->reportStatus(RobotState::IDLE, 100.0, 200.0, 50.0);
        fake->reportHomed("XYZ");                         // trabajos solo con homing
        QVERIFY(session->executeGCode("G1 X100 Y200 Z50 F500"));
        QVERIFY(!loadButton()->isEnabled());              // trabajo en curso
        session->stopAll();
        QVERIFY(!session->isJobRunning());
        fake->reportStatus(RobotState::IDLE, 100.0, 200.0, 50.0);
        QVERIFY(loadButton()->isEnabled());

        // Sin reportes durante más del plazo: "Sin estado" también bloquea
        session->setReportTimeoutMs(200);
        QTRY_VERIFY_WITH_TIMEOUT(!loadButton()->isEnabled(), 2000);
        cam()->requestImage();
        QVERIFY(chooser_dirs_.isEmpty());
    }

    // ---------- Estado de FluidNC en la interfaz ----------

    // Con un robot FALSO conectado: los reportes Run/Jog/Idle mandan en la
    // tarjeta y en el bloqueo del JOG aunque la simulación ya haya terminado
    void fluidncStateDrivesCardAndJogLock() {
        delete window_;
        auto* fake = new FakeRobotBackend(nullptr, CommState::DISCONNECTED);
        window_ = new MainWindow(profiles_, "scara_custom_v1", fake);
        fake->setParent(window_);
        window_->show();
        QVERIFY(QTest::qWaitForWindowActive(window_));

        auto* card = controlSection()->findChild<PositionCard*>();
        auto motion_text = [card]() {
            return card->findChild<QLabel*>("motionBadge")->text();
        };
        QPushButton* jog = button("J1 −");
        QVERIFY(jog);

        fake->setCommState(CommState::CONNECTED);
        fake->reportStatus(RobotState::IDLE, 100.0, 200.0, 50.0);
        QCOMPARE(motion_text(), QString("Quieto"));
        QVERIFY(jog->isEnabled());

        fake->reportStatus(RobotState::RUN, 100.0, 200.0, 50.0);
        QCOMPARE(motion_text(), QString("En movimiento · Run"));
        QVERIFY(!jog->isEnabled());

        fake->reportStatus(RobotState::JOG, 100.0, 200.0, 50.0);
        QCOMPARE(motion_text(), QString("En movimiento · Jog"));
        QVERIFY(!jog->isEnabled());

        fake->reportStatus(RobotState::IDLE, 100.0, 200.0, 50.0);
        QCOMPARE(motion_text(), QString("Quieto"));
        QVERIFY(jog->isEnabled());

        // Al cerrar se manda PARO al robot (falso) y se suelta la conexión
        QVERIFY(window_->close());
        QCOMPARE(fake->stopCalls(), 1);
        QCOMPARE(fake->getCommState(), CommState::DISCONNECTED);
    }

    // ---------- PARO con diálogos abiertos ----------

    // Red de seguridad: aunque alguien abra un diálogo MODAL, Esc sigue siendo PARO
    // (con un QShortcut, Qt lo bloqueaba). Esc no cierra el diálogo.
    void escapeStopsWithModalDialogOpen() {
        QDialog modal(window_);
        modal.setModal(true);
        int before = stopCount();
        int after_escape = -1;
        bool still_open = false;

        QTimer::singleShot(0, &modal, [&]() {
            QVERIFY(QApplication::activeModalWidget() == &modal);
            QTest::keyClick(&modal, Qt::Key_Escape);
            after_escape = stopCount();
            still_open = modal.isVisible();
            modal.reject();
        });
        modal.exec();

        QCOMPARE(after_escape, before + 1);   // una sola vez, sin repetirse
        QVERIFY(still_open);
    }

    // Nota: QTest::mouseClick entrega el clic directo al botón y se salta la
    // modalidad, así que no sirve para probar que un modal bloquea PARO. Lo que
    // garantiza que el botón responde es que NO haya ningún modal activo:
    // eso es lo que comprueba la prueba de cierre más abajo.

    // Cerrar con un trabajo en curso pregunta sin bloquear PARO
    void closeWithJobRunningKeepsStopAvailable() {
        delete window_;
        window_ = new JobRunningWindow(profiles_, "scara_custom_v1");
        window_->show();
        QVERIFY(QTest::qWaitForWindowActive(window_));

        QVERIFY(!window_->close());   // no se cierra sin confirmar
        QVERIFY(window_->isVisible());
        QCOMPARE(QApplication::activeModalWidget(), nullptr);

        auto* box = window_->findChild<QMessageBox*>();
        QVERIFY(box);
        QVERIFY(box->isVisible());

        const int before = stopCount();
        QTest::keyClick(box, Qt::Key_Escape);
        QCOMPARE(stopCount(), before + 1);
        QVERIFY(box->isVisible());

        QTest::mouseClick(stopButton(), Qt::LeftButton);
        QCOMPARE(stopCount(), before + 2);

        QPushButton* confirm = nullptr;
        for (auto* b : box->findChildren<QPushButton*>()) {
            if (b->text() == "Detener y cerrar") confirm = b;
        }
        QVERIFY(confirm);
        confirm->click();
        QVERIFY(!window_->isVisible());       // se cerró
        QCOMPARE(stopCount(), before + 3);    // y antes mandó PARO
    }

    // ---------- Robot virtual: sección propia ----------
    // Todas con un robot FALSO conectado en la sesión real: nunca se conecta nada de verdad.

    // ---------- Mover virtual ----------

    // "Ir": un destino imposible muestra el motivo junto al botón, no mueve
    // nada y no recorta el valor escrito
    void virtualGoToRejectsImpossibleWithoutMoving() {
        goVirtual();
        selectVirtualTab("Ir a · Puntos");
        RobotSession* simulation = vsession();
        QLabel* reason = vlabel("goToReason");
        const scara::JointPos start = simulation->position();

        auto expect_rejected = [&](const QString& expected) {
            vbutton("▶ Ir")->click();
            QVERIFY(!simulation->isMoving());
            QVERIFY(near(simulation->position(), start));
            QVERIFY(reason->isVisibleTo(virtualSection()));
            QVERIFY2(reason->text().contains(expected), qPrintable(reason->text()));
        };

        setGoTo(true, 180.0, 200.0, 100.0);            // J1 pasa su límite (171)
        expect_rejected("J1 (hombro) = 180.00° fuera de límites");
        QCOMPARE(goToValues()[0]->value(), 180.0);     // el campo no se recortó
        setGoTo(true, 100.0, 200.0, 171.0);            // Z pasa su límite (170)
        expect_rejected("Z = 171.00 mm fuera de límites");
        setGoTo(false, 1000.0, 0.0, 100.0);            // fuera del alcance
        expect_rejected("alcance");
        setGoTo(false, 1000.0, 0.0, 100.0, true);      // y en línea recta
        expect_rejected("No se puede ir a X 1000.0");
        // Mismo X, Y con el codo del otro lado: en línea recta no se puede
        setGoTo(true, 85.0, 145.0, 85.0, true);
        expect_rejected("codo");

        // Uno posible: se mueve, el motivo desaparece y el destino se marca
        setGoTo(true, 85.0, 145.0, 85.0);
        vbutton("▶ Ir")->click();
        QVERIFY(simulation->isMoving());
        QVERIFY(!reason->isVisibleTo(virtualSection()));
        QVERIFY(mover()->target().has_value());
        waitVirtualStill();
        QVERIFY(near(simulation->position(), {85.0, 145.0, 85.0}));

        // Cartesiano: llega exactamente a X, Y, Z
        const scara::CartPos p = simulation->toolPosition();
        setGoTo(false, p.x + 20.0, p.y - 15.0, 60.0, true);
        vbutton("▶ Ir")->click();
        QVERIFY2(!reason->isVisibleTo(virtualSection()), qPrintable(reason->text()));
        waitVirtualStill();
        const scara::CartPos reached = simulation->toolPosition();
        QVERIFY(std::abs(reached.x - (p.x + 20.0)) < 0.05);
        QVERIFY(std::abs(reached.y - (p.y - 15.0)) < 0.05);
        QVERIFY(std::abs(reached.z - 60.0) < 0.05);
    }

    // La secuencia se valida entera antes de moverse: si un tramo no se puede,
    // se dice cuál y no se mueve nada
    void virtualSequenceValidatesAllLegsFirst() {
        goVirtual();
        selectVirtualTab("Ir a · Puntos");
        RobotSession* simulation = vsession();
        QLabel* reason = vlabel("pointsReason");
        auto* list = virtualSection()->findChild<QListWidget*>("pointsList");

        moveVirtualTo({150.0, 270.0, 150.0});
        vbutton("💾 Guardar")->click();                 // P1, codo de un lado
        moveVirtualTo({85.0, 145.0, 85.0});
        vbutton("💾 Guardar")->click();                 // P2, codo del otro lado
        QCOMPARE(list->count(), 2);
        QVERIFY(list->item(0)->text().startsWith("P1"));

        const scara::JointPos start{140.0, 265.0, 140.0};
        moveVirtualTo(start);
        auto* points_move = virtualSection()->findChild<QComboBox*>("pointsMove");
        points_move->setCurrentIndex(1);   // línea recta
        vbutton("▶ Reproducir secuencia")->click();
        QVERIFY(!simulation->isMoving());               // no se movió nada
        QVERIFY(near(simulation->position(), start));
        QVERIFY2(reason->text().contains("de P1 a P2") && reason->text().contains("No se movió nada"),
                 qPrintable(reason->text()));

        // Articular sí se puede: pasa por P1 y termina en P2
        points_move->setCurrentIndex(0);   // articular
        vbutton("▶ Reproducir secuencia")->click();
        QVERIFY(simulation->isMoving());
        QVERIFY(!reason->isVisibleTo(virtualSection()));
        waitVirtualStill();
        QVERIFY(near(simulation->position(), {85.0, 145.0, 85.0}));

        // Ir a un punto y borrar
        list->setCurrentRow(0);
        vbutton("Ir al punto")->click();
        waitVirtualStill();
        QVERIFY(near(simulation->position(), {150.0, 270.0, 150.0}));
        vbutton("🗑 Borrar")->click();
        QCOMPARE(list->count(), 1);
        QVERIFY(list->item(0)->text().startsWith("P2"));
    }

    // El rastro es propio: un movimiento nuevo (que borra las líneas de la
    // trayectoria) no lo borra; solo el botón "Limpiar rastro"
    void virtualTrailSurvivesNewMoves() {
        goVirtual();
        moveVirtualTo({150.0, 280.0, 160.0});
        const auto first = mover()->trail();
        QVERIFY(first.size() > 10);
        moveVirtualTo({130.0, 260.0, 150.0});
        const auto& second = mover()->trail();
        QVERIFY(second.size() > first.size());
        QCOMPARE(second.front().x, first.front().x);    // sigue empezando donde empezó
        QCOMPARE(second[first.size() - 1].y, first.back().y);
        QVERIFY(mover()->target().has_value());

        vbutton("🧹 Limpiar rastro")->click();
        QCOMPARE(mover()->trail().size(), std::size_t(1));
        QVERIFY(!mover()->target().has_value());
    }

    // ---------- Solo virtual y el robot físico ----------

    // Desde Solo virtual: PARO, Esc y Pausa llegan al robot físico; Reanudar no
    void soloVirtualTopBarStopAndPauseReachRealRobot() {
        openWithRobot();
        goExplore();
        button("⏸ Pausa")->click();
        QCOMPARE(fake_->pauseCalls(), 1);                   // llega al robot físico
        button("▶ Reanudar")->click();
        QCOMPARE(fake_->resumeCalls(), 0);                  // NO llega al robot físico
        QTest::mouseClick(stopButton(), Qt::LeftButton);
        QCOMPARE(fake_->stopCalls(), 1);                    // PARO llega al robot físico
        QVERIFY(logText().contains("[Solo virtual] ⛔ PARO enviado"));   // y al simulador
        press(Qt::Key_Escape);
        QCOMPARE(fake_->stopCalls(), 2);                    // Esc también
        goControl();
        button("▶ Reanudar")->click();
        QCOMPARE(fake_->resumeCalls(), 1);                  // en Físico-virtual sí
    }

    // En Solo virtual la terminal se oculta y se desactiva; Ctrl+H y Ctrl+X van
    // al simulador y nada al robot físico. Al volver, todo va al robot físico.
    void soloVirtualHidesTerminalAndMachineActsOnSimulator() {
        openWithRobot();
        auto* monitor = window_->findChild<CommandMonitorDialog*>();
        auto* terminal = window_->findChild<QPushButton*>("terminalButton");
        QVERIFY(monitor && terminal && machineMenu());
        press(Qt::Key_M, Qt::ControlModifier);
        QVERIFY(monitor->isVisible());
        window_->activateWindow();
        QVERIFY(QTest::qWaitForWindowActive(window_));

        goExplore();
        QVERIFY(!monitor->isVisible());
        QVERIFY(!terminal->isEnabled());
        QVERIFY(machineMenu()->isEnabled());
        window_->activateWindow();
        QVERIFY(QTest::qWaitForWindowActive(window_));
        const QString before = received();
        press(Qt::Key_X, Qt::ControlModifier);
        press(Qt::Key_H, Qt::ControlModifier);
        press(Qt::Key_M, Qt::ControlModifier);
        QVERIFY(window_->simSession()->isMoving());       // homing en el simulador
        QCOMPARE(received(), before);                     // nada al robot físico
        QVERIFY(!monitor->isVisible());
        window_->simSession()->stopAll();

        goControl();
        QVERIFY(terminal->isEnabled());
        reportIdle();
        press(Qt::Key_X, Qt::ControlModifier);
        QVERIFY2(fake_->sentCommands().contains("$X"), qPrintable(received()));
        window_->session()->stopAll();
    }

    // Todos los controles de Solo virtual (JOG, homing, Ir a, Puntos, rastro,
    // velocidad, placa, reinicio y Explorar) mandan 0 comandos al robot físico
    void soloVirtualControlsSendNothingToRealRobot() {
        openWithRobot();
        goExplore();
        const QString before = received();
        const scara::JointPos real_before = window_->session()->position();
        selectVirtualTab("Mover");
        for (const QString& text : {"J1 +", "J2 +", "Z −", "J1 −"}) {
            QPushButton* b = vbutton(text);
            QVERIFY2(b, qPrintable(text));
            QTRY_VERIFY_WITH_TIMEOUT(b->isEnabled(), 10000);
            b->click();
            waitVirtualStill();
        }
        selectVirtualTab("Máquina");
        vbutton("Homing completo  ($H)")->click();
        QVERIFY(vsession()->isMoving());
        vbutton("⚠ Desbloquear alarma  ($X)")->click();
        window_->simSession()->stopAll();
        selectVirtualTab("Ir a · Puntos");
        vbutton("Usar posición actual")->click();
        vbutton("▶ Ir")->click();                         // sin homing: se explica
        selectVirtualTab("Ir a · Puntos");
        vbutton("💾 Guardar")->click();
        vbutton("▶ Reproducir secuencia")->click();
        vbutton("🧹 Limpiar rastro")->click();
        simSection()->findChild<QComboBox*>("simSpeed")->setCurrentIndex(1);
        vbutton("Reiniciar placa")->click();
        vbutton("Explorar")->click();
        vbutton("Mover")->click();

        QCOMPARE(received(), before);                     // 0 comandos al robot físico
        QVERIFY(!window_->session()->simulation()->is_playing());
        QCOMPARE(window_->session()->position().j1, real_before.j1);
        QVERIFY(logText().contains("[Solo virtual] 🎮 JOG"));
    }

    // Pausa de la barra con Solo virtual quieto: no se anota nada del simulador
    void topPauseSkipsStillSimulator() {
        goExplore();
        button("⏸ Pausa")->click();
        QVERIFY2(!logText().contains("[Solo virtual] ⏸"), qPrintable(logText()));
        vsession()->jogJoint(1, 60.0, 300.0);
        QVERIFY(vsession()->isMoving());
        button("⏸ Pausa")->click();
        QVERIFY(logText().contains("[Solo virtual] ⏸"));
    }

    // El indicador de la barra es siempre el robot físico, también en Solo virtual
    void connectionChipShowsRealRobotInSoloVirtual() {
        delete window_;
        fake_ = new FakeRobotBackend(nullptr, CommState::DISCONNECTED);
        window_ = new MainWindow(profiles_, "scara_custom_v1", fake_);
        fake_->setParent(window_);
        window_->show();
        QVERIFY(QTest::qWaitForWindowActive(window_));
        auto* chip = window_->findChild<QLabel*>("connectionChip");
        QVERIFY(chip);
        goExplore();
        QVERIFY(window_->simSession()->isConnected());     // el simulador sí
        QVERIFY2(chip->text().contains("sin robot"), qPrintable(chip->text()));
        fake_->setCommState(CommState::CONNECTED);
        QVERIFY2(chip->text().contains("ROBOT CONECTADO"), qPrintable(chip->text()));
        fake_->setCommState(CommState::DISCONNECTED);
        QVERIFY(chip->text().contains("sin robot"));
    }

    // Mensajes de Solo virtual: al log con [Solo virtual] y sin tapar en la
    // barra de estado los avisos del robot físico
    void soloVirtualMessagesTaggedAndNeverHideRealWarnings() {
        openWithRobot();
        goExplore();
        QStatusBar* status = window_->statusBar();
        button("⏸ Pausa")->click();                      // solo el físico (el simulador está quieto)
        const QString real_pause = status->currentMessage();
        QVERIFY2(real_pause.startsWith("⏸ Pausa enviada"), qPrintable(real_pause));
        window_->simSession()->jogJoint(0, 400.0, 500.0); // fuera de límite: rechazo en la barra
        QCOMPARE(status->currentMessage(), real_pause);   // el aviso físico se queda

        status->clearMessage();
        window_->simSession()->jogJoint(0, 400.0, 500.0);
        QVERIFY2(status->currentMessage().startsWith("[Solo virtual] "),
                 qPrintable(status->currentMessage()));
        button("⏸ Pausa")->click();                      // un aviso físico lo sustituye
        QVERIFY(status->currentMessage().startsWith("⏸ Pausa enviada"));
    }

    // ---------- Explorar (en Solo virtual) ----------

    // Explorar (en Solo virtual) no cambia la posición del robot simulado; al
    // salir vuelven la cámara de antes y la pose del robot
    void exploreKeepsPositionAndRestoresCamera() {
        SKIP_WITHOUT_MESHES();
        goExplore();
        jogSimTo(0, 20.0);
        RobotSession* simulation = vsession();
        const scara::JointPos before = simulation->position();
        drag(viewer(), QPoint(100, 100), QPoint(150, 120));   // una cámara que no es la de inicio
        const scara_explode::Camera camera_before = viewer()->camera();
        QTRY_VERIFY(samePose(viewer()->drawn_pose(scara_model::Body::Arm2), poseFor(scara_model::Body::Arm2)));

        vbutton("Explorar")->click();
        QVERIFY(window_->simView()->exploring());
        QVERIFY(viewer()->explode_active());
        // Pose de dibujo: θ1 = θ2 = 90° matemáticos y carrera 0
        for (auto body : scara_model::kBodies) {
            QVERIFY(samePose(viewer()->drawn_pose(body), scara_explode::drawingPose(body)));
        }

        // Usarlo todo: grupo, deslizador, selección, giro, zoom
        openGroup("link2");
        explore()->selectPart(partIndex("arm2_arm_2_2"));
        drag(viewer(), QPoint(100, 100), QPoint(180, 140));
        wheel(viewer(), -120);
        QVERIFY(!sameCamera(viewer()->camera(), camera_before));

        vbutton("Mover")->click();
        QVERIFY(!viewer()->explode_active());
        QVERIFY(sameCamera(viewer()->camera(), camera_before));   // cámara restaurada
        QVERIFY(near(simulation->position(), before));             // posición intacta
        QVERIFY(samePose(viewer()->drawn_pose(scara_model::Body::Arm2), poseFor(scara_model::Body::Arm2)));
        QVERIFY(viewer()->selected_parts().empty());
    }

    // Con un movimiento en curso: sigue al entrar, el modelo explotado no se
    // mueve, y al salir se ve la posición actual
    void exploreWithMovementInProgress() {
        SKIP_WITHOUT_MESHES();
        goExplore();
        RobotSession* simulation = vsession();
        const scara::JointPos start = simulation->position();
        simulation->jogJoint(1, 30.0, 300.0);                    // JOG en el FluidNC simulado
        QVERIFY(simulation->isMoving());

        vbutton("Explorar")->click();
        QTRY_VERIFY_WITH_TIMEOUT(!near(simulation->position(), start), 3000);   // continúa
        for (auto body : scara_model::kBodies) {                  // el explotado no se mueve
            QVERIFY(samePose(viewer()->drawn_pose(body), scara_explode::drawingPose(body)));
        }
        waitVirtualStill();
        QVERIFY(std::abs(simulation->position().j2 - (start.j2 + 30.0)) < 0.01);

        vbutton("Mover")->click();
        for (auto body : scara_model::kBodies) {                  // y al salir, la posición actual
            QTRY_VERIFY(samePose(viewer()->drawn_pose(body), poseFor(body)));
        }
    }

    // En Explorar el panel cambia (sin posición, pestañas ni botones de
    // movimiento) y se ocultan el rastro y "Limpiar rastro"; el aviso de
    // simulación sigue. Al salir todo vuelve como estaba.
    void exploreSwapsPanelAndHidesTrail() {
        SKIP_WITHOUT_MESHES();
        openWithRobot();
        goExplore();
        jogSimTo(0, 20.0);
        const std::size_t trail = mover()->trail().size();
        QVERIFY(trail > 1);
        QWidget* section = virtualSection();
        auto* card = section->findChild<PositionCard*>();
        QPushButton* clear = vbutton("🧹 Limpiar rastro");
        auto* tabs = section->findChild<QTabWidget*>("controlTabs");

        vbutton("Explorar")->click();
        for (QWidget* w : std::initializer_list<QWidget*>{card, clear, tabs})
            QVERIFY(!w->isVisibleTo(section));
        QVERIFY(vlabel("simulationBannerText")->isVisibleTo(section));
        QVERIFY(explore()->isVisibleTo(section));

        vbutton("Mover")->click();
        for (QWidget* w : std::initializer_list<QWidget*>{card, clear, tabs})
            QVERIFY(w->isVisibleTo(section));
        QCOMPARE(mover()->trail().size(), trail);                 // el rastro sigue ahí
        QVERIFY2(fake_->sentCommands().isEmpty() && fake_->sentLines().isEmpty(),
                 qPrintable(received()));                         // nada al robot físico
    }

    // Etiquetas de cada grupo: repetidas juntas, sin encimarse ni cruzarse y
    // señalando dentro de la vista
    void exploreLabelsPerGroup() {
        SKIP_WITHOUT_MESHES();
        goExplore();
        vbutton("Explorar")->click();
        // A varios anchos de ventana (en la angosta los nombres largos se parten)
        for (const QSize size : {QSize(1366, 690), QSize(1000, 690), QSize(1920, 1000)}) {
            window_->resize(size);
            QApplication::processEvents();
            const QRectF view(0, 0, viewer()->width(), viewer()->height());
            for (const auto& group : catalog().groups) {
                openGroup(group.id);
                const auto items = explore()->items();
                const auto labels = viewer()->placed_labels();
                QCOMPARE(labels.size(), items.size());
                const QFontMetricsF metrics(Visualizer3D::label_font());
                for (std::size_t a = 0; a < labels.size(); ++a) {
                    QCOMPARE(labels[a].text, items[a].display());
                    QVERIFY2(view.contains(labels[a].anchor), qPrintable(labels[a].text));
                    // Texto completo dentro de su lugar (sin "…") y dentro de la vista
                    const QRectF rect = labels[a].text_rect;
                    const QRectF needed = metrics.boundingRect(rect, Qt::TextWordWrap, labels[a].text);
                    QVERIFY2(needed.width() <= rect.width() + 0.5 && needed.height() <= rect.height() + 0.5,
                             qPrintable(QString("%1 (%2 px)").arg(labels[a].text).arg(size.width())));
                    QVERIFY2(view.contains(rect), qPrintable(labels[a].text));
                    for (std::size_t b = a + 1; b < labels.size(); ++b) {
                        const QRectF other = labels[b].text_rect.adjusted(0.5, 0.5, -0.5, -0.5);
                        QVERIFY2(!rect.adjusted(0.5, 0.5, -0.5, -0.5).intersects(other),
                                 qPrintable(labels[a].text + " / " + labels[b].text));
                        QVERIFY2(!scara_explode::segmentsCross(labels[a].at, labels[a].anchor,
                                                               labels[b].at, labels[b].anchor),
                                 qPrintable(labels[a].text + " / " + labels[b].text));
                    }
                }
                vbutton("◀ Vista general")->click();
            }
        }
        window_->resize(1366, 690);
        QApplication::processEvents();
        QStringList texts;
        openGroup("base");
        for (const auto& label : viewer()->placed_labels()) texts << label.text;
        QVERIFY2(texts.contains("Tornillo M4 × 60  ×4"), qPrintable(texts.join(" | ")));
        QVERIFY(!texts.join("|").contains(" de 4)"));
    }

    // Elegir en la lista o con clic en 3D resalta la pieza y muestra su
    // descripción; clic en vacío deselecciona; arrastrar gira sin elegir;
    // doble clic vuelve a encuadrar
    void explorePickFromListAndView() {
        SKIP_WITHOUT_MESHES();
        goExplore();
        vbutton("Explorar")->click();
        openGroup("link1");
        const int motor = partIndex("arm1_stepper_nema_17_20mm_shaft_1");
        QVERIFY(motor >= 0);

        // En la lista
        auto* list = virtualSection()->findChild<QListWidget*>("partsList");
        bool found = false;
        for (int row = 0; row < list->count(); ++row) {
            if (list->item(row)->text().trimmed() == "Motor de J2 (NEMA 17)") {
                list->setCurrentRow(row);
                found = true;
            }
        }
        auto* info = virtualSection()->findChild<QFrame*>("partInfo");
        QVERIFY(info);
        QVERIFY(info->isVisibleTo(virtualSection()));   // con algo elegido, se ve
        QVERIFY(found);
        QCOMPARE(viewer()->selected_parts(), std::vector<std::size_t>{std::size_t(motor)});
        QCOMPARE(vlabel("partName")->text(), QString("Motor de J2 (NEMA 17)"));
        QVERIFY(virtualSection()->findChildren<QLabel*>().size() > 0);
        bool description = false;
        for (auto* label : virtualSection()->findChildren<QLabel*>())
            if (label->text() == catalog().parts[motor].description) description = true;
        QVERIFY(description);

        // Clic en vacío: nada elegido
        QTest::mouseClick(viewer(), Qt::LeftButton, {}, QPoint(4, 4));
        QVERIFY(viewer()->selected_parts().empty());
        QVERIFY(list->selectedItems().isEmpty());
        QVERIFY(!info->isVisibleTo(virtualSection()));  // sin nada elegido no ocupa lugar

        // Clic en 3D sobre la pieza: se elige la pieza visible más cercana
        const QPoint point = screenPointOf(motor);
        const int expected = viewer()->pick_at(point);
        QVERIFY(expected >= 0);
        QCOMPARE(catalog().parts[expected].group, QString("link1"));
        QTest::mouseClick(viewer(), Qt::LeftButton, {}, point);
        const auto selected = viewer()->selected_parts();
        QVERIFY(std::find(selected.begin(), selected.end(), std::size_t(expected)) != selected.end());
        QCOMPARE(explore()->selectedItem(), scara_explode::labelOf(explore()->items(), expected));

        // Arrastrar gira la cámara y no cambia la selección
        const double angle = viewer()->camera().angle_h;
        drag(viewer(), point, point + QPoint(60, 0));
        QVERIFY(viewer()->camera().angle_h != angle);
        QCOMPARE(viewer()->selected_parts(), selected);

        // Doble clic: vuelve al giro por defecto y encuadra
        wheel(viewer(), 120);
        QTest::mouseDClick(viewer(), Qt::LeftButton, {}, QPoint(4, 4));
        const auto camera = viewer()->camera();
        QCOMPARE(camera.angle_h, 35.0);
        QCOMPARE(camera.angle_v, 62.0);
        const double aspect = double(viewer()->width()) / viewer()->height();
        const auto framed = scara_explode::frameBox(
            scara_explode::sceneBox(catalog(), scara_explode::sharedLocalBoxes(), viewer()->explode_scene()),
            35.0, 62.0, aspect, viewer()->explode_width_fraction());
        QVERIFY(std::abs(camera.ortho - framed.ortho) < 1e-6);
    }

    // La animación del deslizador termina en el factor pedido (0 % y 100 %)
    void exploreSliderAnimatesToTarget() {
        SKIP_WITHOUT_MESHES();
        goExplore();
        vbutton("Explorar")->click();
        explore()->setFactorPercent(0);
        explore()->finishAnimation();
        QCOMPARE(viewer()->explode_scene().factor, 0.0);
        explore()->setFactorPercent(100);
        QVERIFY(viewer()->explode_scene().factor < 1.0);          // empieza a separarse
        QTRY_COMPARE_WITH_TIMEOUT(viewer()->explode_scene().factor, 1.0, 3000);
        QVERIFY(viewer()->explode_scene().general());
    }
};

QTEST_MAIN(MainWindowTest)
#include "test_main_window.moc"
