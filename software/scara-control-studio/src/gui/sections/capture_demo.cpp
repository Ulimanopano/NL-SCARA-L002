#include "capture_demo.h"
#include <QDoubleSpinBox>
#include <QComboBox>
#include <QPushButton>
#include <QTabWidget>
#include <QTimer>
#include <memory>
#include "control_section.h"
#include "explore_panel.h"
#include "../widgets/main_window.h"
#include "../../app/motion_tools.h"
#include "../../app/robot_session.h"
#include "../../simulation/simulation_controller.h"
#include "../../simulation/visualization/scara_parts.h"

namespace capture_demo {

namespace {
    const QStringList kGroups = {"base", "z", "link1", "link2"};

    void selectTab(ControlSection* section, const QString& name) {
        auto* tabs = section->findChild<QTabWidget*>("controlTabs");
        for (int i = 0; tabs && i < tabs->count(); ++i)
            if (tabs->tabText(i) == name) tabs->setCurrentIndex(i);
    }

    // Tres movimientos seguidos para que se vean el rastro y el destino.
    // En "Físico-virtual" sin robot: solo se anima el 3D, no se envía nada.
    void runTrail(ControlSection* section) {
        RobotSession* session = section->session();
        MotionTools* mover = section->mover();
        session->simulation()->set_speed_multiplier(4.0);
        auto step = std::make_shared<int>(0);
        auto next = [session, mover, step]() {
            if (session->isMoving()) return;
            const scara::CartPos p = session->toolPosition();
            switch ((*step)++) {
                case 0: mover->goToJoints({130.0, 250.0, 140.0}, MotionTools::Move::Joint, 1000.0); break;
                case 1: mover->goToCartesian({p.x + 60.0, p.y + 40.0, 120.0}, MotionTools::Move::Linear, 1000.0); break;
                case 2: mover->goToCartesian({p.x - 30.0, p.y + 55.0, 120.0}, MotionTools::Move::Linear, 1000.0); break;
                default: break;
            }
        };
        QObject::connect(session->simulation(), &SimulationController::simulation_finished, section, next);
        // Se empieza cuando la ventana ya cargó el modelo 3D
        QTimer::singleShot(1500, section, next);
    }
}

QStringList scenes() {
    QStringList all = {"explorar-general-0", "explorar-general-100", "explorar-pieza",
                       "mover-rastro", "mover-rechazo"};
    for (const QString& group : kGroups) all << "explorar-" + group + "-100";
    return all;
}

bool run(MainWindow& window, const QString& scene) {
    if (!scenes().contains(scene)) return false;

    if (scene.startsWith("explorar-")) {
        // Explorar vive en "Solo virtual"
        window.showSection(MainWindow::Section::Simulated);
        ControlSection* section = window.simView();
        section->showExplore(true);
        ExplorePanel* explore = section->explore();
        const QStringList parts = scene.split('-');   // explorar, grupo, %
        if (scene == "explorar-pieza") {
            explore->showGroup("link1");
            explore->setFactorPercent(100);
            const auto& catalog = scara_parts::sharedModel().catalog;
            for (std::size_t i = 0; i < catalog.parts.size(); ++i)
                if (catalog.parts[i].id == "arm1_stepper_nema_17_20mm_shaft_1")
                    explore->selectPart(static_cast<int>(i));
        } else {
            if (parts[1] != "general") explore->showGroup(parts[1]);
            explore->setFactorPercent(parts[2].toInt());
        }
        return true;
    }

    // Mover: en "Físico-virtual" sin robot (anima el robot virtual)
    window.showSection(MainWindow::Section::Control);
    ControlSection* section = window.controlView();
    if (scene == "mover-rastro") {
        selectTab(section, ControlSection::kGoToTab);
        runTrail(section);
        return true;
    }

    // mover-rechazo: un destino fuera de límites en "Ir a"
    selectTab(section, ControlSection::kGoToTab);
    auto* page = section->findChild<QWidget*>("goToPage");
    const auto values = page ? page->findChildren<QDoubleSpinBox*>() : QList<QDoubleSpinBox*>();
    if (values.size() >= 3) {
        values[0]->setValue(200.0);   // J1 pasa su límite
        values[1]->setValue(250.0);
        values[2]->setValue(120.0);
    }
    for (auto* button : section->findChildren<QPushButton*>())
        if (button->text() == "▶ Ir") button->click();
    return true;
}

} // namespace capture_demo
