#pragma once

#include <QWidget>
#include "../panels/connection_widget.h"
#include "../../cam/core/toolpath.h"
#include "../../motion/robot_spec.h"

class ControlPanel;
class ExplorePanel;
class QButtonGroup;
class QStackedWidget;
class GoToPointsWidget;
class RobotSession;
class MotionTools;
class VisualizationWidget;
class Visualizer3D;

/**
 * @brief Una sección de control: posición, JOG, Máquina, 3D y CAM de una sesión.
 *
 * Todo lo que muestra sale de la sesión; los botones llaman a la sesión.
 * El 3D sigue el MPos reportado cuando hay posición real (RealPoseFollower)
 * y, sin conexión, lo mueve la simulación de la sesión.
 */
class ControlSection : public QWidget {
    Q_OBJECT

public:
    // Physical: robot físico (Serial/WiFi). Simulated: FluidNC simulado, sin
    // puertos; su CAM ejecuta en el simulador.
    enum class Kind { Physical, Simulated };

    ControlSection(RobotSession* session, const scara::RobotSpec& spec,
                   const ConnectionWidget::Defaults& connection_defaults,
                   QWidget* parent = nullptr, Kind kind = Kind::Physical);

    Kind kind() const { return kind_; }
    // Nombre de la pestaña con "Ir a" y Puntos
    static const char* const kGoToTab;
    // Recibe un trabajo de "Físico-virtual" (solo Simulated)
    void adoptToolpath(const Toolpath& toolpath);

    RobotSession* session() const { return session_; }
    ControlPanel* controlPanel() const { return control_panel_; }
    VisualizationWidget* visualization() const { return visualization_; }
    Visualizer3D* visualizer() const { return visualizer_; }
    // "Ir a", Puntos y rastro de esta sección
    MotionTools* mover() const { return mover_; }

    // Solo Simulated: Mover (false) o Explorar (true, vista explosionada
    // educativa). Explorar no cambia la posición ni detiene un movimiento.
    ExplorePanel* explore() const { return explore_; }
    void showExplore(bool explore);
    bool exploring() const { return exploring_; }

    // Vuelve a mostrar todo desde la sesión
    void refresh();

signals:
    void sendToVirtualRequested(const Toolpath& toolpath);   // Physical
    void simSpeedChanged(double scale);                      // Simulated
    void simRestartRequested();                              // Simulated
    void simBoardChanged(const QString& file);               // Simulated
    void simEstopToggled(bool pressed);                      // Simulated

private:
    void showPosition();
    void showMotion();
    void showConnection(bool connected);
    void showIndicators();
    void showTrail();
    void showTarget();

    Kind kind_;
    RobotSession* session_;
    ControlPanel* control_panel_ = nullptr;
    VisualizationWidget* visualization_ = nullptr;
    Visualizer3D* visualizer_ = nullptr;
    MotionTools* mover_ = nullptr;
    GoToPointsWidget* goto_ = nullptr;
    QWidget* trail_bar_ = nullptr;
    // Explorar (solo Simulated)
    ExplorePanel* explore_ = nullptr;
    QStackedWidget* modes_ = nullptr;
    QButtonGroup* modes_group_ = nullptr;
    bool exploring_ = false;
};
