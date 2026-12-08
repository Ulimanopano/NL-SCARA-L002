#include "simulation_controller.h"
#include "../control/trajectory/trajectory.h"
#include "../control/trajectory/trajectory_point.h"
#include <QDebug>
#include <QFile>
#include <QTextStream>
#include <QTimer>
#include <cmath>

// ============================================================================
// CONSTRUCTOR Y DESTRUCTOR
// ============================================================================

SimulationController::SimulationController(QObject* parent)
    : QObject(parent), visualizer_(nullptr),
      link1_length_(228.0), link2_length_(136.5) {
}

SimulationController::~SimulationController() {
    // Los unique_ptr se limpian automáticamente
}

// ============================================================================
// CONFIGURACIÓN
// ============================================================================

void SimulationController::initialize(double link1_length, double link2_length, ForwardKinematics* fk, InverseKinematics* ik) {
    // Guardar parámetros del robot
    link1_length_ = link1_length;
    link2_length_ = link2_length;
    
    // Crear modelo del robot con instancias compartidas
    robot_model_ = std::make_shared<RobotModel>(fk, ik, link1_length, link2_length);

    // Crear animador
    animator_ = std::make_unique<TrajectoryAnimator>(this);

    connect_signals();
}

void SimulationController::set_visualizer(Visualizer3D* visualizer) {
    visualizer_ = visualizer;
    
    if (visualizer_ && robot_model_) {
        visualizer_->set_robot_parameters(
            robot_model_->get_link1_length(),
            robot_model_->get_link2_length()
        );
    }
}

// ============================================================================
// CARGA DE TRAYECTORIAS
// ============================================================================

bool SimulationController::load_toolpath(const ToolPath& toolpath) {
    // TODO: Implementar conversión de ToolPath a Trajectory usando el nuevo sistema
    emit error_occurred("Carga de toolpath no implementada en el nuevo sistema");
    return false;
}

bool SimulationController::load_gcode_file(const QString& filename) {
    // TODO: Implementar carga de G-code usando el nuevo sistema
    emit error_occurred("Carga de G-code no implementada en el nuevo sistema");
    return false;
}

bool SimulationController::loadTrajectory(std::shared_ptr<Simulation::Trajectory> trajectory) {
    qDebug() << "SimulationController::loadTrajectory called";
    
    if (!trajectory || trajectory->empty()) {
        qDebug() << "Trajectory is null or empty";
        emit error_occurred("Trayectoria vacía o inválida");
        return false;
    }

    qDebug() << "Loading trajectory with" << trajectory->size() << "points";
    current_trajectory_ = trajectory;

    if (animator_) {
        qDebug() << "Setting trajectory in animator";
        // TODO: Necesitamos adaptar el animator para usar Simulation::Trajectory
        // animator_->set_trajectory(current_trajectory_);
    } else {
        qDebug() << "ERROR: Animator is null!";
        emit error_occurred("Animator no inicializado");
        return false;
    }

    qDebug() << "Trajectory loaded successfully";
    return true;
}

void SimulationController::create_point_to_point(double x1, double y1, double z1,
                                                double x2, double y2, double z2,
                                                bool laser_on) {
    // TODO: Implementar trayectoria punto a punto usando el nuevo sistema
    emit error_occurred("Trayectoria punto a punto no implementada en el nuevo sistema");
}

void SimulationController::play() {
    qDebug() << "SimulationController::play called";
    
    if (!has_trajectory()) {
        qDebug() << "Cannot play - no trajectory loaded";
        emit error_occurred("No hay trayectoria cargada");
        return;
    }
    
    // Mostrar trayectoria en visualizador
    if (visualizer_ && current_trajectory_) {
        visualizer_->clear_trajectory();

        // Conectar puntos consecutivos con líneas continuas
        for (size_t i = 0; i < current_trajectory_->points.size() - 1; ++i) {
            const auto& start_point = current_trajectory_->points[i];
            const auto& end_point = current_trajectory_->points[i + 1];

            visualizer_->add_trajectory_line(
                QVector3D(start_point.x, start_point.y, start_point.z),
                QVector3D(end_point.x, end_point.y, end_point.z),
                end_point.laser_on,  // El estado del láser describe el movimiento que llega a end_point, no el que sale de start_point
                end_point.laser_power
            );
        }
    }
    
    // Usar solo TrajectoryAnimator
    if (animator_) {
        // Convertir Simulation::Trajectory a Trajectory para animator
        auto trajectory = convertToAnimatorTrajectory(current_trajectory_);
        animator_->set_trajectory(trajectory);
        animator_->play();
    } else {
        emit error_occurred("Animator no disponible");
    }
}

void SimulationController::pause() {
    if (animator_) {
        animator_->pause();
    }
}

void SimulationController::resume() {
    if (animator_ && animator_->is_paused()) {
        animator_->play();
    }
}

void SimulationController::stop() {
    if (animator_) {
        animator_->stop();
    }
}

std::shared_ptr<Trajectory> SimulationController::convertToAnimatorTrajectory(
    std::shared_ptr<Simulation::Trajectory> sim_trajectory) {
    
    auto trajectory = std::make_shared<Trajectory>();
    
    for (const auto& point : sim_trajectory->points) {
        // Un punto sin solución de cinemática inversa no se puede dibujar
        if (!point.has_angles) continue;

        TrajectoryPoint traj_point;
        traj_point.theta1 = point.theta1;  // ya vienen en marco físico
        traj_point.theta2 = point.theta2;
        
        traj_point.z = point.z;
        traj_point.laser_on = point.laser_on;
        traj_point.time = point.t;
        
        trajectory->addPoint(traj_point);
    }
    
    return trajectory;
}

void SimulationController::reset() {
    if (animator_) {
        animator_->reset();
    }
}

void SimulationController::set_speed_multiplier(double multiplier) {
    if (animator_) {
        animator_->set_speed_multiplier(multiplier);
    }
}

double SimulationController::get_speed_multiplier() const {
    return animator_ ? animator_->get_speed_multiplier() : 1.0;
}

bool SimulationController::is_playing() const {
    return animator_ ? animator_->is_playing() : false;
}

bool SimulationController::is_paused() const {
    return animator_ ? animator_->is_paused() : false;
}

double SimulationController::get_progress() const {
    return animator_ ? animator_->get_progress() : 0.0;
}

bool SimulationController::has_trajectory() const {
    return current_trajectory_ && !current_trajectory_->empty();
}

void SimulationController::on_position_updated(double theta1, double theta2, double z, bool laser_on) {
    if (visualizer_) {
        visualizer_->update_robot_pose(theta1, theta2, z, laser_on);
    }

    // Emit signal for external listeners (like MainWindow for JOG tracking)
    emit position_updated(theta1, theta2, z, laser_on);
}

void SimulationController::on_animation_finished() {
    emit simulation_finished();
}

void SimulationController::connect_signals() {
    if (animator_) {
        connect(animator_.get(), &TrajectoryAnimator::position_updated,
                this, &SimulationController::on_position_updated);

        connect(animator_.get(), &TrajectoryAnimator::animation_started,
                this, &SimulationController::simulation_started);

        connect(animator_.get(), &TrajectoryAnimator::animation_paused,
                this, &SimulationController::simulation_paused);

        connect(animator_.get(), &TrajectoryAnimator::animation_stopped,
                this, &SimulationController::simulation_stopped);

        connect(animator_.get(), &TrajectoryAnimator::animation_finished,
                this, &SimulationController::on_animation_finished);

        connect(animator_.get(), &TrajectoryAnimator::progress_changed,
                this, &SimulationController::progress_changed);
    }
}
