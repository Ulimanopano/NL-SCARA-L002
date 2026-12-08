#pragma once
#include "kinematics/robot_model.h"
#include "animation/trajectory_animator.h"
#include "visualization/visualizer_3d.h"
#include "trajectory/simulation_trajectory.h"
#include <QObject>
#include <memory>

// Forward declarations
class ToolPath;

/**
 * @brief Controlador principal de simulación SCARA
 * 
 * Maneja la simulación completa del brazo robótico incluyendo:
 * - Cinemática directa e inversa
 * - Animación de trayectorias
 * - Visualización 3D
 */
class SimulationController : public QObject {
    Q_OBJECT
    
public:
    explicit SimulationController(QObject* parent = nullptr);
    ~SimulationController();
    
    // === CONFIGURACIÓN ===
    void initialize(double link1_length, double link2_length, ForwardKinematics* fk, InverseKinematics* ik);
    void set_visualizer(Visualizer3D* visualizer);
    
    // === CARGA DE TRAYECTORIAS ===
    bool load_toolpath(const ToolPath& toolpath);
    bool load_gcode_file(const QString& filename);
    bool loadTrajectory(std::shared_ptr<Simulation::Trajectory> trajectory);
    void create_point_to_point(double x1, double y1, double z1,
                               double x2, double y2, double z2,
                               bool laser_on = false);

    // === CONTROL DE REPRODUCCIÓN ===
    void play();
    void pause();
    void resume();   // continúa donde se pausó
    void stop();
    void reset();
    
    // === CONFIGURACIÓN DE VELOCIDAD ===
    void set_speed_multiplier(double multiplier);
    double get_speed_multiplier() const;
    
    // === ESTADO ===
    bool is_playing() const;
    bool is_paused() const;
    double get_progress() const;
    bool has_trajectory() const;
    
signals:
    void simulation_started();
    void simulation_paused();
    void simulation_stopped();
    void simulation_finished();
    void progress_changed(double progress);
    void error_occurred(const QString& error);
    void position_updated(double theta1, double theta2, double z, bool laser_on);
    
private slots:
    void on_position_updated(double theta1, double theta2, double z, bool laser_on);
    void on_animation_finished();
    
private:
    // === COMPONENTES PRINCIPALES ===
    std::shared_ptr<RobotModel> robot_model_;           // Modelo cinemático
    std::unique_ptr<TrajectoryAnimator> animator_;      // Animador de trayectorias
    Visualizer3D* visualizer_;                          // Visualizador 3D

    // === DATOS ===
    std::shared_ptr<Simulation::Trajectory> current_trajectory_;  // Trayectoria actual
    double link1_length_;                               // Longitud link 1
    double link2_length_;                               // Longitud link 2

    // === MÉTODOS INTERNOS ===
    void connect_signals();
    std::shared_ptr<Trajectory> convertToAnimatorTrajectory(
        std::shared_ptr<Simulation::Trajectory> sim_trajectory);
};