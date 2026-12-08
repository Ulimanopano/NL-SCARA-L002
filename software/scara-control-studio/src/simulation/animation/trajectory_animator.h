#pragma once
#include "../../control/trajectory/trajectory.h"
#include <QObject>
#include <QTimer>
#include <memory>

class TrajectoryAnimator : public QObject {
    Q_OBJECT
    
public:
    explicit TrajectoryAnimator(QObject* parent = nullptr);
    ~TrajectoryAnimator();
    
    // Control de reproducción
    void set_trajectory(std::shared_ptr<Trajectory> trajectory);
    void play();
    void pause();
    void stop();
    void reset();
    
    // Control de velocidad
    void set_speed_multiplier(double multiplier) { speed_multiplier_ = multiplier; }
    double get_speed_multiplier() const { return speed_multiplier_; }
    
    // Estado
    bool is_playing() const { return is_playing_; }
    bool is_paused() const { return is_paused_; }
    double get_current_time() const { return current_time_; }
    double get_progress() const; // 0.0 - 1.0
    
signals:
    void position_updated(double theta1, double theta2, double z, bool laser_on);
    void animation_started();
    void animation_paused();
    void animation_stopped();
    void animation_finished();
    void progress_changed(double progress);
    
private slots:
    void update_animation();
    
private:
    std::shared_ptr<Trajectory> trajectory_;
    QTimer* timer_;
    
    double current_time_;
    double speed_multiplier_;
    bool is_playing_;
    bool is_paused_;
    
    static constexpr int UPDATE_INTERVAL_MS = 16; // ~60 FPS
};