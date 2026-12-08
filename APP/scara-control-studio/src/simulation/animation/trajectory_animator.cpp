#include "trajectory_animator.h"
#include <QDebug>

TrajectoryAnimator::TrajectoryAnimator(QObject* parent)
    : QObject(parent), current_time_(0.0), speed_multiplier_(1.0),
      is_playing_(false), is_paused_(false) {
    
    timer_ = new QTimer(this);
    timer_->setInterval(UPDATE_INTERVAL_MS);
    connect(timer_, &QTimer::timeout, this, &TrajectoryAnimator::update_animation);
}

TrajectoryAnimator::~TrajectoryAnimator() {
    stop();
}

void TrajectoryAnimator::set_trajectory(std::shared_ptr<Trajectory> trajectory) {
    qDebug() << "TrajectoryAnimator::set_trajectory called";
    
    bool was_playing = is_playing_;
    stop();
    
    trajectory_ = trajectory;
    current_time_ = 0.0;
    
    if (trajectory_) {
        qDebug() << "Trajectory set with" << trajectory_->size() << "points, duration:" << trajectory_->get_total_time() << "seconds";
    } else {
        qDebug() << "Trajectory set to null";
    }
    
    if (was_playing && trajectory_ && !trajectory_->empty()) {
        qDebug() << "Auto-resuming playback";
        play();
    }
}

void TrajectoryAnimator::play() {
    qDebug() << "TrajectoryAnimator::play called";
    
    if (!trajectory_ || trajectory_->empty()) {
        qDebug() << "Cannot play - trajectory:" << (trajectory_ ? "exists but empty" : "null");
        return;
    }
    
    qDebug() << "Starting animation - trajectory has" << trajectory_->size() << "points, duration:" << trajectory_->get_total_time();
    
    is_playing_ = true;
    is_paused_ = false;
    timer_->start();
    
    qDebug() << "Timer started with interval:" << timer_->interval() << "ms";
    emit animation_started();
}

void TrajectoryAnimator::pause() {
    if (!is_playing_) return;
    
    is_paused_ = true;
    timer_->stop();
    
    emit animation_paused();
}

void TrajectoryAnimator::stop() {
    if (!is_playing_ && !is_paused_) return;
    
    is_playing_ = false;
    is_paused_ = false;
    timer_->stop();
    current_time_ = 0.0;
    
    emit animation_stopped();
}

void TrajectoryAnimator::reset() {
    stop();
    current_time_ = 0.0;
}

double TrajectoryAnimator::get_progress() const {
    if (!trajectory_ || trajectory_->empty()) {
        return 0.0;
    }
    
    double total_time = trajectory_->get_total_time();
    if (total_time <= 0.0) {
        return 0.0;
    }
    
    return std::min(1.0, current_time_ / total_time);
}

void TrajectoryAnimator::update_animation() {
    if (!trajectory_ || trajectory_->empty()) {
        qDebug() << "update_animation: No trajectory, stopping";
        stop();
        return;
    }
    
    // Avanzar tiempo
    double dt = UPDATE_INTERVAL_MS / 1000.0; // Convertir a segundos
    current_time_ += dt * speed_multiplier_;
    
    // Verificar si terminó
    double total_time = trajectory_->get_total_time();
    if (current_time_ >= total_time) {
        current_time_ = total_time;
        
        qDebug() << "Animation finished at time:" << current_time_;
        
        // Emitir posición final
        auto final_point = trajectory_->interpolate_at_time(current_time_);
        emit position_updated(final_point.theta1, final_point.theta2, 
                            final_point.z, final_point.laser_on);
        
        stop();
        emit animation_finished();
        return;
    }
    
    // Interpolar posición actual
    auto current_point = trajectory_->interpolate_at_time(current_time_);
    
    // Emitir nueva posición
    emit position_updated(current_point.theta1, current_point.theta2, 
                         current_point.z, current_point.laser_on);
    
    // Emitir progreso
    emit progress_changed(get_progress());
    
    // Log cada segundo aproximadamente
    static int log_counter = 0;
    if (++log_counter % 60 == 0) {
        qDebug() << "Animation progress:" << (get_progress() * 100.0) << "% - time:" << current_time_ << "/" << total_time;
    }
}