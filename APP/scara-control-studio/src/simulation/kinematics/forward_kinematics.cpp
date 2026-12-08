#define _USE_MATH_DEFINES
#include <cmath>
#include "forward_kinematics.h"

ForwardKinematics::ForwardKinematics(double link1_length, double link2_length)
    : link1_length_(link1_length), link2_length_(link2_length) {}

std::tuple<double, double, double> ForwardKinematics::calculate(double theta1, double theta2, double z) const {
    double t1 = theta1 * M_PI / 180.0; // Convertir a radianes
    double t2 = theta2 * M_PI / 180.0;

    // θ2 local con offset: 90°=perpendicular arriba, 0°=derecha, 180°=izquierda
    double t2_absolute = t1 + (t2 - M_PI/2.0);
    
    double x = link1_length_ * std::cos(t1) + link2_length_ * std::cos(t2_absolute);
    double y = link1_length_ * std::sin(t1) + link2_length_ * std::sin(t2_absolute);

    return std::make_tuple(x, y, z);
}

std::tuple<double, double, double> ForwardKinematics::calculateJogTarget(double current_theta1, double current_theta2, double current_z,
                                                                        double dx, double dy, double dz) const {
    // Calcular posición cartesiana actual
    auto [current_x, current_y, current_z_calc] = calculate(current_theta1, current_theta2, current_z);
    
    // Calcular posición objetivo sumando deltas
    double target_x = current_x + dx;
    double target_y = current_y + dy;
    double target_z = current_z + dz;
    
    return std::make_tuple(target_x, target_y, target_z);
}