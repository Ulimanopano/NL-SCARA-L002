#pragma once
#include <tuple>

class ForwardKinematics {
public:
    ForwardKinematics(double link1_length, double link2_length);
    
    // Convierte ángulos → posición cartesiana
    std::tuple<double, double, double> calculate(double theta1, double theta2, double z) const;
    
    // JOG cartesiano: calcula nueva posición desde ángulos actuales + deltas
    std::tuple<double, double, double> calculateJogTarget(double current_theta1, double current_theta2, double current_z,
                                                         double dx, double dy, double dz) const;
    
private:
    double link1_length_;
    double link2_length_;
};