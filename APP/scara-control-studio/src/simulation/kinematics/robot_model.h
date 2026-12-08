#pragma once
#include "forward_kinematics.h"
#include "inverse_kinematics.h"
#include <memory>

class RobotModel {
public:
    // Constructor que recibe las instancias compartidas
    RobotModel(ForwardKinematics* fk, InverseKinematics* ik, double link1_length, double link2_length);
    
    // Acceso a cinemáticas (referencias a las instancias compartidas)
    const ForwardKinematics& get_forward_kinematics() const { return *fk_; }
    const InverseKinematics& get_inverse_kinematics() const { return *ik_; }
    
    // Parámetros del robot
    double get_link1_length() const { return link1_length_; }
    double get_link2_length() const { return link2_length_; }
    double get_workspace_radius() const { return link1_length_ + link2_length_; }
    
private:
    double link1_length_;
    double link2_length_;
    ForwardKinematics* fk_;  // Puntero a instancia compartida
    InverseKinematics* ik_;  // Puntero a instancia compartida
};