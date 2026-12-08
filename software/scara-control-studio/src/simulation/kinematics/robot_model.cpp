#include "robot_model.h"

RobotModel::RobotModel(ForwardKinematics* fk, InverseKinematics* ik, double link1_length, double link2_length)
    : link1_length_(link1_length), link2_length_(link2_length), fk_(fk), ik_(ik) {
    // No crear instancias propias, usar las compartidas
}