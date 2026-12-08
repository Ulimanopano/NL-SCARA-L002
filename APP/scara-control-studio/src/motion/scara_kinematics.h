#pragma once
#include "robot_spec.h"
#include "../simulation/kinematics/forward_kinematics.h"
#include "../simulation/kinematics/inverse_kinematics.h"
#include <string>
#include <vector>

namespace scara {

/** Hacia qué lado dobla el codo respecto al brazo extendido. */
enum class Elbow { Negative, Straight, Positive };

struct IkCandidate {
    JointPos q;
    Elbow elbow;
};

struct IkResult {
    std::vector<IkCandidate> candidates;  // solo soluciones dentro de límites
    std::string error;                    // motivo cuando no hay ninguna
};

/** Cinemática en el marco físico del robot, respetando sus límites articulares. */
class ScaraKinematics {
public:
    explicit ScaraKinematics(const RobotSpec& spec);

    const RobotSpec& spec() const { return spec_; }

    CartPos forward(const JointPos& q) const;
    IkResult inverse(const CartPos& p) const;
    Elbow elbowOf(const JointPos& q) const;

    /** Cadena vacía si q está dentro de límites (con `tolerance` de margen). */
    std::string checkLimits(const JointPos& q, double tolerance = 1e-6) const;

    /** Recorta q a los límites. */
    JointPos clamp(const JointPos& q) const;

private:
    RobotSpec spec_;
    ForwardKinematics fk_;
    InverseKinematics ik_;
};

} // namespace scara
