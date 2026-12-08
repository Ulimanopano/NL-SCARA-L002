#define _USE_MATH_DEFINES
#include <cmath>
#include "inverse_kinematics.h"
#include <algorithm>

// ============================================================================
// CONSTRUCTOR
// ============================================================================

InverseKinematics::InverseKinematics(double link1_length, double link2_length)
    : link1_length_(link1_length), link2_length_(link2_length) {}

// ============================================================================
// CINEMÁTICA INVERSA SCARA
// ============================================================================

std::vector<IKSolution> InverseKinematics::calculate(double x, double y, double z) const {
    std::vector<IKSolution> solutions;

    // Calcular distancia radial al punto objetivo
    double r = std::sqrt(x*x + y*y);
    double max_reach = link1_length_ + link2_length_;
    double min_reach = std::abs(link1_length_ - link2_length_);
    
    // Margen para el redondeo: un punto justo en el borde (brazo extendido)
    // no debe rechazarse porque r salga 364.50000000001
    constexpr double kReachTolerance = 1e-6;

    // Verificar si el punto está dentro del workspace
    if (r > max_reach + kReachTolerance || r < min_reach - kReachTolerance || r < 1e-6) {
        return solutions; // Vacío - no alcanzable
    }
    
    // Ley de cosenos para calcular θ2
    double cos_theta2 = (r*r - link1_length_*link1_length_ - link2_length_*link2_length_) / 
                        (2.0 * link1_length_ * link2_length_);
    
    // En el borde el redondeo puede sacarlo apenas de [-1, 1]
    cos_theta2 = std::clamp(cos_theta2, -1.0, 1.0);
    
    // Calcular las dos soluciones posibles para θ2
    double theta2_rad_pos = std::acos(cos_theta2);   // Codo abajo
    double theta2_rad_neg = -std::acos(cos_theta2);  // Codo arriba
    
    // Generar ambas soluciones
    for (int i = 0; i < 2; ++i) {
        double theta2_rad = (i == 0) ? theta2_rad_pos : theta2_rad_neg;
        
        // Calcular θ1 usando fórmula estándar SCARA
        double k1 = link1_length_ + link2_length_ * std::cos(theta2_rad);
        double k2 = link2_length_ * std::sin(theta2_rad);
        double theta1_rad = std::atan2(y, x) - std::atan2(k2, k1);
        
        // Convertir a grados y ajustar θ2 para convención local
        // (90° = perpendicular hacia arriba)
        // La resta de dos atan2 puede salirse de (-180, 180]: sin normalizar, una
        // pose válida como θ1 = 171° salía como -189° y se rechazaba por límites
        double theta1_deg = std::remainder(theta1_rad * 180.0 / M_PI, 360.0);
        double theta2_deg = theta2_rad * 180.0 / M_PI + 90.0;
        
        solutions.push_back({
            theta1_deg,
            theta2_deg,
            z,
            i == 1  // true = codo arriba, false = codo abajo
        });
    }
    
    return solutions;
}

// ============================================================================
// VERIFICACIÓN DE ALCANCE
// ============================================================================

bool InverseKinematics::is_reachable(double x, double y) const {
    double r = std::sqrt(x*x + y*y);
    double max_reach = link1_length_ + link2_length_;
    double min_reach = std::abs(link1_length_ - link2_length_);
    return r <= max_reach && r >= min_reach;
}