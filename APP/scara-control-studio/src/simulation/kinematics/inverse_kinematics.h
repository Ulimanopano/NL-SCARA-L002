#pragma once
#include <vector>
#include <optional>

/**
 * @brief Solución de cinemática inversa
 */
struct IKSolution {
    double theta1;      // Ángulo articulación 1 (grados)
    double theta2;      // Ángulo articulación 2 (grados)
    double z;           // Posición Z (mm)
    bool elbow_up;      // true = codo arriba, false = codo abajo
};

/**
 * @brief Cinemática inversa para brazo SCARA
 * 
 * Calcula los ángulos articulares necesarios para alcanzar
 * una posición cartesiana dada (x, y, z).
 */
class InverseKinematics {
public:
    InverseKinematics(double link1_length, double link2_length);
    
    /**
     * @brief Calcula ángulos para posición cartesiana
     * @param x Coordenada X (mm)
     * @param y Coordenada Y (mm) 
     * @param z Coordenada Z (mm)
     * @return Vector de soluciones (máximo 2: codo arriba/abajo)
     */
    std::vector<IKSolution> calculate(double x, double y, double z) const;
    
    /**
     * @brief Verifica si una posición es alcanzable
     * @param x Coordenada X (mm)
     * @param y Coordenada Y (mm)
     * @return true si la posición está dentro del workspace
     */
    bool is_reachable(double x, double y) const;
    
private:
    double link1_length_;   // Longitud del primer link (mm)
    double link2_length_;   // Longitud del segundo link (mm)
};