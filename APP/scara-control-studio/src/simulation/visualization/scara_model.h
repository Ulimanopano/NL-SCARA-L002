#pragma once
// Modelo 3D del SCARA: posición de cada cuerpo y lectura de STL binario.
// C++ puro (sin Qt ni OpenGL) para poder probarlo aparte. Las piezas y sus
// mallas se leen en scara_parts (assets/models/scara/parts).
//
// Las mallas vienen del ensamblaje de SolidWorks (mm, Z arriba, origen en el
// eje J1 al pie de la base) en la pose de dibujo: brazo extendido hacia +X.
// En el marco de la app esa dirección es θ1 = 90° (matemático).

#include <array>
#include <cstddef>
#include <vector>

namespace scara_model {

struct Triangle {
    float normal[3];
    float v[3][3];
};

enum class Body { Base, Column, Arm1, Arm2 };
enum class Material { Printed, Metal, Motor, Belt, Electronics };

constexpr std::array<Body, 4> kBodies{Body::Base, Body::Column, Body::Arm1, Body::Arm2};
constexpr std::array<Material, 5> kMaterials{Material::Printed, Material::Metal,
    Material::Motor, Material::Belt, Material::Electronics};

// Medidas tomadas del CAD (mm)
constexpr double kLink1Mm = 228.0;          // J1 -> J2
constexpr double kLink2Mm = 136.5;          // J2 -> herramienta
// Lo que sube el carro desde la pose de dibujo hasta tocar el limit switch de Z
constexpr double kZSwitchTravelMm = 98.15;
// Cara inferior del brazo 2 en la pose de dibujo (de ahí sale el rayo láser)
constexpr double kArm2UndersideMm = 190.3;

// Un vértice de la malla queda en: Rz(yaw) * v + (x, y, z)
struct Pose {
    double yaw_deg;
    double x, y, z;
    std::array<double, 3> apply(double px, double py, double pz) const;
};

// Desplazamiento vertical del carro respecto a la pose de dibujo.
// z_app = z_home corresponde al limit switch de Z (arriba).
double z_travel(double z_app, double z_home);

// theta1/theta2 en el marco MATEMÁTICO (físico menos angle_offset)
Pose body_pose(Body body, double theta1_math_deg, double theta2_math_deg, double z_travel_mm);

// Nombres que usa parts.json en los campos body y material ("arm1", "metal"...)
const char* body_name(Body body);
const char* material_name(Material material);

std::array<float, 3> material_color(Material material);

// STL binario. Devuelve false si el tamaño no cuadra con el número de triángulos.
bool parse_binary_stl(const char* data, std::size_t size, std::vector<Triangle>& out);

} // namespace scara_model
