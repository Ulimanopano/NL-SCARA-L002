// Pruebas del modelo 3D (sin Qt): la malla debe moverse igual que la cinemática.
// Las mallas por pieza se prueban en test_scara_parts.cpp.
#include "scara_model.h"
#include "forward_kinematics.h"
#include "inverse_kinematics.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <string>
#include <vector>

using namespace scara_model;

static int failures = 0;

static void check(bool ok, const std::string& what) {
    if (!ok) {
        ++failures;
        std::cout << "FALLA: " << what << "\n";
    }
}

static bool near(double a, double b, double tol = 1e-6) { return std::abs(a - b) <= tol; }

int main() {
    ForwardKinematics fk(kLink1Mm, kLink2Mm);

    // El eje J2 y la herramienta de la malla coinciden con la cinemática directa
    for (double t1 = 0.0; t1 <= 171.0; t1 += 28.5) {
        for (double t2 = -55.5; t2 <= 235.5; t2 += 36.375) {
            const Pose arm2 = body_pose(Body::Arm2, t1, t2, 0.0);
            const auto j2 = arm2.apply(kLink1Mm, 0.0, 0.0);
            const double a1 = t1 * 3.14159265358979323846 / 180.0;
            check(near(j2[0], kLink1Mm * std::cos(a1)) && near(j2[1], kLink1Mm * std::sin(a1)),
                  "J2 sobre el extremo del brazo 1");
            const auto tip = arm2.apply(kLink1Mm + kLink2Mm, 0.0, 0.0);
            const auto [x, y, z] = fk.calculate(t1, t2, 0.0);
            check(near(tip[0], x) && near(tip[1], y), "herramienta igual que la cinematica directa");
        }
    }

    // La cinemática inversa recupera la pose en todo el rango articular (físico
    // θ1 0..171, θ2 0..291 con offset 55.5). Los pasos evitan el brazo totalmente
    // estirado (θ2 = 90), donde el redondeo puede dejarlo fuera de alcance.
    InverseKinematics ik(kLink1Mm, kLink2Mm);
    for (double t1 = 0.5; t1 <= 171.0; t1 += 5.5) {
        for (double t2 = -55.2; t2 <= 235.5; t2 += 7.25) {
            const auto [x, y, z] = fk.calculate(t1, t2, 0.0);
            bool found = false;
            for (const auto& s : ik.calculate(x, y, z))
                found = found || (near(s.theta1, t1, 1e-4) && near(s.theta2, t2, 1e-4));
            check(found, "cinematica inversa recupera theta1=" + std::to_string(t1) +
                         " theta2=" + std::to_string(t2));
        }
    }

    // Pose de dibujo del CAD: brazo extendido = theta1 90, theta2 90
    for (Body body : kBodies) {
        const auto p = body_pose(body, 90.0, 90.0, 0.0).apply(100.0, 20.0, 30.0);
        check(near(p[0], -20.0) && near(p[1], 100.0) && near(p[2], 30.0),
              std::string("pose de dibujo: ") + body_name(body));
    }

    check(near(z_travel(170.0, 170.0), kZSwitchTravelMm), "home de Z en el limit switch");
    check(near(z_travel(0.0, 170.0), kZSwitchTravelMm - 170.0), "fondo de carrera de Z");

    // parse_binary_stl: un STL de un triángulo armado aquí
    {
        std::string stl(84 + 50, '\0');
        stl[80] = 1;                                   // 1 triángulo
        const float values[12] = {0, 0, 1,  1, 2, 3,  4, 5, 6,  7, 8, 9};
        std::copy(reinterpret_cast<const char*>(values),
                  reinterpret_cast<const char*>(values) + sizeof(values), stl.begin() + 84);
        std::vector<Triangle> one;
        check(parse_binary_stl(stl.data(), stl.size(), one), "lee un STL valido");
        check(one.size() == 1, "un triangulo");
        check(!one.empty() && one[0].normal[2] == 1.0f && one[0].v[0][0] == 1.0f &&
              one[0].v[2][2] == 9.0f, "normal y vertices en su lugar");
    }

    std::vector<Triangle> out;
    check(!parse_binary_stl("abc", 3, out), "rechaza archivo corto");
    std::string bad(84 + 49, '\0');
    bad[80] = 1;
    check(!parse_binary_stl(bad.data(), bad.size(), out), "rechaza archivo truncado");

    std::cout << (failures == 0 ? "ScaraModelTests: OK" : "ScaraModelTests: con fallas") << "\n";
    return failures == 0 ? 0 : 1;
}
