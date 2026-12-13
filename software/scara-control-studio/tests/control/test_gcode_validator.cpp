// Prueba sin Qt: devuelve 0 si todo pasa.
#include "../../src/control/safety/gcode_validator.h"
#include <iostream>

static int failures = 0;

static void expect(const GCodeValidator& v, const std::string& line, bool accepted) {
    const std::string reason = v.checkLine(line);
    if (reason.empty() != accepted) {
        ++failures;
        std::cerr << "FALLO: '" << line << "' esperado " << (accepted ? "aceptar" : "rechazar")
                  << " (" << reason << ")\n";
    }
}

int main() {
    const GCodeValidator v; // límites por defecto: X 0..171, Y 0..291, Z 0..170

    // Lo que genera la app
    expect(v, "G21 ; mm", true);
    expect(v, "G90 ; absolute", true);
    expect(v, "M5", true);
    expect(v, "M4 S255", true);
    expect(v, "G1 X53.272 Y255.679 Z3.000 F1000", true);
    expect(v, "G0 Z10", true);
    // Variantes válidas
    expect(v, "g1x10y20z3f500", true);
    expect(v, "G1 X+10 Y.5 (comentario) F500", true);
    expect(v, "X0 Y0 Z0", true);
    expect(v, "X171 Y291 Z170", true);
    expect(v, "%", true);

    // Fuera de límites
    expect(v, "G1 X171.001", false);
    expect(v, "G1 X-0.001", false);
    expect(v, "G1 Y292", false);
    expect(v, "G0 Z171", false);
    expect(v, "G0 Z-1", false);
    expect(v, "G1 X10 X500", false);
    expect(v, "M4 S1000", true);    // 100 % (speed_map de FluidNC: 0..1000)
    expect(v, "M4 S1001", false);
    expect(v, "G1 X10 F0", false);
    // Cosas que no se pueden verificar
    expect(v, "G91", false);
    expect(v, "G20", false);
    expect(v, "G92 X0", false);
    expect(v, "G28", false);
    expect(v, "G2 X10 Y10 I1 J1", false);
    expect(v, "G53 G0 X10", false);
    // Herramienta: solo «M6 T100» (láser)
    expect(v, "M6 T100", true);
    expect(v, "M6 T100 ; laser", true);
    expect(v, "t100 m6", true);
    expect(v, "M6", false);
    expect(v, "M6 T1", false);
    expect(v, "M6 T0", false);
    expect(v, "M6 T100.5", false);
    expect(v, "M6 T100 T100", false);
    expect(v, "T100", false);
    expect(v, "M61 T100", false);
    expect(v, "M4 S0", true);
    expect(v, "M4 S-1", false);
    expect(v, "A10 B20", false);
    expect(v, "$X", false);
    expect(v, "$J=G90 X10 F100", false);
    expect(v, "ok", false);
    expect(v, "G1 X", false);
    expect(v, "G1 X1e3", false);
    expect(v, "G1 X10,5", false);
    expect(v, "G1 X+-5", false);
    expect(v, "G1 Xnan", false);
    expect(v, "G1 X10 (sin cerrar", false);
    expect(v, "G1 X10 !", false);

    // Límites personalizados
    SafetyLimits custom;
    custom.joint_limits.theta1_max = 90.0;
    expect(GCodeValidator(custom), "G1 X100", false);

    // validate() informa la primera línea mala
    const auto result = v.validate({"G90", "G1 X10", "G1 X999", "G1 Y999"});
    if (result.ok || result.line != 3) { ++failures; std::cerr << "FALLO: validate()\n"; }
    if (!v.validate({}).ok) { ++failures; std::cerr << "FALLO: trabajo vacío\n"; }

    if (failures == 0) std::cout << "GCodeValidator: todas las pruebas pasaron\n";
    return failures == 0 ? 0 : 1;
}
