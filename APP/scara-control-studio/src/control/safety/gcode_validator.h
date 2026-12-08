#pragma once

#include "safety_limits.h"
#include <cstddef>
#include <string>
#include <vector>

struct GCodeValidationResult {
    bool ok = true;
    std::size_t line = 0;   // 1 = primera línea de comando del trabajo
    std::string message;
};

/**
 * @brief Revisa un trabajo G-code completo ANTES de enviar la primera línea.
 *
 * En este robot X e Y son ángulos (hombro y codo, en grados) y Z es altura en
 * mm, todos absolutos. Solo se acepta lo que se puede verificar contra los
 * límites; cualquier otra cosa (G91, G20, G92, arcos, comandos '$', texto no
 * reconocido) rechaza el trabajo.
 *
 * No conoce offsets de coordenadas guardados en el controlador (G54/G92).
 */
class GCodeValidator {
public:
    explicit GCodeValidator(const SafetyLimits& limits = SafetyLimits());

    GCodeValidationResult validate(const std::vector<std::string>& lines) const;

    // Cadena vacía si la línea es aceptable; si no, el motivo del rechazo.
    std::string checkLine(const std::string& line) const;

private:
    SafetyLimits limits_;
};
