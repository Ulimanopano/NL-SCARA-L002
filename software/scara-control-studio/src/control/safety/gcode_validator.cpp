#include "gcode_validator.h"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <sstream>

namespace {

// Quita comentarios "(...)" y ";..." y todos los espacios; pasa a mayúsculas.
// Devuelve false si queda un paréntesis sin cerrar.
bool normalize(const std::string& line, std::string& out) {
    bool in_comment = false;
    for (char c : line) {
        if (in_comment) {
            if (c == ')') in_comment = false;
            continue;
        }
        if (c == '(') { in_comment = true; continue; }
        if (c == ';') break;
        const unsigned char u = static_cast<unsigned char>(c);
        if (std::isspace(u)) continue;
        out += static_cast<char>(std::toupper(u));
    }
    return !in_comment;
}

// Número decimal simple (sin exponentes). from_chars no depende del idioma
// del sistema, así que el separador decimal siempre es el punto.
bool parseNumber(const std::string& text, double& value) {
    const char* first = text.data();
    const char* last = first + text.size();
    if (first != last && *first == '+') {
        ++first;
        if (first != last && *first == '-') return false;
    }
    if (first == last) return false;
    const auto result = std::from_chars(first, last, value, std::chars_format::fixed);
    return result.ec == std::errc() && result.ptr == last;
}

std::string outOfRange(const char* axis, double value, double min, double max) {
    std::ostringstream msg;
    msg << axis << " = " << value << " fuera de límites [" << min << ", " << max << "]";
    return msg.str();
}

bool isOneOf(double value, std::initializer_list<int> allowed) {
    return std::any_of(allowed.begin(), allowed.end(),
                       [value](int a) { return value == static_cast<double>(a); });
}

} // namespace

GCodeValidator::GCodeValidator(const SafetyLimits& limits) : limits_(limits) {}

std::string GCodeValidator::checkLine(const std::string& line) const {
    std::string code;
    if (!normalize(line, code)) return "comentario sin cerrar";
    if (code.empty() || code == "%") return "";
    if (code[0] == '$') return "los comandos '$' no se permiten dentro de un trabajo";

    // M6 (cambio de herramienta) solo con T100, el láser de ToolPWM
    // (laser_tool_num: 100 en config_pcb_1cara.yaml). Un T1 (pinza) u otro T se rechaza.
    bool tool_change = false;
    bool has_tool = false;
    double tool = 0.0;

    std::size_t i = 0;
    while (i < code.size()) {
        const char letter = code[i++];
        const std::size_t start = i;
        while (i < code.size() && (std::isdigit(static_cast<unsigned char>(code[i])) ||
                                   code[i] == '.' || code[i] == '+' || code[i] == '-')) {
            ++i;
        }
        double value = 0.0;
        if (!std::isupper(static_cast<unsigned char>(letter)) ||
            !parseNumber(code.substr(start, i - start), value)) {
            return "texto no reconocido";
        }

        const auto& joints = limits_.joint_limits;
        switch (letter) {
        case 'G':
            if (!isOneOf(value, {0, 1, 4, 17, 21, 54, 90, 94})) {
                return "G" + code.substr(start, i - start) +
                       " no permitido (solo movimientos absolutos G0/G1 en mm y grados)";
            }
            break;
        case 'M':
            if (!isOneOf(value, {0, 1, 2, 3, 4, 5, 6, 8, 9, 30})) {
                return "M" + code.substr(start, i - start) + " no permitido";
            }
            if (value == 6.0) tool_change = true;
            break;
        case 'X':
            if (value < joints.theta1_min || value > joints.theta1_max)
                return outOfRange("X (hombro)", value, joints.theta1_min, joints.theta1_max);
            break;
        case 'Y':
            if (value < joints.theta2_min || value > joints.theta2_max)
                return outOfRange("Y (codo)", value, joints.theta2_min, joints.theta2_max);
            break;
        case 'Z':
            if (value < joints.z_min || value > joints.z_max)
                return outOfRange("Z", value, joints.z_min, joints.z_max);
            break;
        case 'S':
            if (value < limits_.laser_limits.power_min || value > limits_.laser_limits.power_max)
                return outOfRange("S (láser)", value, limits_.laser_limits.power_min,
                                  limits_.laser_limits.power_max);
            break;
        case 'F':
            if (value <= 0.0) return "F debe ser mayor que cero";
            break;
        case 'T':
            if (has_tool) return "más de una T en la línea";
            has_tool = true;
            tool = value;
            break;
        case 'N':
        case 'P':
            break;
        default:
            return std::string("la letra ") + letter + " no se usa en este robot";
        }
    }
    if (has_tool && tool != 100.0) return "solo se permite la herramienta T100 (láser)";
    if (tool_change && !has_tool) return "M6 solo se permite como 'M6 T100' (láser)";
    if (has_tool && !tool_change) return "T100 solo se permite junto con M6";
    return "";
}

GCodeValidationResult GCodeValidator::validate(const std::vector<std::string>& lines) const {
    GCodeValidationResult result;
    for (std::size_t i = 0; i < lines.size(); ++i) {
        const std::string reason = checkLine(lines[i]);
        if (!reason.empty()) {
            result.ok = false;
            result.line = i + 1;
            result.message = "«" + lines[i] + "»: " + reason;
            break;
        }
    }
    return result;
}
