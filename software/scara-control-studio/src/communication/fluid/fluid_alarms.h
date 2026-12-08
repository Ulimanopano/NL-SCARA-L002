#pragma once
#include <QString>

// Alarmas de FluidNC (ALARM:n), con los números de firmware/FluidNC/src/Alarm.h
// (enum ExecAlarm). Si el firmware agrega alarmas, actualizar esta tabla:
// la prueba AlarmTableTests la compara con Alarm.h cuando está disponible.
namespace FluidAlarms {

// Número más alto que conoce la tabla
constexpr int kLastKnown = 19;

// Nombre corto en español; "Alarma desconocida" si n no está en la tabla
inline QString spanishName(int code) {
    switch (code) {
        case 1:  return "Límite físico (final de carrera)";
        case 2:  return "Límite por software";
        case 3:  return "Ciclo abortado (reset durante un movimiento)";
        case 4:  return "Sonda: fallo inicial";
        case 5:  return "Sonda: sin contacto";
        case 6:  return "Homing: reset durante el homing";
        case 7:  return "Homing: puerta abierta";
        case 8:  return "Homing: el retroceso no liberó el final de carrera";
        case 9:  return "Homing: no encontró el final de carrera";
        case 10: return "Control de la herramienta (husillo/láser)";
        case 11: return "Entrada activa al arrancar";
        case 12: return "Homing: final de carrera ambiguo";
        case 13: return "Paro por hardware";
        case 14: return "Ejes sin homing";
        case 15: return "Inicialización";
        case 16: return "Reinicio del expansor de E/S";
        case 17: return "Error de G-code";
        case 18: return "Límite físico durante el sondeo";
        case 19: return "Sobrecorriente en un motor";
        default: return "Alarma desconocida";
    }
}

// Alarmas que dejan a FluidNC en estado crítico: ahí $X no hace nada
// (disable_alarm_lock solo actúa en State::Alarm). Hace falta un reset (PARO).
inline bool needsReset(int code) {
    return code == 1 || code == 2 || code == 13;
}

// "ALARM:9 · Homing: no encontró el final de carrera"
inline QString describe(int code) {
    return QString("ALARM:%1 · %2").arg(code).arg(spanishName(code));
}

// Qué hacer para salir de la alarma
inline QString advice(int code) {
    if (needsReset(code)) {
        return "$X no basta para esta alarma: FluidNC queda bloqueado hasta un reset. "
               "Revisa la causa, pulsa PARO (reset) y luego haz homing completo.";
    }
    return "Revisa la causa antes de seguir. Luego desbloquea ($X) o haz homing completo.";
}

} // namespace FluidAlarms
