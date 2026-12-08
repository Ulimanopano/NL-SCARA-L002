#pragma once
#include <QFrame>

class QLabel;

// Tarjeta única de posición: articulaciones (J1, J2, Z) y herramienta (X, Y).
// Es el único lugar de la app donde se muestra la posición.
class PositionCard : public QFrame {
    Q_OBJECT

public:
    explicit PositionCard(QWidget* parent = nullptr);

    // j1/j2 en grados (marco físico), z/x/y en mm
    void setPosition(double j1, double j2, double z, double x, double y);
    // real = la posición viene del robot; si no, del robot virtual
    // real = posición leída de FluidNC; simulated = ese FluidNC es el simulador
    void setSource(bool real, bool simulated = false);
    // Ejes con homing confirmado por FluidNC; visible = false oculta la línea
    void setHoming(const QString& homed_axes, bool visible);
    // Alarma con su explicación; vacío la oculta
    void setAlarm(const QString& text);
    // text: "Quieto", "En movimiento · Jog", "Alarma"...
    // state: "idle", "busy" (movimiento) o "error" (alarma)
    void setMotion(const QString& text, const char* state);

private:
    QLabel* source_label_;
    QLabel* motion_label_;
    QLabel* homing_label_;
    QLabel* alarm_label_;
    QLabel* j1_;
    QLabel* j2_;
    QLabel* z_;
    QLabel* x_;
    QLabel* y_;
};
