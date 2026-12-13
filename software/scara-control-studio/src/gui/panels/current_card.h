#pragma once
#include <QFrame>
#include <QList>

class QGridLayout;
class QLabel;
class QProgressBar;

// Tarjeta de corriente de los INA219 (campo Imot del reporte de FluidNC).
// Va fija en el panel izquierdo, debajo de la posición: siempre se ve.
// Un renglón por sensor, en el orden del config: X, Y, Z, láser (tool).
class CurrentCard : public QFrame {
    Q_OBJECT

public:
    explicit CurrentCard(QWidget* parent = nullptr);

    // Amperes y voltios por sensor; NaN = ese sensor no responde. Vacío = sin
    // lectura (volts vacío: la placa no manda Vmot, se muestra solo la corriente).
    void setCurrents(const QList<double>& amps, const QList<double>& volts = {});

    // Escala de las barras (A a barra llena)
    static constexpr double kFullScaleAmps = 2.0;

private:
    struct Row {
        QLabel* value;
        QLabel* volts;
        QProgressBar* bar;
    };
    Row& row(int index);

    QGridLayout* grid_;
    QLabel* status_;
    QList<Row> rows_;
};
