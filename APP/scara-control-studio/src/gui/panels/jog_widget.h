#pragma once
#include <QWidget>
#include <QList>

class QComboBox;
class QLabel;
class QPushButton;
class QSpinBox;

// Movimiento manual (JOG): por articulación (J1, J2) o cartesiano (X, Y, Z).
class JogWidget : public QWidget {
    Q_OBJECT

public:
    // Compact: articulaciones en una fila y cartesiano en dos (sección "Robot virtual")
    enum class Layout { Normal, Compact };
    explicit JogWidget(Layout layout = Layout::Normal, QWidget* parent = nullptr);

    // Mientras hay movimiento los botones se deshabilitan y se explica por qué.
    // Es solo visual: MainWindow vuelve a comprobar antes de mover.
    void setLocked(bool locked, const QString& reason = QString());

signals:
    // axis: 0 = J1 (hombro), 1 = J2 (codo). delta en grados, speed en grados/min
    void jointJogRequested(int axis, double delta, double speed);
    // delta en mm, speed en mm/min
    void cartesianJogRequested(double dx, double dy, double dz, double speed);

private:
    double step() const;

    QComboBox* step_combo_;
    QSpinBox* speed_spin_;
    QLabel* lock_label_;
    QList<QPushButton*> buttons_;
};
