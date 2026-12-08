#include "jog_widget.h"
#include <QComboBox>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QSpinBox>
#include <QVBoxLayout>

JogWidget::JogWidget(Layout layout_mode, QWidget* parent)
    : QWidget(parent) {
    const bool compact = (layout_mode == Layout::Compact);
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(8, 6, 8, 6);
    layout->setSpacing(4);

    // Paso y velocidad en una fila, comunes a los dos modos
    auto* settings = new QHBoxLayout();
    settings->setSpacing(6);
    auto* step_label = new QLabel("Paso:");
    settings->addWidget(step_label);
    step_combo_ = new QComboBox();
    for (int value : {1, 5, 10}) {
        step_combo_->addItem(QString::number(value), value);
    }
    step_combo_->setCurrentIndex(2);
    step_combo_->setToolTip("Grados en J1/J2, milímetros en X/Y/Z");
    step_label->setToolTip(step_combo_->toolTip());
    settings->addWidget(step_combo_);

    auto* speed_label = new QLabel("Velocidad JOG:");
    settings->addSpacing(6);
    settings->addWidget(speed_label);
    speed_spin_ = new QSpinBox();
    speed_spin_->setRange(50, 1000);
    speed_spin_->setValue(500);
    speed_spin_->setSingleStep(50);
    speed_spin_->setSuffix(" /min");
    speed_spin_->setToolTip("Velocidad del JOG: grados/min en J1/J2, mm/min en X/Y/Z");
    speed_label->setToolTip(speed_spin_->toolTip());
    settings->addWidget(speed_spin_, 1);
    layout->addLayout(settings);

    auto* units = new QLabel("Paso en ° (J1, J2) o mm (X, Y, Z); velocidad en °/min o mm/min.");
    units->setObjectName("hint");
    units->setWordWrap(true);
    if (compact) {
        setToolTip(units->text());   // sin la línea de ayuda: ahorra altura
        delete units;
    } else {
        layout->addWidget(units);
    }

    auto make_button = [this](const QString& text) {
        auto* button = new QPushButton(text);
        button->setMinimumHeight(30);
        button->setFocusPolicy(Qt::NoFocus);   // Esc nunca se queda en un botón
        buttons_ << button;
        return button;
    };

    // Por articulación
    // En compacto: un título pequeño en vez de un recuadro (ahorra altura)
    auto make_group = [compact, layout](const QString& title) -> QWidget* {
        if (!compact) return new QGroupBox(title);
        auto* caption = new QLabel(title);
        caption->setObjectName("hint");
        layout->addWidget(caption);
        return new QWidget();
    };
    QWidget* joint_group = make_group("Articulaciones");
    auto* joint_grid = new QGridLayout(joint_group);
    if (compact) joint_grid->setContentsMargins(0, 0, 0, 0);
    joint_grid->setSpacing(6);
    struct JointButton { const char* text; int axis; int direction; int row; int column; };
    for (const JointButton& b : {JointButton{"J1 −", 0, -1, 0, 0}, JointButton{"J1 +", 0, +1, 0, 1},
                                 JointButton{"J2 −", 1, -1, 1, 0}, JointButton{"J2 +", 1, +1, 1, 1}}) {
        QPushButton* button = make_button(b.text);
        const int axis = b.axis;
        const int direction = b.direction;
        connect(button, &QPushButton::clicked, this, [this, axis, direction]() {
            emit jointJogRequested(axis, direction * step(), speed_spin_->value());
        });
        if (compact) {
            joint_grid->addWidget(button, 0, b.row * 2 + b.column);   // J1 − J1 + J2 − J2 +
        } else {
            joint_grid->addWidget(button, b.row, b.column);
        }
    }
    layout->addWidget(joint_group);

    // Cartesiano: la herramienta se mueve en línea recta
    QWidget* cartesian_group = make_group("Cartesiano (herramienta)");
    auto* cartesian_grid = new QGridLayout(cartesian_group);
    if (compact) cartesian_grid->setContentsMargins(0, 0, 0, 0);
    cartesian_grid->setSpacing(6);
    struct CartesianButton { const char* text; int dx; int dy; int dz; int row; int column; };
    for (const CartesianButton& b : {
             CartesianButton{"Y +", 0, 1, 0, 0, 1},
             CartesianButton{"X −", -1, 0, 0, 1, 0},
             CartesianButton{"X +", 1, 0, 0, 1, 2},
             CartesianButton{"Y −", 0, -1, 0, 2, 1},
             CartesianButton{"Z +", 0, 0, 1, 0, 3},
             CartesianButton{"Z −", 0, 0, -1, 2, 3}}) {
        QPushButton* button = make_button(b.text);
        const int dx = b.dx, dy = b.dy, dz = b.dz;
        connect(button, &QPushButton::clicked, this, [this, dx, dy, dz]() {
            const double s = step();
            emit cartesianJogRequested(dx * s, dy * s, dz * s, speed_spin_->value());
        });
        if (compact) {
            // Dos filas, como las flechas del teclado: Y + arriba, X − Y − X + abajo
            cartesian_grid->addWidget(button, b.row == 0 ? 0 : 1, b.column);
        } else {
            cartesian_grid->addWidget(button, b.row, b.column);
        }
    }
    cartesian_grid->setColumnMinimumWidth(3, 60);
    layout->addWidget(cartesian_group);

    lock_label_ = new QLabel();
    lock_label_->setObjectName("lockReason");
    lock_label_->setWordWrap(true);
    lock_label_->setVisible(false);
    layout->addWidget(lock_label_);

    layout->addStretch();
}

double JogWidget::step() const {
    return step_combo_->currentData().toDouble();
}

void JogWidget::setLocked(bool locked, const QString& reason) {
    for (QPushButton* button : buttons_) {
        button->setEnabled(!locked);
    }
    lock_label_->setText("⏳ " + reason);
    lock_label_->setVisible(locked && !reason.isEmpty());
}
