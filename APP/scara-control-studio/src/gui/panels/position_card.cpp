#include "position_card.h"
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QVBoxLayout>
#include "../style/app_style.h"

namespace {
    QLabel* makeValue() {
        auto* label = new QLabel("—");
        label->setObjectName("positionValue");
        label->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
        return label;
    }

    QLabel* makeAxis(const QString& name) {
        auto* label = new QLabel(name);
        label->setObjectName("positionAxis");
        return label;
    }

    QString number(double value, const char* unit) {
        return QString("%1 %2").arg(value, 0, 'f', 1).arg(unit);
    }
}

PositionCard::PositionCard(QWidget* parent)
    : QFrame(parent) {
    setObjectName("positionCard");

    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(12, 8, 12, 10);
    layout->setSpacing(6);

    auto* header = new QHBoxLayout();
    auto* title = new QLabel("POSICIÓN");
    title->setObjectName("cardTitle");
    header->addWidget(title);
    header->addStretch();
    motion_label_ = new QLabel();
    motion_label_->setObjectName("motionBadge");
    header->addWidget(motion_label_);
    source_label_ = new QLabel();
    source_label_->setObjectName("sourceBadge");
    header->addWidget(source_label_);
    layout->addLayout(header);

    // Fila 1: articulaciones (J1, J2, Z). Fila 2: herramienta (X, Y).
    auto* grid = new QGridLayout();
    grid->setHorizontalSpacing(6);
    for (int column : {2, 4}) grid->setColumnMinimumWidth(column, 28);   // aire entre pares
    grid->setVerticalSpacing(2);
    j1_ = makeValue();
    j2_ = makeValue();
    z_ = makeValue();
    x_ = makeValue();
    y_ = makeValue();
    grid->addWidget(makeAxis("J1"), 0, 0);
    grid->addWidget(j1_, 0, 1);
    grid->addWidget(makeAxis("J2"), 0, 2);
    grid->addWidget(j2_, 0, 3);
    grid->addWidget(makeAxis("Z"), 0, 4);
    grid->addWidget(z_, 0, 5);
    grid->addWidget(makeAxis("X"), 1, 0);
    grid->addWidget(x_, 1, 1);
    grid->addWidget(makeAxis("Y"), 1, 2);
    grid->addWidget(y_, 1, 3);
    for (int column : {1, 3, 5}) grid->setColumnStretch(column, 1);
    layout->addLayout(grid);

    // Indicadores comunes de las dos secciones con FluidNC
    homing_label_ = new QLabel();
    homing_label_->setObjectName("homingLine");
    homing_label_->setVisible(false);
    layout->addWidget(homing_label_);
    alarm_label_ = new QLabel();
    alarm_label_->setObjectName("alarmLine");
    alarm_label_->setWordWrap(true);
    alarm_label_->setVisible(false);
    app_style::setProperty(alarm_label_, "state", "error");
    layout->addWidget(alarm_label_);

    setToolTip("J1 = hombro, J2 = codo (grados, marco físico de FluidNC).\n"
               "Z = altura en mm. X, Y = posición de la herramienta en mm.");

    setSource(false);
    setMotion("Quieto", "idle");
}

void PositionCard::setPosition(double j1, double j2, double z, double x, double y) {
    j1_->setText(number(j1, "°"));
    j2_->setText(number(j2, "°"));
    z_->setText(number(z, "mm"));
    x_->setText(number(x, "mm"));
    y_->setText(number(y, "mm"));
}

void PositionCard::setSource(bool real, bool simulated) {
    if (real && simulated) {
        source_label_->setText("SIMULADO");
        source_label_->setToolTip("Posición leída del FluidNC simulado (no hay robot)");
    } else {
        source_label_->setText(real ? "ROBOT" : "VIRTUAL");
        source_label_->setToolTip(real ? "Posición leída del robot (FluidNC)"
                                       : "Posición del robot virtual (simulación)");
    }
    app_style::setProperty(source_label_, "state", real ? "ok" : "idle");
}

void PositionCard::setHoming(const QString& homed_axes, bool visible) {
    homing_label_->setVisible(visible);
    if (!visible) return;
    QStringList parts;
    for (const QChar axis : QString("XYZ")) {
        parts << QString("%1 %2").arg(axis).arg(homed_axes.contains(axis) ? "✓" : "—");
    }
    const bool full = homed_axes.contains('X') && homed_axes.contains('Y') && homed_axes.contains('Z');
    homing_label_->setText("Homing:  " + parts.join("   "));
    homing_label_->setToolTip(full ? "FluidNC confirmó el homing de los tres ejes."
                                   : "Sin homing completo la posición no es confiable: "
                                     "no se pueden ejecutar trabajos.");
    app_style::setProperty(homing_label_, "state", full ? "ok" : "warn");
}

void PositionCard::setAlarm(const QString& text) {
    alarm_label_->setText(text);
    alarm_label_->setVisible(!text.isEmpty());
}

void PositionCard::setMotion(const QString& text, const char* state) {
    motion_label_->setText(text);
    app_style::setProperty(motion_label_, "state", state);
}
