#include "goto_points_widget.h"
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QListWidget>
#include <QPushButton>
#include <QSpinBox>
#include <QVBoxLayout>
#include <algorithm>
#include "../../app/robot_session.h"
#include "../../app/motion_tools.h"

namespace {
    QPushButton* makeButton(const QString& text, const char* role = nullptr) {
        auto* button = new QPushButton(text);
        if (role) button->setProperty("role", role);
        button->setFocusPolicy(Qt::NoFocus);   // Esc nunca se queda en un botón
        return button;
    }

    QLabel* makeReason(const char* name) {
        auto* label = new QLabel();
        label->setObjectName(name);
        label->setProperty("reason", true);   // estilo en app.qss
        label->setWordWrap(true);
        label->hide();
        return label;
    }

    void showReason(QLabel* label, const QString& reason) {
        label->setText(reason.isEmpty() ? QString() : "⛔ " + reason);
        label->setVisible(!reason.isEmpty());
    }

    // Articular / línea recta y la velocidad, con su unidad
    QComboBox* makeMoveCombo() {
        auto* combo = new QComboBox();
        combo->addItem("Articular", static_cast<int>(MotionTools::Move::Joint));
        combo->addItem("Línea recta", static_cast<int>(MotionTools::Move::Linear));
        combo->setToolTip("Articular: cada eje gira a su ritmo (la herramienta hace una curva).\n"
                          "Línea recta: la herramienta va derecho al destino.");
        return combo;
    }

    QSpinBox* makeSpeedSpin(QComboBox* move) {
        auto* spin = new QSpinBox();
        spin->setRange(10, 1000);
        spin->setSingleStep(50);
        spin->setValue(500);
        spin->setToolTip("Articular: grados/min (mm/min en Z). Línea recta: mm/min de la herramienta.\n"
                         "Sin robot solo cambia la animación. Con FluidNC (robot o simulado)\n"
                         "siempre se envía a F200, lento y fijo.");
        auto update_suffix = [spin, move]() {
            spin->setSuffix(move->currentIndex() == 0 ? " °/min" : " mm/min");
        };
        QObject::connect(move, &QComboBox::currentIndexChanged, spin, update_suffix);
        update_suffix();
        return spin;
    }

    MotionTools::Move moveOf(const QComboBox* combo) {
        return static_cast<MotionTools::Move>(combo->currentData().toInt());
    }

    QHBoxLayout* moveRow(QComboBox* move, QSpinBox* speed) {
        auto* row = new QHBoxLayout();
        row->setSpacing(6);
        row->addWidget(new QLabel("Movimiento:"));
        row->addWidget(move);
        row->addSpacing(4);
        row->addWidget(new QLabel("Vel.:"));
        row->addWidget(speed, 1);
        return row;
    }
}

GoToPointsWidget::GoToPointsWidget(RobotSession* session, MotionTools* mover, QObject* parent)
    : QObject(parent), session_(session), mover_(mover) {
    goto_page_ = buildGoToPage();
    points_page_ = buildPointsPage();
    connect(mover_, &MotionTools::pointsChanged, this, &GoToPointsWidget::showPoints);
    fillGoToWithCurrent();
    showPoints();
}

QWidget* GoToPointsWidget::buildGoToPage() {
    auto* page = new QWidget();
    page->setObjectName("goToPage");
    auto* layout = new QVBoxLayout(page);
    layout->setContentsMargins(8, 6, 8, 6);
    layout->setSpacing(6);

    auto* kind_row = new QHBoxLayout();
    kind_row->addWidget(new QLabel("Destino:"));
    goto_kind_ = new QComboBox();
    goto_kind_->setObjectName("goToKind");
    goto_kind_->addItem("Articulaciones (J1, J2, Z)");
    goto_kind_->addItem("Herramienta (X, Y, Z)");
    kind_row->addWidget(goto_kind_, 1);
    layout->addLayout(kind_row);

    // Rango amplio a propósito: un valor fuera de límites NO se recorta en el
    // campo; se rechaza al pulsar Ir y se explica el motivo
    // El nombre del eje va dentro del campo ("J1 171.0 °"): ahorra una fila
    auto* values = new QGridLayout();
    values->setHorizontalSpacing(3);
    for (int i = 0; i < 3; ++i) {
        goto_values_[i] = new QDoubleSpinBox();
        goto_values_[i]->setRange(-9999.0, 9999.0);
        goto_values_[i]->setDecimals(1);
        goto_values_[i]->setSingleStep(1.0);
        goto_values_[i]->setMinimumWidth(60);
        values->addWidget(goto_values_[i], 0, i);
        values->setColumnStretch(i, 1);
    }
    layout->addLayout(values);

    goto_move_ = makeMoveCombo();
    goto_move_->setObjectName("goToMove");
    goto_speed_ = makeSpeedSpin(goto_move_);
    layout->addLayout(moveRow(goto_move_, goto_speed_));

    auto* buttons = new QHBoxLayout();
    auto* current = makeButton("Usar posición actual");
    current->setToolTip("Copia la posición actual en los campos");
    goto_button_ = makeButton("▶ Ir", "primary");
    goto_button_->setToolTip("Sin robot anima el robot virtual. Con FluidNC se envía como un\n"
                             "G-code corto sin láser: requiere homing completo y sin alarma.");
    buttons->addWidget(current);
    buttons->addWidget(goto_button_, 1);
    layout->addLayout(buttons);

    goto_reason_ = makeReason("goToReason");
    layout->addWidget(goto_reason_);
    layout->addStretch();

    connect(goto_kind_, &QComboBox::currentIndexChanged, this, [this]() {
        updateGoToLabels();
        fillGoToWithCurrent();
        showReason(goto_reason_, QString());
    });
    connect(current, &QPushButton::clicked, this, &GoToPointsWidget::fillGoToWithCurrent);
    connect(goto_button_, &QPushButton::clicked, this, &GoToPointsWidget::goTo);
    updateGoToLabels();
    return page;
}

QWidget* GoToPointsWidget::buildPointsPage() {
    auto* page = new QWidget();
    page->setObjectName("pointsPage");
    auto* layout = new QVBoxLayout(page);
    layout->setContentsMargins(8, 6, 8, 6);
    layout->setSpacing(6);

    points_list_ = new QListWidget();
    points_list_->setObjectName("pointsList");
    points_list_->setMinimumHeight(60);
    layout->addWidget(points_list_, 1);

    auto* buttons = new QHBoxLayout();
    save_point_ = makeButton("💾 Guardar");
    save_point_->setToolTip("Guarda la posición actual como un punto nuevo");
    go_point_ = makeButton("Ir al punto");
    delete_point_ = makeButton("🗑 Borrar");
    buttons->addWidget(save_point_);
    buttons->addWidget(go_point_);
    buttons->addWidget(delete_point_);
    layout->addLayout(buttons);

    points_move_ = makeMoveCombo();
    points_move_->setObjectName("pointsMove");
    points_speed_ = makeSpeedSpin(points_move_);
    layout->addLayout(moveRow(points_move_, points_speed_));

    play_points_ = makeButton("▶ Reproducir secuencia", "primary");
    play_points_->setToolTip("Recorre los puntos en orden. Antes de moverse comprueba todos los tramos.");
    layout->addWidget(play_points_);

    points_reason_ = makeReason("pointsReason");
    layout->addWidget(points_reason_);

    connect(save_point_, &QPushButton::clicked, this, [this]() {
        showReason(points_reason_, mover_->savePoint());
        points_list_->setCurrentRow(points_list_->count() - 1);
    });
    connect(go_point_, &QPushButton::clicked, this, [this]() {
        showReason(points_reason_, mover_->goToPoint(points_list_->currentRow(), moveOf(points_move_),
                                                     points_speed_->value()));
    });
    connect(delete_point_, &QPushButton::clicked, this, [this]() {
        const int row = points_list_->currentRow();
        if (row < 0) {
            showReason(points_reason_, "Elige un punto de la lista.");
            return;
        }
        mover_->removePoint(row);
        points_list_->setCurrentRow(std::min(row, points_list_->count() - 1));
        showReason(points_reason_, QString());
    });
    connect(play_points_, &QPushButton::clicked, this, [this]() {
        showReason(points_reason_, mover_->playSequence(moveOf(points_move_), points_speed_->value()));
    });
    return page;
}

void GoToPointsWidget::setFree(bool free) {
    for (QPushButton* button : {goto_button_, go_point_, play_points_, save_point_}) {
        button->setEnabled(free);
    }
}

void GoToPointsWidget::showPoints() {
    const int row = points_list_->currentRow();
    points_list_->clear();
    for (const MotionTools::SavedPoint& point : mover_->points()) {
        points_list_->addItem(QString("%1 · J1 %2° J2 %3° Z %4 · X %5 Y %6")
            .arg(point.name)
            .arg(point.q.j1, 0, 'f', 1).arg(point.q.j2, 0, 'f', 1).arg(point.q.z, 0, 'f', 1)
            .arg(point.p.x, 0, 'f', 1).arg(point.p.y, 0, 'f', 1));
    }
    if (points_list_->count() > 0) {
        points_list_->setCurrentRow(std::clamp(row, 0, points_list_->count() - 1));
    }
    const bool any = !mover_->points().empty();
    delete_point_->setEnabled(any);
    // El aviso solo mientras no hay puntos; con puntos se quita
    go_point_->setToolTip(any ? "Va al punto elegido en la lista" : "Primero guarda un punto");
}

bool GoToPointsWidget::goToIsJoint() const {
    return goto_kind_->currentIndex() == 0;
}

void GoToPointsWidget::updateGoToLabels() {
    const bool joint = goToIsJoint();
    const char* names[3] = {joint ? "J1" : "X", joint ? "J2" : "Y", "Z"};
    for (int i = 0; i < 3; ++i) {
        goto_values_[i]->setPrefix(QString(names[i]) + " ");
        goto_values_[i]->setSuffix(joint && i < 2 ? " °" : " mm");
    }
}

void GoToPointsWidget::fillGoToWithCurrent() {
    const scara::JointPos q = session_->position();
    const scara::CartPos p = session_->toolPosition();
    const double values[3] = {goToIsJoint() ? q.j1 : p.x, goToIsJoint() ? q.j2 : p.y, q.z};
    for (int i = 0; i < 3; ++i) goto_values_[i]->setValue(values[i]);
}

void GoToPointsWidget::goTo() {
    const double a = goto_values_[0]->value();
    const double b = goto_values_[1]->value();
    const double z = goto_values_[2]->value();
    const QString reason = goToIsJoint()
        ? mover_->goToJoints({a, b, z}, moveOf(goto_move_), goto_speed_->value())
        : mover_->goToCartesian({a, b, z}, moveOf(goto_move_), goto_speed_->value());
    showReason(goto_reason_, reason);
}
