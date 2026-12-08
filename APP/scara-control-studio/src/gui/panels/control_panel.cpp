#include "control_panel.h"
#include "../widgets/fit_scroll_area.h"
#include <QTabWidget>
#include <QVBoxLayout>
#include "jog_widget.h"
#include "machine_widget.h"
#include "position_card.h"

ControlPanel::ControlPanel(const ConnectionWidget::Defaults& connection_defaults, QWidget* parent,
                           MachineWidget::Mode mode)
    : QWidget(parent) {
    setObjectName("controlPanel");
    setMinimumWidth(310);
    setMaximumWidth(400);

    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(6);

    position_ = new PositionCard();
    layout->addWidget(position_);

    tabs_ = new QTabWidget();
    tabs_->setObjectName("controlTabs");
    jog_ = new JogWidget();
    machine_ = new MachineWidget(connection_defaults, nullptr, mode);
    // Cada pestaña con su propio scroll: en pantallas bajas nada se aplasta
    tabs_->addTab(new FitScrollArea(jog_), "Mover");
    tabs_->addTab(new FitScrollArea(machine_), "Máquina");
    layout->addWidget(tabs_, 1);
}

void ControlPanel::addTab(QWidget* page, const QString& title) {
    tabs_->addTab(new FitScrollArea(page), title);
}
