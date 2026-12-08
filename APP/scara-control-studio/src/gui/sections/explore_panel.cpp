#include "explore_panel.h"
#include <QEasingCurve>
#include <QFrame>
#include <QHBoxLayout>
#include <QLabel>
#include <QListWidget>
#include <QPushButton>
#include <QSlider>
#include <QStackedWidget>
#include <QVariantAnimation>
#include <QVBoxLayout>
#include "../widgets/fit_scroll_area.h"
#include "../../simulation/visualization/scara_parts.h"
#include "../../simulation/visualization/visualizer_3d.h"

namespace {
    constexpr int kAnimationMs = 350;
    constexpr int kItemRole = Qt::UserRole + 1;   // índice en items_ (-1: encabezado)

    const scara_parts::Catalog& catalog() { return scara_parts::sharedModel().catalog; }

    const char* kGeneralSummary =
        "El robot tiene cuatro grupos de piezas. Mueve el deslizador para separarlos "
        "y entra a un grupo para ver sus piezas.";
}

ExplorePanel::ExplorePanel(Visualizer3D* visualizer, QWidget* parent)
    : QWidget(parent), visualizer_(visualizer) {
    setObjectName("explorePanel");
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(6, 0, 6, 0);   // margen lateral
    layout->setSpacing(5);

    // Encabezado: volver + título
    auto* header = new QHBoxLayout();
    back_ = new QPushButton("◀ Vista general");
    back_->setObjectName("exploreBack");
    back_->setFocusPolicy(Qt::NoFocus);
    title_ = new QLabel();
    title_->setObjectName("exploreTitle");
    header->addWidget(back_);
    header->addWidget(title_, 1);
    layout->addLayout(header);

    summary_ = new QLabel();
    summary_->setObjectName("exploreSummary");
    summary_->setWordWrap(true);
    layout->addWidget(summary_);

    auto* slider_row = new QHBoxLayout();
    slider_row->addWidget(new QLabel("Separación:"));
    slider_ = new QSlider(Qt::Horizontal);
    slider_->setObjectName("exploreSlider");
    slider_->setRange(0, 100);
    slider_->setValue(kDefaultPercent);
    slider_->setFocusPolicy(Qt::NoFocus);   // Esc siempre es PARO
    percent_ = new QLabel();
    percent_->setMinimumWidth(44);
    percent_->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    slider_row->addWidget(slider_, 1);
    slider_row->addWidget(percent_);
    layout->addLayout(slider_row);

    // Páginas: grupos (vista general) o lista de piezas (vista de grupo)
    pages_ = new QStackedWidget();
    auto* groups = new QWidget();
    auto* groups_layout = new QVBoxLayout(groups);
    groups_layout->setContentsMargins(0, 0, 0, 0);
    groups_layout->setSpacing(3);
    for (const scara_parts::Group& group : catalog().groups) {
        auto* button = new QPushButton(group.name);
        button->setObjectName("groupButton");
        button->setFocusPolicy(Qt::NoFocus);
        button->setToolTip("Ver solo las piezas de " + group.name);
        auto* text = new QLabel(group.summary);
        text->setObjectName("hint");
        text->setWordWrap(true);
        groups_layout->addWidget(button);
        groups_layout->addWidget(text);
        const QString id = group.id;
        connect(button, &QPushButton::clicked, this, [this, id]() { showGroup(id); });
    }
    groups_layout->addStretch();
    pages_->addWidget(new FitScrollArea(groups));

    list_ = new QListWidget();
    list_->setObjectName("partsList");
    list_->setWordWrap(true);
    list_->setFocusPolicy(Qt::NoFocus);
    pages_->addWidget(list_);
    layout->addWidget(pages_, 1);

    // Lo elegido
    auto* info = new QFrame();
    info_ = info;
    info->setObjectName("partInfo");
    auto* info_layout = new QVBoxLayout(info);
    info_layout->setContentsMargins(8, 6, 8, 6);
    info_layout->setSpacing(2);
    info_name_ = new QLabel();
    info_name_->setObjectName("partName");
    info_name_->setWordWrap(true);
    info_function_ = new QLabel();
    info_function_->setObjectName("hint");
    info_function_->setWordWrap(true);
    info_text_ = new QLabel();
    info_text_->setWordWrap(true);
    info_layout->addWidget(info_name_);
    info_layout->addWidget(info_function_);
    info_layout->addWidget(info_text_);
    layout->addWidget(info);

    animation_ = new QVariantAnimation(this);
    animation_->setDuration(kAnimationMs);
    animation_->setEasingCurve(QEasingCurve::InOutCubic);
    connect(animation_, &QVariantAnimation::valueChanged, this, [this](const QVariant& value) {
        applyScene(value.toDouble());
    });

    connect(back_, &QPushButton::clicked, this, &ExplorePanel::showGeneral);
    connect(slider_, &QSlider::valueChanged, this, [this](int value) {
        percent_->setText(QString("%1 %").arg(value));
        animateTo(value / 100.0, shown_factor_);
    });
    connect(list_, &QListWidget::itemSelectionChanged, this, &ExplorePanel::onListSelection);
    connect(visualizer_, &Visualizer3D::partClicked, this, &ExplorePanel::selectPart);

    percent_->setText(QString("%1 %").arg(slider_->value()));
    target_.factor = slider_->value() / 100.0;
}

// ============================================================================
// Entrar / salir
// ============================================================================
void ExplorePanel::enter() {
    visualizer_->enter_explode();
    showGeneral();
}

void ExplorePanel::exit() {
    animation_->stop();
    visualizer_->exit_explode();
}

void ExplorePanel::showGeneral() {
    target_.group.clear();
    items_.clear();
    selected_item_ = -1;
    back_->setVisible(false);
    title_->setText("Vista general");
    summary_->setText(kGeneralSummary);
    pages_->setCurrentIndex(0);

    // Una etiqueta por grupo
    std::vector<Visualizer3D::ExplodeLabel> labels;
    for (const scara_parts::Group& group : catalog().groups) {
        Visualizer3D::ExplodeLabel label{group.name, {}};
        for (std::size_t i = 0; i < catalog().parts.size(); ++i)
            if (catalog().parts[i].group == group.id) label.parts.push_back(i);
        if (!label.parts.empty()) labels.push_back(label);
    }
    visualizer_->set_explode_labels(labels);
    visualizer_->set_selected_parts({});
    showInfo(nullptr);
    animateTo(slider_->value() / 100.0, shown_factor_);
}

void ExplorePanel::showGroup(const QString& group_id) {
    const scara_parts::Group* group = catalog().group(group_id);
    if (!group) return;
    target_.group = group_id;
    items_ = scara_explode::labelItems(catalog(), group_id);
    selected_item_ = -1;
    back_->setVisible(true);
    title_->setText(group->name);
    summary_->setText(group->summary);
    pages_->setCurrentIndex(1);
    fillList();

    std::vector<Visualizer3D::ExplodeLabel> labels;
    for (const auto& item : items_) labels.push_back({item.display(), item.parts});
    visualizer_->set_explode_labels(labels);
    visualizer_->set_selected_parts({});
    showInfo(nullptr);
    // Al entrar, el grupo se ve armado y se separa con suavidad
    animateTo(slider_->value() / 100.0, 0.0);
}

void ExplorePanel::setFactorPercent(int percent) {
    slider_->setValue(percent);
}

void ExplorePanel::finishAnimation() {
    if (animation_->state() == QAbstractAnimation::Running) {
        animation_->setCurrentTime(animation_->duration());
        animation_->stop();
    }
    applyScene(target_.factor);
}

// ============================================================================
// Animación
// ============================================================================
void ExplorePanel::animateTo(double factor, double from) {
    target_.factor = factor;
    animation_->stop();
    animation_->setStartValue(from);
    animation_->setEndValue(factor);
    applyScene(from);
    animation_->start();
}

void ExplorePanel::applyScene(double factor) {
    shown_factor_ = factor;
    scara_explode::Scene scene = target_;
    scene.factor = factor;
    if (visualizer_->explode_active()) {
        visualizer_->set_explode_scene(scene, true);   // encuadra según el factor
    }
}

// ============================================================================
// Lista y selección
// ============================================================================
void ExplorePanel::fillList() {
    filling_list_ = true;
    list_->clear();
    QString last_function;
    for (std::size_t i = 0; i < items_.size(); ++i) {
        const auto& item = items_[i];
        if (item.function != last_function) {
            last_function = item.function;
            const scara_parts::Function* function = catalog().function(item.function);
            auto* header = new QListWidgetItem(function ? function->name : item.function);
            QFont bold = header->font();
            bold.setBold(true);
            header->setFont(bold);
            header->setFlags(Qt::ItemIsEnabled);   // no se elige
            header->setData(kItemRole, -1);
            list_->addItem(header);
            if (function && !function->summary.isEmpty()) {
                auto* summary = new QListWidgetItem(function->summary);
                summary->setForeground(QColor(154, 161, 171));
                summary->setFlags(Qt::ItemIsEnabled);
                summary->setData(kItemRole, -1);
                list_->addItem(summary);
            }
        }
        auto* row = new QListWidgetItem("    " + item.display());
        row->setData(kItemRole, static_cast<int>(i));
        list_->addItem(row);
    }
    filling_list_ = false;
}

void ExplorePanel::onListSelection() {
    if (filling_list_) return;
    const auto selected = list_->selectedItems();
    selectItem(selected.isEmpty() ? -1 : selected.first()->data(kItemRole).toInt());
}

void ExplorePanel::selectItem(int item) {
    selected_item_ = (item >= 0 && item < static_cast<int>(items_.size())) ? item : -1;
    if (selected_item_ < 0) {
        visualizer_->set_selected_parts({});
        showInfo(nullptr);
        return;
    }
    const auto& label = items_[static_cast<std::size_t>(selected_item_)];
    visualizer_->set_selected_parts(label.parts);
    showInfo(&label);
}

void ExplorePanel::selectPart(int part) {
    if (part < 0 || part >= static_cast<int>(catalog().parts.size())) {
        // Clic en vacío: nada elegido
        filling_list_ = true;
        list_->clearSelection();
        filling_list_ = false;
        selected_item_ = -1;
        visualizer_->set_selected_parts({});
        showInfo(nullptr);
        return;
    }
    const std::size_t index = static_cast<std::size_t>(part);
    if (target_.general()) {
        // En la vista general se elige la pieza (con sus repetidas) de su grupo
        const auto group_items = scara_explode::labelItems(catalog(), catalog().parts[index].group);
        const int item = scara_explode::labelOf(group_items, index);
        if (item < 0) return;
        visualizer_->set_selected_parts(group_items[static_cast<std::size_t>(item)].parts);
        showInfo(&group_items[static_cast<std::size_t>(item)]);
        return;
    }
    const int item = scara_explode::labelOf(items_, index);
    if (item < 0) return;
    // Se marca también en la lista
    filling_list_ = true;
    for (int row = 0; row < list_->count(); ++row) {
        if (list_->item(row)->data(kItemRole).toInt() == item) {
            list_->setCurrentRow(row);
            list_->scrollToItem(list_->item(row), QAbstractItemView::PositionAtCenter);
        }
    }
    filling_list_ = false;
    selectItem(item);
}

void ExplorePanel::showInfo(const scara_explode::LabelItem* item) {
    if (!item) {
        // Sin nada elegido el cuadro no ocupa lugar: así caben los grupos y la lista
        info_name_->clear();
        info_function_->clear();
        info_text_->clear();
        info_->hide();
        return;
    }
    info_->show();
    const scara_parts::Part& part = catalog().parts[item->parts.front()];
    const scara_parts::Function* function = catalog().function(item->function);
    const scara_parts::Group* group = catalog().group(part.group);
    info_name_->setText(item->display());
    info_function_->setText(QString("%1 · %2").arg(group ? group->name : part.group,
                                                    function ? function->name : item->function));
    info_text_->setText(part.description);
}
