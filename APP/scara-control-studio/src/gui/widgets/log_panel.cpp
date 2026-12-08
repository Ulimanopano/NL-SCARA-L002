#include "log_panel.h"
#include <QHBoxLayout>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QTime>
#include <QVBoxLayout>

namespace {
    // Un trabajo largo escribe mucho: se guardan solo las últimas líneas
    constexpr int kMaxLines = 5000;
}

LogPanel::LogPanel(QWidget* parent)
    : QDockWidget("Log del sistema", parent) {
    setObjectName("logPanel");   // necesario para guardar/restaurar el estado de la ventana
    setAllowedAreas(Qt::BottomDockWidgetArea);
    setFeatures(QDockWidget::DockWidgetClosable);

    auto* body = new QWidget();
    auto* layout = new QHBoxLayout(body);
    layout->setContentsMargins(6, 4, 6, 6);
    layout->setSpacing(6);

    text_ = new QPlainTextEdit();
    text_->setObjectName("console");
    text_->setReadOnly(true);
    text_->setMaximumBlockCount(kMaxLines);
    text_->setMinimumHeight(60);
    layout->addWidget(text_, 1);

    auto* side = new QVBoxLayout();
    auto* clear_button = new QPushButton("Limpiar");
    clear_button->setFocusPolicy(Qt::NoFocus);
    connect(clear_button, &QPushButton::clicked, this, &LogPanel::clear);
    side->addWidget(clear_button);
    side->addStretch();
    layout->addLayout(side);

    setWidget(body);
}

void LogPanel::append(const QString& message) {
    text_->appendPlainText(QTime::currentTime().toString("HH:mm:ss  ") + message);
}

void LogPanel::clear() {
    text_->clear();
}
