#include "app_style.h"
#include <QApplication>
#include <QFile>
#include <QPalette>
#include <QStyle>
#include <QStyleFactory>
#include <QWidget>

namespace app_style {

bool apply(QApplication& app) {
    // Fusion se ve igual en todas las versiones de Windows y respeta la hoja
    // de estilos completa (el estilo nativo de Windows 11 ignora partes).
    if (QStyle* fusion = QStyleFactory::create("Fusion")) {
        app.setStyle(fusion);
    }

    // Paleta oscura base: lo que la hoja de estilos no pinta (fondos de
    // áreas con scroll, vistas de listas...) no debe quedar en blanco.
    QPalette palette;
    palette.setColor(QPalette::Window, QColor("#1d2025"));
    palette.setColor(QPalette::WindowText, QColor("#e3e6ea"));
    palette.setColor(QPalette::Base, QColor("#1b1e23"));
    palette.setColor(QPalette::AlternateBase, QColor("#262a31"));
    palette.setColor(QPalette::Text, QColor("#e3e6ea"));
    palette.setColor(QPalette::Button, QColor("#343a43"));
    palette.setColor(QPalette::ButtonText, QColor("#e3e6ea"));
    palette.setColor(QPalette::Highlight, QColor("#3d8bfd"));
    palette.setColor(QPalette::HighlightedText, Qt::white);
    palette.setColor(QPalette::ToolTipBase, QColor("#2f343c"));
    palette.setColor(QPalette::ToolTipText, QColor("#e3e6ea"));
    palette.setColor(QPalette::PlaceholderText, QColor("#6b727c"));
    palette.setColor(QPalette::Disabled, QPalette::WindowText, QColor("#6b727c"));
    palette.setColor(QPalette::Disabled, QPalette::Text, QColor("#6b727c"));
    palette.setColor(QPalette::Disabled, QPalette::ButtonText, QColor("#6b727c"));
    app.setPalette(palette);

    QFile file(":/style/app.qss");
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) {
        return false;
    }
    app.setStyleSheet(QString::fromUtf8(file.readAll()));
    return true;
}

void setProperty(QWidget* widget, const char* name, const QVariant& value) {
    if (!widget) return;
    widget->setProperty(name, value);
    widget->style()->unpolish(widget);
    widget->style()->polish(widget);
    widget->update();
}

} // namespace app_style
