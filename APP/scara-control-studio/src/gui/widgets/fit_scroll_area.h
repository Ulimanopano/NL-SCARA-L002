#pragma once
#include <QScrollArea>
#include <QScrollBar>

// Área con scroll solo vertical que nunca recorta su contenido a lo ancho:
// pide al layout el ancho mínimo del contenido más la barra de desplazamiento.
// (Con un QScrollArea normal y la barra horizontal apagada, los campos de la
// derecha quedaban cortados debajo de la barra vertical.)
class FitScrollArea : public QScrollArea {
public:
    explicit FitScrollArea(QWidget* content, QWidget* parent = nullptr)
        : QScrollArea(parent) {
        setWidget(content);
        setWidgetResizable(true);
        setFrameShape(QFrame::NoFrame);
        setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    }

    QSize minimumSizeHint() const override {
        const int content = widget() ? widget()->minimumSizeHint().width() : 0;
        const int bar = verticalScrollBar()->sizeHint().width();
        return QSize(content + bar + 2 * frameWidth(), QScrollArea::minimumSizeHint().height());
    }
};
