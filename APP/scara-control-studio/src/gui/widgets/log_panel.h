#pragma once
#include <QDockWidget>

class QPlainTextEdit;

// Log del sistema en un panel inferior que se puede ocultar (Ctrl+L).
class LogPanel : public QDockWidget {
    Q_OBJECT

public:
    explicit LogPanel(QWidget* parent = nullptr);

public slots:
    void append(const QString& message);
    void clear();

private:
    QPlainTextEdit* text_;
};
