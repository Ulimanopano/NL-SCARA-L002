#pragma once
#include <QToolBar>

class QButtonGroup;
class QLabel;
class QPushButton;

// Barra superior siempre visible: PARO, Pausa, Reanudar, selector de sección
// ("Control del robot" / "Robot virtual") y estado de conexión del robot REAL.
// No se puede mover, ocultar ni cerrar.
class SafetyBar : public QToolBar {
    Q_OBJECT

public:
    explicit SafetyBar(QWidget* parent = nullptr);

    // detail: destino de la conexión ("COM5 · 115200 baudios", "WiFi 192.168.0.1:23")
    void setConnection(bool connected, const QString& detail = QString());
    // Sección marcada en el selector: 0 = Control del robot, 1 = Robot virtual
    void setSection(int section);
    // La terminal FluidNC solo existe en "Control del robot"
    void setTerminalEnabled(bool enabled);

signals:
    void stopRequested();
    void pauseRequested();
    void resumeRequested();
    void terminalRequested();
    void sectionRequested(int section);

private:
    QLabel* connection_label_;
    QPushButton* terminal_button_;
    QButtonGroup* sections_;
};
