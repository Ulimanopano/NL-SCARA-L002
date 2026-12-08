#pragma once
#include <QWidget>
#include "../panels/cam_panel.h"

class CamPreviewWidget;
class QTabWidget;
class RobotSession;
class Visualizer3D;

// Zona central: vista 3D y CAM. Solo arma la vista; planificar, simular y
// ejecutar los trabajos lo hace RobotSession.
class VisualizationWidget : public QWidget {
    Q_OBJECT

public:
    VisualizationWidget(Visualizer3D* visualizer_3d, RobotSession* session,
                        QWidget* parent = nullptr);

    CamPanel* camPanel() const { return cam_panel_; }
    // Una fila debajo del visor 3D (leyenda y botón del rastro)
    void add3DFooter(QWidget* footer);
    // Robot: el botón "Solo virtual" pide llevar el trabajo a esa sección
    void setCamTarget(CamPanel::Target target) { cam_panel_->setTarget(target); }
    // Recibe un trabajo de otra sección y muestra la pestaña CAM
    void adoptToolpath(const Toolpath& toolpath, const QString& origin);

signals:
    void sendToVirtualRequested(const Toolpath& toolpath);

private:
    void onSimulateToolpath(const Toolpath& toolpath);
    void onExecuteToolpath(const Toolpath& toolpath);

    RobotSession* session_;
    Visualizer3D* visualizer_3d_;
    CamPanel* cam_panel_;
    CamPreviewWidget* cam_preview_;
    QTabWidget* tab_widget_;
    class QVBoxLayout* layout_3d_ = nullptr;
};
