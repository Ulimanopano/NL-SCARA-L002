#include "visualization_widget.h"
#include "fit_scroll_area.h"
#include <QSplitter>
#include <QTabWidget>
#include <QVBoxLayout>
#include "../../app/robot_session.h"
#include "../../cam/preview/cam_preview_widget.h"
#include "../../simulation/visualization/visualizer_3d.h"

VisualizationWidget::VisualizationWidget(Visualizer3D* visualizer_3d,
                                         RobotSession* session, QWidget* parent)
    : QWidget(parent), session_(session), visualizer_3d_(visualizer_3d) {

    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);

    tab_widget_ = new QTabWidget();

    // Vista 3D
    auto* tab_3d = new QWidget();
    layout_3d_ = new QVBoxLayout(tab_3d);
    layout_3d_->addWidget(visualizer_3d_, 1);
    tab_widget_->addTab(tab_3d, "🎯 3D");

    // CAM: controles (con scroll) a la izquierda y vista previa a la derecha
    cam_panel_ = new CamPanel();
    if (session_) {
        // Z de corte: la del perfil, dentro del recorrido de Z
        const scara::RobotSpec& spec = session_->spec();
        cam_panel_->setWorkZ(spec.work_z_mm, spec.z.min, spec.z.max);
    }
    auto* cam_scroll = new FitScrollArea(cam_panel_);

    cam_preview_ = new CamPreviewWidget();

    auto* cam_splitter = new QSplitter(Qt::Horizontal);
    cam_splitter->setObjectName("camSplitter");
    cam_splitter->setChildrenCollapsible(false);
    cam_splitter->addWidget(cam_scroll);
    cam_splitter->addWidget(cam_preview_);
    cam_splitter->setStretchFactor(0, 0);
    cam_splitter->setStretchFactor(1, 1);
    cam_splitter->setSizes({380, 700});
    tab_widget_->addTab(cam_splitter, "🔧 CAM");

    connect(cam_panel_, &CamPanel::imageChanged, cam_preview_, &CamPreviewWidget::setImage);
    connect(cam_panel_, &CamPanel::toolpathGenerated, cam_preview_, &CamPreviewWidget::setToolpath);
    connect(cam_panel_, &CamPanel::toolpathCleared, cam_preview_, &CamPreviewWidget::clearToolpath);
    // La imagen se dibuja donde caerá: en la posición de grabado
    cam_preview_->setPlacement(cam_panel_->placement());
    connect(cam_panel_, &CamPanel::placementChanged, cam_preview_, &CamPreviewWidget::setPlacement);
    connect(cam_panel_, &CamPanel::simulateToolpath, this, &VisualizationWidget::onSimulateToolpath);
    connect(cam_panel_, &CamPanel::executeToolpath, this, &VisualizationWidget::onExecuteToolpath);

    // "Cargar imagen" abre un diálogo nativo que bloquea PARO/Esc: solo sin movimiento
    if (session_) {
        cam_panel_->setLoadBlocker([session = session_]() { return session->busyReason(); });
        connect(session_, &RobotSession::motionChanged, cam_panel_, &CamPanel::refreshLoadButton);
        connect(session_, &RobotSession::connectionChanged, cam_panel_, &CamPanel::refreshLoadButton);
    }

    layout->addWidget(tab_widget_);
}

void VisualizationWidget::onSimulateToolpath(const Toolpath& toolpath) {
    // "Solo virtual": el trabajo se prueba en esa sección, nunca aquí
    if (cam_panel_->target() == CamPanel::Target::Robot) {
        emit sendToVirtualRequested(toolpath);
    }
}

void VisualizationWidget::add3DFooter(QWidget* footer) {
    layout_3d_->addWidget(footer);
}

void VisualizationWidget::adoptToolpath(const Toolpath& toolpath, const QString& origin) {
    cam_panel_->adoptToolpath(toolpath, origin);
    tab_widget_->setCurrentIndex(1);   // pestaña CAM, con "Ejecutar en simulador"
}

void VisualizationWidget::onExecuteToolpath(const Toolpath& toolpath) {
    if (session_) {
        session_->executeToolpath(toolpath);
    }
}
