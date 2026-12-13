#pragma once
#include <QGroupBox>
#include <QFormLayout>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QTextEdit>
#include <QProgressBar>
#include <QSlider>
#include <QSpinBox>
#include <QDoubleSpinBox>
#include <QComboBox>
#include <QCheckBox>
#include <QGroupBox>
#include <memory>
#include <functional>
#include "../../cam/core/image_data.h"
#include "../../cam/core/contour.h"
#include "../../cam/core/toolpath.h"
#include "../../cam/loaders/design_loader.h"
#include "../../cam/processors/image_processor.h"
#include "../../cam/generators/path_generator.h"
#include "../../cam/generators/raster_generator.h"

class CamPanel : public QWidget {
    Q_OBJECT

public:
    explicit CamPanel(QWidget* parent = nullptr);
    ~CamPanel();

    // Robot: "Solo virtual" lleva el trabajo a esa sección y "Ejecutar en
    // robot" lo envía al robot. Simulator: solo "Ejecutar en simulador".
    enum class Target { Robot, Simulator };
    void setTarget(Target target);
    Target target() const { return target_; }

    // Recibe una trayectoria ya hecha (la que manda "Físico-virtual" a
    // "Solo virtual"); queda como la trayectoria vigente de este panel.
    void adoptToolpath(const Toolpath& toolpath, const QString& origin);

    void setStatus(const QString& status);
    void setProgress(int progress);

    // Hay una trayectoria vigente para la imagen y los parámetros actuales
    bool hasToolpath() const { return current_toolpath_.isValid(); }
    const Toolpath& currentToolpath() const { return current_toolpath_; }
    // Posición de grabado X/Y (mm): esquina de la imagen sobre la mesa
    QPointF placement() const;

    // Altura de corte (Z, mm) y su rango: el del eje Z del perfil.
    // work_z = valor inicial (motion.work_z del perfil).
    void setWorkZ(double work_z, double min_z, double max_z);
    double workZ() const;
    // Potencia máxima del láser en % (0-100)
    double powerPercent() const;

    // --- Selector de imagen (Explorador nativo de Windows) ---
    // El diálogo nativo tiene su propio bucle de mensajes: mientras está abierto
    // PARO y Esc no responden. Por eso solo se abre cuando no hay nada que parar.
    // blocker() devuelve el motivo para no abrirlo (vacío = se puede).
    void setLoadBlocker(std::function<QString()> blocker);
    // Vuelve a mirar blocker() y habilita o deshabilita "Cargar imagen"
    void refreshLoadButton();
    // Para pruebas: reemplaza al Explorador. Recibe la carpeta inicial y
    // devuelve la ruta elegida (vacía = cancelar).
    void setFileChooser(std::function<QString(const QString& start_dir)> chooser);
    // Carpeta donde se abrirá el selector: la última usada o Descargas
    QString imageStartDir() const;

public slots:
    // "Cargar imagen": comprueba el bloqueo justo antes de abrir el selector
    void requestImage();
    // Carga una imagen. Invalida el diseño anterior aunque la carga falle.
    void loadImageFile(const QString& file_path);

signals:
    // Imagen actual; inválida si la carga falló (la vista previa se vacía)
    void imageChanged(const ImageData& image);
    void toolpathGenerated(const Toolpath& toolpath);
    // La trayectoria anterior ya no corresponde a la imagen/parámetros actuales
    void toolpathCleared();
    // Cambió la posición de grabado (la vista previa mueve la imagen)
    void placementChanged(const QPointF& placement_mm);
    void simulateToolpath(const Toolpath& toolpath);  // CONEXIÓN CORRECTA: Toolpath → Simulación

    void executeToolpath(const Toolpath& toolpath);

private slots:
    void onProcessImage();
    void onGeneratePath();
    void onSimulate();          // Simular trayectoria en 3D
    void onParameterChanged();  // Real-time parameter updates
    // Posición o velocidad de grabado cambiaron: regenera o invalida
    void regenerateToolpath();
    void onModeChanged();

    void onExecute();

private:
    // Único lugar donde cambia la trayectoria: habilita Simular/Ejecutar solo
    // si es válida y avisa a la vista previa (toolpathGenerated / toolpathCleared)
    void setToolpath(const Toolpath& toolpath);
    void invalidateToolpath() { setToolpath(Toolpath()); }

    std::function<QString()> load_blocker_;
    std::function<QString(const QString&)> file_chooser_;
    QLabel* load_lock_label_ = nullptr;

    // CAM components
    std::unique_ptr<DesignLoader> design_loader_;
    std::unique_ptr<ImageProcessor> image_processor_;
    std::unique_ptr<PathGenerator> path_generator_;
    std::unique_ptr<RasterGenerator> raster_generator_;

    // Current data
    ImageData current_image_;
    std::vector<Contour> current_contours_;
    Toolpath current_toolpath_;

    // UI components
    QLabel* status_label_;
    QProgressBar* progress_bar_;
    QTextEdit* info_text_;
    QPushButton* load_image_btn_;
    QPushButton* process_image_btn_;
    QPushButton* generate_path_btn_;
    QPushButton* simulate_btn_;
    QPushButton* execute_btn_;
    Target target_ = Target::Robot;

    // Real-time parameter controls
    QGroupBox* params_group_;
    QSlider* threshold_slider_;
    QLabel* threshold_label_;
    QDoubleSpinBox* min_area_spin_;
    QDoubleSpinBox* tolerance_spin_;

    // Positioning controls
    QGroupBox* position_group_;
    QDoubleSpinBox* pos_x_spin_;
    QDoubleSpinBox* pos_y_spin_;
    QDoubleSpinBox* pos_z_spin_;

    // Engraving mode
    QGroupBox* mode_group_;
    QFormLayout* mode_form_;
    QComboBox* engraving_mode_combo_;
    QDoubleSpinBox* offset_spin_;
    QDoubleSpinBox* feedrate_spin_;
    QDoubleSpinBox* power_spin_;
    QComboBox* detail_combo_;
    QCheckBox* invert_power_check_;
};