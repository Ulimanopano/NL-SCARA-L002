#include "cam_panel.h"
#include <cmath>
#include <QSignalBlocker>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QTextEdit>
#include <QProgressBar>
#include <QGroupBox>
#include <QFormLayout>
#include <QGridLayout>
#include <QFileDialog>
#include <QFileInfo>
#include <QSettings>
#include <QStandardPaths>
#include "../../cam/loaders/design_loader.h"
#include "../../cam/processors/image_processor.h"
#include "../../cam/generators/path_generator.h"
#include "../../cam/generators/raster_generator.h"

CamPanel::CamPanel(QWidget* parent)
    : QWidget(parent) {
    setObjectName("camPanel");

    // Initialize CAM components
    design_loader_ = std::make_unique<DesignLoader>();
    image_processor_ = std::make_unique<ImageProcessor>();
    path_generator_ = std::make_unique<PathGenerator>();
    raster_generator_ = std::make_unique<RasterGenerator>();

    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(8, 8, 8, 8);
    layout->setSpacing(6);

    auto make_form = [](QGroupBox* group) {
        auto* form = new QFormLayout(group);
        form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
        return form;
    };

    // Estado y progreso
    status_label_ = new QLabel("Estado: Listo");
    layout->addWidget(status_label_);
    progress_bar_ = new QProgressBar();
    progress_bar_->setRange(0, 100);
    progress_bar_->setValue(0);
    layout->addWidget(progress_bar_);

    // Pasos, en el orden en que se usan
    auto* steps = new QGridLayout();
    steps->setSpacing(6);
    load_image_btn_ = new QPushButton("🖼️ Cargar imagen");
    process_image_btn_ = new QPushButton("🔍 Procesar imagen");
    generate_path_btn_ = new QPushButton("🔄 Generar trayectoria");
    simulate_btn_ = new QPushButton();
    simulate_btn_->setObjectName("soloVirtualButton");
    execute_btn_ = new QPushButton();
    execute_btn_->setObjectName("executeButton");
    steps->addWidget(load_image_btn_, 0, 0);
    steps->addWidget(process_image_btn_, 0, 1);
    steps->addWidget(generate_path_btn_, 1, 0);
    steps->addWidget(simulate_btn_, 1, 1);
    steps->addWidget(execute_btn_, 2, 0, 1, 2);
    layout->addLayout(steps);

    // Por qué "Cargar imagen" está deshabilitado (ver setLoadBlocker)
    load_lock_label_ = new QLabel();
    load_lock_label_->setObjectName("lockReason");
    load_lock_label_->setWordWrap(true);
    load_lock_label_->setVisible(false);
    layout->addWidget(load_lock_label_);

    // Modo de grabado
    mode_group_ = new QGroupBox("Modo de grabado");
    mode_form_ = make_form(mode_group_);

    engraving_mode_combo_ = new QComboBox();
    engraving_mode_combo_->addItem("Vectorial (Contorno)", "vectorial");
    engraving_mode_combo_->addItem("Contorneado (Offset)", "contorneado");
    engraving_mode_combo_->addItem("Raster (foto en escala de grises)", "raster");
    mode_form_->addRow("Modo:", engraving_mode_combo_);

    offset_spin_ = new QDoubleSpinBox();
    offset_spin_->setRange(0, 5.0);
    offset_spin_->setValue(0.5);
    offset_spin_->setSingleStep(0.1);
    offset_spin_->setSuffix(" mm");
    mode_form_->addRow("Offset:", offset_spin_);

    detail_combo_ = new QComboBox();
    detail_combo_->addItem("Bajo", static_cast<int>(RasterDetail::Low));
    detail_combo_->addItem("Medio", static_cast<int>(RasterDetail::Medium));
    detail_combo_->addItem("Alto", static_cast<int>(RasterDetail::High));
    detail_combo_->setCurrentIndex(1); // Medio por defecto
    mode_form_->addRow("Detalle:", detail_combo_);

    invert_power_check_ = new QCheckBox("Invertir: claro = más potencia");
    mode_form_->addRow(invert_power_check_);

    feedrate_spin_ = new QDoubleSpinBox();
    feedrate_spin_->setRange(10, 5000);
    feedrate_spin_->setValue(1000);
    feedrate_spin_->setSingleStep(50);
    feedrate_spin_->setSuffix(" mm/min");
    mode_form_->addRow("Velocidad de grabado:", feedrate_spin_);

    // Potencia del láser en % (FluidNC: S0..S1000 = 0..100 %)
    power_spin_ = new QDoubleSpinBox();
    power_spin_->setObjectName("camPower");
    power_spin_->setRange(0, 100);
    power_spin_->setDecimals(1);
    power_spin_->setSingleStep(5);
    power_spin_->setValue(10);   // bajo para las primeras pruebas
    power_spin_->setSuffix(" %");
    power_spin_->setToolTip("Potencia máxima del láser en el trabajo.\n"
                            "Se envía como M4 S (0 a 1000 = 0 a 100 %).\n"
                            "En raster, los tonos claros usan menos que este máximo.");
    mode_form_->addRow("Potencia del láser:", power_spin_);
    layout->addWidget(mode_group_);

    // Posición de grabado (esquina del diseño sobre la mesa)
    position_group_ = new QGroupBox("Posición de grabado");
    auto* position_form = make_form(position_group_);
    pos_x_spin_ = new QDoubleSpinBox();
    pos_x_spin_->setRange(-500, 500);
    pos_x_spin_->setValue(-50);   // un diseño de 100 x 100 mm queda al alcance del brazo
    pos_x_spin_->setSuffix(" mm");
    position_form->addRow("X:", pos_x_spin_);

    pos_y_spin_ = new QDoubleSpinBox();
    pos_y_spin_->setRange(-500, 500);
    pos_y_spin_->setValue(200);
    pos_y_spin_->setSuffix(" mm");
    position_form->addRow("Y:", pos_y_spin_);

    pos_z_spin_ = new QDoubleSpinBox();
    pos_z_spin_->setObjectName("camWorkZ");
    pos_z_spin_->setRange(0, 170);
    pos_z_spin_->setDecimals(1);
    pos_z_spin_->setValue(3);
    pos_z_spin_->setSingleStep(0.5);
    pos_z_spin_->setSuffix(" mm");
    pos_z_spin_->setToolTip("Altura de corte (eje Z). Menos = el brazo baja más.\n"
                            "Rango: el recorrido de Z. Al empezar y terminar sube a safe_z.");
    position_form->addRow("Z:", pos_z_spin_);
    layout->addWidget(position_group_);

    // Procesamiento de la imagen (modos vectoriales)
    params_group_ = new QGroupBox("Procesamiento de la imagen");
    auto* params_form = make_form(params_group_);
    auto* threshold_row = new QHBoxLayout();
    threshold_slider_ = new QSlider(Qt::Horizontal);
    threshold_slider_->setRange(0, 255);
    threshold_slider_->setValue(100);
    threshold_row->addWidget(threshold_slider_, 1);
    threshold_label_ = new QLabel("100");
    threshold_label_->setMinimumWidth(30);
    threshold_row->addWidget(threshold_label_);
    params_form->addRow("Umbral:", threshold_row);

    min_area_spin_ = new QDoubleSpinBox();
    min_area_spin_->setRange(0.01, 10.0);
    min_area_spin_->setValue(0.1);
    min_area_spin_->setSingleStep(0.01);
    min_area_spin_->setSuffix(" mm²");
    params_form->addRow("Área mínima:", min_area_spin_);

    tolerance_spin_ = new QDoubleSpinBox();
    tolerance_spin_->setRange(0.01, 1.0);
    tolerance_spin_->setValue(0.05);
    tolerance_spin_->setSingleStep(0.01);
    tolerance_spin_->setSuffix(" mm");
    params_form->addRow("Tolerancia:", tolerance_spin_);
    layout->addWidget(params_group_);

    // Mensajes del CAM
    info_text_ = new QTextEdit();
    info_text_->setObjectName("console");
    info_text_->setReadOnly(true);
    info_text_->setMinimumHeight(70);
    info_text_->setMaximumHeight(120);
    info_text_->setPlainText("Panel CAM listo.\nAjusta los parámetros y carga una imagen.");
    layout->addWidget(info_text_);
    layout->addStretch();

    // Connect signals
    connect(load_image_btn_, &QPushButton::clicked, this, &CamPanel::requestImage);
    connect(process_image_btn_, &QPushButton::clicked, this, &CamPanel::onProcessImage);
    connect(generate_path_btn_, &QPushButton::clicked, this, &CamPanel::onGeneratePath);
    connect(simulate_btn_, &QPushButton::clicked, this, &CamPanel::onSimulate);
    connect(execute_btn_, &QPushButton::clicked, this, &CamPanel::onExecute);

    // Real-time parameter connections
    connect(threshold_slider_, &QSlider::valueChanged, [this](int value) {
        threshold_label_->setText(QString::number(value));
        onParameterChanged();
    });
    connect(min_area_spin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &CamPanel::onParameterChanged);
    connect(tolerance_spin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &CamPanel::onParameterChanged);
    connect(pos_x_spin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &CamPanel::regenerateToolpath);
    connect(pos_y_spin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &CamPanel::regenerateToolpath);
    // Z y potencia no cambian la trayectoria XY: se aplican al simular/ejecutar
    // Antes no estaba conectada: Ejecutar usaba la velocidad con la que se generó
    connect(feedrate_spin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &CamPanel::regenerateToolpath);
    connect(engraving_mode_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &CamPanel::onModeChanged);
    connect(offset_spin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &CamPanel::onModeChanged);
    connect(detail_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &CamPanel::onModeChanged);
    connect(invert_power_check_, &QCheckBox::toggled, this, &CamPanel::onModeChanged);

    // Sync initial visibility of mode-dependent controls (detail_combo_, invert_power_check_, offset_spin_)
    // with the default engraving mode selected in engraving_mode_combo_.
    onModeChanged();
    setTarget(Target::Robot);
}

CamPanel::~CamPanel() {}

void CamPanel::setTarget(Target target) {
    target_ = target;
    if (target_ == Target::Robot) {
        simulate_btn_->setText("🧪 Solo virtual");
        simulate_btn_->setToolTip("Lleva este trabajo a la sección \"Solo virtual\" para probarlo\n"
                                  "en el FluidNC simulado. No se envía nada al robot.");
        simulate_btn_->setVisible(true);
        execute_btn_->setText("Ejecutar en robot");
        execute_btn_->setToolTip("Envía el trabajo al robot físico. Requiere el robot conectado,\n"
                                 "quieto, sin alarma y con homing completo.\n"
                                 "El G-code se valida contra los límites antes de enviarse.");
    } else {
        simulate_btn_->setVisible(false);
        execute_btn_->setText("Ejecutar en simulador");
        execute_btn_->setToolTip("Envía el trabajo al FluidNC simulado, con las mismas reglas que el\n"
                                 "robot: quieto, sin alarma y con homing completo.");
    }
}

void CamPanel::setWorkZ(double work_z, double min_z, double max_z) {
    const QSignalBlocker block(pos_z_spin_);
    pos_z_spin_->setRange(min_z, max_z);
    pos_z_spin_->setValue(work_z);
}

double CamPanel::workZ() const { return pos_z_spin_->value(); }

double CamPanel::powerPercent() const { return power_spin_->value(); }

void CamPanel::adoptToolpath(const Toolpath& toolpath, const QString& origin) {
    // Trae su Z y su potencia: se muestran aquí para que el trabajo sea el mismo
    if (!std::isnan(toolpath.work_z)) pos_z_spin_->setValue(toolpath.work_z);
    power_spin_->setValue(toolpath.power_percent);
    setToolpath(toolpath);
    if (!toolpath.isValid()) return;
    setStatus("Trabajo recibido de " + origin);
    info_text_->append(QString("Trabajo recibido de %1: %2 contornos, %3 mm")
                           .arg(origin)
                           .arg(toolpath.contourCount())
                           .arg(toolpath.totalLength(), 0, 'f', 1));
}

void CamPanel::setStatus(const QString& status) {
    status_label_->setText("Estado: " + status);
}

void CamPanel::setProgress(int progress) {
    progress_bar_->setValue(progress);
}

void CamPanel::setToolpath(const Toolpath& toolpath) {
    current_toolpath_ = toolpath;
    const bool valid = current_toolpath_.isValid();
    simulate_btn_->setEnabled(valid);
    execute_btn_->setEnabled(valid);
    if (valid) {
        emit toolpathGenerated(current_toolpath_);
    } else {
        emit toolpathCleared();
    }
}

namespace {
    constexpr const char* kLastImageDirKey = "cam/last_image_dir";
}

void CamPanel::setLoadBlocker(std::function<QString()> blocker) {
    load_blocker_ = std::move(blocker);
    refreshLoadButton();
}

void CamPanel::refreshLoadButton() {
    const QString reason = load_blocker_ ? load_blocker_() : QString();
    load_image_btn_->setEnabled(reason.isEmpty());
    load_image_btn_->setToolTip(reason.isEmpty()
        ? QString("Elegir una imagen con el Explorador de Windows")
        : "No se puede abrir el Explorador ahora: " + reason);
    load_lock_label_->setText("⏳ Cargar imagen no disponible: " + reason);
    load_lock_label_->setVisible(!reason.isEmpty());
}

void CamPanel::setFileChooser(std::function<QString(const QString&)> chooser) {
    file_chooser_ = std::move(chooser);
}

QString CamPanel::imageStartDir() const {
    const QString last = QSettings().value(kLastImageDirKey).toString();
    if (!last.isEmpty() && QFileInfo(last).isDir()) {
        return last;
    }
    return QStandardPaths::writableLocation(QStandardPaths::DownloadLocation);
}

void CamPanel::requestImage() {
    // Se vuelve a comprobar justo antes de abrir: el botón pudo quedar
    // habilitado un instante después de empezar un movimiento.
    if (const QString reason = load_blocker_ ? load_blocker_() : QString(); !reason.isEmpty()) {
        info_text_->append("No se abre el selector de imagen: " + reason);
        refreshLoadButton();
        return;
    }

    const QString start_dir = imageStartDir();
    QString file_path;
    if (file_chooser_) {
        file_path = file_chooser_(start_dir);
    } else {
        // ÚNICA excepción a la regla de notice.h: Explorador nativo (modal).
        // Solo llega aquí si no hay nada en movimiento (ver arriba).
        file_path = QFileDialog::getOpenFileName(
            this, "Seleccionar imagen", start_dir,
            "Imágenes (*.png *.jpg *.jpeg *.bmp);;SVG (*.svg);;Todos los archivos (*.*)");
    }
    if (file_path.isEmpty()) {
        return;   // cancelado
    }
    QSettings().setValue(kLastImageDirKey, QFileInfo(file_path).absolutePath());
    loadImageFile(file_path);
}

void CamPanel::loadImageFile(const QString& file_path) {
    if (file_path.isEmpty()) {
        return;
    }

    // Lo del diseño anterior deja de valer, cargue o no la nueva imagen
    current_contours_.clear();
    invalidateToolpath();

    setStatus("Cargando imagen...");
    progress_bar_->setValue(10);

    current_image_ = design_loader_->loadImage(file_path);
    emit imageChanged(current_image_);

    if (current_image_.isValid()) {
        setStatus("Imagen cargada");
        progress_bar_->setValue(100);
        info_text_->append(QString("Imagen cargada: %1x%2 píxeles")
                          .arg(current_image_.image_size_px.width())
                          .arg(current_image_.image_size_px.height()));
        info_text_->append(QString("Tamaño físico: %1x%2 mm")
                          .arg(current_image_.physical_size_mm.width())
                          .arg(current_image_.physical_size_mm.height()));
    } else {
        setStatus("Error al cargar imagen");
        progress_bar_->setValue(0);
        info_text_->append("Error: No se pudo cargar la imagen");
        info_text_->append("Posibles causas:");
        info_text_->append("- Formato no soportado (usa PNG, JPG, BMP)");
        info_text_->append("- Imagen demasiado grande (máx. 4096x4096, 16MP)");
        info_text_->append("- Archivo corrupto o inaccesible");
    }
}

void CamPanel::onProcessImage() {
    if (!current_image_.isValid()) {
        info_text_->append("Error: No hay imagen cargada");
        return;
    }

    invalidateToolpath();

    QString mode = engraving_mode_combo_->currentData().toString();
    if (mode == "raster") {
        // El modo raster no binariza ni extrae contornos: usa el gris real
        // de la imagen directamente en onGeneratePath().
        current_contours_.clear();
        setStatus("Imagen lista para raster");
        progress_bar_->setValue(60);
        info_text_->append("Modo raster: no se extraen contornos, se usa el gris de la imagen directamente.");
        return;
    }

    setStatus("Procesando imagen...");
    progress_bar_->setValue(20);

    current_contours_ = image_processor_->processImage(current_image_);

    setStatus("Contornos generados");
    progress_bar_->setValue(60);
    info_text_->append(QString("Contornos encontrados: %1").arg(current_contours_.size()));

}

void CamPanel::onGeneratePath() {
    QString mode = engraving_mode_combo_->currentData().toString();
    QPointF offset(pos_x_spin_->value(), pos_y_spin_->value());

    if (mode == "raster") {
        if (!current_image_.isValid()) {
            info_text_->append("Error: No hay imagen cargada");
            invalidateToolpath();
            return;
        }

        setStatus("Generando raster...");
        progress_bar_->setValue(70);

        RasterDetail detail = static_cast<RasterDetail>(detail_combo_->currentData().toInt());
        raster_generator_->setDetail(detail);
        raster_generator_->setInvertPower(invert_power_check_->isChecked());
        raster_generator_->setFeedrate(feedrate_spin_->value());

        int target_lines = raster_generator_->targetLineCountForDetail();
        int target_columns = raster_generator_->targetColumnCountForDetail();

        Toolpath toolpath = raster_generator_->generateRaster(current_image_);

        for (Contour& contour : toolpath.contours) {
            for (QPointF& point : contour.points) {
                point += offset;
            }
        }

        if (raster_generator_->lastLineCount() < target_lines ||
            raster_generator_->lastColumnCount() < target_columns) {
            info_text_->append(QString("Aviso: la imagen es más chica que el detalle elegido; se redujo a %1x%2 líneas/columnas.")
                              .arg(raster_generator_->lastLineCount())
                              .arg(raster_generator_->lastColumnCount()));
        }

        setStatus("Trayectoria raster generada");
        progress_bar_->setValue(100);
        info_text_->append(QString("Raster: %1 líneas de barrido").arg(toolpath.contourCount()));
        info_text_->append(QString("Posición: X=%1, Y=%2, Z=%3 mm")
                          .arg(pos_x_spin_->value(), 0, 'f', 1)
                          .arg(pos_y_spin_->value(), 0, 'f', 1)
                          .arg(pos_z_spin_->value(), 0, 'f', 1));

        setToolpath(toolpath);
        return;
    }

    if (current_contours_.empty()) {
        info_text_->append("Error: No hay contornos para procesar");
        invalidateToolpath();
        return;
    }

    setStatus("Generando trayectoria...");
    progress_bar_->setValue(70);

    std::vector<Contour> positioned_contours = current_contours_;

    // Apply offset to all contours
    for (auto& contour : positioned_contours) {
        for (auto& point : contour.points) {
            point += offset;
        }
    }

    Toolpath toolpath = path_generator_->generatePath(positioned_contours);
    toolpath.feedrate = feedrate_spin_->value();

    if (mode == "contorneado") {
        // TODO: Implement offset path generation
        info_text_->append("Modo contorneado: pendiente de implementar");
    }

    setStatus("Trayectoria generada");
    progress_bar_->setValue(100);
    info_text_->append(QString("Trayectoria creada con %1 contornos")
                      .arg(toolpath.contourCount()));
    info_text_->append(QString("Longitud total: %1 mm").arg(toolpath.totalLength(), 0, 'f', 2));
    info_text_->append(QString("Posición: X=%1, Y=%2, Z=%3 mm")
                      .arg(pos_x_spin_->value(), 0, 'f', 1)
                      .arg(pos_y_spin_->value(), 0, 'f', 1)
                      .arg(pos_z_spin_->value(), 0, 'f', 1));

    setToolpath(toolpath);
}

void CamPanel::onParameterChanged() {
    if (!current_image_.isValid()) return;

    // Update processor parameters
    image_processor_->setThreshold(threshold_slider_->value());
    image_processor_->setMinContourArea(min_area_spin_->value());
    image_processor_->setSimplifyTolerance(tolerance_spin_->value());

    // Re-process image with new parameters
    setStatus("Actualizando parámetros...");
    progress_bar_->setValue(30);

    current_contours_ = image_processor_->processImage(current_image_);

    setStatus("Parámetros actualizados");
    progress_bar_->setValue(60);
    info_text_->append(QString("Contornos: %1 (umbral: %2)")
                      .arg(current_contours_.size())
                      .arg(threshold_slider_->value()));

    // Con contornos se regenera; sin ellos la trayectoria anterior ya no vale
    if (!current_contours_.empty()) {
        onGeneratePath();
    } else {
        invalidateToolpath();
    }
}

QPointF CamPanel::placement() const {
    return QPointF(pos_x_spin_->value(), pos_y_spin_->value());
}

void CamPanel::regenerateToolpath() {
    emit placementChanged(placement());
    QString mode = engraving_mode_combo_->currentData().toString();
    if (mode == "raster") {
        if (current_image_.isValid()) {
            onGeneratePath();
        } else {
            invalidateToolpath();
        }
        return;
    }

    // Regenerate toolpath with new position
    if (!current_contours_.empty()) {
        onGeneratePath();
    } else {
        invalidateToolpath();
    }
}

void CamPanel::onModeChanged() {
    QString mode = engraving_mode_combo_->currentData().toString();
    bool is_raster = (mode == "raster");

    // Se ocultan fila completa (etiqueta incluida) las opciones que no aplican
    mode_form_->setRowVisible(detail_combo_, is_raster);
    mode_form_->setRowVisible(invert_power_check_, is_raster);
    params_group_->setVisible(!is_raster);   // raster no binariza la imagen
    offset_spin_->setEnabled(mode == "contorneado");

    if (mode == "vectorial") {
        info_text_->append("Modo: Grabado vectorial (contorno)");
    } else if (mode == "contorneado") {
        info_text_->append(QString("Modo: Contorneado (offset: %1 mm)")
                          .arg(offset_spin_->value(), 0, 'f', 1));
    } else if (mode == "raster") {
        info_text_->append("Modo: Raster (foto en escala de grises)");
    }

    // Se regenera con el modo nuevo; si no se puede, la anterior ya no vale
    if (is_raster ? current_image_.isValid() : !current_contours_.empty()) {
        onGeneratePath();
    } else {
        invalidateToolpath();
    }
}

void CamPanel::onSimulate() {
    if (!current_toolpath_.isValid()) {
        info_text_->append("Error: No hay trayectoria para simular");
        return;
    }

    setStatus("Preparando simulación 3D...");
    progress_bar_->setValue(80);

    // FLUJO CORRECTO: Toolpath → Trajectory (simulación)
    // No usamos CamTrajectory aquí, vamos directo a simulación
    
    setStatus("Simulación lista");
    progress_bar_->setValue(100);

    info_text_->append(QString("Toolpath listo para simulación 3D"));
    info_text_->append(QString("Contornos: %1, Longitud: %2 mm")
                      .arg(current_toolpath_.contourCount())
                      .arg(current_toolpath_.totalLength(), 0, 'f', 2));

    // Emitir señal con el Toolpath (no CamTrajectory), con Z y potencia actuales
    Toolpath job = current_toolpath_;
    job.work_z = pos_z_spin_->value();
    job.power_percent = power_spin_->value();
    emit simulateToolpath(job);
}

void CamPanel::onExecute() {
    if (!current_toolpath_.isValid()) {
        info_text_->append("Error: No hay trayectoria para ejecutar");
        return;
    }

    setStatus("Preparando ejecución en robot...");
    progress_bar_->setValue(90);

    setStatus("Ejecución lista");
    progress_bar_->setValue(100);

    info_text_->append("Toolpath listo para ejecución en ESP32");

    // Emitir señal para ejecución, con Z y potencia actuales
    Toolpath job = current_toolpath_;
    job.work_z = pos_z_spin_->value();
    job.power_percent = power_spin_->value();
    info_text_->append(QString("Potencia máx. %1 %, Z de corte %2 mm")
                           .arg(job.power_percent, 0, 'f', 1)
                           .arg(job.work_z, 0, 'f', 1));
    emit executeToolpath(job);
}