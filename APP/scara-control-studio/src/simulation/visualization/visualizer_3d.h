#pragma once
#include <QOpenGLWidget>
#include <QOpenGLFunctions>
#include <QMatrix4x4>
#include <QVector3D>
#include <QTimer>
#include <QPainter>
#include <vector>
#include "scara_model.h"
#include "scara_explode.h"

// Forward declaration
class ForwardKinematics;

struct RobotPose {
    double theta1;
    double theta2;
    double z;
    bool laser_on;
};

struct TrajectoryLine {
    QVector3D start;
    QVector3D end;
    QVector3D color;
};

class Visualizer3D : public QOpenGLWidget, protected QOpenGLFunctions {
    Q_OBJECT
    
public:
    explicit Visualizer3D(QWidget* parent = nullptr);
    ~Visualizer3D();
    
    // Configuración del robot
    void set_robot_parameters(double link1_length, double link2_length);
    void set_forward_kinematics(ForwardKinematics* fk) { forward_kinematics_ = fk; }
    void set_angle_offset(double offset_theta1, double offset_theta2) {
        angle_offset_theta1_ = offset_theta1;
        angle_offset_theta2_ = offset_theta2;
    }
    
    // z del perfil en la que el carro toca el limit switch (referencia del modelo 3D)
    void set_model_z_reference(double z_home) { model_z_reference_ = z_home; update(); }

    // Actualización de estado (ángulos en el marco FÍSICO, con angle_offset)
    void update_robot_pose(double theta1, double theta2, double z, bool laser_on);
    void add_trajectory_line(const QVector3D& start, const QVector3D& end, bool laser_on, int laser_power = 255);
    void add_trajectory_point(const QVector3D& point, bool laser_on, int laser_power = 255);
    void clear_trajectory();

    // Rastro de la herramienta (mm, mismo marco que la trayectoria). Es aparte
    // de la trayectoria: clear_trajectory() no lo borra.
    void set_tool_trail(const std::vector<QVector3D>& points) { tool_trail_ = points; update(); }
    // Marcador del destino (cruz y círculo); visible = false lo quita
    void set_target_marker(bool visible, const QVector3D& position = QVector3D()) {
        show_target_ = visible;
        target_ = position;
        update();
    }
    
    // Control de visualización
    void set_show_workspace(bool show) { show_workspace_ = show; update(); }
    void set_show_coordinates(bool show) { show_coordinates_ = show; update(); }
    void reset_camera();

    // ---- Explorar: vista explosionada ----
    // Mientras está activa se dibuja la pose de dibujo con los offsets de la
    // escena; la pose del robot se sigue guardando (un movimiento en curso
    // continúa) y al salir se ve la posición actual. No se dibujan rastro,
    // destino ni líneas de trayectoria (se conservan para la salida).
    // La cámara de Explorar es propia: al salir vuelve la anterior.
    void enter_explode();
    void exit_explode();
    bool explode_active() const { return explode_active_; }
    // reframe: encuadra lo visible conservando el giro de la cámara
    void set_explode_scene(const scara_explode::Scene& scene, bool reframe = true);
    const scara_explode::Scene& explode_scene() const { return explode_scene_; }
    struct ExplodeLabel {
        QString text;
        std::vector<std::size_t> parts;   // la primera da el punto que señala
    };
    void set_explode_labels(const std::vector<ExplodeLabel>& labels);
    void set_selected_parts(const std::vector<std::size_t>& parts);   // vacío = ninguna
    const std::vector<std::size_t>& selected_parts() const { return selected_parts_; }
    void frame_explode();                     // giro por defecto y encuadre
    int pick_at(const QPointF& pos) const;    // pieza visible bajo el cursor o -1
    QPointF project(const QVector3D& world) const;   // mundo → pantalla
    scara_explode::Camera camera() const;     // la que se está usando
    // Pose con la que se dibuja un cuerpo (en Explorar, la de dibujo)
    scara_model::Pose drawn_pose(scara_model::Body body) const;
    struct PlacedLabel {
        QString text;
        QPointF anchor;   // lo que señala
        QPointF at;       // punto de la etiqueta donde empieza la línea guía
        bool left;
        bool selected;
        QRectF text_rect;   // donde va el texto completo (nunca se recorta)
    };
    std::vector<PlacedLabel> placed_labels() const;
    // Letra de las etiquetas y ancho de sus columnas para los textos actuales
    static QFont label_font();
    scara_explode::LabelFit label_fit() const;
    double label_height() const;               // alto de cada etiqueta (1 o más líneas)
    double explode_width_fraction() const;     // parte del ancho para el modelo al encuadrar
    // Lo pinta la capa de encima del visor (etiquetas, líneas guía y ayuda)
    void paint_explode_overlay(QPainter& painter);

signals:
    // Clic (sin arrastrar) en Explorar: pieza elegida, o -1 si fue en vacío
    void partClicked(int part);

protected:
    void initializeGL() override;
    void resizeGL(int w, int h) override;
    void paintGL() override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;
    void mouseDoubleClickEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void resizeEvent(QResizeEvent* event) override;
    void keyPressEvent(QKeyEvent* event) override;
    
private:
    // Parámetros del robot
    double link1_length_;
    double link2_length_;
    double angle_offset_theta1_ = 0.0;
    double angle_offset_theta2_ = 0.0;
    RobotPose current_pose_;
    ForwardKinematics* forward_kinematics_;
    
    // Trayectoria
    std::vector<TrajectoryLine> trajectory_lines_;
    std::vector<QVector3D> tool_trail_;
    bool show_target_ = false;
    QVector3D target_;
    
    // Cámara
    double camera_angle_h_;
    double camera_angle_v_;
    double camera_pan_x_;
    double camera_pan_y_;
    double ortho_size_;
    QPoint last_mouse_pos_;
    QPoint press_pos_;
    bool dragged_ = false;          // el botón se movió: es arrastre, no clic
    bool after_double_ = false;     // la suelta que sigue a un doble clic no elige

    // Explorar
    bool explode_active_ = false;
    scara_explode::Scene explode_scene_;
    scara_explode::Camera explode_camera_;
    std::vector<ExplodeLabel> explode_labels_;
    std::vector<std::size_t> selected_parts_;
    void paint_explode();
    QWidget* explode_overlay_ = nullptr;
    static constexpr double kLabelHeight = 18.0;
    void refit_explode();
    QMatrix4x4 explode_transform() const;   // proyección × vista
    
    // Modelo 3D: una display list por pieza (scara_parts::sharedModel)
    struct ModelPart {
        GLuint list;
        scara_model::Body body;
        scara_model::Material material;
        std::size_t index;   // posición en el catálogo de piezas
    };
    std::vector<ModelPart> model_parts_;
    bool show_model_ = true;
    double model_z_reference_ = 170.0;

    // Opciones de visualización
    bool show_workspace_;
    bool show_coordinates_;
    
    // Métodos de dibujo
    void draw_grid();
    void draw_workspace();
    void draw_coordinate_axes();
    void draw_robot();      // esquema de líneas
    void draw_model();      // mallas del CAD
    void draw_trajectory();
    void draw_tool_trail();
    void draw_target_marker();
    void draw_laser_beam(double x, double y, double z_top); // punta del efector en XY
    QPointF tool_position() const;

    void load_model();
    void release_model();
    bool model_visible() const; // modelo activado, cargado y compatible con el perfil
};