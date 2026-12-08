#include "visualizer_3d.h"
#include "scara_parts.h"
#include "../kinematics/forward_kinematics.h"
#include <QMouseEvent>
#include <QDebug>
#include <QFontMetricsF>
#include <QFile>
#include <QKeyEvent>
#include <QResizeEvent>
#include <QSurfaceFormat>
#include <algorithm>
#include <cmath>

namespace {
// Capa transparente encima del visor para las etiquetas de Explorar
class ExplodeOverlay : public QWidget {
public:
    explicit ExplodeOverlay(Visualizer3D* visualizer)
        : QWidget(visualizer), visualizer_(visualizer) {
        setAttribute(Qt::WA_TransparentForMouseEvents);   // clics y giros llegan al visor
        setAttribute(Qt::WA_NoSystemBackground);
        hide();
    }
protected:
    void paintEvent(QPaintEvent*) override {
        QPainter painter(this);
        visualizer_->paint_explode_overlay(painter);
    }
private:
    Visualizer3D* visualizer_;
};

// Cámara inicial: tres cuartos, con X a la derecha y Y hacia el fondo
constexpr double kDefaultAngleH = 35.0;
constexpr double kDefaultAngleV = 62.0;
constexpr double kDefaultOrthoSize = 360.0;
constexpr double kModelCenterZ = 220.0; // altura que queda al centro con el modelo
constexpr double kSchemeCenterZ = 85.0; // ídem con el esquema de líneas
}

Visualizer3D::Visualizer3D(QWidget* parent)
    : QOpenGLWidget(parent), link1_length_(228.0), link2_length_(136.5),
      forward_kinematics_(nullptr),
      camera_angle_h_(kDefaultAngleH), camera_angle_v_(kDefaultAngleV),
      camera_pan_x_(0), camera_pan_y_(0),
      ortho_size_(kDefaultOrthoSize), show_workspace_(true), show_coordinates_(true) {
    
    QSurfaceFormat surface = format();
    surface.setSamples(4); // bordes suaves en el modelo
    setFormat(surface);

    current_pose_ = {0, 0, 0, false};
    // Pequeño a propósito: la ventana debe caber en 1366x768
    setMinimumSize(360, 300);
    setMouseTracking(true);
    setFocusPolicy(Qt::StrongFocus);
    explode_overlay_ = new ExplodeOverlay(this);
}

Visualizer3D::~Visualizer3D() {
    if (context()) {
        makeCurrent();
        release_model();
        doneCurrent();
    }
}

void Visualizer3D::set_robot_parameters(double link1_length, double link2_length) {
    link1_length_ = link1_length;
    link2_length_ = link2_length;
    update();
}

void Visualizer3D::update_robot_pose(double theta1, double theta2, double z, bool laser_on) {
    current_pose_.theta1 = theta1;
    current_pose_.theta2 = theta2;
    current_pose_.z = z;
    current_pose_.laser_on = laser_on;
    update();
}

void Visualizer3D::add_trajectory_line(const QVector3D& start, const QVector3D& end, bool laser_on, int laser_power) {
    TrajectoryLine line;
    line.start = start;
    line.end = end;

    if (laser_on) {
        float intensity = std::clamp(laser_power, 0, 255) / 255.0f;
        // Potencia baja: rojo tenue; potencia máxima (o modo vectorial, con
        // potencia fija): rojo intenso, igual que antes de este cambio.
        line.color = QVector3D(1.0f, 0.9f - 0.7f * intensity, 0.9f - 0.7f * intensity);
    } else {
        line.color = QVector3D(0.2f, 0.8f, 1.0f);
    }

    trajectory_lines_.push_back(line);
    update();
}

void Visualizer3D::add_trajectory_point(const QVector3D& point, bool laser_on, int laser_power) {
    // Crear una línea pequeña para representar el punto
    QVector3D start = point;
    QVector3D end = point + QVector3D(0, 0, 1); // Pequeña línea vertical
    add_trajectory_line(start, end, laser_on, laser_power);
}

void Visualizer3D::draw_tool_trail() {
    if (tool_trail_.size() < 2) return;
    // Igual que la trayectoria: con el modelo se dibuja sobre la mesa
    const bool on_table = model_visible();
    glLineWidth(2.0f);
    glColor3f(1.0f, 0.82f, 0.2f);   // amarillo
    glBegin(GL_LINE_STRIP);
    for (const QVector3D& p : tool_trail_) {
        glVertex3f(p.x(), p.y(), on_table ? 0.6f : p.z());
    }
    glEnd();
    glLineWidth(1.0f);
}

void Visualizer3D::draw_target_marker() {
    if (!show_target_) return;
    const bool on_table = model_visible();
    const float x = target_.x(), y = target_.y();
    const float z = on_table ? 0.7f : target_.z();
    constexpr float kRadius = 8.0f;
    glLineWidth(2.5f);
    glColor3f(1.0f, 0.3f, 0.9f);    // magenta
    glBegin(GL_LINE_LOOP);
    for (int i = 0; i < 32; ++i) {
        const double a = 2.0 * M_PI * i / 32.0;
        glVertex3f(x + kRadius * std::cos(a), y + kRadius * std::sin(a), z);
    }
    glEnd();
    glBegin(GL_LINES);
    glVertex3f(x - 1.6f * kRadius, y, z);
    glVertex3f(x + 1.6f * kRadius, y, z);
    glVertex3f(x, y - 1.6f * kRadius, z);
    glVertex3f(x, y + 1.6f * kRadius, z);
    glEnd();
    glLineWidth(1.0f);
}

void Visualizer3D::clear_trajectory() {
    trajectory_lines_.clear();
    update();
}

void Visualizer3D::initializeGL() {
    initializeOpenGLFunctions();
    glClearColor(0.104f, 0.104f, 0.104f, 1.0f);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_LINE_SMOOTH);
    glHint(GL_LINE_SMOOTH_HINT, GL_NICEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    // Si Qt recreó el contexto, las listas anteriores ya no existen
    model_parts_.clear();
    load_model();
}

void Visualizer3D::load_model() {
    // Una display list por pieza (79), con las mallas leídas una sola vez
    const scara_parts::Model& model = scara_parts::sharedModel();
    for (const QString& error : model.errors) {
        qWarning() << "Modelo 3D:" << error;
    }
    if (!model.ok()) {
        qWarning() << "No se cargó el modelo 3D del SCARA; se usa el esquema de líneas";
        return;
    }

    for (std::size_t i = 0; i < model.catalog.parts.size(); ++i) {
        const scara_parts::Part& part = model.catalog.parts[i];
        const GLuint list = glGenLists(1);
        if (list == 0) continue;
        glNewList(list, GL_COMPILE);
        glBegin(GL_TRIANGLES);
        for (const auto& triangle : model.meshes[i]) {
            glNormal3fv(triangle.normal);
            for (const auto& vertex : triangle.v) glVertex3fv(vertex);
        }
        glEnd();
        glEndList();
        model_parts_.push_back({list, part.body, part.material, i});
    }
}

void Visualizer3D::release_model() {
    for (const auto& part : model_parts_) {
        glDeleteLists(part.list, 1);
    }
    model_parts_.clear();
}

bool Visualizer3D::model_visible() const {
    // Las mallas solo corresponden a un robot con las medidas del CAD
    const bool same_size = std::abs(link1_length_ - scara_model::kLink1Mm) < 0.5 &&
                           std::abs(link2_length_ - scara_model::kLink2Mm) < 0.5;
    return show_model_ && same_size && !model_parts_.empty();
}

void Visualizer3D::resizeGL(int w, int h) {
    glViewport(0, 0, w, h);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    
    float aspect = (float)w / (float)h;
    
    if (aspect >= 1.0f) {
        glOrtho(-ortho_size_ * aspect, ortho_size_ * aspect,
                -ortho_size_, ortho_size_,
                -5000.0f, 5000.0f);
    } else {
        glOrtho(-ortho_size_, ortho_size_,
                -ortho_size_ / aspect, ortho_size_ / aspect,
                -5000.0f, 5000.0f);
    }
    
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
}

void Visualizer3D::paintGL() {
    if (explode_active_) {
        paint_explode();
        return;
    }
    // QPainter (texto) cambia el estado de OpenGL: se restablece en cada cuadro
    glUseProgram(0);
    glDisable(GL_SCISSOR_TEST);
    glDisable(GL_CULL_FACE);
    glDisable(GL_LIGHTING);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);
    glDepthMask(GL_TRUE);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glClearColor(0.104f, 0.104f, 0.104f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    
    // Configurar matriz de vista
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();

    // Luz fija respecto a la cámara (se define antes de girar la escena)
    const GLfloat light_direction[4] = {0.35f, 0.45f, 0.82f, 0.0f};
    const GLfloat light_ambient[4] = {0.38f, 0.38f, 0.38f, 1.0f};
    const GLfloat light_diffuse[4] = {0.70f, 0.70f, 0.70f, 1.0f};
    glLightfv(GL_LIGHT0, GL_POSITION, light_direction);
    glLightfv(GL_LIGHT0, GL_AMBIENT, light_ambient);
    glLightfv(GL_LIGHT0, GL_DIFFUSE, light_diffuse);
    
    glTranslated(camera_pan_x_, camera_pan_y_, 0); // pan en coordenadas de pantalla
    glRotated(-camera_angle_v_, 1, 0, 0);
    glRotated(-camera_angle_h_, 0, 0, 1);
    glTranslated(0, 0, -(model_visible() ? kModelCenterZ : kSchemeCenterZ));
    
    // Dibujar elementos
    draw_grid();
    
    if (show_coordinates_) {
        draw_coordinate_axes();
    }
    
    if (show_workspace_) {
        draw_workspace();
    }
    
    if (model_visible()) {
        draw_model();
    } else {
        draw_robot();
    }
    draw_trajectory();
    draw_tool_trail();
    draw_target_marker();
    
    // Overlay: solo zoom y ayuda. La posición se muestra en la tarjeta de
    // posición del panel izquierdo (un único lugar en toda la app).
    QPainter painter(this);
    painter.setPen(QColor(180, 180, 180));
    painter.setFont(QFont("Arial", 10));
    const QString zoom = QString("Zoom: %1%").arg(kDefaultOrthoSize/ortho_size_*100, 0, 'f', 0);
    painter.drawText(QRect(0, 8, width() - 12, 20), Qt::AlignRight | Qt::AlignVCenter, zoom);
    
    // Controles
    painter.setPen(QColor(180, 180, 180));
    QFont small_font("Arial", 10);
    painter.setFont(small_font);
    painter.drawText(10, height() - 75, "M: Modelo 3D / esquema");
    painter.drawText(10, height() - 60, "Rueda: Zoom");
    painter.drawText(10, height() - 45, "Click izq + arrastrar: Rotar");
    painter.drawText(10, height() - 30, "Click der + arrastrar: Pan");
    painter.drawText(10, height() - 15, "Doble click: Reset cámara");
    if (show_model_ && !model_visible()) {
        painter.setPen(QColor(255, 170, 0));
        painter.drawText(10, 20, model_parts_.empty()
            ? "Modelo 3D no disponible"
            : "Las medidas del perfil no coinciden con el modelo 3D");
    }
    painter.end();
}

void Visualizer3D::draw_grid() {
    glDisable(GL_DEPTH_TEST);
    glColor3f(0.156f, 0.156f, 0.156f);
    glBegin(GL_LINES);
    
    int grid_size = 500;
    int grid_step = 50;
    
    for (int i = -grid_size; i <= grid_size; i += grid_step) {
        glVertex3f(i, -grid_size, 0.01f);
        glVertex3f(i, grid_size, 0.01f);
        
        glVertex3f(-grid_size, i, 0.01f);
        glVertex3f(grid_size, i, 0.01f);
    }
    
    glEnd();
    glEnable(GL_DEPTH_TEST);
}

void Visualizer3D::draw_workspace() {
    glColor4f(0.267f, 0.533f, 1.0f, 0.3f);
    double radius = link1_length_ + link2_length_;
    int segments = 64;
    
    glBegin(GL_LINE_LOOP);
    for (int i = 0; i < segments; ++i) {
        double angle = 2.0 * M_PI * i / segments;
        glVertex3f(radius * cos(angle), radius * sin(angle), 0.0f);
    }
    glEnd();
}

void Visualizer3D::draw_coordinate_axes() {
    glLineWidth(4.0f);
    
    double axis_length = link1_length_ * 0.5;
    
    // X axis - Red
    glColor3f(1.0f, 0.0f, 0.0f);
    glBegin(GL_LINES);
    glVertex3f(0, 0, 0);
    glVertex3f(axis_length, 0, 0);
    glEnd();
    
    // Y axis - Green
    glColor3f(0.0f, 1.0f, 0.0f);
    glBegin(GL_LINES);
    glVertex3f(0, 0, 0);
    glVertex3f(0, axis_length, 0);
    glEnd();
    
    // Z axis - Blue
    glColor3f(0.0f, 0.0f, 1.0f);
    glBegin(GL_LINES);
    glVertex3f(0, 0, 0);
    glVertex3f(0, 0, axis_length);
    glEnd();
    
    glLineWidth(1.0f);
}

QPointF Visualizer3D::tool_position() const {
    // Usar ForwardKinematics si está disponible, sino usar cálculo local
    if (forward_kinematics_) {
        // Convertir físico → matemático antes de FK
        double theta1_math = current_pose_.theta1 - angle_offset_theta1_;
        double theta2_math = current_pose_.theta2 - angle_offset_theta2_;
        auto [end_x, end_y, end_z] = forward_kinematics_->calculate(theta1_math, theta2_math, current_pose_.z);
        return QPointF(end_x, end_y);
    }

    double t1_rad = (current_pose_.theta1 - angle_offset_theta1_) * M_PI / 180.0;
    double t2_rad = (current_pose_.theta2 - angle_offset_theta2_) * M_PI / 180.0;
    double theta2_absolute = t1_rad + (t2_rad - M_PI/2.0);
    return QPointF(link1_length_ * cos(t1_rad) + link2_length_ * cos(theta2_absolute),
                   link1_length_ * sin(t1_rad) + link2_length_ * sin(theta2_absolute));
}

void Visualizer3D::draw_model() {
    const double theta1 = current_pose_.theta1 - angle_offset_theta1_;
    const double theta2 = current_pose_.theta2 - angle_offset_theta2_;
    const double travel = scara_model::z_travel(current_pose_.z, model_z_reference_);

    glEnable(GL_LIGHTING);
    glEnable(GL_LIGHT0);
    glEnable(GL_COLOR_MATERIAL);
    glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);
    glEnable(GL_NORMALIZE);
    glLightModeli(GL_LIGHT_MODEL_TWO_SIDE, GL_TRUE);

    for (const auto& part : model_parts_) {
        const auto pose = scara_model::body_pose(part.body, theta1, theta2, travel);
        const auto color = scara_model::material_color(part.material);
        glPushMatrix();
        glTranslated(pose.x, pose.y, pose.z);
        glRotated(pose.yaw_deg, 0, 0, 1);
        glColor3fv(color.data());
        glCallList(part.list);
        glPopMatrix();
    }

    glDisable(GL_COLOR_MATERIAL);
    glDisable(GL_LIGHTING);

    if (current_pose_.laser_on) {
        const QPointF tool = tool_position();
        draw_laser_beam(tool.x(), tool.y(), scara_model::kArm2UndersideMm + travel);
        glPointSize(1.0f);
        glLineWidth(1.0f);
    }
}

void Visualizer3D::draw_robot() {
    // Convertir físico → matemático para el codo
    const double t1_rad = (current_pose_.theta1 - angle_offset_theta1_) * M_PI / 180.0;
    const double x1 = link1_length_ * cos(t1_rad);
    const double y1 = link1_length_ * sin(t1_rad);
    const QPointF tool = tool_position();
    const double x2 = tool.x();
    const double y2 = tool.y();
    
    // Base
    glColor3f(0.2f, 0.2f, 0.2f);
    glPointSize(20.0f);
    glBegin(GL_POINTS);
    glVertex3f(0, 0, 0);
    glEnd();
    
    // Z column
    if (current_pose_.z > 0.1) {
        glColor3f(0.4f, 0.4f, 0.4f);
        glLineWidth(6.0f);
        glBegin(GL_LINES);
        glVertex3f(0, 0, 0);
        glVertex3f(0, 0, current_pose_.z);
        glEnd();
        glLineWidth(1.0f);
    }
    
    // Platform
    glColor3f(0.533f, 0.533f, 0.533f);
    glPointSize(15.0f);
    glBegin(GL_POINTS);
    glVertex3f(0, 0, current_pose_.z);
    glEnd();
    
    // Link 1
    glColor3f(1.0f, 0.267f, 0.267f);
    glLineWidth(8.0f);
    glBegin(GL_LINES);
    glVertex3f(0, 0, current_pose_.z);
    glVertex3f(x1, y1, current_pose_.z);
    glEnd();
    
    // Joint 1
    glColor3f(0.267f, 0.267f, 1.0f);
    glPointSize(12.0f);
    glBegin(GL_POINTS);
    glVertex3f(x1, y1, current_pose_.z);
    glEnd();
    
    // Link 2
    glColor3f(0.267f, 1.0f, 0.267f);
    glLineWidth(8.0f);
    glBegin(GL_LINES);
    glVertex3f(x1, y1, current_pose_.z);
    glVertex3f(x2, y2, current_pose_.z);
    glEnd();
    
    // End effector
    glColor3f(1.0f, 0.0f, 0.0f);
    glPointSize(10.0f);
    glBegin(GL_POINTS);
    glVertex3f(x2, y2, current_pose_.z);
    glEnd();
    
    // Laser beam
    if (current_pose_.laser_on) {
        draw_laser_beam(x2, y2, current_pose_.z);
    }
    
    glPointSize(1.0f);
    glLineWidth(1.0f);
}

void Visualizer3D::draw_laser_beam(double x2, double y2, double z_top) {
    // Rayo láser principal
    glColor4f(1.0f, 0.0f, 0.0f, 0.9f);
    glLineWidth(4.0f);
    glBegin(GL_LINES);
    glVertex3f(x2, y2, z_top);
    glVertex3f(x2, y2, 0);
    glEnd();
    
    // Efecto de brillo
    glColor4f(1.0f, 0.3f, 0.3f, 0.5f);
    glLineWidth(8.0f);
    glBegin(GL_LINES);
    glVertex3f(x2, y2, z_top);
    glVertex3f(x2, y2, 0);
    glEnd();
    
    // Punto de impacto
    glColor4f(1.0f, 0.0f, 0.0f, 0.8f);
    glPointSize(8.0f);
    glBegin(GL_POINTS);
    glVertex3f(x2, y2, 0);
    glEnd();
}

void Visualizer3D::draw_trajectory() {
    if (!trajectory_lines_.empty()) {
        // Con el modelo, el recorrido se proyecta sobre la mesa (donde apunta el láser)
        const bool on_table = model_visible();
        glLineWidth(2.0f);
        glBegin(GL_LINES);
        
        for (const auto& line : trajectory_lines_) {
            glColor3f(line.color.x(), line.color.y(), line.color.z());
            glVertex3f(line.start.x(), line.start.y(), on_table ? 0.5f : line.start.z());
            glVertex3f(line.end.x(), line.end.y(), on_table ? 0.5f : line.end.z());
        }
        
        glEnd();
        glLineWidth(1.0f);
    }
}

void Visualizer3D::mousePressEvent(QMouseEvent* event) {
    last_mouse_pos_ = event->pos();
    press_pos_ = event->pos();
    dragged_ = false;
}

void Visualizer3D::mouseReleaseEvent(QMouseEvent* event) {
    // Clic = soltar casi donde se pulsó; si se arrastró, era para girar
    const bool click = !dragged_ && (event->pos() - press_pos_).manhattanLength() <= 4;
    if (explode_active_ && event->button() == Qt::LeftButton && click && !after_double_) {
        emit partClicked(pick_at(event->position()));
    }
    after_double_ = false;
    QOpenGLWidget::mouseReleaseEvent(event);
}

void Visualizer3D::resizeEvent(QResizeEvent* event) {
    QOpenGLWidget::resizeEvent(event);
    explode_overlay_->setGeometry(rect());
    if (explode_active_) refit_explode();
}

void Visualizer3D::mouseMoveEvent(QMouseEvent* event) {
    int dx = event->pos().x() - last_mouse_pos_.x();
    int dy = event->pos().y() - last_mouse_pos_.y();
    if ((event->pos() - press_pos_).manhattanLength() > 4) dragged_ = true;

    if (explode_active_) {
        // Cámara propia de Explorar
        if (event->buttons() & Qt::LeftButton) {
            explode_camera_.angle_h -= dx * 0.5;
            explode_camera_.angle_v = std::clamp(explode_camera_.angle_v - dy * 0.5, -89.0, 90.0);
            update();
        } else if (event->buttons() & Qt::RightButton) {
            const double mm_per_px = 2.0 * explode_camera_.ortho / std::max(1, std::min(width(), height()));
            explode_camera_.pan_x += dx * mm_per_px;
            explode_camera_.pan_y -= dy * mm_per_px;
            update();
        }
        last_mouse_pos_ = event->pos();
        return;
    }

    if (event->buttons() & Qt::LeftButton) {
        camera_angle_h_ -= dx * 0.5;
        camera_angle_v_ -= dy * 0.5;
        camera_angle_v_ = std::max(-89.0, std::min(camera_angle_v_, 90.0));
        update();
    } else if (event->buttons() & Qt::RightButton) {
        // La escena sigue al cursor: milímetros por píxel de la proyección
        const double mm_per_px = 2.0 * ortho_size_ / std::max(1, std::min(width(), height()));
        camera_pan_x_ += dx * mm_per_px;
        camera_pan_y_ -= dy * mm_per_px;
        update();
    }
    
    last_mouse_pos_ = event->pos();
}

void Visualizer3D::wheelEvent(QWheelEvent* event) {
    double delta = event->angleDelta().y();
    if (explode_active_) {
        explode_camera_.ortho = std::clamp(explode_camera_.ortho * (delta > 0 ? 0.9 : 1.1), 10.0, 4000.0);
        update();
        event->accept();
        return;
    }
    qDebug() << "Wheel event - delta:" << delta << "current ortho_size_:" << ortho_size_;
    
    double zoom_factor = delta > 0 ? 0.9 : 1.1;
    ortho_size_ *= zoom_factor;
    ortho_size_ = std::max(10.0, std::min(ortho_size_, 2000.0));
    
    qDebug() << "New ortho_size_:" << ortho_size_;
    
    // Forzar actualización completa
    makeCurrent();
    resizeGL(width(), height());
    update();
    event->accept();
}

void Visualizer3D::mouseDoubleClickEvent(QMouseEvent* event) {
    Q_UNUSED(event);
    after_double_ = true;
    if (explode_active_) {
        frame_explode();   // vuelve a encuadrar lo visible
        return;
    }
    reset_camera();
}

void Visualizer3D::keyPressEvent(QKeyEvent* event) {
    if (event->key() == Qt::Key_M && !explode_active_) {
        show_model_ = !show_model_;
        update();
        return;
    }
    QOpenGLWidget::keyPressEvent(event);
}

void Visualizer3D::reset_camera() {
    camera_angle_h_ = kDefaultAngleH;
    camera_angle_v_ = kDefaultAngleV;
    camera_pan_x_ = 0;
    camera_pan_y_ = 0;
    ortho_size_ = kDefaultOrthoSize;
    makeCurrent();
    resizeGL(width(), height());
    doneCurrent();
    update();
}
// ============================================================================
// Explorar: vista explosionada
// ============================================================================
void Visualizer3D::enter_explode() {
    if (explode_active_) return;
    explode_active_ = true;
    selected_parts_.clear();
    explode_overlay_->setGeometry(rect());
    explode_overlay_->show();
    explode_overlay_->raise();
    frame_explode();
}

void Visualizer3D::exit_explode() {
    if (!explode_active_) return;
    explode_active_ = false;
    selected_parts_.clear();
    explode_labels_.clear();
    explode_overlay_->hide();
    // La cámara normal nunca se tocó; su proyección se vuelve a cargar
    // (solo si OpenGL ya se inicializó)
    if (isValid()) {
        makeCurrent();
        resizeGL(width(), height());
        doneCurrent();
    }
    update();
}

void Visualizer3D::set_explode_scene(const scara_explode::Scene& scene, bool reframe) {
    explode_scene_ = scene;
    if (reframe) refit_explode();
    update();
}

void Visualizer3D::set_explode_labels(const std::vector<ExplodeLabel>& labels) {
    explode_labels_ = labels;
    update();
}

void Visualizer3D::set_selected_parts(const std::vector<std::size_t>& parts) {
    selected_parts_ = parts;
    update();
}

void Visualizer3D::frame_explode() {
    explode_camera_.angle_h = kDefaultAngleH;
    explode_camera_.angle_v = kDefaultAngleV;
    refit_explode();
    update();
}

void Visualizer3D::refit_explode() {
    const scara_parts::Model& model = scara_parts::sharedModel();
    if (!model.ok()) return;
    const auto box = scara_explode::sceneBox(model.catalog, scara_explode::sharedLocalBoxes(),
                                             explode_scene_);
    const double aspect = double(std::max(1, width())) / std::max(1, height());
    // El centro del ancho para el modelo; los lados, para las etiquetas
    explode_camera_ = scara_explode::frameBox(box, explode_camera_.angle_h, explode_camera_.angle_v,
                                              aspect, explode_width_fraction());
}

QFont Visualizer3D::label_font() {
    return QFont("Segoe UI", 9);
}

namespace {
    constexpr int kWrapFlags = Qt::TextWordWrap;
}

scara_explode::LabelFit Visualizer3D::label_fit() const {
    const QFontMetricsF metrics(label_font());
    std::vector<double> widths;
    for (const ExplodeLabel& label : explode_labels_)
        widths.push_back(metrics.horizontalAdvance(label.text));
    return scara_explode::fitLabelColumns(widths, width(), 8.0, height() - 30.0);
}

double Visualizer3D::label_height() const {
    const scara_explode::LabelFit fit = label_fit();
    if (!fit.needs_wrap) return kLabelHeight;
    // Con textos largos, todas las etiquetas toman el alto del que más líneas ocupa
    const QFontMetricsF metrics(label_font());
    double tallest = 0.0;
    for (const ExplodeLabel& label : explode_labels_) {
        const QRectF needed = metrics.boundingRect(QRectF(0, 0, fit.text_width, 10000),
                                                   kWrapFlags, label.text);
        tallest = std::max(tallest, needed.height());
    }
    return std::max(kLabelHeight, std::ceil(tallest) + 4.0);
}

double Visualizer3D::explode_width_fraction() const {
    return explode_labels_.empty() ? 0.56 : label_fit().model_fraction;
}

scara_explode::Camera Visualizer3D::camera() const {
    if (explode_active_) return explode_camera_;
    scara_explode::Camera normal;
    normal.angle_h = camera_angle_h_;
    normal.angle_v = camera_angle_v_;
    normal.center = QVector3D(0, 0, float(model_visible() ? kModelCenterZ : kSchemeCenterZ));
    normal.ortho = ortho_size_;
    normal.pan_x = camera_pan_x_;
    normal.pan_y = camera_pan_y_;
    return normal;
}

QMatrix4x4 Visualizer3D::explode_transform() const {
    const double aspect = double(std::max(1, width())) / std::max(1, height());
    return scara_explode::projectionMatrix(explode_camera_, aspect) *
           scara_explode::viewMatrix(explode_camera_);
}

QPointF Visualizer3D::project(const QVector3D& world) const {
    const QVector3D ndc = explode_transform().map(world);
    return QPointF((ndc.x() + 1.0) / 2.0 * width(), (1.0 - ndc.y()) / 2.0 * height());
}

int Visualizer3D::pick_at(const QPointF& pos) const {
    if (!explode_active_) return -1;
    const scara_parts::Model& model = scara_parts::sharedModel();
    if (!model.ok()) return -1;
    const float x = float(2.0 * pos.x() / std::max(1, width()) - 1.0);
    const float y = float(1.0 - 2.0 * pos.y() / std::max(1, height()));
    const QMatrix4x4 inverse = explode_transform().inverted();
    const QVector3D near_point = inverse.map(QVector3D(x, y, -1.0f));
    const QVector3D far_point = inverse.map(QVector3D(x, y, 1.0f));
    const QVector3D dir = far_point - near_point;
    return scara_explode::pickPart(model, scara_explode::sharedLocalBoxes(), explode_scene_,
                                   {near_point.x(), near_point.y(), near_point.z()},
                                   {dir.x(), dir.y(), dir.z()});
}

scara_model::Pose Visualizer3D::drawn_pose(scara_model::Body body) const {
    if (explode_active_) return scara_explode::drawingPose(body);
    return scara_model::body_pose(body, current_pose_.theta1 - angle_offset_theta1_,
                                  current_pose_.theta2 - angle_offset_theta2_,
                                  scara_model::z_travel(current_pose_.z, model_z_reference_));
}

std::vector<Visualizer3D::PlacedLabel> Visualizer3D::placed_labels() const {
    std::vector<PlacedLabel> placed;
    const scara_parts::Model& model = scara_parts::sharedModel();
    if (!explode_active_ || !model.ok() || explode_labels_.empty()) return placed;
    const auto& local = scara_explode::sharedLocalBoxes();

    std::vector<QPointF> anchors;
    for (const ExplodeLabel& label : explode_labels_) {
        // Señala el centro de la primera pieza visible que nombra (con las
        // repetidas, una de ellas: así la línea siempre llega a una pieza)
        scara_explode::Box box;
        for (std::size_t part : label.parts) {
            if (!scara_explode::partVisible(model.catalog, part, explode_scene_)) continue;
            box = scara_explode::partWorldBox(model.catalog, local, part, explode_scene_);
            if (box.valid()) break;
        }
        const auto c = box.valid() ? box.center() : scara_explode::Vec3{0, 0, 0};
        anchors.push_back(project(QVector3D(float(c[0]), float(c[1]), float(c[2]))));
    }

    const scara_explode::LabelFit fit = label_fit();
    const scara_explode::LabelColumns& columns = fit.columns;
    const double label_h = label_height();
    const auto placement = scara_explode::layoutLabels(anchors, columns, label_h);
    constexpr double kEdge = 6.0, kGap = 6.0;   // los de fitLabelColumns
    for (std::size_t i = 0; i < explode_labels_.size(); ++i) {
        const bool selected = !selected_parts_.empty() &&
            std::find(selected_parts_.begin(), selected_parts_.end(),
                      explode_labels_[i].parts.front()) != selected_parts_.end();
        const bool left = placement[i].left;
        const QPointF at(left ? columns.left_x : columns.right_x, placement[i].y);
        const double text_x = left ? kEdge : columns.right_x + kGap;
        const QRectF rect(text_x, at.y() - label_h / 2, fit.text_width, label_h);
        placed.push_back({explode_labels_[i].text, anchors[i], at, left, selected, rect});
    }
    return placed;
}

void Visualizer3D::paint_explode() {
    glUseProgram(0);
    glDisable(GL_SCISSOR_TEST);
    glDisable(GL_CULL_FACE);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);
    glDepthMask(GL_TRUE);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glClearColor(0.104f, 0.104f, 0.104f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    const double aspect = double(std::max(1, width())) / std::max(1, height());
    glMatrixMode(GL_PROJECTION);
    glLoadMatrixf(scara_explode::projectionMatrix(explode_camera_, aspect).constData());
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    const GLfloat light_direction[4] = {0.35f, 0.45f, 0.82f, 0.0f};
    const GLfloat light_ambient[4] = {0.38f, 0.38f, 0.38f, 1.0f};
    const GLfloat light_diffuse[4] = {0.70f, 0.70f, 0.70f, 1.0f};
    glLightfv(GL_LIGHT0, GL_POSITION, light_direction);
    glLightfv(GL_LIGHT0, GL_AMBIENT, light_ambient);
    glLightfv(GL_LIGHT0, GL_DIFFUSE, light_diffuse);
    glMultMatrixf(scara_explode::viewMatrix(explode_camera_).constData());

    const scara_parts::Model& model = scara_parts::sharedModel();
    if (!model_parts_.empty() && model.ok()) {
        glEnable(GL_LIGHTING);
        glEnable(GL_LIGHT0);
        glEnable(GL_COLOR_MATERIAL);
        glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);
        glEnable(GL_NORMALIZE);
        glLightModeli(GL_LIGHT_MODEL_TWO_SIDE, GL_TRUE);
        const bool any_selected = !selected_parts_.empty();
        for (const auto& part : model_parts_) {
            if (!scara_explode::partVisible(model.catalog, part.index, explode_scene_)) continue;
            const auto pose = scara_explode::drawingPose(part.body);
            const auto offset = scara_explode::partOffset(model.catalog, part.index, explode_scene_);
            auto color = scara_model::material_color(part.material);
            if (any_selected) {
                const bool selected = std::find(selected_parts_.begin(), selected_parts_.end(),
                                                part.index) != selected_parts_.end();
                if (selected) {
                    color = {0.35f, 0.85f, 1.0f};   // resaltada
                } else {
                    for (float& c : color) c = 0.104f + (c - 0.104f) * 0.28f;   // atenuada
                }
            }
            glPushMatrix();
            // mundo = pose(v + offset): primero la pose, luego el offset en el marco de la malla
            glTranslated(pose.x, pose.y, pose.z);
            glRotated(pose.yaw_deg, 0, 0, 1);
            glTranslated(offset[0], offset[1], offset[2]);
            glColor3fv(color.data());
            glCallList(part.list);
            glPopMatrix();
        }
        glDisable(GL_COLOR_MATERIAL);
        glDisable(GL_LIGHTING);
    }

    // Etiquetas y ayuda: en una capa encima (el texto pintado sobre el
    // framebuffer de OpenGL no siempre sale)
    if (explode_overlay_) explode_overlay_->update();
}

void Visualizer3D::paint_explode_overlay(QPainter& painter) {
    painter.setRenderHint(QPainter::Antialiasing);
    painter.setFont(label_font());
    for (const PlacedLabel& label : placed_labels()) {
        const QColor color = label.selected ? QColor(90, 215, 255) : QColor(200, 205, 212);
        painter.setPen(QPen(color, label.selected ? 1.6 : 1.0));
        painter.drawLine(label.at, label.anchor);
        painter.setBrush(color);
        painter.drawEllipse(label.anchor, 2.5, 2.5);
        // Completo: si no cabe en una línea, se parte en varias
        const int align = (label.left ? Qt::AlignRight : Qt::AlignLeft) | Qt::AlignVCenter;
        painter.drawText(label.text_rect, align | kWrapFlags, label.text);
    }
    painter.setPen(QColor(160, 160, 160));
    painter.drawText(QRect(10, height() - 22, width() - 20, 18), Qt::AlignLeft | Qt::AlignVCenter,
                     "Clic: elegir pieza · Arrastrar: girar · Rueda: zoom · Doble clic: encuadrar");
    if (model_parts_.empty() && context()) {
        painter.setPen(QColor(255, 170, 0));
        painter.drawText(10, 20, "Modelo 3D no disponible");
    }
}
