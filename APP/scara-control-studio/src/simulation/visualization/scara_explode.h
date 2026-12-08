#pragma once
// Vista explosionada del SCARA (sección "Robot virtual" → Explorar).
// Sin ventanas ni OpenGL: solo cálculo, para poder probarlo aparte.
//
//   - Pose: la de dibujo (θ1 = θ2 = 90° matemáticos, carrera 0). El offset de
//     explosión (mm, marco de dibujo de la malla) se suma a los vértices ANTES
//     de la pose: mundo = pose(v + offset).
//   - Vista general: todas las piezas; cada grupo se separa con
//     explode del grupo × factor.
//   - Vista de grupo: solo las piezas de ese grupo; cada una se separa con
//     explode de la pieza × factor.
//   - Etiquetas: piezas repetidas juntas ("Tornillo M4 × 60" ×4), acomodadas
//     en dos columnas sin encimarse ni cruzar sus líneas guía.
//   - Picking: rayo contra los triángulos de las piezas visibles.
//   - Encuadre: cámara ortográfica que muestra todo lo visible.
//
// Todos los textos, grupos, funciones y offsets salen de parts.json.

#include <QMatrix4x4>
#include <QPointF>
#include <QString>
#include <QVector3D>
#include <array>
#include <vector>
#include "scara_parts.h"

namespace scara_explode {

using Vec3 = std::array<double, 3>;

// Qué se ve: group vacío = vista general
struct Scene {
    QString group;
    double factor = 0.0;   // 0..1
    bool general() const { return group.isEmpty(); }
};

// Pose de dibujo de cada cuerpo
scara_model::Pose drawingPose(scara_model::Body body);

bool partVisible(const scara_parts::Catalog& catalog, std::size_t part, const Scene& scene);
// Offset que se suma a los vértices de la pieza (antes de la pose)
Vec3 partOffset(const scara_parts::Catalog& catalog, std::size_t part, const Scene& scene);
// Punto de la malla de una pieza → mundo, con su offset
Vec3 toWorld(const scara_parts::Part& part, const Vec3& offset, const Vec3& vertex);

// --- Cajas ---
struct Box {
    Vec3 min{1e300, 1e300, 1e300};
    Vec3 max{-1e300, -1e300, -1e300};
    bool valid() const { return min[0] <= max[0]; }
    void add(const Vec3& p);
    Vec3 center() const;
};

// Caja de cada malla en su propio marco (se calcula una vez)
std::vector<Box> localBoxes(const std::vector<std::vector<scara_model::Triangle>>& meshes);
const std::vector<Box>& sharedLocalBoxes();   // las de sharedModel()

// Caja en el mundo de una pieza y de todo lo visible
Box partWorldBox(const scara_parts::Catalog& catalog, const std::vector<Box>& local,
                 std::size_t part, const Scene& scene);
Box sceneBox(const scara_parts::Catalog& catalog, const std::vector<Box>& local, const Scene& scene);

// --- Etiquetas ---
// "Tornillo M4 × 60 (2 de 4)" → "Tornillo M4 × 60"
QString baseName(const QString& name);

struct LabelItem {
    QString text;                    // nombre sin "(n de m)"
    QString function;                // id de la función
    std::vector<std::size_t> parts;  // índices en el catálogo (1 o más)
    int count() const { return static_cast<int>(parts.size()); }
    // "Tornillo M4 × 60  ×4" o solo el nombre
    QString display() const;
};

// Piezas de un grupo, con las repetidas juntas, ordenadas por función (orden
// de parts.json) y luego por orden de aparición
std::vector<LabelItem> labelItems(const scara_parts::Catalog& catalog, const QString& group);
// La etiqueta que contiene una pieza (-1 si no está)
int labelOf(const std::vector<LabelItem>& items, std::size_t part);

// Acomoda una etiqueta por ancla (posición en pantalla de lo que señala) en dos
// columnas a los lados: sin encimarse (alto label_h) y sin cruzar las líneas
// guía de su mismo lado. Devuelve el centro vertical de cada etiqueta y su lado.
struct LabelSlot {
    bool left = true;
    double y = 0.0;
};
struct LabelColumns {
    double left_x;    // donde termina el texto de la columna izquierda
    double right_x;   // donde empieza el texto de la columna derecha
    double top;
    double bottom;
};
// Columnas lo bastante anchas para que quepan los textos sin recortarse.
// widths: ancho de cada texto en una sola línea. La columna izquierda termina
// en left_x y su texto ocupa [edge, left_x - gap]; la derecha es simétrica.
// Se ensanchan desde min_fraction hasta max_fraction del ancho; si aun así no
// cabe el más largo, text_width es el ancho disponible y el texto se parte en
// varias líneas (lo decide quien lo pinta).
struct LabelFit {
    LabelColumns columns{};
    double text_width = 0.0;      // ancho disponible para el texto de cada etiqueta
    bool needs_wrap = false;      // algún texto no cabe en una línea
    double model_fraction = 0.0;  // parte central del ancho que queda para el modelo
};
LabelFit fitLabelColumns(const std::vector<double>& widths, double view_w, double top, double bottom,
                         double edge = 6.0, double gap = 6.0,
                         double min_fraction = 0.21, double max_fraction = 0.32);
std::vector<LabelSlot> layoutLabels(const std::vector<QPointF>& anchors, const LabelColumns& columns,
                                    double label_h);
// ¿Se cruzan los segmentos a-b y c-d? (sin contar puntos compartidos)
bool segmentsCross(const QPointF& a, const QPointF& b, const QPointF& c, const QPointF& d);

// --- Cámara ortográfica ---
struct Camera {
    double angle_h = 35.0;      // giro alrededor de Z (grados)
    double angle_v = 62.0;      // inclinación (grados)
    QVector3D center;           // punto del mundo que queda al centro
    double ortho = 360.0;       // media altura visible (mm) si aspect >= 1
    double pan_x = 0.0;         // desplazamiento en pantalla (mm)
    double pan_y = 0.0;
    double depth = 5000.0;      // near/far = ±depth
};
QMatrix4x4 viewMatrix(const Camera& camera);
QMatrix4x4 projectionMatrix(const Camera& camera, double aspect);
// Media anchura y media altura visibles (mm)
QPointF halfExtents(const Camera& camera, double aspect);

// Encuadra la caja con los ángulos dados: todo visible, dentro de la fracción
// central `width_fraction` del ancho (los lados quedan para las etiquetas),
// y con near/far que la contienen entera.
Camera frameBox(const Box& box, double angle_h, double angle_v, double aspect,
                double width_fraction);

// --- Picking ---
// Pieza visible más cercana que corta el rayo (origen + t·dir, t > 0); -1 si ninguna.
int pickPart(const scara_parts::Model& model, const std::vector<Box>& local,
             const Scene& scene, const Vec3& origin, const Vec3& dir);

} // namespace scara_explode
