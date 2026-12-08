#include "scara_explode.h"
#include <QRegularExpression>
#include <algorithm>
#include <cmath>
#include <map>

namespace scara_explode {

namespace {
    constexpr double kPi = 3.14159265358979323846;

    // Rayo en el marco de la malla de una pieza: invierte mundo = R(v + o) + t
    void toLocal(const scara_model::Pose& pose, const Vec3& offset, const Vec3& origin,
                 const Vec3& dir, Vec3& local_origin, Vec3& local_dir) {
        const double a = -pose.yaw_deg * kPi / 180.0;
        const double c = std::cos(a), s = std::sin(a);
        const double px = origin[0] - pose.x, py = origin[1] - pose.y, pz = origin[2] - pose.z;
        local_origin = {c * px - s * py - offset[0], s * px + c * py - offset[1], pz - offset[2]};
        local_dir = {c * dir[0] - s * dir[1], s * dir[0] + c * dir[1], dir[2]};
    }

    // Slab: ¿el rayo toca la caja? (t > 0)
    bool hitsBox(const Box& box, const Vec3& o, const Vec3& d) {
        double t0 = 0.0, t1 = 1e300;
        for (int i = 0; i < 3; ++i) {
            if (std::abs(d[i]) < 1e-12) {
                if (o[i] < box.min[i] || o[i] > box.max[i]) return false;
                continue;
            }
            double a = (box.min[i] - o[i]) / d[i];
            double b = (box.max[i] - o[i]) / d[i];
            if (a > b) std::swap(a, b);
            t0 = std::max(t0, a);
            t1 = std::min(t1, b);
            if (t0 > t1) return false;
        }
        return true;
    }

    // Möller–Trumbore; devuelve t > 0 o -1
    double hitTriangle(const scara_model::Triangle& tri, const Vec3& o, const Vec3& d) {
        const Vec3 v0{tri.v[0][0], tri.v[0][1], tri.v[0][2]};
        const Vec3 e1{tri.v[1][0] - v0[0], tri.v[1][1] - v0[1], tri.v[1][2] - v0[2]};
        const Vec3 e2{tri.v[2][0] - v0[0], tri.v[2][1] - v0[1], tri.v[2][2] - v0[2]};
        const Vec3 p{d[1] * e2[2] - d[2] * e2[1], d[2] * e2[0] - d[0] * e2[2], d[0] * e2[1] - d[1] * e2[0]};
        const double det = e1[0] * p[0] + e1[1] * p[1] + e1[2] * p[2];
        if (std::abs(det) < 1e-12) return -1.0;
        const double inv = 1.0 / det;
        const Vec3 t{o[0] - v0[0], o[1] - v0[1], o[2] - v0[2]};
        const double u = (t[0] * p[0] + t[1] * p[1] + t[2] * p[2]) * inv;
        if (u < 0.0 || u > 1.0) return -1.0;
        const Vec3 q{t[1] * e1[2] - t[2] * e1[1], t[2] * e1[0] - t[0] * e1[2], t[0] * e1[1] - t[1] * e1[0]};
        const double v = (d[0] * q[0] + d[1] * q[1] + d[2] * q[2]) * inv;
        if (v < 0.0 || u + v > 1.0) return -1.0;
        const double hit = (e2[0] * q[0] + e2[1] * q[1] + e2[2] * q[2]) * inv;
        return hit > 1e-9 ? hit : -1.0;
    }
}

// ============================================================================
// Pose y offsets
// ============================================================================
scara_model::Pose drawingPose(scara_model::Body body) {
    return scara_model::body_pose(body, 90.0, 90.0, 0.0);
}

bool partVisible(const scara_parts::Catalog& catalog, std::size_t part, const Scene& scene) {
    return scene.general() || catalog.parts[part].group == scene.group;
}

Vec3 partOffset(const scara_parts::Catalog& catalog, std::size_t part, const Scene& scene) {
    const scara_parts::Part& p = catalog.parts[part];
    const double f = std::clamp(scene.factor, 0.0, 1.0);
    if (scene.general()) {
        const scara_parts::Group* group = catalog.group(p.group);
        if (!group) return {0, 0, 0};
        return {group->explode[0] * f, group->explode[1] * f, group->explode[2] * f};
    }
    return {p.explode[0] * f, p.explode[1] * f, p.explode[2] * f};
}

Vec3 toWorld(const scara_parts::Part& part, const Vec3& offset, const Vec3& vertex) {
    return drawingPose(part.body).apply(vertex[0] + offset[0], vertex[1] + offset[1],
                                        vertex[2] + offset[2]);
}

// ============================================================================
// Cajas
// ============================================================================
void Box::add(const Vec3& p) {
    for (int i = 0; i < 3; ++i) {
        min[i] = std::min(min[i], p[i]);
        max[i] = std::max(max[i], p[i]);
    }
}

Vec3 Box::center() const {
    return {(min[0] + max[0]) / 2, (min[1] + max[1]) / 2, (min[2] + max[2]) / 2};
}

std::vector<Box> localBoxes(const std::vector<std::vector<scara_model::Triangle>>& meshes) {
    std::vector<Box> boxes(meshes.size());
    for (std::size_t i = 0; i < meshes.size(); ++i) {
        for (const auto& tri : meshes[i])
            for (const auto& v : tri.v) boxes[i].add({v[0], v[1], v[2]});
    }
    return boxes;
}

const std::vector<Box>& sharedLocalBoxes() {
    static const std::vector<Box> boxes = localBoxes(scara_parts::sharedModel().meshes);
    return boxes;
}

Box partWorldBox(const scara_parts::Catalog& catalog, const std::vector<Box>& local,
                 std::size_t part, const Scene& scene) {
    Box world;
    const Box& box = local[part];
    if (!box.valid()) return world;
    const Vec3 offset = partOffset(catalog, part, scene);
    for (int corner = 0; corner < 8; ++corner) {
        const Vec3 v{(corner & 1) ? box.max[0] : box.min[0], (corner & 2) ? box.max[1] : box.min[1],
                     (corner & 4) ? box.max[2] : box.min[2]};
        world.add(toWorld(catalog.parts[part], offset, v));
    }
    return world;
}

Box sceneBox(const scara_parts::Catalog& catalog, const std::vector<Box>& local, const Scene& scene) {
    Box all;
    for (std::size_t i = 0; i < catalog.parts.size() && i < local.size(); ++i) {
        if (!partVisible(catalog, i, scene)) continue;
        const Box box = partWorldBox(catalog, local, i, scene);
        if (!box.valid()) continue;
        all.add(box.min);
        all.add(box.max);
    }
    return all;
}

// ============================================================================
// Etiquetas
// ============================================================================
QString baseName(const QString& name) {
    static const QRegularExpression suffix(QStringLiteral("\\s*\\(\\d+ de \\d+\\)\\s*$"));
    return QString(name).remove(suffix).trimmed();
}

QString LabelItem::display() const {
    return count() > 1 ? QString("%1  ×%2").arg(text).arg(count()) : text;
}

std::vector<LabelItem> labelItems(const scara_parts::Catalog& catalog, const QString& group) {
    std::vector<LabelItem> items;
    for (const scara_parts::Function& function : catalog.functions) {
        if (function.group != group) continue;
        for (std::size_t i = 0; i < catalog.parts.size(); ++i) {
            const scara_parts::Part& part = catalog.parts[i];
            if (part.group != group || part.function != function.id) continue;
            const QString name = baseName(part.name);
            auto same = std::find_if(items.begin(), items.end(), [&](const LabelItem& item) {
                return item.function == function.id && item.text == name;
            });
            if (same != items.end()) {
                same->parts.push_back(i);
            } else {
                items.push_back({name, function.id, {i}});
            }
        }
    }
    return items;
}

int labelOf(const std::vector<LabelItem>& items, std::size_t part) {
    for (std::size_t i = 0; i < items.size(); ++i) {
        if (std::find(items[i].parts.begin(), items[i].parts.end(), part) != items[i].parts.end())
            return static_cast<int>(i);
    }
    return -1;
}

bool segmentsCross(const QPointF& a, const QPointF& b, const QPointF& c, const QPointF& d) {
    auto cross = [](const QPointF& o, const QPointF& p, const QPointF& q) {
        return (p.x() - o.x()) * (q.y() - o.y()) - (p.y() - o.y()) * (q.x() - o.x());
    };
    const double d1 = cross(c, d, a), d2 = cross(c, d, b);
    const double d3 = cross(a, b, c), d4 = cross(a, b, d);
    return ((d1 > 1e-9 && d2 < -1e-9) || (d1 < -1e-9 && d2 > 1e-9)) &&
           ((d3 > 1e-9 && d4 < -1e-9) || (d3 < -1e-9 && d4 > 1e-9));
}

LabelFit fitLabelColumns(const std::vector<double>& widths, double view_w, double top, double bottom,
                         double edge, double gap, double min_fraction, double max_fraction) {
    double longest = 0.0;
    for (double w : widths) longest = std::max(longest, w);
    const double pad = edge + gap;
    const double min_x = min_fraction * view_w;
    const double max_x = std::max(min_x, max_fraction * view_w);
    const double left_x = std::clamp(std::ceil(longest + pad + 1.0), min_x, max_x);
    LabelFit fit;
    fit.columns = {left_x, view_w - left_x, top, bottom};
    fit.text_width = std::max(1.0, left_x - pad);
    fit.needs_wrap = longest > fit.text_width;
    // El modelo, entre las columnas y con un poco de aire
    fit.model_fraction = std::clamp((view_w - 2.0 * left_x) / std::max(1.0, view_w) - 0.02, 0.2, 0.56);
    return fit;
}

std::vector<LabelSlot> layoutLabels(const std::vector<QPointF>& anchors, const LabelColumns& columns,
                                    double label_h) {
    const std::size_t n = anchors.size();
    std::vector<LabelSlot> placement(n);
    if (n == 0) return placement;

    const double top = columns.top + label_h / 2;
    const double bottom = columns.bottom - label_h / 2;
    const std::size_t capacity =
        std::max<std::size_t>(1, static_cast<std::size_t>((columns.bottom - columns.top) / label_h));
    const double middle = (columns.left_x + columns.right_x) / 2;

    // Lado según dónde está lo que señala; si un lado no cabe, pasan al otro
    // las más cercanas al centro
    std::vector<std::size_t> left, right;
    for (std::size_t i = 0; i < n; ++i) (anchors[i].x() < middle ? left : right).push_back(i);
    auto by_center = [&](std::size_t a, std::size_t b) {
        return std::abs(anchors[a].x() - middle) < std::abs(anchors[b].x() - middle);
    };
    while (left.size() > capacity && right.size() < capacity) {
        auto it = std::min_element(left.begin(), left.end(), by_center);
        right.push_back(*it);
        left.erase(it);
    }
    while (right.size() > capacity && left.size() < capacity) {
        auto it = std::min_element(right.begin(), right.end(), by_center);
        left.push_back(*it);
        right.erase(it);
    }

    auto place = [&](std::vector<std::size_t>& side, bool is_left) {
        std::sort(side.begin(), side.end(),
                  [&](std::size_t a, std::size_t b) { return anchors[a].y() < anchors[b].y(); });
        std::vector<double> y(side.size());
        // Hacia abajo sin encimarse, y si se sale por abajo, hacia arriba
        for (std::size_t k = 0; k < side.size(); ++k) {
            const double wanted = std::clamp(anchors[side[k]].y(), top, bottom);
            y[k] = k == 0 ? wanted : std::max(wanted, y[k - 1] + label_h);
        }
        for (std::size_t k = side.size(); k-- > 0;) {
            const double limit = k + 1 == side.size() ? bottom : y[k + 1] - label_h;
            y[k] = std::min(y[k], limit);
        }
        const double x = is_left ? columns.left_x : columns.right_x;
        // Si dos líneas guía se cruzan, se intercambian sus lugares: la suma
        // de longitudes baja en cada cambio, así que termina
        for (int pass = 0; pass < 200; ++pass) {
            bool swapped = false;
            for (std::size_t a = 0; a < side.size(); ++a) {
                for (std::size_t b = a + 1; b < side.size(); ++b) {
                    if (segmentsCross({x, y[a]}, anchors[side[a]], {x, y[b]}, anchors[side[b]])) {
                        std::swap(y[a], y[b]);
                        swapped = true;
                    }
                }
            }
            if (!swapped) break;
        }
        for (std::size_t k = 0; k < side.size(); ++k) placement[side[k]] = {is_left, y[k]};
    };
    place(left, true);
    place(right, false);
    return placement;
}

// ============================================================================
// Cámara
// ============================================================================
QMatrix4x4 viewMatrix(const Camera& camera) {
    QMatrix4x4 m;
    m.translate(static_cast<float>(camera.pan_x), static_cast<float>(camera.pan_y), 0.0f);
    m.rotate(static_cast<float>(-camera.angle_v), 1, 0, 0);
    m.rotate(static_cast<float>(-camera.angle_h), 0, 0, 1);
    m.translate(-camera.center);
    return m;
}

QPointF halfExtents(const Camera& camera, double aspect) {
    return aspect >= 1.0 ? QPointF(camera.ortho * aspect, camera.ortho)
                         : QPointF(camera.ortho, camera.ortho / aspect);
}

QMatrix4x4 projectionMatrix(const Camera& camera, double aspect) {
    const QPointF half = halfExtents(camera, aspect);
    QMatrix4x4 m;
    m.ortho(static_cast<float>(-half.x()), static_cast<float>(half.x()),
            static_cast<float>(-half.y()), static_cast<float>(half.y()),
            static_cast<float>(-camera.depth), static_cast<float>(camera.depth));
    return m;
}

Camera frameBox(const Box& box, double angle_h, double angle_v, double aspect,
                double width_fraction) {
    Camera camera;
    camera.angle_h = angle_h;
    camera.angle_v = angle_v;
    if (!box.valid()) return camera;
    const Vec3 c = box.center();
    camera.center = QVector3D(float(c[0]), float(c[1]), float(c[2]));

    const QMatrix4x4 view = viewMatrix(camera);
    double min_x = 1e300, max_x = -1e300, min_y = 1e300, max_y = -1e300, max_depth = 0.0;
    for (int corner = 0; corner < 8; ++corner) {
        const QVector3D v(float((corner & 1) ? box.max[0] : box.min[0]),
                          float((corner & 2) ? box.max[1] : box.min[1]),
                          float((corner & 4) ? box.max[2] : box.min[2]));
        const QVector3D e = view.map(v);
        min_x = std::min(min_x, double(e.x()));
        max_x = std::max(max_x, double(e.x()));
        min_y = std::min(min_y, double(e.y()));
        max_y = std::max(max_y, double(e.y()));
        max_depth = std::max(max_depth, std::abs(double(e.z())));
    }
    camera.pan_x = -(min_x + max_x) / 2;
    camera.pan_y = -(min_y + max_y) / 2;

    constexpr double kMargin = 1.08;
    const double half_w = (max_x - min_x) / 2 * kMargin / std::max(0.1, width_fraction);
    const double half_h = (max_y - min_y) / 2 * kMargin;
    // ortho = media altura si aspect >= 1; media anchura si no
    camera.ortho = aspect >= 1.0 ? std::max(half_h, half_w / aspect)
                                 : std::max(half_w, half_h * aspect);
    camera.ortho = std::max(camera.ortho, 20.0);
    // near/far contienen la caja entera (y nunca menos que la vista normal)
    camera.depth = std::max(5000.0, 2.0 * max_depth + 100.0);
    return camera;
}

// ============================================================================
// Picking
// ============================================================================
int pickPart(const scara_parts::Model& model, const std::vector<Box>& local,
             const Scene& scene, const Vec3& origin, const Vec3& dir) {
    int best = -1;
    double best_t = 1e300;
    for (std::size_t i = 0; i < model.catalog.parts.size() && i < model.meshes.size(); ++i) {
        if (!partVisible(model.catalog, i, scene) || i >= local.size()) continue;
        const scara_parts::Part& part = model.catalog.parts[i];
        Vec3 o, d;
        toLocal(drawingPose(part.body), partOffset(model.catalog, i, scene), origin, dir, o, d);
        if (!hitsBox(local[i], o, d)) continue;
        for (const auto& tri : model.meshes[i]) {
            const double t = hitTriangle(tri, o, d);
            if (t > 0.0 && t < best_t) {
                best_t = t;
                best = static_cast<int>(i);
            }
        }
    }
    return best;
}

} // namespace scara_explode
