// Vista explosionada (Explorar): offsets, agrupado de etiquetas, acomodo de
// etiquetas, picking y encuadre. Solo cálculo: sin ventanas ni OpenGL.
#include <QtTest>
#include <QRandomGenerator>
#include <algorithm>
#include <cmath>
#include "simulation/visualization/scara_explode.h"

using namespace scara_explode;

namespace {
    const scara_parts::Model& model() { return scara_parts::sharedModel(); }
    const scara_parts::Catalog& catalog() { return model().catalog; }

    int indexOf(const QString& id) {
        for (std::size_t i = 0; i < catalog().parts.size(); ++i)
            if (catalog().parts[i].id == id) return static_cast<int>(i);
        return -1;
    }

    const LabelItem* itemNamed(const std::vector<LabelItem>& items, const QString& text) {
        for (const auto& item : items)
            if (item.text == text) return &item;
        return nullptr;
    }

    // Cuadrado horizontal (2 triángulos) de lado 20 centrado en (x, y) a la altura z
    std::vector<scara_model::Triangle> square(float x, float y, float z) {
        auto tri = [](std::array<std::array<float, 3>, 3> v) {
            scara_model::Triangle t{};
            t.normal[2] = 1.0f;
            for (int i = 0; i < 3; ++i)
                for (int k = 0; k < 3; ++k) t.v[i][k] = v[i][k];
            return t;
        };
        return {tri({{{x - 10, y - 10, z}, {x + 10, y - 10, z}, {x + 10, y + 10, z}}}),
                tri({{{x - 10, y - 10, z}, {x + 10, y + 10, z}, {x - 10, y + 10, z}}})};
    }
}

class ScaraExplodeTest : public QObject {
    Q_OBJECT

private slots:
    void initTestCase() {
        // Sin las mallas STL (no vienen en el repositorio) no hay nada que medir
        if (model().triangleCount() == 0) QSKIP("Faltan las mallas STL del brazo (no vienen en el repositorio): ver assets/models/scara/parts/README.md");
        QVERIFY2(model().ok(), qPrintable(model().errors.join("\n")));
        QCOMPARE(sharedLocalBoxes().size(), catalog().parts.size());
    }

    // Pose de dibujo: θ1 = θ2 = 90° matemáticos y carrera 0
    void drawingPoseIsTheMeshPose() {
        for (auto body : scara_model::kBodies) {
            const auto pose = drawingPose(body);
            const auto expected = scara_model::body_pose(body, 90.0, 90.0, 0.0);
            QCOMPARE(pose.yaw_deg, expected.yaw_deg);
            QVERIFY(std::abs(pose.x) < 1e-9 && std::abs(pose.y) < 1e-9 && std::abs(pose.z) < 1e-9);
        }
    }

    // 0 %: todo armado. 100 %: explode del grupo (general) o de la pieza (grupo)
    void offsetsAtZeroAndFull() {
        for (std::size_t i = 0; i < catalog().parts.size(); ++i) {
            const auto& part = catalog().parts[i];
            const auto* group = catalog().group(part.group);
            QVERIFY(group);

            QCOMPARE(partOffset(catalog(), i, {QString(), 0.0}), (Vec3{0, 0, 0}));
            QCOMPARE(partOffset(catalog(), i, {part.group, 0.0}), (Vec3{0, 0, 0}));
            QCOMPARE(partOffset(catalog(), i, {QString(), 1.0}), group->explode);
            QCOMPARE(partOffset(catalog(), i, {part.group, 1.0}), part.explode);
            const Vec3 half = partOffset(catalog(), i, {part.group, 0.5});
            for (int k = 0; k < 3; ++k) QCOMPARE(half[k], part.explode[k] * 0.5);

            // En la vista general se ve todo; en la de grupo, solo su grupo
            QVERIFY(partVisible(catalog(), i, {QString(), 1.0}));
            for (const auto& other : catalog().groups) {
                QCOMPARE(partVisible(catalog(), i, {other.id, 1.0}), other.id == part.group);
            }
        }
    }

    // El offset se suma a los vértices ANTES de la pose
    void offsetIsAddedBeforeThePose() {
        const int motor = indexOf("arm1_stepper_nema_17_20mm_shaft_1");
        QVERIFY(motor >= 0);
        const auto& part = catalog().parts[motor];
        const Vec3 v{10, 20, 30}, offset{5, -7, 11};
        const Vec3 world = toWorld(part, offset, v);
        const auto expected = drawingPose(part.body).apply(15, 13, 41);
        for (int k = 0; k < 3; ++k) QVERIFY(std::abs(world[k] - expected[k]) < 1e-9);
    }

    // Repetidas juntas: sin "(n de m)" y con su cantidad
    void repeatedPartsAreGrouped() {
        QCOMPARE(baseName("Tornillo M4 × 60 (2 de 4)"), QString("Tornillo M4 × 60"));
        QCOMPARE(baseName("Abrazadera superior (5 de 8)"), QString("Abrazadera superior"));
        QCOMPARE(baseName("Rodamiento 608 (superior)"), QString("Rodamiento 608 (superior)"));

        struct Expected { const char* group; const char* text; int count; };
        for (const Expected& e : {Expected{"base", "Tornillo M4 × 60", 4},
                                  Expected{"base", "Tuerca de seguridad M4", 4},
                                  Expected{"z", "Abrazadera inferior", 4},
                                  Expected{"z", "Abrazadera superior", 4},
                                  Expected{"z", "Varilla lisa Ø10 × 400", 4},
                                  Expected{"z", "Rodamiento lineal LM10", 4},
                                  Expected{"link2", "Tornillo M4 × 50", 4},
                                  Expected{"link1", "Motor de J2 (NEMA 17)", 1}}) {
            const auto items = labelItems(catalog(), e.group);
            const LabelItem* item = itemNamed(items, e.text);
            QVERIFY2(item, e.text);
            QCOMPARE(item->count(), e.count);
            QCOMPARE(item->display(), e.count > 1 ? QString("%1  ×%2").arg(e.text).arg(e.count)
                                                  : QString(e.text));
        }

        // Cada pieza aparece una sola vez, en el orden de las funciones de parts.json
        std::size_t total = 0;
        for (const auto& group : catalog().groups) {
            const auto items = labelItems(catalog(), group.id);
            QStringList function_order;
            for (const auto& f : catalog().functions)
                if (f.group == group.id) function_order << f.id;
            int last = -1;
            for (const auto& item : items) {
                QVERIFY(!item.text.contains(QRegularExpression("\\(\\d+ de \\d+\\)")));
                const int position = function_order.indexOf(item.function);
                QVERIFY(position >= last);
                last = position;
                for (std::size_t part : item.parts) {
                    QCOMPARE(catalog().parts[part].group, group.id);
                    QCOMPARE(labelOf(items, part), static_cast<int>(&item - items.data()));
                }
                total += item.parts.size();
            }
        }
        QCOMPARE(total, catalog().parts.size());
    }

    // Etiquetas en dos columnas: sin encimarse, dentro del área y sin cruzar
    // las líneas guía, con anclas al azar (semilla fija) y con los grupos reales
    void labelsNeverOverlapOrCross() {
        QRandomGenerator random(1234);
        const LabelColumns columns{210, 790, 8, 470};
        constexpr double h = 18.0;
        for (int trial = 0; trial < 300; ++trial) {
            const int n = 1 + random.bounded(22);
            std::vector<QPointF> anchors;
            for (int i = 0; i < n; ++i)
                anchors.emplace_back(240 + random.bounded(520.0), 20 + random.bounded(440.0));
            const auto placed = layoutLabels(anchors, columns, h);
            QCOMPARE(placed.size(), anchors.size());
            for (int a = 0; a < n; ++a) {
                QVERIFY(placed[a].y >= columns.top + h / 2 - 1e-6);
                QVERIFY(placed[a].y <= columns.bottom - h / 2 + 1e-6);
                const QPointF pa(placed[a].left ? columns.left_x : columns.right_x, placed[a].y);
                for (int b = a + 1; b < n; ++b) {
                    if (placed[a].left == placed[b].left) {
                        QVERIFY2(std::abs(placed[a].y - placed[b].y) >= h - 1e-6,
                                 qPrintable(QString("prueba %1: se enciman").arg(trial)));
                    }
                    const QPointF pb(placed[b].left ? columns.left_x : columns.right_x, placed[b].y);
                    QVERIFY2(!segmentsCross(pa, anchors[a], pb, anchors[b]),
                             qPrintable(QString("prueba %1: se cruzan %2 y %3").arg(trial).arg(a).arg(b)));
                }
            }
        }
    }

    // Encuadre: lo visible cabe entero (ancho central, alto y profundidad)
    // Las columnas se ensanchan para que ningún texto se recorte; si ni con el
    // máximo cabe, se pide partirlo en líneas. El modelo queda entre columnas.
    void labelColumnsFitTheTexts() {
        const double w = 920.0;
        // Cortos: columnas mínimas, sin partir
        auto fit = scara_explode::fitLabelColumns({80.0, 120.0}, w, 8.0, 500.0);
        QCOMPARE(fit.columns.left_x, 0.21 * w);
        QCOMPARE(fit.columns.right_x, w - 0.21 * w);
        QVERIFY(!fit.needs_wrap);
        QVERIFY(fit.text_width >= 120.0);
        // Uno más largo que la columna mínima: se ensancha justo lo necesario
        fit = scara_explode::fitLabelColumns({80.0, 230.0}, w, 8.0, 500.0);
        QVERIFY(fit.columns.left_x > 0.21 * w);
        QVERIFY(fit.columns.left_x <= 0.32 * w);
        QVERIFY(!fit.needs_wrap);
        QVERIFY(fit.text_width >= 230.0);
        QVERIFY(std::abs(fit.columns.left_x + fit.columns.right_x - w) < 1e-9);   // simétricas
        // El modelo cabe entre las dos columnas
        QVERIFY(fit.model_fraction * w <= fit.columns.right_x - fit.columns.left_x);
        // Demasiado largo: columna máxima y se parte en líneas
        fit = scara_explode::fitLabelColumns({80.0, 600.0}, w, 8.0, 500.0);
        QCOMPARE(fit.columns.left_x, 0.32 * w);
        QVERIFY(fit.needs_wrap);
        QVERIFY(fit.text_width < 600.0);
        QVERIFY(fit.model_fraction * w <= fit.columns.right_x - fit.columns.left_x);
        // Sin etiquetas, el mismo encuadre de siempre
        fit = scara_explode::fitLabelColumns({}, w, 8.0, 500.0);
        QCOMPARE(fit.model_fraction, 0.56);
    }

    void framingShowsEverythingVisible() {
        QList<Scene> scenes = {{QString(), 0.0}, {QString(), 0.5}, {QString(), 1.0}};
        for (const auto& group : catalog().groups) scenes.append({group.id, 1.0});
        constexpr double kAspect = 1.7, kFraction = 0.56;
        double previous_general = 0.0;
        for (const Scene& scene : scenes) {
            const Box box = sceneBox(catalog(), sharedLocalBoxes(), scene);
            QVERIFY(box.valid());
            const Camera camera = frameBox(box, 35.0, 62.0, kAspect, kFraction);
            const QMatrix4x4 transform = projectionMatrix(camera, kAspect) * viewMatrix(camera);
            for (int corner = 0; corner < 8; ++corner) {
                const QVector3D v(float((corner & 1) ? box.max[0] : box.min[0]),
                                  float((corner & 2) ? box.max[1] : box.min[1]),
                                  float((corner & 4) ? box.max[2] : box.min[2]));
                const QVector3D ndc = transform.map(v);
                QVERIFY2(std::abs(ndc.x()) <= kFraction + 1e-3,
                         qPrintable(QString("%1 %2: x %3").arg(scene.group).arg(scene.factor).arg(ndc.x())));
                QVERIFY(std::abs(ndc.y()) <= 1.0 + 1e-3);
                QVERIFY2(std::abs(ndc.z()) < 1.0, "fuera de near/far");   // sin recortes
            }
            // Más separado, más zoom hacia afuera
            if (scene.general()) {
                QVERIFY(camera.ortho >= previous_general);
                previous_general = camera.ortho;
            }
        }
    }

    // Picking con un modelo pequeño hecho aquí: la pieza visible más cercana
    void pickingFindsNearestVisiblePart() {
        scara_parts::Model small;
        small.catalog.groups = {{"g1", "Uno", "", {0, 0, 0}}, {"g2", "Dos", "", {0, 0, 0}}};
        small.catalog.functions = {{"f1", "g1", "F1", ""}, {"f2", "g2", "F2", ""}};
        auto part = [](const char* id, const char* group, const char* function, Vec3 explode) {
            scara_parts::Part p;
            p.id = id;
            p.name = id;
            p.group = group;
            p.function = function;
            p.body = scara_model::Body::Base;
            p.explode = explode;
            return p;
        };
        small.catalog.parts = {part("abajo", "g1", "f1", {0, 0, 0}),
                               part("arriba", "g1", "f1", {200, 0, 0}),
                               part("otro_grupo", "g2", "f2", {0, 0, 0})};
        small.meshes = {square(0, 0, 0), square(0, 0, 10), square(0, 0, 50)};
        const auto local = localBoxes(small.meshes);
        // La base tiene yaw 90: el punto (0,0) de la malla queda en (0,0) del mundo
        const Vec3 above{0, 0, 500}, down{0, 0, -1}, below{0, 0, -500}, up{0, 0, 1};

        // Vista general armada: la más alta de todas
        QCOMPARE(pickPart(small, local, {QString(), 0.0}, above, down), 2);
        // Vista del grupo g1 armado: "otro_grupo" no está; gana "arriba"
        QCOMPARE(pickPart(small, local, {"g1", 0.0}, above, down), 1);
        // Desde abajo, la más cercana es "abajo"
        QCOMPARE(pickPart(small, local, {"g1", 0.0}, below, up), 0);
        // Explotado: "arriba" se movió 200 mm; ahora se ve "abajo"
        QCOMPARE(pickPart(small, local, {"g1", 1.0}, above, down), 0);
        // Fuera de todo: nada
        QCOMPARE(pickPart(small, local, {"g1", 0.0}, {500, 500, 500}, down), -1);
    }

    // Con el modelo real: un rayo de la cámara hacia un punto de cada pieza
    // visible siempre toca una pieza, y nunca una de otro grupo
    void pickingRealModelHitsSomething() {
        const Scene scene{"link1", 1.0};
        const Camera camera = frameBox(sceneBox(catalog(), sharedLocalBoxes(), scene), 35, 62, 1.7, 0.56);
        const QMatrix4x4 inverse = (projectionMatrix(camera, 1.7) * viewMatrix(camera)).inverted();
        const QVector3D far_point = inverse.map(QVector3D(0, 0, 1)), near_point = inverse.map(QVector3D(0, 0, -1));
        const QVector3D dir = far_point - near_point;
        int hits = 0, total = 0;
        for (std::size_t i = 0; i < catalog().parts.size(); ++i) {
            if (!partVisible(catalog(), i, scene)) continue;
            ++total;
            // Centro de un triángulo real de la pieza (una caja puede estar hueca)
            const auto& tri = model().meshes[i][model().meshes[i].size() / 2];
            const Vec3 local{(tri.v[0][0] + tri.v[1][0] + tri.v[2][0]) / 3.0,
                             (tri.v[0][1] + tri.v[1][1] + tri.v[2][1]) / 3.0,
                             (tri.v[0][2] + tri.v[1][2] + tri.v[2][2]) / 3.0};
            const Vec3 c = toWorld(catalog().parts[i], partOffset(catalog(), i, scene), local);
            const QVector3D origin = QVector3D(float(c[0]), float(c[1]), float(c[2])) - dir;
            const int picked = pickPart(model(), sharedLocalBoxes(), scene,
                                        {origin.x(), origin.y(), origin.z()}, {dir.x(), dir.y(), dir.z()});
            if (picked >= 0) {
                ++hits;
                QCOMPARE(catalog().parts[picked].group, QString("link1"));   // nunca otro grupo
            }
        }
        QCOMPARE(hits, total);   // el rayo pasa por la pieza: siempre toca algo
    }
};

QTEST_GUILESS_MAIN(ScaraExplodeTest)
#include "test_scara_explode.moc"
