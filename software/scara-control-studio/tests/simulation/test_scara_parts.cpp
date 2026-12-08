// Modelo por piezas: parts.json + una malla STL por pieza.
#include <QtTest>
#include <QFile>
#include <algorithm>
#include "simulation/visualization/scara_parts.h"

namespace {
    const QString kPartsDir = QStringLiteral(SCARA_ASSETS_DIR "/parts/");

    bool readFile(const QString& path, QByteArray& data) {
        QFile file(path);
        if (!file.open(QIODevice::ReadOnly)) return false;
        data = file.readAll();
        return true;
    }

    // Las mallas STL no están en el repositorio (ver parts/README.md); sin ellas
    // solo se prueban parts.json y el validador.
    const char* const kNoMeshes = "Faltan las mallas STL del brazo (no vienen en el repositorio): ver assets/models/scara/parts/README.md";

}

class ScaraPartsTest : public QObject {
    Q_OBJECT

    scara_parts::Catalog catalog_;
    std::vector<std::vector<scara_model::Triangle>> meshes_;
    bool meshes_available_ = false;

private slots:
    void initTestCase() {
        QByteArray json;
        QVERIFY(readFile(kPartsDir + "parts.json", json));
        QStringList errors;
        QVERIFY2(scara_parts::parseCatalog(json, catalog_, errors), qPrintable(errors.join("\n")));
        meshes_available_ = QFile::exists(kPartsDir + catalog_.parts.front().file);
        if (!meshes_available_) return;
        QVERIFY2(scara_parts::loadMeshes(catalog_,
                     [](const QString& file, QByteArray& data) { return readFile(kPartsDir + file, data); },
                     meshes_, errors),
                 qPrintable(errors.join("\n")));
    }

    void catalogHasEverything() {
        QCOMPARE(catalog_.parts.size(), std::size_t(79));
        QCOMPARE(catalog_.groups.size(), std::size_t(4));
        QCOMPARE(catalog_.functions.size(), std::size_t(16));
        for (const QString id : {"base", "z", "link1", "link2"}) {
            QVERIFY2(catalog_.group(id), qPrintable(id));
        }
    }

    // body/material ya se validaron al leer; group y function existen y encajan
    void partFieldsAreValid() {
        for (const scara_parts::Part& part : catalog_.parts) {
            QVERIFY2(catalog_.group(part.group), qPrintable(part.id));
            const scara_parts::Function* function = catalog_.function(part.function);
            QVERIFY2(function, qPrintable(part.id));
            QCOMPARE(function->group, part.group);
            QVERIFY(!part.name.isEmpty());
            QVERIFY(!part.description.isEmpty());
        }
    }

    void allFilesLoad() {
        if (!meshes_available_) QSKIP(kNoMeshes);
        QCOMPARE(meshes_.size(), catalog_.parts.size());
        for (std::size_t i = 0; i < meshes_.size(); ++i) {
            QVERIFY2(!meshes_[i].empty(), qPrintable(catalog_.parts[i].file));
        }
    }

    void totalTriangles() {
        if (!meshes_available_) QSKIP(kNoMeshes);
        std::size_t total = 0;
        for (const auto& mesh : meshes_) total += mesh.size();
        QCOMPARE(total, std::size_t(259110));
    }

    // El que usan los visores: desde los recursos del ejecutable
    void sharedModelLoadsFromResources() {
        if (!meshes_available_) QSKIP(kNoMeshes);
        const scara_parts::Model& model = scara_parts::sharedModel();
        QVERIFY2(model.ok(), qPrintable(model.errors.join("\n")));
        QCOMPARE(model.catalog.parts.size(), std::size_t(79));
        QCOMPARE(model.triangleCount(), std::size_t(259110));
    }

    // El validador sí detecta datos malos
    void validatorRejectsBadData() {
        const QByteArray bad = R"({
            "groups": [{"id": "base", "name": "Base", "summary": "", "explode": [0, 0, 0]}],
            "functions": [{"id": "f", "group": "base", "name": "F", "summary": ""}],
            "parts": [{"id": "p", "file": "p.stl", "name": "P", "body": "brazo",
                       "material": "madera", "group": "z", "function": "nada",
                       "description": "", "explode": [1, 2]}]
        })";
        scara_parts::Catalog catalog;
        QStringList errors;
        QVERIFY(!scara_parts::parseCatalog(bad, catalog, errors));
        const QString all = errors.join("\n");
        QVERIFY2(all.contains("body"), qPrintable(all));
        QVERIFY(all.contains("material"));
        QVERIFY(all.contains("grupo"));
        QVERIFY(all.contains("función"));
        QVERIFY(all.contains("explode"));
    }

    // Cada cuerpo móvil tiene piezas
    void everyBodyHasParts() {
        for (auto body : scara_model::kBodies) {
            const bool found = std::any_of(catalog_.parts.begin(), catalog_.parts.end(),
                [body](const scara_parts::Part& part) { return part.body == body; });
            QVERIFY2(found, scara_model::body_name(body));
        }
    }

    // En el fondo de carrera el carro (piezas impresas del brazo 1) no atraviesa
    // la tapa inferior de la columna (z = 100.2)
    void carriageClearsColumnCover() {
        if (!meshes_available_) QSKIP(kNoMeshes);
        double min_z = 1e9;
        int parts = 0;
        for (std::size_t i = 0; i < catalog_.parts.size(); ++i) {
            const scara_parts::Part& part = catalog_.parts[i];
            if (part.body != scara_model::Body::Arm1 ||
                part.material != scara_model::Material::Printed) continue;
            ++parts;
            for (const auto& t : meshes_[i])
                for (const auto& v : t.v) min_z = std::min(min_z, double(v[2]));
        }
        QVERIFY(parts > 0);
        QVERIFY2(min_z + scara_model::z_travel(0.0, 170.0) > 100.2,
                 qPrintable(QString::number(min_z + scara_model::z_travel(0.0, 170.0))));
    }
};

QTEST_GUILESS_MAIN(ScaraPartsTest)
#include "test_scara_parts.moc"
