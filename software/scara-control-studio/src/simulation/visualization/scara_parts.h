#pragma once
// Modelo del SCARA por piezas: catálogo (parts.json) y una malla STL por pieza.
// Solo usa Qt Core (sin ventanas ni OpenGL) para poder probarlo aparte.
//
// parts.json:
//   groups[]    {id, name, summary, explode}   grupo educativo (base, z, ...)
//   functions[] {id, group, name, summary}     para qué sirve un conjunto de piezas
//   parts[]     {id, file, name, body, material, group, function, description, explode}
// body decide la pose (scara_model::body_pose); group es solo educativo.
// explode (mm, marco de dibujo de la malla) se suma a los vértices ANTES de la pose.

#include <QByteArray>
#include <QString>
#include <QStringList>
#include <array>
#include <functional>
#include <vector>
#include "scara_model.h"

namespace scara_parts {

using Vec3 = std::array<double, 3>;

struct Group {
    QString id;
    QString name;
    QString summary;
    Vec3 explode{0, 0, 0};
};

struct Function {
    QString id;
    QString group;
    QString name;
    QString summary;
};

struct Part {
    QString id;
    QString file;
    QString name;
    scara_model::Body body = scara_model::Body::Base;
    scara_model::Material material = scara_model::Material::Printed;
    QString group;
    QString function;
    QString description;
    Vec3 explode{0, 0, 0};
};

struct Catalog {
    std::vector<Group> groups;
    std::vector<Function> functions;
    std::vector<Part> parts;

    const Group* group(const QString& id) const;
    const Function* function(const QString& id) const;
};

// "base", "column", "arm1", "arm2" / "printed", "metal", ...
bool parseBody(const QString& text, scara_model::Body& out);
bool parseMaterial(const QString& text, scara_model::Material& out);

// Lee y valida parts.json. Cada problema se agrega a errors; devuelve true si no hay.
bool parseCatalog(const QByteArray& json, Catalog& out, QStringList& errors);

// Lee la malla de cada pieza (mismo orden que catalog.parts).
// reader(file, data) devuelve false si el archivo no existe o no se puede leer.
using FileReader = std::function<bool(const QString& file, QByteArray& data)>;
bool loadMeshes(const Catalog& catalog, const FileReader& reader,
                std::vector<std::vector<scara_model::Triangle>>& meshes, QStringList& errors);

// Modelo completo, leído de los recursos (:/models/scara/parts) una sola vez
// y compartido por todos los visores.
struct Model {
    Catalog catalog;
    std::vector<std::vector<scara_model::Triangle>> meshes;   // una por pieza
    QStringList errors;
    bool ok() const { return errors.isEmpty() && !catalog.parts.empty(); }
    std::size_t triangleCount() const;
};

const Model& sharedModel();

} // namespace scara_parts
