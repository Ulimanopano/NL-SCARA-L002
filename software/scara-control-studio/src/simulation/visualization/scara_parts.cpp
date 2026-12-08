#include "scara_parts.h"
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSet>

namespace scara_parts {

namespace {
    constexpr const char* kResourceDir = ":/models/scara/parts/";

    bool readVec3(const QJsonValue& value, Vec3& out) {
        const QJsonArray array = value.toArray();
        if (array.size() != 3) return false;
        for (int i = 0; i < 3; ++i) {
            if (!array[i].isDouble()) return false;
            out[static_cast<std::size_t>(i)] = array[i].toDouble();
        }
        return true;
    }

    QString text(const QJsonObject& object, const char* key) {
        return object.value(QLatin1String(key)).toString();
    }
}

const Group* Catalog::group(const QString& id) const {
    for (const Group& g : groups) {
        if (g.id == id) return &g;
    }
    return nullptr;
}

const Function* Catalog::function(const QString& id) const {
    for (const Function& f : functions) {
        if (f.id == id) return &f;
    }
    return nullptr;
}

bool parseBody(const QString& value, scara_model::Body& out) {
    for (auto body : scara_model::kBodies) {
        if (value == QLatin1String(scara_model::body_name(body))) {
            out = body;
            return true;
        }
    }
    return false;
}

bool parseMaterial(const QString& value, scara_model::Material& out) {
    for (auto material : scara_model::kMaterials) {
        if (value == QLatin1String(scara_model::material_name(material))) {
            out = material;
            return true;
        }
    }
    return false;
}

bool parseCatalog(const QByteArray& json, Catalog& out, QStringList& errors) {
    out = Catalog{};
    const int errors_before = errors.size();

    QJsonParseError parse_error;
    const QJsonDocument document = QJsonDocument::fromJson(json, &parse_error);
    if (!document.isObject()) {
        errors << "parts.json no es un objeto JSON válido: " + parse_error.errorString();
        return false;
    }
    const QJsonObject root = document.object();

    QSet<QString> group_ids;
    for (const QJsonValue& value : root.value("groups").toArray()) {
        const QJsonObject object = value.toObject();
        Group group{text(object, "id"), text(object, "name"), text(object, "summary")};
        if (group.id.isEmpty() || group.name.isEmpty()) errors << "Grupo sin id o sin nombre";
        if (!readVec3(object.value("explode"), group.explode))
            errors << "Grupo " + group.id + ": explode debe tener 3 números";
        if (group_ids.contains(group.id)) errors << "Grupo repetido: " + group.id;
        group_ids.insert(group.id);
        out.groups.push_back(group);
    }

    QSet<QString> function_ids;
    for (const QJsonValue& value : root.value("functions").toArray()) {
        const QJsonObject object = value.toObject();
        Function function{text(object, "id"), text(object, "group"), text(object, "name"),
                          text(object, "summary")};
        if (function.id.isEmpty() || function.name.isEmpty())
            errors << "Función sin id o sin nombre";
        if (!group_ids.contains(function.group))
            errors << "Función " + function.id + ": grupo desconocido " + function.group;
        if (function_ids.contains(function.id)) errors << "Función repetida: " + function.id;
        function_ids.insert(function.id);
        out.functions.push_back(function);
    }

    QSet<QString> part_ids;
    for (const QJsonValue& value : root.value("parts").toArray()) {
        const QJsonObject object = value.toObject();
        Part part;
        part.id = text(object, "id");
        part.file = text(object, "file");
        part.name = text(object, "name");
        part.group = text(object, "group");
        part.function = text(object, "function");
        part.description = text(object, "description");
        const QString where = "Pieza " + part.id + ": ";

        if (part.id.isEmpty() || part.file.isEmpty() || part.name.isEmpty())
            errors << where + "falta id, archivo o nombre";
        if (part_ids.contains(part.id)) errors << where + "id repetido";
        part_ids.insert(part.id);
        if (!parseBody(text(object, "body"), part.body))
            errors << where + "body desconocido " + text(object, "body");
        if (!parseMaterial(text(object, "material"), part.material))
            errors << where + "material desconocido " + text(object, "material");
        if (!group_ids.contains(part.group))
            errors << where + "grupo desconocido " + part.group;
        if (const Function* function = out.function(part.function); !function) {
            errors << where + "función desconocida " + part.function;
        } else if (function->group != part.group) {
            errors << where + "la función " + part.function + " es de otro grupo";
        }
        if (!readVec3(object.value("explode"), part.explode))
            errors << where + "explode debe tener 3 números";
        out.parts.push_back(part);
    }

    if (out.parts.empty()) errors << "parts.json no tiene piezas";
    return errors.size() == errors_before;
}

bool loadMeshes(const Catalog& catalog, const FileReader& reader,
                std::vector<std::vector<scara_model::Triangle>>& meshes, QStringList& errors) {
    const int errors_before = errors.size();
    meshes.assign(catalog.parts.size(), {});
    for (std::size_t i = 0; i < catalog.parts.size(); ++i) {
        const Part& part = catalog.parts[i];
        QByteArray data;
        if (!reader(part.file, data)) {
            errors << "No se pudo leer la malla " + part.file;
            continue;
        }
        if (!scara_model::parse_binary_stl(data.constData(), static_cast<std::size_t>(data.size()),
                                           meshes[i])) {
            errors << "Malla STL no válida: " + part.file;
        }
    }
    return errors.size() == errors_before;
}

std::size_t Model::triangleCount() const {
    std::size_t total = 0;
    for (const auto& mesh : meshes) total += mesh.size();
    return total;
}

const Model& sharedModel() {
    static const Model model = [] {
        Model loaded;
        QFile json(QString(kResourceDir) + "parts.json");
        if (!json.open(QIODevice::ReadOnly)) {
            loaded.errors << "No se encontró parts.json en los recursos";
            return loaded;
        }
        if (!parseCatalog(json.readAll(), loaded.catalog, loaded.errors)) {
            return loaded;
        }
        loadMeshes(loaded.catalog,
                   [](const QString& file, QByteArray& data) {
                       QFile mesh(QString(kResourceDir) + file);
                       if (!mesh.open(QIODevice::ReadOnly)) return false;
                       data = mesh.readAll();
                       return true;
                   },
                   loaded.meshes, loaded.errors);
        return loaded;
    }();
    return model;
}

} // namespace scara_parts
