#pragma once

#include <QList>
#include <QString>

/**
 * @brief Placas que puede simular "Solo virtual".
 *
 * Cada una es una copia de un YAML del firmware (config/fluidnc/),
 * metida en el ejecutable como recurso (:/fluidnc/<archivo>). La prueba
 * FluidConfigTests compara cada copia con su original.
 */
namespace SimBoards {

struct Board {
    QString file;    // nombre del archivo (también es el id que se guarda)
    QString label;   // lo que ve el usuario
};

inline QList<Board> all() {
    return {
        {"config_pcb_1cara.yaml", "SCARA_LASER_1cara (config_pcb_1cara.yaml)"},
    };
}

inline QString defaultBoard() { return "config_pcb_1cara.yaml"; }   // la placa en uso

inline QString resourcePath(const QString& file) { return ":/fluidnc/" + file; }

// Clave de QSettings con la placa elegida (se recuerda entre sesiones)
inline QString settingsKey() { return "soloVirtual/board"; }

}  // namespace SimBoards
