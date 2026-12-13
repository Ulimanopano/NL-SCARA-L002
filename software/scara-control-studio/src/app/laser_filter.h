#pragma once

#include <QRegularExpression>
#include <QString>
#include <QStringList>

/**
 * @brief Quita del G-code todo lo que enciende o selecciona el láser.
 *
 * Para probar los motores con el láser desconectado: se quitan M3, M4, M6,
 * las palabras T (herramienta) y S (potencia). M5 (apagado) se deja. Una línea
 * que se queda sin nada útil (solo "M6 T100", por ejemplo) se elimina.
 *
 * Sin M6 T100 FluidNC no pide el sensor del láser (interlock: tool), así que no
 * salta ALARM:17. Los movimientos (G0/G1 y sus X Y Z F) quedan igual.
 */
namespace LaserFilter {

inline QString strip(const QString& gcode, int* removed_words = nullptr) {
    static const QRegularExpression word(R"(([A-Za-z])\s*([-+]?\d*\.?\d+))");
    int removed = 0;
    QStringList out;
    for (const QString& raw : gcode.split('\n')) {
        QString line = raw;
        line.remove('\r');
        // Los comentarios no se tocan ni se analizan
        QString code = line;
        QString comment;
        const int semicolon = code.indexOf(';');
        if (semicolon >= 0) {
            comment = code.mid(semicolon);
            code = code.left(semicolon);
        }
        code.remove(QRegularExpression(R"(\([^)]*\))"));

        QStringList kept;
        bool had_code = false;
        auto it = word.globalMatch(code);
        while (it.hasNext()) {
            const auto m = it.next();
            had_code = true;
            const QChar letter = m.captured(1).at(0).toUpper();
            const double value = m.captured(2).toDouble();
            const bool laser = letter == 'S' || letter == 'T' ||
                               (letter == 'M' && (value == 3 || value == 4 || value == 6));
            if (laser) {
                ++removed;
            } else {
                kept << QString(letter) + m.captured(2);
            }
        }
        if (!had_code) {
            out << line;   // vacía o solo comentario: igual que antes
        } else if (!kept.isEmpty()) {
            out << kept.join(' ') + (comment.isEmpty() ? QString() : " " + comment);
        }
        // con código pero todo era láser: la línea se elimina
    }
    if (removed_words) *removed_words = removed;
    return out.join('\n');
}

}  // namespace LaserFilter
