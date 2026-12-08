#pragma once
#include <QString>
#include <QStringList>

class MainWindow;

// Solo para desarrollo (opción --demo de la app): deja la sección
// "Robot virtual" en una escena fija para tomar capturas de revisión.
// Usa únicamente el robot VIRTUAL; nunca la sesión del robot real.
namespace capture_demo {

QStringList scenes();
// Devuelve false si la escena no existe
bool run(MainWindow& window, const QString& scene);

} // namespace capture_demo
