#pragma once
#include <QString>
#include <QVariant>

class QApplication;
class QWidget;

namespace app_style {

// Carga la hoja de estilos única (:/style/app.qss) y la aplica a toda la app.
// Devuelve false si no se encontró el recurso.
bool apply(QApplication& app);

// Cambia una propiedad que usa la hoja de estilos (role, state...) y
// vuelve a aplicar el estilo al widget: Qt no lo hace solo.
void setProperty(QWidget* widget, const char* name, const QVariant& value);

} // namespace app_style
