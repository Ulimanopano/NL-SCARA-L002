#include <QApplication>
#include <algorithm>
#include <QCommandLineParser>
#include <QMessageBox>
#include <QTabWidget>
#include <QTimer>
#include <QDebug>
#include "profiles/profile_manager.h"
#include "gui/widgets/main_window.h"
#include "gui/style/app_style.h"
#include "gui/sections/capture_demo.h"

int main(int argc, char *argv[]) {
    QApplication app(argc, argv);
    app.setOrganizationName("SCARA Control Studio");   // QSettings (última carpeta de imágenes)
    app.setApplicationName("SCARA Control Studio");
    app.setApplicationVersion(SCARA_APP_VERSION);

    if (!app_style::apply(app)) {
        qWarning() << "No se encontró la hoja de estilos :/style/app.qss";
    }

    // Opciones para revisar el diseño a un tamaño fijo (no afectan al robot)
    QCommandLineParser parser;
    parser.addHelpOption();
    QCommandLineOption size_option("size", "Tamaño inicial de la ventana, p. ej. 1366x768.", "WxH");
    QCommandLineOption capture_option("captura",
        "Guarda una captura de la ventana en <ruta> y cierra la app.", "ruta");
    parser.addOption(size_option);
    QCommandLineOption section_option("seccion",
        "Sección inicial: control o virtual (Solo virtual).", "nombre");
    parser.addOption(capture_option);
    QCommandLineOption tab_option("pestana",
        "Pestaña inicial de la sección (p. ej. JOG, \"Ir a\", Puntos, CAM).", "nombre");
    parser.addOption(section_option);
    parser.addOption(tab_option);
    QCommandLineOption demo_option("demo",
        "Desarrollo: escena para capturas (Explorar en Solo virtual, Mover sin robot) (" +
        capture_demo::scenes().join(", ") + ").", "escena");
    parser.addOption(demo_option);
    QCommandLineOption wait_option("espera",
        "Milisegundos antes de tomar la captura (por defecto 4000).", "ms", "4000");
    parser.addOption(wait_option);
    parser.process(app);

    try {
        QString profiles_dir = app.applicationDirPath() + "/config/profiles";
        ProfileManager profile_manager(profiles_dir);

        const QString selected_profile = "scara_custom_v1";
        qDebug() << "Loading profile:" << selected_profile;

        if (!profile_manager.load_profile(selected_profile)) {
            QMessageBox::critical(nullptr, "Error", "No se pudo cargar el perfil " + selected_profile);
            return 1;
        }

        MainWindow window(&profile_manager, selected_profile);

        if (parser.isSet(size_option)) {
            const QStringList parts = parser.value(size_option).split('x');
            if (parts.size() == 2 && parts[0].toInt() > 0 && parts[1].toInt() > 0) {
                window.resize(parts[0].toInt(), parts[1].toInt());
            }
        }
        if (parser.value(section_option) == "virtual") {
            window.showSection(MainWindow::Section::Simulated);
        }
        if (parser.isSet(tab_option)) {
            // Busca la pestaña por su texto en la sección visible
            const QString wanted = parser.value(tab_option);
            for (QTabWidget* tabs : window.centralWidget()->findChildren<QTabWidget*>()) {
                for (int i = 0; i < tabs->count(); ++i) {
                    if (tabs->tabText(i).remove('&').contains(wanted, Qt::CaseInsensitive)) {
                        tabs->setCurrentIndex(i);
                    }
                }
            }
        }
        window.show();
        window.raise();
        window.activateWindow();
        if (parser.isSet(demo_option) && !capture_demo::run(window, parser.value(demo_option))) {
            qWarning() << "Escena desconocida:" << parser.value(demo_option);
        }

        if (parser.isSet(capture_option)) {
            const QString path = parser.value(capture_option);
            QTimer::singleShot(std::max(500, parser.value(wait_option).toInt()), &window, [&window, &app, path]() {
                if (!window.grab().save(path)) {
                    qWarning() << "No se pudo guardar la captura en" << path;
                }
                app.quit();
            });
        }
        return app.exec();
    } catch (const std::exception& e) {
        QMessageBox::critical(nullptr, "Error de inicialización", e.what());
        return 1;
    } catch (...) {
        QMessageBox::critical(nullptr, "Error de inicialización", "Error desconocido");
        return 1;
    }
}
