#pragma once
#include <QMainWindow>
#include <QPointer>
#include <memory>

class CommandMonitorDialog;
class ControlSection;
class LogPanel;
class ProfileManager;
class QAction;
class QMenu;
class QMessageBox;
class QStackedWidget;
class RobotBackend;
class RobotSession;
class SafetyBar;
class ScaledSimClock;
class VirtualFluidNC;
namespace scara { struct RobotSpec; }

// Ventana principal: arma la interfaz y la conecta con RobotSession, que es
// quien habla con el robot. Aquí no hay lógica de movimiento.
class MainWindow : public QMainWindow {
    Q_OBJECT

public:
    // backend == nullptr: el backend real (ESP32/FluidNC). Las pruebas pasan uno falso.
    MainWindow(ProfileManager* profile_manager, const QString& profile_name,
               RobotBackend* backend = nullptr, QWidget* parent = nullptr);
    ~MainWindow() override;

    // Sesión de "Físico-virtual" (robot físico; el 3D copia lo que reporta)
    RobotSession* session() const { return session_; }
    // Las dos secciones (posición, Mover/Máquina/Ir a/Puntos, 3D y CAM)
    ControlSection* controlView() const { return control_; }
    ControlSection* simView() const { return sim_; }
    // Sesión de "Solo virtual" y su FluidNC simulado (no abre puertos)
    RobotSession* simSession() const { return sim_session_; }
    VirtualFluidNC* simulator() const { return simulator_; }
    ScaledSimClock* simClock() const { return sim_clock_.get(); }

    // Secciones del selector de la barra superior
    enum class Section { Control = 0, Simulated = 1 };
    Section section() const { return section_; }
    // Menú Máquina, Ctrl+H y Ctrl+X actúan sobre la sección visible.
    // La terminal (Ctrl+M) solo existe en "Físico-virtual".
    void showSection(Section section);

public slots:
    void log(const QString& message);

protected:
    // Esc = PARO en toda la aplicación (filtro instalado en qApp)
    bool eventFilter(QObject* watched, QEvent* event) override;
    void closeEvent(QCloseEvent* event) override;
    void showEvent(QShowEvent* event) override;
    // Virtual para que las pruebas simulen un trabajo sin conectar un robot
    virtual bool isJobRunning() const;

private:
    void setupSafetyControls();
    void setupViewMenu();
    void setupMachineMenu();
    void setupTerminal();
    void toggleCommandMonitor();

    // Barra superior: PARO y Pausa alcanzan a todas las sesiones; Reanudar solo
    // a la sección visible (desde otra sección nunca reanuda el robot real)
    void stopAll();
    void pauseAll();
    void resumeVisible();
    // Mensaje de "Solo virtual": nunca tapa un aviso del robot real
    void showVirtualStatus(const QString& text, int ms);

    // Lo que muestra la interfaz sale siempre de la sesión
    void showConnection(bool connected);

    // "Solo virtual": FluidNC simulado + su sesión + su sección
    void setupSimulatedSection(const scara::RobotSpec& spec);
    // Sesión de la sección visible (para el menú Máquina)
    RobotSession* activeSession() const;
    // Placa que simula "Solo virtual" (archivo de config/fluidnc/); se recuerda
    void selectSimBoard(const QString& file, bool restart);

public:
    QString simBoard() const { return sim_board_; }

private:

    RobotSession* session_ = nullptr;

    LogPanel* log_panel_ = nullptr;
    SafetyBar* safety_bar_ = nullptr;
    ControlSection* control_ = nullptr;
    QStackedWidget* sections_ = nullptr;
    RobotSession* sim_session_ = nullptr;
    VirtualFluidNC* simulator_ = nullptr;
    std::shared_ptr<ScaledSimClock> sim_clock_;
    ControlSection* sim_ = nullptr;
    QString sim_board_;
    Section section_ = Section::Control;
    QString virtual_status_;               // último mensaje virtual en la barra de estado

    // Lo que solo existe en "Control del robot"
    QMenu* machine_menu_ = nullptr;
    QAction* home_action_ = nullptr;
    QAction* unlock_action_ = nullptr;
    QAction* monitor_action_ = nullptr;
    CommandMonitorDialog* command_monitor_ = nullptr;

    QPointer<QMessageBox> close_prompt_;   // confirmación de cierre (no modal)
    bool close_confirmed_ = false;         // ya se confirmó "Detener y cerrar"
    bool sized_log_ = false;               // altura inicial del log ya ajustada
};
