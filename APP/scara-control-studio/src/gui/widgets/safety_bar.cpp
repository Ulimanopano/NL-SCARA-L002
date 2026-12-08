#include "safety_bar.h"
#include <QAction>
#include <QButtonGroup>
#include <QLabel>
#include <QPushButton>
#include <QSizePolicy>
#include "../style/app_style.h"

SafetyBar::SafetyBar(QWidget* parent)
    : QToolBar("Seguridad", parent) {
    setObjectName("safetyBar");
    setMovable(false);
    setFloatable(false);
    setContextMenuPolicy(Qt::PreventContextMenu);
    toggleViewAction()->setEnabled(false);   // no se puede ocultar

    auto make_button = [this](const QString& text, const char* role, int width) {
        auto* button = new QPushButton(text);
        button->setProperty("role", role);   // color en app.qss
        button->setMinimumWidth(width);
        button->setFocusPolicy(Qt::NoFocus); // Esc y los clics nunca se quedan en un campo
        addWidget(button);
        return button;
    };

    auto* stop_button = make_button("⛔ PARO (Esc)", "danger", 240);
    stop_button->setToolTip("Cancela el movimiento y el trabajo (reset de FluidNC).\n"
                            "No sustituye un paro de emergencia físico.");
    addSeparator();
    auto* pause_button = make_button("⏸ Pausa", "warn", 120);
    auto* resume_button = make_button("▶ Reanudar", "go", 120);

    connect(stop_button, &QPushButton::clicked, this, &SafetyBar::stopRequested);
    connect(pause_button, &QPushButton::clicked, this, &SafetyBar::pauseRequested);
    connect(resume_button, &QPushButton::clicked, this, &SafetyBar::resumeRequested);

    // Selector de sección: botones que funcionan como pestañas. El id es el de
    // MainWindow::Section (0 Físico-virtual, 1 Solo virtual).
    addSeparator();
    sections_ = new QButtonGroup(this);
    sections_->setExclusive(true);
    const struct {
        int id;
        const char* name;
        const char* tip;
    } sections[] = {
        {0, "Físico-virtual",
         "Robot físico: conexión, JOG, homing y CAM. El 3D copia lo que reporta FluidNC."},
        {1, "Solo virtual",
         "FluidNC simulado con los mismos controles y Explorar: no abre puertos ni\n"
         "mueve el robot. PARO, Esc y Pausa también actúan sobre el robot real."},
    };
    for (const auto& section : sections) {
        auto* button = new QPushButton(QString::fromUtf8(section.name));
        button->setObjectName("sectionButton");   // aspecto de pestaña en app.qss
        button->setCheckable(true);
        button->setFocusPolicy(Qt::NoFocus);
        button->setToolTip(QString::fromUtf8(section.tip));
        sections_->addButton(button, section.id);
        addWidget(button);
    }
    sections_->button(0)->setChecked(true);
    connect(sections_, &QButtonGroup::idClicked, this, &SafetyBar::sectionRequested);

    auto* spacer = new QWidget();
    spacer->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
    addWidget(spacer);

    connection_label_ = new QLabel();
    connection_label_->setObjectName("connectionChip");
    addWidget(connection_label_);

    terminal_button_ = new QPushButton("Terminal");
    terminal_button_->setObjectName("terminalButton");   // margen en app.qss
    terminal_button_->setToolTip("Terminal FluidNC (Ctrl+M)");
    terminal_button_->setFocusPolicy(Qt::NoFocus);
    connect(terminal_button_, &QPushButton::clicked, this, &SafetyBar::terminalRequested);
    addWidget(terminal_button_);

    setConnection(false);
}

void SafetyBar::setConnection(bool connected, const QString& detail) {
    if (connected) {
        connection_label_->setText("●  ROBOT CONECTADO" +
                                   (detail.isEmpty() ? QString() : "  ·  " + detail));
        connection_label_->setToolTip("Los movimientos se envían al robot físico.");
        app_style::setProperty(connection_label_, "state", "ok");
    } else {
        connection_label_->setText("●  VIRTUAL  ·  sin robot");
        connection_label_->setToolTip("Solo se mueve el robot de la simulación.\n"
                                      "No se envía nada al robot físico.");
        app_style::setProperty(connection_label_, "state", "idle");
    }
}

void SafetyBar::setSection(int section) {
    if (QAbstractButton* button = sections_->button(section)) {
        button->setChecked(true);
    }
}

void SafetyBar::setTerminalEnabled(bool enabled) {
    terminal_button_->setEnabled(enabled);
    terminal_button_->setToolTip(enabled ? "Terminal FluidNC (Ctrl+M)"
                                         : "La terminal FluidNC solo está en \"Físico-virtual\"");
}
