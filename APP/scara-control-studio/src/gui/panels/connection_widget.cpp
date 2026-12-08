#include "connection_widget.h"
#include <QComboBox>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QRadioButton>
#include <QSerialPortInfo>
#include <QSpinBox>
#include <QStackedWidget>
#include <QVBoxLayout>
#include "../style/app_style.h"
#include "../widgets/notice.h"

ConnectionWidget::ConnectionWidget(const Defaults& defaults, QWidget* parent)
    : QWidget(parent), preferred_port_(defaults.serial_port) {
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(8);

    // Tipo de conexión
    auto* mode_row = new QHBoxLayout();
    serial_radio_ = new QRadioButton("USB");
    wifi_radio_ = new QRadioButton("WiFi");
    serial_radio_->setChecked(true);
    mode_row->addWidget(serial_radio_);
    mode_row->addWidget(wifi_radio_);
    mode_row->addStretch();
    layout->addLayout(mode_row);

    // Campos de cada tipo: solo se ve el que corresponde
    fields_ = new QStackedWidget();

    auto* serial_page = new QWidget();
    auto* serial_form = new QFormLayout(serial_page);
    serial_form->setContentsMargins(0, 0, 0, 0);
    serial_form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    auto* port_row = new QHBoxLayout();
    port_combo_ = new QComboBox();
    port_combo_->setEditable(true);   // se puede escribir un puerto que no aparezca
    port_combo_->setMinimumContentsLength(6);
    port_row->addWidget(port_combo_, 1);
    auto* refresh_button = new QPushButton("⟳");
    refresh_button->setToolTip("Buscar puertos COM");
    refresh_button->setFixedWidth(36);
    connect(refresh_button, &QPushButton::clicked, this, &ConnectionWidget::refreshPorts);
    port_row->addWidget(refresh_button);
    serial_form->addRow("Puerto:", port_row);

    baud_combo_ = new QComboBox();
    for (int baud : {9600, 19200, 38400, 57600, 115200, 230400}) {
        baud_combo_->addItem(QString::number(baud), baud);
    }
    baud_combo_->setCurrentText(QString::number(defaults.baud_rate));
    serial_form->addRow("Baudios:", baud_combo_);
    fields_->addWidget(serial_page);

    auto* wifi_page = new QWidget();
    auto* wifi_form = new QFormLayout(wifi_page);
    wifi_form->setContentsMargins(0, 0, 0, 0);
    wifi_form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    ip_edit_ = new QLineEdit(defaults.wifi_ip.isEmpty() ? "192.168.0.1" : defaults.wifi_ip);
    wifi_form->addRow("IP:", ip_edit_);
    tcp_port_spin_ = new QSpinBox();
    tcp_port_spin_->setRange(1, 65535);
    tcp_port_spin_->setValue(defaults.wifi_port);
    wifi_form->addRow("Puerto TCP:", tcp_port_spin_);
    fields_->addWidget(wifi_page);

    layout->addWidget(fields_);
    connect(wifi_radio_, &QRadioButton::toggled, this, [this](bool wifi) {
        fields_->setCurrentIndex(wifi ? 1 : 0);
    });

    // Botones: mitad y mitad, el texto completo siempre cabe
    auto* buttons = new QHBoxLayout();
    connect_button_ = new QPushButton("Conectar");
    connect_button_->setProperty("role", "go");
    disconnect_button_ = new QPushButton("Desconectar");
    disconnect_button_->setEnabled(false);
    buttons->addWidget(connect_button_, 1);
    buttons->addWidget(disconnect_button_, 1);
    layout->addLayout(buttons);
    connect(connect_button_, &QPushButton::clicked, this, &ConnectionWidget::onConnectClicked);
    connect(disconnect_button_, &QPushButton::clicked, this, &ConnectionWidget::disconnectRequested);

    status_label_ = new QLabel();
    layout->addWidget(status_label_);

    refreshPorts();
    setConnected(false);
}

void ConnectionWidget::refreshPorts() {
    const QString current = port_combo_->currentText();
    port_combo_->clear();

    QStringList ports;
    for (const QSerialPortInfo& info : QSerialPortInfo::availablePorts()) {
        ports << info.portName();
    }
    // El puerto del perfil siempre aparece, aunque ahora no esté enchufado
    if (!preferred_port_.isEmpty() && !ports.contains(preferred_port_)) {
        ports.prepend(preferred_port_);
    }
    port_combo_->addItems(ports);

    const QString wanted = current.isEmpty() ? preferred_port_ : current;
    if (!wanted.isEmpty()) {
        port_combo_->setCurrentText(wanted);
    }
}

void ConnectionWidget::onConnectClicked() {
    if (wifi_radio_->isChecked()) {
        const QString ip = ip_edit_->text().trimmed();
        if (ip.isEmpty()) {
            notice::warn(this, "Falta la IP", "Ingresa la dirección IP de FluidNC.");
            return;
        }
        emit connectWifiRequested(ip, tcp_port_spin_->value());
        return;
    }

    const QString port = port_combo_->currentText().trimmed();
    if (port.isEmpty()) {
        notice::warn(this, "Falta el puerto", "Selecciona un puerto COM.");
        return;
    }
    emit connectSerialRequested(port, baud_combo_->currentData().toInt());
}

void ConnectionWidget::setConnected(bool connected) {
    connect_button_->setEnabled(!connected);
    disconnect_button_->setEnabled(connected);
    // Mientras hay conexión no se cambian los datos
    serial_radio_->setEnabled(!connected);
    wifi_radio_->setEnabled(!connected);
    fields_->setEnabled(!connected);

    status_label_->setText(connected ? "● Conectado" : "● Sin conexión — solo robot virtual");
    app_style::setProperty(status_label_, "state", connected ? "ok" : "idle");
}
