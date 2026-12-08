#pragma once
#include <QWidget>

class QComboBox;
class QLabel;
class QLineEdit;
class QPushButton;
class QRadioButton;
class QSpinBox;
class QStackedWidget;

// Conexión con FluidNC: USB (puerto + baudios) o WiFi (IP + puerto TCP).
class ConnectionWidget : public QWidget {
    Q_OBJECT

public:
    struct Defaults {
        QString serial_port = "COM3";
        int baud_rate = 115200;
        QString wifi_ip = "192.168.0.1";
        int wifi_port = 23;
    };

    explicit ConnectionWidget(const Defaults& defaults, QWidget* parent = nullptr);

    void setConnected(bool connected);

public slots:
    // Vuelve a buscar los puertos COM del sistema
    void refreshPorts();

signals:
    void connectSerialRequested(const QString& port, int baud_rate);
    void connectWifiRequested(const QString& ip, int port);
    void disconnectRequested();

private:
    void onConnectClicked();

    QRadioButton* serial_radio_;
    QRadioButton* wifi_radio_;
    QStackedWidget* fields_;
    QComboBox* port_combo_;
    QComboBox* baud_combo_;
    QLineEdit* ip_edit_;
    QSpinBox* tcp_port_spin_;
    QPushButton* connect_button_;
    QPushButton* disconnect_button_;
    QLabel* status_label_;
    QString preferred_port_;
};
