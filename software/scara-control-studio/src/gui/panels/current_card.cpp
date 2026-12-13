#include "current_card.h"
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QProgressBar>
#include <QVBoxLayout>
#include <cmath>

namespace {
    // Nombre de cada sensor, en el orden del config (sensor0, sensor1...)
    QString sensorName(int index) {
        static const QStringList names{"X", "Y", "Z", "Láser"};
        return index < names.size() ? names[index] : QString("S%1").arg(index);
    }
}

CurrentCard::CurrentCard(QWidget* parent)
    : QFrame(parent) {
    setObjectName("currentCard");
    setToolTip("Corriente que mide cada INA219 (VMOT de 12 V de su driver),\n"
               "y su voltaje de bus, leídos del reporte de estado de FluidNC\n(campos Imot y Vmot; Vmot requiere el firmware nuevo).\n"
               "Se actualiza con cada reporte, unas 4 veces por segundo.");

    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(12, 8, 12, 10);
    layout->setSpacing(4);

    auto* header = new QHBoxLayout();
    auto* title = new QLabel("CORRIENTE Y VOLTAJE (INA219)");
    title->setObjectName("cardTitle");
    header->addWidget(title);
    header->addStretch();
    status_ = new QLabel();
    status_->setObjectName("currentStatus");
    header->addWidget(status_);
    layout->addLayout(header);

    grid_ = new QGridLayout();
    grid_->setHorizontalSpacing(8);
    grid_->setVerticalSpacing(2);
    grid_->setColumnStretch(1, 1);
    layout->addLayout(grid_);

    // X, Y, Z y láser desde el principio, aunque aún no haya lectura
    for (int i = 0; i < 4; ++i) row(i);
    setCurrents({}, {});
}

CurrentCard::Row& CurrentCard::row(int index) {
    while (rows_.size() <= index) {
        const int r = rows_.size();
        auto* name = new QLabel(sensorName(r));
        name->setObjectName("positionAxis");
        auto* bar = new QProgressBar();
        bar->setObjectName("currentBar");
        bar->setRange(0, int(kFullScaleAmps * 1000));
        bar->setTextVisible(false);
        bar->setFixedHeight(8);
        auto* value = new QLabel("—");
        value->setObjectName("positionValue");
        value->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
        value->setMinimumWidth(80);
        auto* volts = new QLabel("—");
        volts->setObjectName("positionValue");
        volts->setProperty("sensor", "volts");
        volts->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
        volts->setMinimumWidth(64);
        grid_->addWidget(name, r, 0);
        grid_->addWidget(bar, r, 1);
        grid_->addWidget(value, r, 2);
        grid_->addWidget(volts, r, 3);
        rows_.append({value, volts, bar});
    }
    return rows_[index];
}

void CurrentCard::setCurrents(const QList<double>& amps, const QList<double>& volts) {
    status_->setText(amps.isEmpty() ? "sin lectura" : "en vivo");
    for (int i = 0; i < std::max<int>(rows_.size(), amps.size()); ++i) {
        Row& r = row(i);
        const bool has = i < amps.size() && !std::isnan(amps[i]);
        const bool has_volts = i < volts.size() && !std::isnan(volts[i]);
        r.volts->setText(has_volts ? QString("%1 V").arg(volts[i], 0, 'f', 2) : "—");
        if (!has) {
            // Sin conexión, o ese sensor no responde (p. ej. el del láser sin instalar)
            r.value->setText(amps.isEmpty() ? "—" : "no responde");
            r.bar->setValue(0);
            continue;
        }
        r.value->setText(QString("%1 A").arg(amps[i], 0, 'f', 2));
        // La barra muestra la magnitud; el signo se ve en el número
        r.bar->setValue(int(std::min(std::abs(amps[i]), kFullScaleAmps) * 1000));
    }
}
