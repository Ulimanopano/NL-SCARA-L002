#include "profile_manager.h"
#include <QtCore>
#include <QFile>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonArray>
#include <QDir>
#include <QList>
#include <QFileInfo>
#include <QMap>
#include <QVariant>

ProfileManager::ProfileManager(const QString& profiles_dir) 
    : profiles_dir_(profiles_dir) {
    scan_profiles();
}

void ProfileManager::scan_profiles() {
    available_profiles_.clear();
    QDir dir(profiles_dir_);
    qDebug() << "Scanning profiles in:" << profiles_dir_;
    qDebug() << "Dir exists:" << dir.exists();
    auto entries = dir.entryList(QDir::Filter::Dirs | QDir::Filter::NoDotAndDotDot);
    qDebug() << "Dir entries:" << entries;
    
    for (const auto& type_dir : entries) {
        QDir sub_dir(dir.filePath(type_dir));
        QList<QString> profiles;
        qDebug() << "Checking subdir:" << sub_dir.absolutePath() << "exists:" << sub_dir.exists();
        QList<QString> nameFilters;
        nameFilters << "*.json";
        for (const auto& file : sub_dir.entryList(nameFilters, QDir::Filter::Files)) {

            qDebug() << "Found file:" << file;
            profiles.append(QFileInfo(file).baseName());
        }

        if (!profiles.isEmpty()) {
            available_profiles_[type_dir] = profiles;
            qDebug() << "Added profiles for" << type_dir << ":" << profiles;
        }
    }
    qDebug() << "Available profiles:" << available_profiles_;
}

bool ProfileManager::load_profile(const QString& profile_name, const QString& robot_type) {
    QString profile_path;
    
    if (!robot_type.isEmpty()) {
        profile_path = QString("%1/%2/%3.json").arg(profiles_dir_).arg(robot_type).arg(profile_name);
    } else {
        for (auto it = available_profiles_.begin(); it != available_profiles_.end(); ++it) {
            if (it.value().contains(profile_name)) {
                profile_path = QString("%1/%2/%3.json").arg(profiles_dir_).arg(it.key()).arg(profile_name);
                break;
            }
        }
    }
    
    QFile file(profile_path);
    if (!file.open(QIODevice::ReadOnly)) {
        return false;
    }
    
    QJsonDocument doc = QJsonDocument::fromJson(file.readAll());
    if (doc.isNull() || !doc.isObject()) {
        return false;
    }
    
    current_profile_ = doc.object();
    return validate_profile();
}

bool ProfileManager::validate_profile() const {
    QList<QString> required;
    required << "profile_info" << "geometry" << "kinematics" << "tool" << "safety" << "communication";

    for (const auto& section : required) {
        if (!current_profile_.contains(section)) {
            return false;
        }
    }
    return true;
}

QVariant ProfileManager::get_value(const QString& path, const QVariant& default_value) const {
    QList<QString> keys = path.split(QString("."));
    QJsonValue value = current_profile_;
    
    for (const auto& key : keys) {
        if (value.isObject()) {
            value = value.toObject()[key];
        } else if (value.isArray()) {
            value = value.toArray()[key.toInt()];
        } else {
            return default_value;
        }
    }
    
    // Una clave que no existe también devuelve el valor por defecto
    if (value.isUndefined() || value.isNull()) {
        return default_value;
    }
    return value.toVariant();
}

double ProfileManager::getLinkLength(int index) const {
    return get_value(QString("geometry.links.%1.length").arg(index), 0.0).toDouble();
}

double ProfileManager::getWorkspaceRadius() const {
    return get_value("geometry.workspace.max_reach", 0.0).toDouble();
}

std::pair<double, double> ProfileManager::getZLimits() const {
    double z_min = get_value("geometry.z_axis.min", 0.0).toDouble();
    double z_max = get_value("geometry.z_axis.max", 170.0).toDouble();
    return {z_min, z_max};
}

std::pair<double, double> ProfileManager::getLaserPowerLimits() const {
    double min_power = get_value("tool.power.min", 0).toDouble();
    double max_power = get_value("tool.power.max", 255).toDouble();
    return {min_power, max_power};
}

double ProfileManager::getDeadZoneRadius() const {
    return get_value("safety.dead_zone_radius", 50.0).toDouble();
}

std::pair<double, double> ProfileManager::getJointLimits(const QString& joint_id) const {
    QJsonObject kinematics = current_profile_["kinematics"].toObject();
    QJsonArray joints = kinematics["joints"].toArray();
    for (const auto& joint : joints) {
        QJsonObject obj = joint.toObject();
        if (obj["id"].toString() == joint_id) {
            double min_val = obj["min"].toDouble();
            double max_val = obj["max"].toDouble();
            return {min_val, max_val};
        }
    }
    return {-180.0, 180.0}; // default
}

std::pair<double, double> ProfileManager::getAngleOffset() const {
    double offset_theta1 = get_value("kinematics.angle_offset.theta1", 0.0).toDouble();
    double offset_theta2 = get_value("kinematics.angle_offset.theta2", 0.0).toDouble();
    return {offset_theta1, offset_theta2};
}

std::tuple<double, double, double> ProfileManager::getHomePosition() const {
    double x = get_value("kinematics.homing.home_position.x", 0.0).toDouble();
    double y = get_value("kinematics.homing.home_position.y", 450.0).toDouble();
    double z = get_value("kinematics.homing.home_position.z", 200.0).toDouble();
    return {x, y, z};
}

std::tuple<double, double, double> ProfileManager::getHomeAngles() const {
    double theta1 = get_value("communication.home_position.theta1", 0.0).toDouble();
    double theta2 = get_value("communication.home_position.theta2", 90.0).toDouble();
    double z = get_value("communication.home_position.z", 200.0).toDouble();
    return {theta1, theta2, z};
}

scara::RobotSpec ProfileManager::robotSpec() const {
    scara::RobotSpec spec;
    auto number = [this](const QString& path, double& field) {
        field = get_value(path, field).toDouble();
    };

    number("geometry.links.0.length", spec.l1_mm);
    number("geometry.links.1.length", spec.l2_mm);
    number("kinematics.angle_offset.theta1", spec.offset_j1);
    number("kinematics.angle_offset.theta2", spec.offset_j2);

    const QJsonArray joints = current_profile_["kinematics"].toObject()["joints"].toArray();
    for (const auto& item : joints) {
        const QJsonObject joint = item.toObject();
        const QString id = joint["id"].toString();
        scara::JointSpec* target = id == "theta1" ? &spec.j1
                                 : id == "theta2" ? &spec.j2
                                 : id == "z"      ? &spec.z
                                                  : nullptr;
        if (!target) continue;
        target->min = joint["min"].toDouble(target->min);
        target->max = joint["max"].toDouble(target->max);
        target->max_velocity = joint["max_velocity"].toDouble(target->max_velocity);
    }

    number("communication.home_position.theta1", spec.home.j1);
    number("communication.home_position.theta2", spec.home.j2);
    number("communication.home_position.z", spec.home.z);
    number("communication.calibration.work_position.theta1", spec.work_position.j1);
    number("communication.calibration.work_position.theta2", spec.work_position.j2);
    number("communication.calibration.work_position.z", spec.work_position.z);

    number("motion.work_z", spec.work_z_mm);
    number("motion.safe_z", spec.safe_z_mm);
    number("motion.segment_length", spec.segment_mm);
    return spec;
}

QString ProfileManager::getSerialPort() const {
    return get_value("communication.serial.port", "COM3").toString();
}

int ProfileManager::getBaudrate() const {
    return get_value("communication.serial.baudrate", 115200).toInt();
}

QString ProfileManager::getWifiIP() const {
    return get_value("communication.wifi.ip", "").toString();
}

int ProfileManager::getWifiPort() const {
    return get_value("communication.wifi.port", 23).toInt();
}

double ProfileManager::getTheta2SwitchPosition() const {
    return get_value("communication.calibration.theta2_switch_position", 235.0).toDouble();
}

double ProfileManager::getArcSegmentLength() const {
    return get_value("motion.arc_segment_length", 2.0).toDouble();
}

QMap<QString, QVariant> ProfileManager::export_to_legacy_config() const {
    QMap<QString, QVariant> config;

    config["link1_length"] = getLinkLength(0);
    config["link2_length"] = getLinkLength(1);
    config["z_min"] = getZLimits().first;
    config["z_max"] = getZLimits().second;
    config["workspace_radius"] = getWorkspaceRadius();
    config["max_laser_power"] = getLaserPowerLimits().second;
    config["serial_port"] = getSerialPort();
    config["baudrate"] = getBaudrate();

    return config;
}
