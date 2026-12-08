#pragma once
#include <QString>
#include <QList>
#include <QMap>
#include <QVariant>
#include <QJsonObject>
#include <utility>
#include "../motion/robot_spec.h"

class ProfileManager {
private:
    QString profiles_dir_;
    QJsonObject current_profile_;
    QMap<QString, QList<QString>> available_profiles_;
    
    bool validate_profile() const;
    
public:
    ProfileManager(const QString& profiles_directory);
    
    void scan_profiles();
    bool load_profile(const QString& profile_name, const QString& robot_type = "");
    
    QVariant get_value(const QString& path, const QVariant& default_value = QVariant()) const;
    double getLinkLength(int index) const;
    double getWorkspaceRadius() const;
    std::pair<double, double> getZLimits() const;
    std::pair<double, double> getLaserPowerLimits() const;
    double getDeadZoneRadius() const;
    std::pair<double, double> getJointLimits(const QString& joint_id) const;
    std::pair<double, double> getAngleOffset() const;
    std::tuple<double, double, double> getHomePosition() const;
    std::tuple<double, double, double> getHomeAngles() const;
    // Ficha completa del robot; lo que falte en el perfil toma el valor por defecto
    scara::RobotSpec robotSpec() const;
    QString getSerialPort() const;
    int getBaudrate() const;
    QString getWifiIP() const;
    int getWifiPort() const;
    double getTheta2SwitchPosition() const;
    double getArcSegmentLength() const;
    
    QMap<QString, QVariant> export_to_legacy_config() const;

    const QMap<QString, QList<QString>>& get_available_profiles() const { return available_profiles_; }
    const QJsonObject& get_current_profile() const { return current_profile_; }
};