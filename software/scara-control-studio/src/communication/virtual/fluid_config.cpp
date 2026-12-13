#include "fluid_config.h"

#include <QFile>
#include <QRegularExpression>
#include <QStringList>
#include <QVector>

namespace {

// Quita un comentario "# ..." que empieza la línea o va precedido de espacio.
QString stripComment(const QString& line) {
    for (int i = 0; i < line.size(); ++i) {
        if (line[i] == '#' && (i == 0 || line[i - 1].isSpace())) {
            return line.left(i);
        }
    }
    return line;
}

bool toBool(const QString& value, bool fallback) {
    const QString v = value.trimmed().toLower();
    if (v == "true") return true;
    if (v == "false") return false;
    return fallback;
}

bool isPin(const QString& value) {
    const QString v = value.trimmed();
    return !v.isEmpty() && v.compare("NO_PIN", Qt::CaseInsensitive) != 0;
}

}  // namespace

QHash<QString, QString> FluidConfig::flatten(const QString& yaml) {
    QHash<QString, QString> out;
    struct Level { int indent; QString key; };
    QVector<Level> stack;

    const QStringList lines = yaml.split('\n');
    for (QString raw : lines) {
        raw.remove('\r');
        const QString line = stripComment(raw);
        if (line.trimmed().isEmpty()) continue;

        int indent = 0;
        while (indent < line.size() && line[indent] == ' ') ++indent;

        const QString body = line.mid(indent).trimmed();
        const int colon = body.indexOf(':');
        if (colon <= 0) continue;
        const QString key = body.left(colon).trimmed().toLower();
        const QString value = body.mid(colon + 1).trimmed();

        while (!stack.isEmpty() && stack.last().indent >= indent) stack.removeLast();

        QStringList path;
        for (const auto& level : stack) path << level.key;
        path << key;
        const QString fullKey = path.join('/');

        if (value.isEmpty()) {
            out.insert(fullKey, QString());  // mapa (p. ej. "homing:")
            stack.append({indent, key});
        } else {
            out.insert(fullKey, value);
        }
    }
    return out;
}

std::optional<FluidConfig> FluidConfig::parse(const QString& yaml, QString* error) {
    const auto kv = flatten(yaml);
    if (!kv.contains("axes")) {
        if (error) *error = "config de FluidNC sin sección axes";
        return std::nullopt;
    }

    FluidConfig cfg;
    auto number = [&kv](const QString& key, double fallback) {
        bool ok = false;
        const double v = kv.value(key).toDouble(&ok);
        return ok ? v : fallback;
    };

    cfg.homingRuns = int(number("axes/homing_runs", cfg.homingRuns));
    cfg.plannerBlocks = int(number("planner_blocks", cfg.plannerBlocks));
    cfg.mustHome = toBool(kv.value("start/must_home"), cfg.mustHome);
    cfg.verboseErrors = toBool(kv.value("verbose_errors"), cfg.verboseErrors);

    const char names[3] = {'x', 'y', 'z'};
    for (int i = 0; i < 3; ++i) {
        FluidAxisConfig& a = cfg.axes[i];
        a.name = char(QChar(names[i]).toUpper().toLatin1());
        const QString base = QString("axes/%1").arg(names[i]);
        a.present = kv.contains(base);
        if (!a.present) continue;

        a.stepsPerMm = number(base + "/steps_per_mm", a.stepsPerMm);
        a.maxRateMmPerMin = number(base + "/max_rate_mm_per_min", a.maxRateMmPerMin);
        a.accelMmPerSec2 = number(base + "/acceleration_mm_per_sec2", a.accelMmPerSec2);
        a.maxTravelMm = number(base + "/max_travel_mm", a.maxTravelMm);
        a.softLimits = toBool(kv.value(base + "/soft_limits"), a.softLimits);

        const QString h = base + "/homing";
        a.hasHoming = kv.contains(h);
        if (a.hasHoming) {
            a.homingCycle = int(number(h + "/cycle", a.homingCycle));
            a.positiveDirection = toBool(kv.value(h + "/positive_direction"), a.positiveDirection);
            a.homingMposMm = number(h + "/mpos_mm", a.homingMposMm);
            a.feedMmPerMin = number(h + "/feed_mm_per_min", a.feedMmPerMin);
            a.seekMmPerMin = number(h + "/seek_mm_per_min", a.seekMmPerMin);
            a.settleMs = int(number(h + "/settle_ms", a.settleMs));
            a.seekScaler = number(h + "/seek_scaler", a.seekScaler);
            a.feedScaler = number(h + "/feed_scaler", a.feedScaler);
            a.allowSingleAxis = toBool(kv.value(h + "/allow_single_axis"), a.allowSingleAxis);
        }

        const QString m = base + "/motor0";
        a.pulloffMm = number(m + "/pulloff_mm", a.pulloffMm);
        a.hardLimits = toBool(kv.value(m + "/hard_limits"), a.hardLimits);
        a.hasPosLimit = isPin(kv.value(m + "/limit_pos_pin")) || isPin(kv.value(m + "/limit_all_pin"));
        a.hasNegLimit = isPin(kv.value(m + "/limit_neg_pin")) || isPin(kv.value(m + "/limit_all_pin"));
    }

    cfg.hasEstop = isPin(kv.value("control/estop_pin"));

    cfg.hasToolSpindle = kv.contains("toolpwm");
    if (cfg.hasToolSpindle) {
        cfg.interlock = toBool(kv.value("toolpwm/interlock"), cfg.interlock);
        cfg.gripperToolNum = int(number("toolpwm/gripper_tool_num", cfg.gripperToolNum));
        cfg.laserToolNum = int(number("toolpwm/laser_tool_num", cfg.laserToolNum));
        cfg.laserDetectAmps = number("toolpwm/laser_detect_amps", cfg.laserDetectAmps);
        cfg.offOnAlarm = toBool(kv.value("toolpwm/off_on_alarm"), cfg.offOnAlarm);
        if (!kv.value("toolpwm/interlock_sensor").isEmpty()) {
            cfg.interlockSensor = kv.value("toolpwm/interlock_sensor").trimmed();
        }
        // speed_map: 0=0.000% 1000=100.000%  -> la S del 100 %
        static const QRegularExpression pair(R"((\d+(?:\.\d+)?)\s*=\s*(\d+(?:\.\d+)?)%)");
        for (auto it = pair.globalMatch(kv.value("toolpwm/speed_map")); it.hasNext();) {
            const auto match = it.next();
            if (match.captured(2).toDouble() >= 100.0) {
                cfg.spindleMaxS = match.captured(1).toDouble();
            }
        }
    }
    return cfg;
}

std::optional<FluidConfig> FluidConfig::load(const QString& path, QString* error) {
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) {
        if (error) *error = QString("No se pudo abrir %1").arg(path);
        return std::nullopt;
    }
    return parse(QString::fromUtf8(file.readAll()), error);
}
