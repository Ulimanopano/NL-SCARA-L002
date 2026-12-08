#include "gcode_streamer.h"
#include "../../robot/robot_backend.h"
#include "../../control/safety/gcode_validator.h"
#include <QTextStream>
#include <QDebug>

GCodeStreamer::GCodeStreamer(QObject* parent)
    : QObject(parent)
    , m_running(false)
    , m_paused(false)
    , m_currentLine(0)
    , m_totalLines(0)
    , m_robot(nullptr) {
}

GCodeStreamer::~GCodeStreamer() {
    // Nunca un reset implícito: el PARO lo decide el usuario
    abort(QString());
}

bool GCodeStreamer::loadFile(const QString& path) {
    // reset() olvidaría el trabajo actual sin detener el robot.
    if (m_running) {
        emit errorOccurred("Ya hay un trabajo en curso; detenlo antes de cargar otro");
        return false;
    }
    reset();

    m_file.setFileName(path);
    if (!m_file.open(QIODevice::ReadOnly | QIODevice::Text)) {
        emit errorOccurred("Cannot open G-code file: " + path);
        return false;
    }

    parseFile();
    m_file.close();

    emit progressChanged(0, m_totalLines);
    qDebug() << "[GCodeStreamer] Loaded" << m_totalLines << "lines from" << path;
    return true;
}

bool GCodeStreamer::start() {
    if (m_running) {
        emit errorOccurred("Ya hay un trabajo en curso");
        return false;
    }

    if (m_lines.isEmpty()) {
        emit errorOccurred("No G-code loaded");
        return false;
    }

    if (!m_robot) {
        emit errorOccurred("Robot backend not set");
        return false;
    }

    std::vector<std::string> job;
    job.reserve(m_lines.size());
    for (const QString& line : m_lines) {
        job.push_back(line.toStdString());
    }
    const GCodeValidationResult check = GCodeValidator(m_limits).validate(job);
    if (!check.ok) {
        emit errorOccurred(QString("Trabajo rechazado, línea de comando %1: %2")
                               .arg(check.line)
                               .arg(QString::fromStdString(check.message)));
        return false;
    }

    m_running = true;
    m_paused = false;
    m_currentLine = 0;
    m_pendingIds.clear();

    connect(m_robot, &RobotBackend::lineAcknowledged,
            this, &GCodeStreamer::onLineAcknowledged);
    connect(m_robot, &RobotBackend::commStateChanged,
            this, &GCodeStreamer::onRobotCommStateChanged);

    emit started();
    qDebug() << "[GCodeStreamer] Started, enqueuing" << m_totalLines << "lines...";

    // Copia: si algo llama a stop() durante el envío, reset() vacía m_lines.
    const QStringList lines = m_lines;
    for (const QString& line : lines) {
        if (!m_running) {
            return false;
        }
        int id = m_robot->executeGCode(line);
        if (id < 0) {
            abort("No se pudo encolar la línea de G-code: " + line);
            return false;
        }
        m_pendingIds.insert(id);
    }
    return true;
}

void GCodeStreamer::pause() {
    if (m_running && !m_paused) {
        m_paused = true;
        m_robot->pause();
        emit paused();
    }
}

void GCodeStreamer::resume() {
    if (m_running && m_paused) {
        m_paused = false;
        m_robot->resume();
        emit resumed();
    }
}

void GCodeStreamer::stop() {
    if (m_running) {
        m_running = false;
        m_paused = false;
        m_robot->stop();
        emit stopped();
    }
    reset();
}

void GCodeStreamer::abort(const QString& reason) {
    if (m_running) {
        m_running = false;
        m_paused = false;
        if (m_robot) {
            m_robot->cancelQueued();
        }
        if (!reason.isEmpty()) {
            emit errorOccurred(reason);
        }
        emit stopped();
    }
    reset();
}

void GCodeStreamer::parseFile() {
    QTextStream in(&m_file);

    QByteArray bom = "\xEF\xBB\xBF";
    QByteArray firstBytes = m_file.read(3);
    if (firstBytes != bom) {
        m_file.seek(0);
    }

    while (!in.atEnd()) {
        QString line = in.readLine().trimmed();

        if (line.isEmpty() || line.startsWith(';') || line.startsWith('(')) {
            continue;
        }

        m_lines.append(line);
    }

    m_totalLines = m_lines.size();
    qDebug() << "[GCodeStreamer] Parse complete. Valid lines:" << m_totalLines;
}

void GCodeStreamer::reset() {
    if (m_robot) {
        disconnect(m_robot, &RobotBackend::lineAcknowledged,
                   this, &GCodeStreamer::onLineAcknowledged);
        disconnect(m_robot, &RobotBackend::commStateChanged,
                   this, &GCodeStreamer::onRobotCommStateChanged);
    }
    m_running = false;
    m_paused = false;
    m_currentLine = 0;
    m_totalLines = 0;
    m_lines.clear();
    m_pendingIds.clear();
    if (m_file.isOpen()) {
        m_file.close();
    }
}

void GCodeStreamer::onLineAcknowledged(int id, CommandType type, bool success) {
    Q_UNUSED(type);

    if (!m_pendingIds.contains(id)) {
        return; // no es una línea de este job (p.ej. comando manual desde la terminal)
    }
    m_pendingIds.remove(id);

    if (!success) {
        // Sin reset: el error: puede venir de una alarma que aún no se reporta
        // (y tras ALARM:1 un reset deja a FluidNC en Idle). Lo que ya está en el
        // búfer de FluidNC puede seguir ejecutándose: el PARO es del usuario.
        abort(QString("FluidNC rechazó una línea del trabajo (id %1). Trabajo cancelado "
                      "en la app; lo que ya estaba en el búfer del robot puede seguir "
                      "ejecutándose: usa PARO si hace falta.").arg(id));
        return;
    }

    m_currentLine++;
    emit progressChanged(m_currentLine, m_totalLines);

    if (m_pendingIds.isEmpty() && m_currentLine >= m_totalLines) {
        m_running = false;
        emit completed();
    }
}

void GCodeStreamer::onRobotCommStateChanged(CommState state) {
    if (m_running && state != CommState::CONNECTED) {
        abort("Se perdió la conexión con el robot durante la ejecución del G-code");
    }
}
