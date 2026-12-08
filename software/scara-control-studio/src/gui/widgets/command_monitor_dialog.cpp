#include "command_monitor_dialog.h"
#include <QDateTime>
#include <QScrollBar>

CommandMonitorDialog::CommandMonitorDialog(QWidget* parent)
    : QDialog(parent) {
    setupUI();
    logInfo("Terminal FluidNC lista");
}

CommandMonitorDialog::~CommandMonitorDialog() {
}

void CommandMonitorDialog::setupUI() {
    setWindowTitle("Terminal FluidNC");
    setMinimumSize(800, 600);
    setModal(false);

    auto* mainLayout = new QVBoxLayout(this);

    statusLabel_ = new QLabel("Desconectado");
    mainLayout->addWidget(statusLabel_);

    logText_ = new QTextEdit();
    logText_->setReadOnly(true);
    logText_->setObjectName("console");
    mainLayout->addWidget(logText_);

    // Entrada de comando manual
    auto* inputLayout = new QHBoxLayout();
    commandInput_ = new QLineEdit();
    commandInput_->setPlaceholderText("Escribe un comando (G-code o $...) y Enter");
    commandInput_->setObjectName("console");
    connect(commandInput_, &QLineEdit::returnPressed, this, &CommandMonitorDialog::onSendClicked);
    inputLayout->addWidget(commandInput_);

    sendButton_ = new QPushButton("Send");
    connect(sendButton_, &QPushButton::clicked, this, &CommandMonitorDialog::onSendClicked);
    inputLayout->addWidget(sendButton_);
    mainLayout->addLayout(inputLayout);

    // Botones de tiempo real
    auto* realtimeLayout = new QHBoxLayout();
    statusButton_ = new QPushButton("? (status)");
    connect(statusButton_, &QPushButton::clicked, this, [this]() { emit realtimeRequested("?"); });
    realtimeLayout->addWidget(statusButton_);

    holdButton_ = new QPushButton("! (hold)");
    connect(holdButton_, &QPushButton::clicked, this, [this]() { emit realtimeRequested("!"); });
    realtimeLayout->addWidget(holdButton_);

    resumeButton_ = new QPushButton("~ (resume)");
    connect(resumeButton_, &QPushButton::clicked, this, [this]() { emit realtimeRequested("~"); });
    realtimeLayout->addWidget(resumeButton_);

    resetButton_ = new QPushButton("Reset (Ctrl-X)");
    connect(resetButton_, &QPushButton::clicked, this, [this]() { emit realtimeRequested(QString(QChar(0x18))); });
    realtimeLayout->addWidget(resetButton_);

    realtimeLayout->addStretch();

    clearButton_ = new QPushButton("Limpiar");
    connect(clearButton_, &QPushButton::clicked, this, &CommandMonitorDialog::clearLog);
    realtimeLayout->addWidget(clearButton_);

    closeButton_ = new QPushButton("Cerrar");
    connect(closeButton_, &QPushButton::clicked, this, &QWidget::close);
    realtimeLayout->addWidget(closeButton_);

    mainLayout->addLayout(realtimeLayout);
}

void CommandMonitorDialog::logCommand(const QString& command) {
    appendToLog("> " + command.trimmed());
}

void CommandMonitorDialog::logResponse(const QString& response) {
    appendToLog(response.trimmed());
}

void CommandMonitorDialog::logInfo(const QString& info) {
    appendToLog("[" + info + "]");
}

void CommandMonitorDialog::setConnected(bool connected) {
    statusLabel_->setText(connected ? "Conectado" : "Desconectado");
}

void CommandMonitorDialog::appendToLog(const QString& text) {
    logText_->append(text);
    QScrollBar* scrollbar = logText_->verticalScrollBar();
    scrollbar->setValue(scrollbar->maximum());
}

void CommandMonitorDialog::clearLog() {
    logText_->clear();
}

void CommandMonitorDialog::onSendClicked() {
    QString command = commandInput_->text().trimmed();
    if (command.isEmpty()) return;

    emit commandEntered(command);
    commandInput_->clear();
}
