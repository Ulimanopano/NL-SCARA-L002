#pragma once
#include <QDialog>
#include <QTextEdit>
#include <QLineEdit>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QPushButton>
#include <QLabel>

class CommandMonitorDialog : public QDialog {
    Q_OBJECT

private:
    QTextEdit* logText_;
    QLineEdit* commandInput_;
    QPushButton* sendButton_;
    QPushButton* statusButton_;
    QPushButton* holdButton_;
    QPushButton* resumeButton_;
    QPushButton* resetButton_;
    QPushButton* clearButton_;
    QPushButton* closeButton_;
    QLabel* statusLabel_;

public:
    CommandMonitorDialog(QWidget* parent = nullptr);
    ~CommandMonitorDialog();

    void logCommand(const QString& command);
    void logResponse(const QString& response);
    void logInfo(const QString& info);
    void setConnected(bool connected);

signals:
    void commandEntered(const QString& command);
    void realtimeRequested(const QString& rtCommand);

private slots:
    void clearLog();
    void onSendClicked();

private:
    void setupUI();
    void appendToLog(const QString& text);
};
