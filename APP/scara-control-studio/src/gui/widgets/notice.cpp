#include "notice.h"
#include <QMessageBox>
#include <QPushButton>

namespace notice {

namespace {
    QMessageBox* make(QMessageBox::Icon icon, QWidget* parent,
                      const QString& title, const QString& text) {
        auto* box = new QMessageBox(icon, title, text, QMessageBox::NoButton, parent);
        box->setAttribute(Qt::WA_DeleteOnClose);
        box->setWindowModality(Qt::NonModal);
        return box;
    }
}

QMessageBox* warn(QWidget* parent, const QString& title, const QString& text) {
    auto* box = make(QMessageBox::Warning, parent, title, text);
    box->addButton(QMessageBox::Ok);
    box->show();
    return box;
}

QMessageBox* ask(QWidget* parent, const QString& title, const QString& text,
                 const QString& confirm_text, std::function<void()> on_confirm) {
    auto* box = make(QMessageBox::Question, parent, title, text);
    QPushButton* confirm = box->addButton(confirm_text, QMessageBox::AcceptRole);
    QPushButton* cancel = box->addButton("Cancelar", QMessageBox::RejectRole);
    box->setDefaultButton(cancel);   // Enter no confirma por accidente
    QObject::connect(confirm, &QPushButton::clicked, box, [on_confirm = std::move(on_confirm)]() {
        if (on_confirm) on_confirm();
    });
    box->show();
    return box;
}

} // namespace notice
