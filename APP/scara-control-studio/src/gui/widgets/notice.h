#pragma once
#include <QString>
#include <functional>

class QMessageBox;
class QWidget;

// Avisos y confirmaciones de la GUI.
//
// REGLA: la app no abre diálogos modales ni nativos. Un diálogo modal bloquea
// el botón PARO (y los atajos de Qt) mientras está abierto, y el robot puede
// seguir moviéndose. Todo aviso o pregunta pasa por aquí.
//
// ÚNICA EXCEPCIÓN: "Cargar imagen" (CamPanel::requestImage) abre el Explorador
// nativo de Windows, que sí bloquea PARO y Esc. Por eso solo se puede abrir
// cuando RobotSession::busyReason() está vacío (nada en movimiento, ni trabajo,
// ni homing, ni simulación, ni robot conectado que pueda moverse o sin estado),
// y se comprueba otra vez justo antes de abrirlo. No agregar otras excepciones.
namespace notice {

// Aviso no modal; se borra solo al cerrarlo.
QMessageBox* warn(QWidget* parent, const QString& title, const QString& text);

// Pregunta no modal: llama a on_confirm solo si se pulsa el botón confirm_text.
QMessageBox* ask(QWidget* parent, const QString& title, const QString& text,
                 const QString& confirm_text, std::function<void()> on_confirm);

} // namespace notice
