#pragma once
#include <QObject>

class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QListWidget;
class QPushButton;
class QSpinBox;
class QWidget;
class RobotSession;
class MotionTools;

// Pestañas "Ir a" y "Puntos" de una sección, sobre su RobotSession y su
// MotionTools. Sirven igual sin conexión (anima el robot virtual) y con
// FluidNC, físico o simulado (envía un G-code corto sin láser; ver
// RobotSession::moveAlong). Solo arma la vista: los movimientos los valida
// y decide el MotionTools.
class GoToPointsWidget : public QObject {
    Q_OBJECT

public:
    GoToPointsWidget(RobotSession* session, MotionTools* mover, QObject* parent = nullptr);

    QWidget* goToPage() const { return goto_page_; }
    QWidget* pointsPage() const { return points_page_; }

    // Bloqueo visual mientras hay algo en movimiento (la sesión vuelve a comprobar)
    void setFree(bool free);
    void fillGoToWithCurrent();

private:
    QWidget* buildGoToPage();
    QWidget* buildPointsPage();
    void showPoints();
    bool goToIsJoint() const;
    void updateGoToLabels();
    void goTo();

    RobotSession* session_;
    MotionTools* mover_;
    QWidget* goto_page_ = nullptr;
    QWidget* points_page_ = nullptr;

    QComboBox* goto_kind_ = nullptr;
    QDoubleSpinBox* goto_values_[3] = {};
    QComboBox* goto_move_ = nullptr;
    QSpinBox* goto_speed_ = nullptr;
    QPushButton* goto_button_ = nullptr;
    QLabel* goto_reason_ = nullptr;

    QListWidget* points_list_ = nullptr;
    QPushButton* save_point_ = nullptr;
    QPushButton* go_point_ = nullptr;
    QPushButton* delete_point_ = nullptr;
    QComboBox* points_move_ = nullptr;
    QSpinBox* points_speed_ = nullptr;
    QPushButton* play_points_ = nullptr;
    QLabel* points_reason_ = nullptr;
};
