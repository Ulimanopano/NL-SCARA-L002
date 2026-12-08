#pragma once
#include <QWidget>
#include <vector>
#include "../../simulation/visualization/scara_explode.h"

class QLabel;
class QListWidget;
class QPushButton;
class QSlider;
class QStackedWidget;
class QVariantAnimation;
class Visualizer3D;

// Panel "Explorar" de la sección Robot virtual: vista explosionada educativa.
//
//   - Vista general: los 4 grupos (nombre y resumen); el deslizador separa
//     los grupos (explode del grupo × factor). Desde ahí se entra a cada grupo.
//   - Vista de grupo: solo ese grupo; el deslizador separa sus piezas
//     (explode de la pieza × factor). Lista de piezas por función, con el
//     resumen de cada función.
//   - Elegir una pieza (en la lista o con clic en 3D) la resalta, atenúa las
//     demás y muestra su nombre y descripción. Clic en vacío deselecciona.
//
// El cálculo (offsets, agrupado, picking, encuadre) está en scara_explode;
// aquí solo se arma la vista. Nunca toca la posición del robot virtual.
class ExplorePanel : public QWidget {
    Q_OBJECT

public:
    explicit ExplorePanel(Visualizer3D* visualizer, QWidget* parent = nullptr);

    void enter();   // el visor pasa a la vista explosionada (guarda su cámara)
    void exit();    // vuelve a la vista normal (restaura la cámara)

    void showGeneral();
    void showGroup(const QString& group);
    void setFactorPercent(int percent);    // mueve el deslizador
    void finishAnimation();                // salta al final de la animación
    // Elige una pieza (índice del catálogo) como si se hiciera clic; -1 = ninguna
    void selectPart(int part);

    const scara_explode::Scene& target() const { return target_; }
    const std::vector<scara_explode::LabelItem>& items() const { return items_; }
    // Etiqueta elegida en la vista de grupo (-1 si ninguna)
    int selectedItem() const { return selected_item_; }

    static constexpr int kDefaultPercent = 60;

private:
    void animateTo(double factor, double from);
    void applyScene(double factor);
    void fillList();
    void selectItem(int item);   // en items_ de la vista de grupo
    void showInfo(const scara_explode::LabelItem* item);
    void onListSelection();

    Visualizer3D* visualizer_;
    scara_explode::Scene target_;   // lo que se quiere ver (factor del deslizador)
    double shown_factor_ = 0.0;     // lo que se ve ahora (durante la animación)
    std::vector<scara_explode::LabelItem> items_;
    int selected_item_ = -1;
    bool filling_list_ = false;

    QPushButton* back_ = nullptr;
    QLabel* title_ = nullptr;
    QLabel* summary_ = nullptr;
    QSlider* slider_ = nullptr;
    QLabel* percent_ = nullptr;
    QStackedWidget* pages_ = nullptr;
    QListWidget* list_ = nullptr;
    QWidget* info_ = nullptr;          // se oculta mientras no haya nada elegido
    QLabel* info_name_ = nullptr;
    QLabel* info_function_ = nullptr;
    QLabel* info_text_ = nullptr;
    QVariantAnimation* animation_ = nullptr;
};
