#pragma once
#include "../core/image_data.h"
#include "../core/toolpath.h"

enum class RasterDetail { Low, Medium, High };

// Genera un Toolpath de líneas de barrido horizontales (zigzag) a partir del
// gris real de la imagen (sin binarizar), con potencia de láser por punto.
// Complementa a PathGenerator (modo vectorial/contorno): mismo tipo de salida
// (Toolpath), pipeline de entrada distinto (imagen directa, no contornos).
class RasterGenerator {
public:
    RasterGenerator();
    ~RasterGenerator() = default;

    Toolpath generateRaster(const ImageData& image_data);

    void setDetail(RasterDetail level) { detail_ = level; }
    void setInvertPower(bool invert) { invert_power_ = invert; }
    void setFeedrate(double mm_per_min);
    void setMaxLaserPower(int power_0_255);

    RasterDetail getDetail() const { return detail_; }
    bool getInvertPower() const { return invert_power_; }
    double getFeedrate() const { return feedrate_; }
    int getMaxLaserPower() const { return max_power_; }

    // Cantidad real de líneas/columnas usadas en la última llamada a
    // generateRaster (puede ser menor al objetivo del nivel de detalle si la
    // imagen es más chica en píxeles).
    int lastLineCount() const { return last_line_count_; }
    int lastColumnCount() const { return last_column_count_; }

    // Objetivo de líneas/columnas para el nivel de detalle actual, antes de
    // recortar por el tamaño real de la imagen.
    int targetLineCountForDetail() const;
    int targetColumnCountForDetail() const;

private:
    RasterDetail detail_;
    bool invert_power_;
    double feedrate_;
    int max_power_;
    int last_line_count_;
    int last_column_count_;

    double sampleGray(const QImage& img, int x, int y) const;
    double grayToPower(double gray) const;
};
