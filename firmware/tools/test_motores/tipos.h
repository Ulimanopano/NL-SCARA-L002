#pragma once
#include <Arduino.h>

struct Lectura { bool ok; float amps; float volts; };

struct Driver {
  const char* nombre;
  uint8_t step, dir, en;
  uint8_t ina;
  bool inaOk;
};

struct Color { uint8_t r, g, b; };

// Sector del anillo NeoPixel de un driver
struct Sector { uint8_t ini, fin; Color color; };
