// Prueba de los 4 drivers A4988 de la placa SCARA_LASER_1cara (ESP32 DevKit 38P),
// con lectura de corriente de cada driver por su INA219 y el anillo NeoPixel
// (16 LED WS2812B en GPIO15, libreria Adafruit NeoPixel) mostrando que motor
// esta activo.
// No usa finales de carrera, paro ni laser.
//
// Drivers de abajo hacia arriba en la placa:
//   1. Driver1  U6  conector H4   STEP 4   DIR 16  EN 17   INA U18 0x44
//   2. Driver2  U5  conector H3   STEP 18  DIR 19  EN 23   INA U19 0x40
//   3. Driver3  U3  conector H1   STEP 13  DIR 12  EN 14   INA U20 0x45
//   4. Driver4  U4  conector H2   STEP 27  DIR 33  EN 5    INA U21 0x41
// INA de motores en I2C0: SDA 21, SCL 22. Cada INA mide la corriente de VMOT
// (12 V) de su driver, shunt 0.1 ohm. Leidos por bit-bang como en FluidNC
// (el I2C por hardware del ESP32 fallaba en estas placas).
// EN del A4988 es activo en BAJO (LOW = habilitado).
// Micropasos 1/16 (MS1-3 a 5V): 200 * 16 = 3200 pasos por vuelta del motor.
//
// NeoPixel: 4 LED por driver, colores de NeoPixelStatus de FluidNC
// (en FluidNC el naranja solo usa 12-13; aqui usa los 4):
//   LED 0-3   rojo     Driver1 (X)
//   LED 4-7   verde    Driver3 (Y)
//   LED 8-11  azul     Driver4 (Z)
//   LED 12-15 naranja  Driver2 (libre)
// Sector apagado = motor suelto, tenue = habilitado y frenado, fuerte = girando.
//
// Monitor serie a 115200. Comandos:
//   1..4  prueba ese motor: corriente suelto, frenado, girando, adelante/atras
//   a     prueba los 4 en orden
//   h     habilita los 4 y los deja frenados (sentir torque con la mano)
//   o     deshabilita los 4 (motores sueltos)
//   i     lee los 4 INA una vez
//   m     monitor de corriente cada 0.5 s (otra tecla lo detiene)
//   s     busca INA en el bus (0x40-0x4F)
//   +/-   mas rapido / mas lento
//   n     prueba del anillo NeoPixel (cada sector, todo blanco, apagado)
//   v     GPIO15 fijo alto 5 s y bajo 5 s, para medir la senal NEO con multimetro
//
// OJO: subir este sketch BORRA FluidNC de la ESP32. Despues hay que volver a
// flashear FluidNC (y revisar que scara_1cara.yaml siga en la memoria).

#include <Adafruit_NeoPixel.h>
#include "tipos.h"

// ---------------------------------------------------------------- I2C bit-bang
const uint8_t SDA_PIN = 21;
const uint8_t SCL_PIN = 22;
const unsigned I2C_HALF_US = 20;   // ~25 kHz

// Open-drain: soltar la linea = INPUT (la sube el pull-up del modulo), bajar = OUTPUT LOW
inline void sdaLow()  { pinMode(SDA_PIN, OUTPUT); digitalWrite(SDA_PIN, LOW); }
inline void sdaHigh() { pinMode(SDA_PIN, INPUT); }
inline void sclLow()  { pinMode(SCL_PIN, OUTPUT); digitalWrite(SCL_PIN, LOW); }
inline void sclHigh() {
  pinMode(SCL_PIN, INPUT);
  uint32_t t0 = micros();
  while (!digitalRead(SCL_PIN) && micros() - t0 < 1000) {}   // clock stretching
}
inline void dly() { delayMicroseconds(I2C_HALF_US); }

void i2cStart() { sdaHigh(); sclHigh(); dly(); sdaLow(); dly(); sclLow(); dly(); }
void i2cStop()  { sdaLow(); dly(); sclHigh(); dly(); sdaHigh(); dly(); }

bool i2cWriteByte(uint8_t b) {   // devuelve true si hubo ACK
  for (int i = 7; i >= 0; i--) {
    if (b & (1 << i)) sdaHigh(); else sdaLow();
    dly(); sclHigh(); dly(); sclLow();
  }
  sdaHigh(); dly(); sclHigh(); dly();
  bool ack = !digitalRead(SDA_PIN);
  sclLow(); dly();
  return ack;
}

uint8_t i2cReadByte(bool ack) {
  uint8_t b = 0;
  sdaHigh();
  for (int i = 7; i >= 0; i--) {
    dly(); sclHigh(); dly();
    if (digitalRead(SDA_PIN)) b |= (1 << i);
    sclLow();
  }
  if (ack) sdaLow(); else sdaHigh();
  dly(); sclHigh(); dly(); sclLow(); sdaHigh(); dly();
  return b;
}

bool i2cProbe(uint8_t addr) {
  i2cStart();
  bool ok = i2cWriteByte(addr << 1);
  i2cStop();
  return ok;
}

bool inaWrite(uint8_t addr, uint8_t reg, uint16_t val) {
  i2cStart();
  bool ok = i2cWriteByte(addr << 1) && i2cWriteByte(reg) &&
            i2cWriteByte(val >> 8) && i2cWriteByte(val & 0xFF);
  i2cStop();
  return ok;
}

bool inaRead(uint8_t addr, uint8_t reg, int16_t& out) {
  i2cStart();
  bool ok = i2cWriteByte(addr << 1) && i2cWriteByte(reg);
  i2cStop();
  if (!ok) return false;
  i2cStart();
  if (!i2cWriteByte((addr << 1) | 1)) { i2cStop(); return false; }
  uint8_t hi = i2cReadByte(true);
  uint8_t lo = i2cReadByte(false);
  i2cStop();
  out = (int16_t)((hi << 8) | lo);
  return true;
}

// ---------------------------------------------------------------- INA219
const uint16_t INA_CONFIG = 0x399F;   // 32 V, +-320 mV, 12 bit, continuo (igual que FluidNC)
const float    SHUNT_OHMS = 0.1f;

Lectura leerIna(uint8_t addr) {
  Lectura r = {false, 0, 0};
  int16_t shunt, bus;
  if (!inaRead(addr, 0x01, shunt) || !inaRead(addr, 0x02, bus)) return r;
  r.ok    = true;
  r.amps  = shunt * 10e-6f / SHUNT_OHMS;            // LSB 10 uV
  r.volts = ((uint16_t)bus >> 3) * 0.004f;          // LSB 4 mV
  return r;
}

// Promedio de n lecturas (el A4988 pica la corriente, una sola lectura brinca)
Lectura leerInaProm(uint8_t addr, int n = 8) {
  Lectura acc = {true, 0, 0};
  int buenas = 0;
  for (int k = 0; k < n; k++) {
    Lectura r = leerIna(addr);
    if (r.ok) { acc.amps += r.amps; acc.volts += r.volts; buenas++; }
    delay(2);
  }
  if (!buenas) return {false, 0, 0};
  acc.amps /= buenas; acc.volts /= buenas;
  return acc;
}

// ---------------------------------------------------------------- NeoPixel
// Libreria Adafruit NeoPixel (Gestor de librerias: "Adafruit NeoPixel").
const uint8_t NEO_PIN  = 15;
const uint8_t NUM_LEDS = 16;
const uint8_t BRILLO_FUERTE = 255;   // 0-255; bajo para no cargar el 5 V
const uint8_t BRILLO_TENUE  = 200;

Adafruit_NeoPixel anillo(NUM_LEDS, NEO_PIN, NEO_GRB + NEO_KHZ800);

const Color ROJO = {255, 0, 0}, VERDE = {0, 255, 0}, AZUL = {0, 0, 255},
            NARANJA = {255, 165, 0}, BLANCO = {255, 255, 255}, NEGRO = {0, 0, 0};

Color escalar(Color c, uint8_t brillo) {
  return {uint8_t(c.r * brillo / 255), uint8_t(c.g * brillo / 255), uint8_t(c.b * brillo / 255)};
}

void sector(uint8_t ini, uint8_t fin, Color c) {
  for (uint8_t i = ini; i <= fin && i < NUM_LEDS; i++) anillo.setPixelColor(i, c.r, c.g, c.b);
}

void neoMostrar() { anillo.show(); }

void neoIniciar() {
  anillo.begin();
  // Al arrancar: todo el anillo en blanco 1 s, para ver de inmediato si responde
  sector(0, NUM_LEDS - 1, escalar(BLANCO, BRILLO_FUERTE));
  anillo.show();
  Serial.printf("NeoPixel: %d LEDs en GPIO%d (blanco 1 s al arrancar)\n", NUM_LEDS, NEO_PIN);
  delay(1000);
  anillo.clear();
  anillo.show();
}

// Prueba con multimetro: deja GPIO15 fijo en alto (3.3 V) o bajo (0 V) para
// medir en el pin 3 de P2 (NEO) si la senal llega a la bornera (pasa por JP7).
void probarPinNeo() {
  Serial.println("GPIO15 fijo en ALTO 5 s: mide entre P2 pin 3 (NEO) y P2 pin 2 (GND), debe dar ~3.3 V");
  pinMode(NEO_PIN, OUTPUT);
  digitalWrite(NEO_PIN, HIGH);
  delay(5000);
  Serial.println("GPIO15 fijo en BAJO 5 s: ahora debe dar ~0 V");
  digitalWrite(NEO_PIN, LOW);
  delay(5000);
  anillo.begin();   // regresa el pin a la libreria
  neoEstado();
  Serial.println("Si no cambio de 3.3 V a 0 V: revisa JP7 y la pista NEO.");
}

// ---------------------------------------------------------------- Drivers
Driver drivers[4] = {
  {"Driver1 U6/H4 (abajo)",        4, 16, 17, 0x44, false},
  {"Driver2 U5/H3 (2o de abajo)", 18, 19, 23, 0x40, false},
  {"Driver3 U3/H1 (3o de abajo)", 13, 12, 14, 0x45, false},
  {"Driver4 U4/H2 (arriba)",      27, 33,  5, 0x41, false},
};

// Sector del anillo de cada driver (mismo orden que drivers[])
const Sector sectores[4] = {
  { 0,  3, ROJO},      // Driver1 = X
  {12, 15, NARANJA},   // Driver2 = libre
  { 4,  7, VERDE},     // Driver3 = Y
  { 8, 11, AZUL},      // Driver4 = Z
};
bool habilitado[4] = {false, false, false, false};
int girando = -1;   // driver que esta dando pasos, -1 = ninguno

// Redibuja el anillo segun el estado de los drivers
void neoEstado() {
  sector(0, NUM_LEDS - 1, NEGRO);
  for (int i = 0; i < 4; i++) {
    uint8_t brillo = (i == girando) ? BRILLO_FUERTE : habilitado[i] ? BRILLO_TENUE : 0;
    if (brillo) sector(sectores[i].ini, sectores[i].fin, escalar(sectores[i].color, brillo));
  }
  neoMostrar();
}

void probarAnillo() {
  Serial.println("Anillo: rojo X, verde Y, azul Z, naranja libre, blanco todo, apagado.");
  const int orden[4] = {0, 2, 3, 1};
  for (int k = 0; k < 4; k++) {
    const Sector& s = sectores[orden[k]];
    sector(0, NUM_LEDS - 1, NEGRO);
    sector(s.ini, s.fin, escalar(s.color, BRILLO_FUERTE));
    neoMostrar();
    delay(800);
  }
  sector(0, NUM_LEDS - 1, escalar(BLANCO, BRILLO_FUERTE));
  neoMostrar();
  delay(800);
  // Un LED a la vez para ver que no falte ninguno
  for (int i = 0; i < NUM_LEDS; i++) {
    sector(0, NUM_LEDS - 1, NEGRO);
    sector(i, i, escalar(BLANCO, BRILLO_FUERTE));
    neoMostrar();
    delay(120);
  }
  neoEstado();
  Serial.println("Si no prende nada: revisa 5V/GND del anillo y la linea NEO (GPIO15).");
}

const long PASOS_VUELTA = 3200;   // 200 pasos * 1/16
unsigned int us_por_paso = 600;   // ~1.9 s por vuelta
bool monitor = false;

void habilitar(int i, bool on, bool mostrar = true) {
  digitalWrite(drivers[i].en, on ? LOW : HIGH);
  habilitado[i] = on;
  if (mostrar) neoEstado();
}
void todos(bool on) {
  for (int i = 0; i < 4; i++) habilitar(i, on, false);
  neoEstado();
}

void imprimirIna(int i, const char* etiqueta) {
  if (!drivers[i].inaOk) {
    Serial.printf("  %-22s INA 0x%02X no responde\n", etiqueta, drivers[i].ina);
    return;
  }
  Lectura r = leerInaProm(drivers[i].ina);
  if (r.ok) Serial.printf("  %-22s I = %6.3f A   VMOT = %5.2f V\n", etiqueta, r.amps, r.volts);
  else      Serial.printf("  %-22s error leyendo INA 0x%02X\n", etiqueta, drivers[i].ina);
}

// Gira y, a la mitad, se detiene un instante para leer la corriente
// (leer el INA por bit-bang tarda unos ms y frenaria los pasos).
void girar(int i, long pasos, bool adelante, const char* etiqueta) {
  digitalWrite(drivers[i].dir, adelante ? HIGH : LOW);
  girando = i;
  neoEstado();   // se escribe antes de los pasos: el anillo tarda ~0.5 ms
  delayMicroseconds(5);
  for (long p = 0; p < pasos; p++) {
    digitalWrite(drivers[i].step, HIGH);
    delayMicroseconds(5);
    digitalWrite(drivers[i].step, LOW);
    delayMicroseconds(us_por_paso);
    if ((p & 255) == 0) yield();
    if (p == pasos / 2 && etiqueta) imprimirIna(i, etiqueta);
  }
  girando = -1;
  neoEstado();
}

void probar(int i) {
  Serial.printf("\n== %s  STEP %d DIR %d EN %d  INA 0x%02X ==\n",
                drivers[i].nombre, drivers[i].step, drivers[i].dir, drivers[i].en, drivers[i].ina);
  todos(false);
  delay(300);
  imprimirIna(i, "Suelto (EN alto):");
  habilitar(i, true);
  delay(500);
  imprimirIna(i, "Frenado (EN bajo):");
  girar(i, PASOS_VUELTA, true, "Girando adelante:");
  delay(300);
  girar(i, PASOS_VUELTA, false, "Girando atras:");
  delay(300);
  imprimirIna(i, "Frenado al final:");
  delay(2000);
  habilitar(i, false);
  Serial.println("  Si frenado da ~0 A: el driver no esta energizando el motor");
  Serial.println("  (Vref en 0, GND/VMOT sin soldar, modulo danado o motor desconectado).");
}

void leerTodos() {
  for (int i = 0; i < 4; i++) imprimirIna(i, drivers[i].nombre);
}

void escanear() {
  Serial.println("Buscando INA219 en SDA 21 / SCL 22...");
  int n = 0;
  for (uint8_t a = 0x40; a <= 0x4F; a++) {
    if (i2cProbe(a)) { Serial.printf("  encontrado 0x%02X\n", a); n++; }
  }
  if (!n) Serial.println("  ninguno (revisa 3.3V, GND, SDA/SCL y pull-ups)");
}

void iniciarInas() {
  for (int i = 0; i < 4; i++) {
    drivers[i].inaOk = i2cProbe(drivers[i].ina) && inaWrite(drivers[i].ina, 0x00, INA_CONFIG);
    Serial.printf("  INA 0x%02X (%s): %s\n", drivers[i].ina, drivers[i].nombre,
                  drivers[i].inaOk ? "OK" : "NO RESPONDE");
  }
}

void menu() {
  Serial.println("\n--- Prueba de motores SCARA_LASER_1cara ---");
  for (int i = 0; i < 4; i++) Serial.printf("  %d = %s\n", i + 1, drivers[i].nombre);
  Serial.println("  a = probar los 4   h = habilitar todos   o = soltar todos");
  Serial.println("  i = leer INA   m = monitor de corriente   s = buscar INA");
  Serial.printf("  +/- = velocidad (ahora %u us/paso)   n = probar NeoPixel   v = medir pin NEO\n", us_por_paso);
}

void setup() {
  // EN primero en alto para que ningun motor arranque energizado
  for (int i = 0; i < 4; i++) {
    pinMode(drivers[i].en, OUTPUT);
    digitalWrite(drivers[i].en, HIGH);
    pinMode(drivers[i].step, OUTPUT);
    digitalWrite(drivers[i].step, LOW);
    pinMode(drivers[i].dir, OUTPUT);   // GPIO12 es strapping: solo se usa ya arrancado
    digitalWrite(drivers[i].dir, LOW);
  }
  sdaHigh();
  sclHigh();
  Serial.begin(115200);
  delay(500);
  neoIniciar();
  Serial.println("\nIniciando INA219:");
  iniciarInas();
  menu();
}

void loop() {
  static uint32_t ultimo = 0;
  if (monitor && millis() - ultimo > 500) {
    ultimo = millis();
    Serial.print("I:");
    for (int i = 0; i < 4; i++) {
      Lectura r = drivers[i].inaOk ? leerIna(drivers[i].ina) : Lectura{false, 0, 0};
      if (r.ok) Serial.printf("  D%d %6.3fA", i + 1, r.amps);
      else      Serial.printf("  D%d   ---  ", i + 1);
    }
    Serial.println();
  }

  if (!Serial.available()) return;
  char c = Serial.read();
  if (c == '\n' || c == '\r') return;
  if (monitor) { monitor = false; Serial.println("Monitor detenido."); }

  if (c >= '1' && c <= '4') {
    probar(c - '1');
    menu();
  } else if (c == 'a') {
    for (int i = 0; i < 4; i++) probar(i);
    menu();
  } else if (c == 'h') {
    todos(true);
    Serial.println("Los 4 habilitados: gira cada eje con la mano, todos deben estar duros.");
    delay(300);
    leerTodos();
  } else if (c == 'o') {
    todos(false);
    Serial.println("Los 4 deshabilitados.");
  } else if (c == 'i') {
    leerTodos();
  } else if (c == 'm') {
    monitor = true;
    Serial.println("Monitor de corriente (cualquier tecla para detener):");
  } else if (c == 's') {
    escanear();
    iniciarInas();
  } else if (c == 'n') {
    probarAnillo();
  } else if (c == 'v') {
    probarPinNeo();
  } else if (c == '+') {
    if (us_por_paso > 200) us_por_paso -= 100;
    Serial.printf("%u us/paso\n", us_por_paso);
  } else if (c == '-') {
    us_por_paso += 100;
    Serial.printf("%u us/paso\n", us_por_paso);
  }
}
