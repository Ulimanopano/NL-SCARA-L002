# SCARA Control Studio

Aplicación de escritorio en C++17 / Qt 6 para controlar un brazo robótico SCARA de 3 ejes con
controladora FluidNC (ESP32) y un láser como efector.

## Qué es

- **Control del robot:** jog, homing, PARO (tecla Esc en toda la app), desbloqueo de alarma y
  terminal G-code. Conexión por USB/Serial o por WiFi (Telnet, puerto 23).
- **Dos modos con los mismos controles:**
  - **Físico-virtual:** el robot real. La vista 3D muestra la posición que reporta FluidNC
    (`MPos`); no predice ni inventa posiciones.
  - **Solo virtual:** un FluidNC simulado dentro de la app (`VirtualFluidNC`) que responde como
    el firmware (estados, `ok`/`error:`, alarmas, homing, reportes). No abre puertos. Permite
    elegir la placa simulada y tiene velocidad ×1 / ×10.
- **Ir a · Puntos · rastro:** movimientos a un punto o por una lista de puntos, a F200 y dentro
  del recorrido de la placa.
- **CAM (imagen → G-code):** modo vectorial (contornos con suavizado subpíxel) y modo raster
  (escala de grises, potencia por punto). Vista previa 2D/3D.
- **Explorar:** en Solo virtual, el brazo se ve desarmado por piezas.
- **Perfiles de robot en JSON:** la geometría, límites y home no están en el código.

### Cinemática

El firmware trabaja en modo cartesiano con cinemática directa: cada eje del G-code mueve una
articulación. La cinemática inversa la calcula la app.

| Eje G-code | Articulación | Unidad | Rango | Home |
|---|---|---|---|---|
| `X` | Hombro (J1) | grados | 0 a 171 | 171 |
| `Y` | Codo (J2) | grados | 0 a 291 | 291 |
| `Z` | Altura del láser | mm | 0 a 170 | 170 |

Brazos: L1 = 228 mm (hombro → codo), L2 = 136.5 mm (codo → láser).

## Estructura

```
scara-control-studio/
  src/
    app/             Sesión del robot; Ir a, Puntos y rastro
    cam/             Imagen → contornos / raster → G-code
    common/          Constantes compartidas
    communication/   Protocolo FluidNC, transporte Serial y TCP
      virtual/       FluidNC simulado (Solo virtual)
    control/         Seguridad, trayectorias, jog
    execution/       Streaming de G-code, calibración
    gui/             Ventana principal, paneles y secciones
    motion/          Ficha del robot y planificador de trayectorias
    profiles/        Carga de perfiles JSON
    robot/           FluidBackend (el mismo para el robot y el simulador)
    simulation/      Cinemática directa/inversa y vista 3D
  tests/             Pruebas QtTest
  config/
    profiles/        Perfil del robot (scara_custom_v1.json)
    fluidnc/         Copias de los config.yaml del firmware, una por placa
  assets/            Modelos 3D y ejemplos
Scara_directa.yaml   Configuración de FluidNC del robot de referencia
```

## Compilar y probar

Requisitos: Windows, Visual Studio 2022 (MSVC), Qt 6.10 (Core, Gui, Widgets, SerialPort,
Network, OpenGL, OpenGLWidgets, Test) y CMake ≥ 3.16. La ruta de Qt está en
`scara-control-studio/CMakeLists.txt` (`CMAKE_PREFIX_PATH`).

```bash
cd scara-control-studio
cmake -B build -S . -G "Visual Studio 17 2022"
cmake --build build --config Release
cd build && ctest -C Release --output-on-failure
```

Si la carpeta del firmware (`../FluidNC`, junto a `APP`) existe, algunas pruebas comparan las
alarmas y las copias de `config/fluidnc/` con el firmware; sin ella esas comparaciones se omiten.

## Qué falta

### Antes de usar el robot físico

La app y el simulador pasan sus pruebas, pero **esta versión no se ha probado en el robot
físico**.

1. **Pasos por grado** (`steps_per_mm`): enviar un jog conocido (p. ej. 10°) y medir. En la
   placa nueva, X 177.78 e Y 142.22 son calculados con 1/16 de micropaso, no medidos; Z 135
   tampoco está medido.
2. **Sentido de cada eje:** comprobar con pasos pequeños que J1+, J2+ y Z+ van hacia su final de
   carrera. Si uno va al revés, se corrige con `:low` en su `direction_pin`.
3. **Signo de θ2:** el offset entre ángulo matemático y físico está aplicado, pero el signo del
   codo no se ha verificado en una pose no extendida.
4. **Polaridad del PARO** (`estop_pin`, placa nueva): suelto no debe aparecer `E` en `|Pn:`;
   pulsado sí, con ALARM:13.
5. **Prueba lenta con la mano en el PARO:** jog pequeño, homing, "Ir a" y un trabajo con el
   láser apagado, en ese orden.

### Limitaciones conocidas

- **Sensor del láser:** todo trabajo empieza con `M6 T100`. Con `interlock: true`, FluidNC exige
  que el sensor INA219 `tool` detecte el láser; si no, da ALARM:17 y ningún trabajo con láser
  corre en el robot real.
- **Potencia del láser:** la app envía `S` de 0 a 255 y `speed_map` va de 0 a 1000; el máximo de
  la app es cerca del 25 % de potencia.
- **Sin encoders:** FluidNC reporta la posición ordenada, no la medida. Si un motor pierde pasos
  nadie lo detecta; solo un nuevo homing corrige la referencia.
- **Simulador aproximado:** no replica el planificador de FluidNC (lookahead, uniones entre
  segmentos); tiempos y trayectorias de Solo virtual son aproximados.
- **Retraso del 3D:** unos 250 ms, por el intervalo de los reportes de estado.
- **Placa `SCARA_LASER_1cara`:** su configuración del firmware no se ha compilado ni probado.
- **Solo Windows:** la ruta de Qt está fija en `CMakeLists.txt`.

### Pendiente en el código

- Carga de SVG vectorial (`src/cam/loaders/design_loader.cpp`).
- Generación de trayectorias con offset (`src/gui/panels/cam_panel.cpp`).
- `SimulationController`: conversión de ToolPath y G-code a trayectoria y movimiento punto a
  punto (`src/simulation/simulation_controller.cpp`).

## Seguridad

Este proyecto mueve un brazo motorizado con un láser real: usar lentes de protección adecuados
al láser, no dejarlo encendido sin supervisión y tener el PARO al alcance.
