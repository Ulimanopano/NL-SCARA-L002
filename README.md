<div align="center">

# NL-SCARA-L002

**Brazo robótico SCARA de 3 ejes con láser: placa, firmware, app de control y simulador**

![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white)
![Qt 6](https://img.shields.io/badge/Qt-6.10-41CD52?logo=qt&logoColor=white)
![ESP32](https://img.shields.io/badge/ESP32-FluidNC-E7352C?logo=espressif&logoColor=white)
![CMake](https://img.shields.io/badge/CMake-%E2%89%A5%203.16-064F8C?logo=cmake&logoColor=white)
![Plataforma](https://img.shields.io/badge/plataforma-Windows-0078D6?logo=windows&logoColor=white)
![KiCad 10](https://img.shields.io/badge/KiCad-10.0-314CB0?logo=kicad&logoColor=white)
![Licencia firmware](https://img.shields.io/badge/firmware-GPLv3-blue)

<img src="PCB-Kicad/imagenes/pcb_3d_perspectiva.png" alt="Vista 3D de la placa controladora" width="720">

<sub>Placa controladora SCARA_LASER_1cara (render de KiCad)</sub>

</div>

---

## ¿Qué hay aquí?

| Carpeta | Qué es |
|---|---|
| [`APP/`](APP/) | **SCARA Control Studio**: app de escritorio (C++17 / Qt 6) para mover el brazo, simularlo en 3D y convertir imágenes en G-code para el láser. |
| [`FluidNC/`](FluidNC/) | Firmware **FluidNC** para el ESP32, con la configuración del robot y una versión de escritorio que se conecta a un simulador por WebSocket. |
| [`PCB-Kicad/`](PCB-Kicad/) | **Placa controladora** de una sola cara en KiCad 10: ESP32, 4 drivers A4988, 5 sensores INA219, finales de carrera y PARO. |

```mermaid
flowchart LR
    U([Usuario]) --> APP[SCARA Control Studio<br/>Qt 6]
    APP -- "G-code<br/>USB/Serial o WiFi (Telnet)" --> FW[FluidNC<br/>ESP32]
    FW --> M[Motores<br/>hombro · codo · Z]
    FW --> L[Láser]
    FW -- "estado y MPos" --> APP
    APP -. "modo Solo virtual" .-> V[FluidNC simulado<br/>dentro de la app]
```

## ✨ Funciones de la app

- 🎮 **Control del robot:** jog, homing, desbloqueo de alarma, terminal G-code y **PARO con la tecla Esc** en toda la app.
- 🔌 **Conexión** por USB/Serial o por WiFi (Telnet, puerto 23).
- 🧊 **Vista 3D** del brazo con la posición que reporta el firmware.
- 🖥️ **Modo Solo virtual:** un FluidNC simulado dentro de la app que responde como el real (estados, alarmas, homing). No abre puertos y corre a ×1 o ×10.
- 📍 **Ir a · Puntos · rastro:** mover el láser a un punto o recorrer una lista de puntos.
- 🖼️ **CAM imagen → G-code:** modo vectorial (contornos) y modo raster (escala de grises), con vista previa 2D/3D.
- 🧩 **Explorar:** ver el brazo desarmado por piezas.
- ⚙️ **Perfiles JSON:** geometría, límites y home fuera del código.

## 📐 El robot

El firmware trabaja con cinemática directa: cada eje del G-code mueve una articulación, y la app calcula la cinemática inversa.

| Eje G-code | Articulación | Unidad | Rango | Home |
|:---:|---|:---:|:---:|:---:|
| `X` | Hombro (J1) | grados | 0 – 171 | 171 |
| `Y` | Codo (J2) | grados | 0 – 291 | 291 |
| `Z` | Altura del láser | mm | 0 – 170 | 170 |

**Brazos:** L1 = 228 mm (hombro → codo) · L2 = 136.5 mm (codo → láser)

## 🚀 Compilar la app

Requisitos: Windows, Visual Studio 2022, Qt 6.10 y CMake ≥ 3.16.

```bash
cd APP/scara-control-studio
cmake -B build -S . -G "Visual Studio 17 2022"
cmake --build build --config Release
cd build && ctest -C Release --output-on-failure
```

Los detalles (estructura del código, pruebas y pendientes) están en [`APP/README.md`](APP/README.md).

## 🔧 Firmware

El firmware es FluidNC compilado con PlatformIO. Las configuraciones del robot son
[`FluidNC/config.yaml`](FluidNC/config.yaml) y [`FluidNC/config_pcb_1cara.yaml`](FluidNC/config_pcb_1cara.yaml).
Para instalarlo y configurarlo, consulta [`FluidNC/README.md`](FluidNC/README.md) y la [wiki de FluidNC](http://wiki.fluidnc.com).

## 🔌 Placa controladora

PCB de una sola cara, de agujero pasante, pensada para fabricarse en casa. Componentes, esquemático por hojas y vistas 3D en [`PCB-Kicad/README.md`](PCB-Kicad/README.md).

## 🚧 Estado

La app y el simulador pasan sus pruebas, pero **esta versión todavía no se ha probado en el robot físico**: faltan calibrar los pasos por grado, verificar el sentido de cada eje y la polaridad del PARO. La lista completa está en [`APP/README.md`](APP/README.md#qué-falta).

## ⚠️ Seguridad

Este proyecto mueve un brazo motorizado con un **láser real**. Usa lentes de protección adecuados al láser, no lo dejes encendido sin supervisión y ten el PARO siempre al alcance.

## 📄 Licencia

El firmware en [`FluidNC/`](FluidNC/) se distribuye bajo **GPLv3**, según su [`LICENSE`](FluidNC/LICENSE). FluidNC es un proyecto de [bdring/FluidNC](https://github.com/bdring/FluidNC).
