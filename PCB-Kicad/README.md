<div align="center">

# 🔌 Placa controladora SCARA_LASER_1cara

**PCB de una sola cara para el brazo SCARA con láser, basada en ESP32 + FluidNC**

![KiCad 10](https://img.shields.io/badge/KiCad-10.0-314CB0?logo=kicad&logoColor=white)
![Una cara](https://img.shields.io/badge/cobre-1%20cara-B87333)
![ESP32](https://img.shields.io/badge/MCU-ESP32%20DevKit%2038P-E7352C?logo=espressif&logoColor=white)
![Tamaño](https://img.shields.io/badge/tama%C3%B1o-133%20%C3%97%20138%20mm-555)

<img src="imagenes/pcb_3d_perspectiva.png" alt="Vista 3D de la placa en perspectiva" width="760">

</div>

---

## ¿Qué hace?

Es la placa que une el ESP32 con todo el brazo: mueve los motores a pasos, lee los finales de carrera y el PARO, mide corrientes y controla el láser. Corre el firmware [FluidNC](../FluidNC/) y la app [SCARA Control Studio](../APP/) se conecta a ella por USB o WiFi.

Está pensada para **fabricarse en casa o en un taller**: todo es de agujero pasante, el cobre va en una sola cara (la de abajo) con pistas anchas de 1.55 mm, y los cruces que no caben se resuelven con **14 puentes de alambre** por arriba.

```mermaid
flowchart LR
    V12[Entrada 12 V] --> BUCK[MP1584<br/>12 V → 5 V]
    BUCK --> ESP[ESP32 DevKit<br/>FluidNC]
    V12 --> INA[5 × INA219<br/>corriente]
    INA --> DRV[4 × A4988]
    ESP -- "STEP / DIR / ENA" --> DRV
    DRV --> MOT[Motores<br/>hombro · codo · Z]
    ESP -- "I²C" --> INA
    FC[Finales de carrera<br/>L1–L4 + PARO] --> ESP
    ESP -- "L_S" --> LAS[Láser]
    ESP -- "NEO" --> LED[NeoPixel]
```

## 📸 Vistas

| Arriba (componentes) | Abajo (pistas de cobre) |
|:---:|:---:|
| <img src="imagenes/pcb_3d_arriba.png" alt="Cara de componentes" width="420"> | <img src="imagenes/pcb_3d_abajo.png" alt="Cara de cobre" width="420"> |

<sub>Imágenes generadas con el visor 3D de KiCad 10. El ESP32 aparece solo como contorno porque su modelo 3D no está incluido.</sub>

## 🧩 Componentes

| Cant. | Componente | Referencias | Para qué |
|:---:|---|---|---|
| 1 | ESP32 DevKit 38 pines | U17 | Controlador con FluidNC |
| 4 | Driver A4988 | U3–U6 | Motores a pasos |
| 4 | Conector de motor 4 pines | H1–H4 | Salida a cada motor |
| 4 | Capacitor electrolítico 100 µF | C13, C24–C26 | Desacoplo de cada driver |
| 5 | Módulo INA219 (I²C) | U18–U22 | Sensores de corriente |
| 1 | Módulo buck MP1584 | U2 | 12 V → 5 V |
| 1 | Diodo 1N5408 | D1 | Protección de la línea de 5 V |
| 1 | LED 5 mm | D2 | Indicador |
| 5 | Bornera KF128 2P | U12–U16 | Finales de carrera y PARO |
| 1 | Bornera 2P 5.08 mm | P1 | Entrada de alimentación 12 V |
| 1 | Bornera 3P 5.08 mm | P2 | LED NeoPixel (5 V, GND, NEO) |
| 5 | Capacitor cerámico 100 nF | C27–C31 | Filtro de las entradas |
| 6 | Resistencia axial ¼ W | R4–R9 | Pull-down de las 5 entradas (R4–R8) y LED (R9) |
| 2 | Tira de pines 1×3 | J2, J3 | Conexión del láser (señal `L_S`; J3 pasa por un INA219) |
| 14 | Puente de alambre | JP1–JP14 | Cruces por la cara de arriba |

## 🗺️ Esquemático

El esquemático está dividido en hojas. Haz clic para ver cada una:

| Hoja | Archivo KiCad | Contenido |
|---|---|---|
| [Principal](imagenes/esquematico/0_principal.svg) | `SCARA_LASER_1cara.kicad_sch` | ESP32, alimentación y conexiones generales |
| [Drivers y motores](imagenes/esquematico/1_drivers_y_motores.svg) | `Motores_A4988.kicad_sch` | 4 × A4988 y salidas de motor |
| [Finales de carrera y paro](imagenes/esquematico/2_finales_de_carrera_y_paro.svg) | `Entradas_y_paro.kicad_sch` | Entradas L1–L4 y PARO (PE) |
| [Sensores de corriente](imagenes/esquematico/3_sensores_de_corriente.svg) | `Sensores_INA219.kicad_sch` | 5 × INA219 en dos buses I²C |
| [Puentes de alambre](imagenes/esquematico/4_puentes_de_alambre.svg) | `Puentes_de_alambre.kicad_sch` | Los 14 puentes de la cara de arriba |

### Señales principales del ESP32

| Señal | Qué es |
|---|---|
| `STEP_1…4`, `DIR_1…4`, `ENA_1…4` | Paso, dirección y habilitación de cada driver |
| `L_1…L_4` | Finales de carrera |
| `PE` | PARO de emergencia |
| `SDA_1/SCL_1`, `SDA_2/SCL_2` | Dos buses I²C para los INA219 |
| `L_S` | Señal del láser |
| `NEO` | LED NeoPixel de estado |

## 📁 Archivos

```
PCB-Kicad/
  SCARA_LASER_1cara/
    SCARA_LASER_1cara.kicad_pro   Proyecto (ábrelo con KiCad 10)
    SCARA_LASER_1cara.kicad_sch   Esquemático principal
    *.kicad_sch                   Hojas del esquemático
    SCARA_LASER_1cara.kicad_pcb   Diseño de la placa
    SCARA.kicad_sym               Biblioteca de símbolos propia
    ProtoFlow.pretty/             Biblioteca de huellas propia
    Models/                       Modelos 3D de los componentes
    Verificacion/                 Reportes DRC y ERC de KiCad
  imagenes/                       Renders 3D y esquemáticos en SVG
```

Las bibliotecas de símbolos, huellas y modelos 3D están dentro del proyecto, así que se abre sin instalar nada extra.

## 🛠️ Abrir y regenerar las imágenes

1. Instala [KiCad 10](https://www.kicad.org/download/).
2. Abre `SCARA_LASER_1cara/SCARA_LASER_1cara.kicad_pro`.

Para volver a generar las imágenes desde la terminal:

```bash
cd PCB-Kicad/SCARA_LASER_1cara
kicad-cli pcb render --side top --quality high -w 1800 -h 1100 -o ../imagenes/pcb_3d_arriba.png SCARA_LASER_1cara.kicad_pcb
kicad-cli pcb render --side bottom --quality high -w 1800 -h 1100 -o ../imagenes/pcb_3d_abajo.png SCARA_LASER_1cara.kicad_pcb
kicad-cli pcb render --side top --quality high -w 1800 -h 1100 --rotate "-45,0,30" -o ../imagenes/pcb_3d_perspectiva.png SCARA_LASER_1cara.kicad_pcb
kicad-cli sch export svg -o ../imagenes/esquematico SCARA_LASER_1cara.kicad_sch
```

## 🚧 Estado

- La placa **todavía no se ha fabricado ni probado** con el robot.
- La configuración de FluidNC para esta placa ([`FluidNC/config_pcb_1cara.yaml`](../FluidNC/config_pcb_1cara.yaml)) tampoco se ha probado.
- Los reportes de [`Verificacion/`](SCARA_LASER_1cara/Verificacion/) son del 26 y 28 de noviembre de 2026; revísalos antes de mandar a fabricar.

## ⚠️ Seguridad

La placa maneja 12 V, motores y un láser. Revisa la polaridad de la alimentación antes de conectar, ajusta la corriente de cada A4988 con su potenciómetro y prueba primero sin motores ni láser.
