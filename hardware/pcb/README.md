<div align="center">

# 🔌 SCARA_LASER_1cara control board

**Single-sided PCB for the SCARA laser arm, based on an ESP32 running FluidNC**

![KiCad 10](https://img.shields.io/badge/KiCad-10.0-314CB0?logo=kicad&logoColor=white)
![Single sided](https://img.shields.io/badge/copper-single%20sided-B87333)
![ESP32](https://img.shields.io/badge/MCU-ESP32%20DevKit%2038P-E7352C?logo=espressif&logoColor=white)
![Size](https://img.shields.io/badge/size-133%20%C3%97%20138%20mm-555)
![Status](https://img.shields.io/badge/status-tested%20with%20the%20arm-success)

<img src="images/pcb_3d_perspectiva.png" alt="3D view of the board in perspective" width="760">

</div>

> [!NOTE]
> This board runs the [FluidNC](../../firmware/) firmware of this repo and has driven the real arm
> (homing and machining jobs). Its official configuration is
> [`firmware/config_pcb_1cara.yaml`](../../firmware/config_pcb_1cara.yaml).

---

## What it does

This board ties the ESP32 to the whole arm: it drives the stepper motors, reads the limit switches
and the E-stop, measures currents and switches the laser. It runs the [FluidNC](../../firmware/)
firmware, and [SCARA Control Studio](../../software/) connects to it over USB or WiFi.

It is designed to be **made at home or in a small workshop**: every part is through-hole, the copper
is on one side only (the bottom) with wide 1.55 mm tracks, and the crossings that don't fit are
solved with **15 wire jumpers** on the top side.

```mermaid
flowchart LR
    V12[12 V input] --> BUCK[MP1584<br/>12 V → 5 V]
    V12 --> INA[5 × INA219<br/>current]
    FC[Limit switches<br/>L1–L4 + E-stop] --> ESP
    BUCK -- "5 V" --> ESP[ESP32 DevKit<br/>FluidNC]
    INA -. "I²C readings" .-> ESP
    INA -- "12 V" --> DRV[4 × A4988]
    ESP -- "STEP / DIR / ENA" --> DRV
    ESP -- "L_S" --> LAS[Laser]
    ESP -- "NEO" --> LED[NeoPixel]
    DRV --> MOT[Motors<br/>shoulder · elbow · Z]
```

## 📸 Views

| Top (components) | Bottom (copper tracks) |
|:---:|:---:|
| <img src="images/pcb_3d_arriba.png" alt="Component side" width="420"> | <img src="images/pcb_3d_abajo.png" alt="Copper side" width="420"> |

<sub>Rendered with the KiCad 10 3D viewer. The ESP32 shows only as an outline because its 3D model is not included.</sub>

## 🧩 Components

| Qty | Part | References | Purpose |
|:---:|---|---|---|
| 1 | ESP32 DevKit, 38 pins | U17 | Controller running FluidNC |
| 4 | A4988 driver | U3–U6 | Stepper motors |
| 4 | 4-pin motor header | H1–H4 | Output to each motor |
| 4 | 100 µF electrolytic capacitor | C13, C24–C26 | Decoupling for each driver |
| 5 | INA219 module (I²C) | U18–U22 | Current sensors |
| 1 | MP1584 buck module | U2 | 12 V → 5 V |
| 1 | 1N5408 diode | D1 | Protection on the 5 V rail |
| 1 | 5 mm LED | D2 | Indicator |
| 5 | KF128 2-pin terminal block | U12–U16 | Limit switches and E-stop |
| 1 | 2-pin 5.08 mm terminal block | P1 | 12 V power input |
| 1 | 3-pin 5.08 mm terminal block | P2 | NeoPixel LED (5 V, GND, NEO) |
| 5 | 100 nF ceramic capacitor | C27–C31 | Input filtering |
| 6 | ¼ W axial resistor | R4–R9 | Pull-downs for the 5 inputs (R4–R8) and LED (R9) |
| 2 | 1×3 pin header | J2, J3 | Laser connection (`L_S` signal; J3 goes through an INA219) |
| 1 | Terminal block | J4 | 12 V output for fans |
| 15 | Wire jumper | JP1–JP15 | Crossings on the top side |

## 🗺️ Schematic

The schematic is split into sheets. Click to open each one:

| Sheet | KiCad file | Contents |
|---|---|---|
| [Main](images/esquematico/0_principal.svg) | `SCARA_LASER_1cara.kicad_sch` | ESP32, power and general connections |
| [Drivers and motors](images/esquematico/1_drivers_y_motores.svg) | `Motores_A4988.kicad_sch` | 4 × A4988 and motor outputs |
| [Limit switches and E-stop](images/esquematico/2_finales_de_carrera_y_paro.svg) | `Entradas_y_paro.kicad_sch` | Inputs L1–L4 and E-stop (PE) |
| [Current sensors](images/esquematico/3_sensores_de_corriente.svg) | `Sensores_INA219.kicad_sch` | 5 × INA219 on two I²C buses |
| [Wire jumpers](images/esquematico/4_puentes_de_alambre.svg) | `Puentes_de_alambre.kicad_sch` | Jumpers on the top side (JP1–JP14) |

The schematic labels are in Spanish.

### Main ESP32 signals

| Signal | Meaning |
|---|---|
| `STEP_1…4`, `DIR_1…4`, `ENA_1…4` | Step, direction and enable for each driver |
| `L_1…L_4` | Limit switches |
| `PE` | Emergency stop |
| `SDA_1/SCL_1`, `SDA_2/SCL_2` | Two I²C buses for the INA219 sensors |
| `L_S` | Laser signal |
| `NEO` | NeoPixel status LED |

## 📁 Files

```
hardware/pcb/
  SCARA_LASER_1cara/
    SCARA_LASER_1cara.kicad_pro   Project (open with KiCad 10)
    SCARA_LASER_1cara.kicad_sch   Main schematic
    *.kicad_sch                   Schematic sheets
    SCARA_LASER_1cara.kicad_pcb   Board layout
    SCARA.kicad_sym               Custom symbol library
    ProtoFlow.pretty/             Custom footprint library
    Models/                       3D models of the parts
    Verificacion/                 KiCad DRC and ERC reports
  images/                         3D renders and schematic SVGs
```

The symbol, footprint and 3D model libraries are inside the project, so it opens without installing
anything else.

## 🔍 Known issues in this revision

A fresh DRC/ERC run with KiCad 10.0.7 on this revision found:

- **Capacitors vs. drivers:** C13, C24, C25 and C26 (100 µF) sit inside the courtyard of the A4988
  drivers, so they are under the driver modules. Mount the drivers on sockets.
- **15 unconnected items:** each one matches a wire jumper. KiCad doesn't know the wire joins both
  pads, so these are expected.
- **23 schematic parity warnings:** J4 and JP15 are on the board but not in the schematic yet; the
  other 21 are pins marked "no connect" in the schematic that have no net on
  the board (unused ESP32 pins and the INA219 screw terminals).
- **Cosmetic warnings:** footprints that differ from the library copy, overlapping silkscreen, and
  INA219 silkscreen past the board edge.
- **ERC:** 4 warnings on the A4988 `RESET` pins, which are tied to `SLEEP` (the usual wiring for
  these modules).

## 🛠️ Open and regenerate the images

1. Install [KiCad 10](https://www.kicad.org/download/).
2. Open `SCARA_LASER_1cara/SCARA_LASER_1cara.kicad_pro`.

To regenerate the images from the command line:

```bash
cd hardware/pcb/SCARA_LASER_1cara
kicad-cli pcb render --side top --quality high -w 1800 -h 1100 -o ../images/pcb_3d_arriba.png SCARA_LASER_1cara.kicad_pcb
kicad-cli pcb render --side bottom --quality high -w 1800 -h 1100 -o ../images/pcb_3d_abajo.png SCARA_LASER_1cara.kicad_pcb
kicad-cli pcb render --side top --quality high -w 1800 -h 1100 --rotate "-45,0,30" -o ../images/pcb_3d_perspectiva.png SCARA_LASER_1cara.kicad_pcb
kicad-cli sch export svg -o ../images/esquematico SCARA_LASER_1cara.kicad_sch
```

## 👥 Credits

- **Castañeda Islas Yoan:** main designer of the board.
- **Nava Nolazco Nantai:** helped with the ESP32 pin selection and part of the limit switch
  configuration.

## ⚠️ Safety

The board handles 12 V, motors and a laser. Check the power polarity before connecting, set the
current of each A4988 with its potentiometer, and test first without motors or laser.
