<div align="center">

# NL-SCARA-L002

**A 3-axis SCARA robot arm with a laser tool: control board, firmware, desktop app and simulator**

![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white)
![Qt 6](https://img.shields.io/badge/Qt-6.10-41CD52?logo=qt&logoColor=white)
![ESP32](https://img.shields.io/badge/ESP32-FluidNC-E7352C?logo=espressif&logoColor=white)
![KiCad 10](https://img.shields.io/badge/KiCad-10.0-314CB0?logo=kicad&logoColor=white)
![CMake](https://img.shields.io/badge/CMake-%E2%89%A5%203.16-064F8C?logo=cmake&logoColor=white)
![Platform](https://img.shields.io/badge/platform-Windows-0078D6?logo=windows&logoColor=white)
![Status](https://img.shields.io/badge/status-in%20testing-orange)

<img src="docs/images/app/control-3d.png" alt="SCARA Control Studio showing the arm in 3D" width="820">

<sub>SCARA Control Studio: jog controls on the left, live 3D view of the arm on the right</sub>

</div>

---

## Overview

This repository brings together everything needed to drive a SCARA arm with a laser as its tool:

| Folder | What it is |
|---|---|
| [`software/`](software/) | **SCARA Control Studio**, a desktop app (C++17 / Qt 6) to jog the arm, simulate it in 3D and turn images into laser G-code. |
| [`firmware/`](firmware/) | **FluidNC** firmware for the ESP32, with the robot's configuration file and a desktop build that talks to a simulator over WebSocket. |
| [`hardware/pcb/`](hardware/pcb/) | **Control board** in KiCad 10: ESP32, four A4988 drivers, five INA219 current sensors, limit switches and E-stop. |
| [`hardware/enclosure/`](hardware/enclosure/) | **3D-printable enclosure** for the board, with two fans and a NeoPixel status ring (README in Spanish). |
| [`docs/`](docs/) | Images used by these READMEs. |

```mermaid
flowchart LR
    U([User]) --> APP[SCARA Control Studio<br/>Qt 6]
    APP <-- "G-code ⇄ status / MPos<br/>USB/Serial or WiFi (Telnet)" --> FW[FluidNC<br/>ESP32 on the control board]
    APP -. "Simulation only mode" .-> V[Simulated FluidNC<br/>inside the app]
    FW --> M[Stepper motors<br/>shoulder · elbow · Z]
    FW --> L[Laser]
```

## 🚧 Project status

This is a work in progress. What works and what is still pending:

- ✅ **App and simulator:** build and pass their automated tests.
- ✅ **Control board + FluidNC:** the board in [`hardware/pcb/`](hardware/pcb/) runs the firmware in this repo and drives the arm. The official configuration is [`firmware/config_pcb_1cara.yaml`](firmware/config_pcb_1cara.yaml).
- ✅ **Arm:** homing and machining jobs have been run on the real arm.
- 🐞 **Known problem:** some jobs **stalled part-way**. Two causes are fixed in the app, still to be confirmed on the real arm; see [the details](software/README.md#jobs-that-stall).

## 🖥️ The app

SCARA Control Studio connects to FluidNC over USB/Serial or WiFi. It can also run with **no hardware at all** using a simulated FluidNC built into the app.

> **Note:** the app's user interface is in **Spanish**. The code, the docs and this repository are in English where possible.

| Control and 3D view | Go to · Points · trace |
|:---:|:---:|
| <img src="docs/images/app/control-3d.png" alt="Main control screen" width="420"> | <img src="docs/images/app/go-to-trace.png" alt="Go to a point with the trace drawn in yellow" width="420"> |
| **Explore:** the arm taken apart by groups | **CAM:** image → laser G-code |
| <img src="docs/images/app/explore.png" alt="Exploded view of the arm with labelled part groups" width="420"> | <img src="docs/images/app/cam.png" alt="CAM tab for converting images into G-code" width="420"> |

**Features**

- 🛑 **Safety first:** E-stop on the **Esc** key anywhere in the app, plus pause, resume and alarm unlock.
- 🎮 **Jog** by joint (J1, J2) or in Cartesian space (X, Y, Z), homing and a G-code terminal.
- 🔌 **Two modes with the same controls:**
  - **Physical-virtual:** drives the real robot. The 3D view shows the position FluidNC reports (`MPos`); it never guesses.
  - **Simulation only:** an in-app FluidNC that answers like the firmware (states, `ok`/`error:`, alarms, homing). No ports are opened. Runs at ×1 or ×10 speed.
- 📍 **Go to · Points · trace:** move to a point or play back a list of points, with the path drawn in 3D.
- 🖼️ **CAM:** vector mode (contours) and raster mode (grayscale), with a 2D/3D preview.
- 🧩 **Explore:** the arm split into its part groups, with a short explanation of each one.
- ⚙️ **Robot profiles in JSON:** geometry, limits and home position live outside the code.

### Build

Requirements: Windows, Visual Studio 2022, Qt 6.10 and CMake ≥ 3.16.

```bash
cd software/scara-control-studio
cmake -B build -S . -G "Visual Studio 17 2022"
cmake --build build --config Release
cd build && ctest -C Release --output-on-failure
```

More details (code layout, tests, known limitations) in [`software/README.md`](software/README.md).

## 🦾 The mechanical design

To test the app, the firmware and the board, we are using an existing, proven SCARA design instead of designing an arm first:

**[SCARA Robot – How To Build Your Own Arduino Based Robot](https://howtomechatronics.com/projects/scara-robot-how-to-build-your-own-arduino-based-robot/)** by Dejan, **[How To Mechatronics](https://howtomechatronics.com)**.

The original is a 3D-printed arm with NEMA 17 steppers, GT2 belt reductions on the joints, a Z axis on an 8 mm lead screw and four 10 mm rods, a servo gripper, and an Arduino UNO with a CNC shield. For our tests we use it this way:

| | Original (How To Mechatronics) | Our test setup |
|---|---|---|
| Controller | Arduino UNO + CNC shield + A4988 | ESP32 + FluidNC on our own [control board](hardware/pcb/) |
| Axes used | J1, J2, J3 (rotation) + Z | J1 (shoulder), J2 (elbow) + Z |
| Tool | Servo gripper | Laser |
| Software | Arduino code from the article | FluidNC + [SCARA Control Studio](software/) |

| G-code axis | Joint | Unit | Range | Home |
|:---:|---|:---:|:---:|:---:|
| `X` | Shoulder (J1) | degrees | 0 – 171 | 171 |
| `Y` | Elbow (J2) | degrees | 0 – 291 | 291 |
| `Z` | Laser height | mm | 0 – 170 | 170 |

**Arm lengths:** L1 = 228 mm (shoulder → elbow) · L2 = 136.5 mm (elbow → laser). FluidNC moves each joint directly (one G-code axis per joint) and the app solves the inverse kinematics.

All credit for the mechanical design goes to How To Mechatronics. **The arm's 3D model and STL files are not included in this repository**; get them from the original source. The app works without them (with a simplified 3D view); see [how to add them](software/scara-control-studio/assets/models/scara/parts/README.md).

## 🗺️ Roadmap

1. Confirm on the real arm the fix for the [jobs that stall](software/README.md#jobs-that-stall).
2. Finish calibrating the arm (steps per degree).
3. **Design our own arm from scratch.** The How To Mechatronics arm is only our test platform. Once our own robot is ready, its design will be published in this repository.

## ⚠️ Safety

This project moves a motorized arm with a **real laser**. Wear laser safety glasses rated for your laser, never leave it running unattended and keep the E-stop within reach.

## 📄 License and credits

- **Control board ([`hardware/pcb/`](hardware/pcb/)):** designed mainly by **Castañeda Islas Yoan**. Nava Nolazco Nantai helped with the ESP32 pin selection and part of the limit switch configuration.
- **Mechanical design used for testing:** [How To Mechatronics](https://howtomechatronics.com/projects/scara-robot-how-to-build-your-own-arduino-based-robot/) (Dejan).
- **Firmware:** [`firmware/`](firmware/) is based on [bdring/FluidNC](https://github.com/bdring/FluidNC) and is licensed under **GPLv3** (see [`firmware/LICENSE`](firmware/LICENSE)).
