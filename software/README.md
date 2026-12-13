# SCARA Control Studio

Desktop app in C++17 / Qt 6 to control a 3-axis SCARA robot arm running FluidNC (ESP32), with a
laser as the tool.

> **Note:** the user interface is in **Spanish**. Button and tab names below are given in English
> with the Spanish label in parentheses where it helps.

<img src="../docs/images/app/control-3d.png" alt="Main control screen" width="760">

## What it does

- **Robot control:** jog, homing, E-stop (**Esc** key anywhere in the app — *PARO*), alarm unlock
  and a G-code terminal. Connects over USB/Serial or WiFi (Telnet, port 23).
- **Two modes with the same controls:**
  - **Physical-virtual** (*Físico-virtual*): the real robot. The 3D view shows the position
    FluidNC reports (`MPos`); it never predicts or invents positions.
  - **Simulation only** (*Solo virtual*): a simulated FluidNC inside the app (`VirtualFluidNC`)
    that answers like the firmware (states, `ok`/`error:`, alarms, homing, reports). It opens no
    ports. You can pick the simulated board and run at ×1 / ×10 speed.
- **Go to · Points · trace** (*Ir a · Puntos*): move to a point or through a list of points, at
  F200 and within the board's travel limits.
- **CAM (image → G-code):** vector mode (contours with sub-pixel smoothing) and raster mode
  (grayscale, power per dot). 2D/3D preview.
- **Explore** (*Explorar*): in Simulation only, the arm is shown taken apart by part groups.
- **Robot profiles in JSON:** geometry, limits and home position are not hard-coded.

| Go to · Points · trace | Explore |
|:---:|:---:|
| <img src="../docs/images/app/go-to-trace.png" alt="Go to with trace" width="400"> | <img src="../docs/images/app/explore.png" alt="Explore view" width="400"> |
| **Simulation only** | **CAM** |
| <img src="../docs/images/app/simulation-only.png" alt="Simulation only mode" width="400"> | <img src="../docs/images/app/cam.png" alt="CAM tab" width="400"> |

### Kinematics

The firmware runs in Cartesian mode with direct (forward) kinematics: each G-code axis moves one
joint. The app computes the inverse kinematics.

| G-code axis | Joint | Unit | Range | Home |
|---|---|---|---|---|
| `X` | Shoulder (J1) | degrees | 0 to 171 | 171 |
| `Y` | Elbow (J2) | degrees | 0 to 291 | 291 |
| `Z` | Laser height | mm | 0 to 170 | 170 |

Links: L1 = 228 mm (shoulder → elbow), L2 = 136.5 mm (elbow → laser).

The arm used for testing is the SCARA design by
[How To Mechatronics](https://howtomechatronics.com/projects/scara-robot-how-to-build-your-own-arduino-based-robot/).
See the [main README](../README.md#-the-mechanical-design).

## Layout

```
scara-control-studio/
  src/
    app/             Robot session; Go to, Points and trace
    cam/             Image → contours / raster → G-code
    common/          Shared constants
    communication/   FluidNC protocol, Serial and TCP transport
      virtual/       Simulated FluidNC (Simulation only)
    control/         Safety, trajectories, jog
    execution/       G-code streaming, calibration
    gui/             Main window, panels and sections
    motion/          Robot spec and trajectory planner
    profiles/        JSON profile loading
    robot/           FluidBackend (same for the robot and the simulator)
    simulation/      Forward/inverse kinematics and 3D view
  tests/             QtTest tests
  config/
    profiles/        Robot profile (scara_custom_v1.json)
    fluidnc/         Copy of the official firmware/config_pcb_1cara.yaml
  assets/            Examples and parts.json (arm STL meshes not included, see below)
```

## Build and test

Requirements: Windows, Visual Studio 2022 (MSVC), Qt 6.10 (Core, Gui, Widgets, SerialPort,
Network, OpenGL, OpenGLWidgets, Test) and CMake ≥ 3.16. The Qt path is set in
`scara-control-studio/CMakeLists.txt` (`CMAKE_PREFIX_PATH`).

```bash
cd scara-control-studio
cmake -B build -S . -G "Visual Studio 17 2022"
cmake --build build --config Release
cd build && ctest -C Release --output-on-failure
```

**Arm 3D models:** the STL meshes of the arm are **not included** in this repository (they belong to
How To Mechatronics). Without them the app still builds and runs, with a simplified 3D view, and the
tests that need them are skipped. See
[`assets/models/scara/parts/README.md`](scara-control-studio/assets/models/scara/parts/README.md)
for how to get them.

If the firmware folder (`../firmware`, next to `software`) exists, some tests compare the alarms and the
copies in `config/fluidnc/` against the firmware; without it those comparisons are skipped.

### Screenshots from the command line

The app can save a screenshot of its window and close, which is how the images in this README were
made (options are in Spanish):

```bash
SCARAControlApp.exe --size 1600x900 --seccion virtual --pestana CAM --captura cam.png
SCARAControlApp.exe --size 1600x900 --seccion virtual --demo explorar-general-100 --captura explore.png
```

## What's missing

### Before using the physical robot

Homing and machining jobs have been run on the real arm with the `SCARA_LASER_1cara` board and
`firmware/config_pcb_1cara.yaml`. On a new build, check this first:

1. **Steps per degree** (`steps_per_mm`): X 177.78 and Y 142.22 are calculated for 1/16
   microstepping; send a known jog (e.g. 10°) and measure. Z is 400 (T8 screw).
2. **Direction of each axis:** J1+, J2+ and Z+ must go towards their homing switch. If one is
   reversed, add or remove `:low` on its `direction_pin`.
3. **E-stop polarity** (`estop_pin`): released, `E` must not appear in `|Pn:`; pressed, it must, with
   ALARM:13.
4. **Sign of θ2:** the offset between the math angle and the physical angle is applied, but the
   elbow sign has not been checked in a non-extended pose.
5. **Slow test with a hand on the E-stop:** small jog, homing, "Go to" and a job with the laser off,
   in that order.

In *Physical-virtual* the **"Láser conectado"** checkbox starts unchecked: jobs are sent without any
laser command, so only the motors move. Check it only with the laser installed.

### Jobs that stall

Some jobs stall part-way on the real arm. The cause has **not been confirmed on the hardware**; this
is what the code shows:

- **Overflowing the ESP32 receive buffer is unlikely.** The app never has more than 127 bytes
  waiting for an answer, and the firmware can hold more than that.
- **Short stops in raster jobs with the laser on (found in the code).** Each power change is sent as
  a separate `M4 S…` line. FluidNC empties its motion queue before running it, so the arm brakes at
  every change of tone. *Proposed fix:* send the power inside the move (`G1 X… Y… F… S…`).
- **Permanent stall if an `ok` is lost (possible).** The app waits for every `ok` with no timeout.
  Each lost one takes space from the 127 bytes until nothing else is sent, and no error is shown.
  *Proposed fix:* detect that FluidNC is `Idle` with lines still unanswered, then stop the job and
  report it. Lines must not be resent blindly: the arm could repeat a move.

To tell them apart, look at the state FluidNC reports when it stalls:

| State | Meaning |
|---|---|
| `Idle`, and the job never ends | Communication: an `ok` or a line was lost |
| `Run`, position changing in jerks | Motion queue running empty (power changes or slow link) |
| `Run`, position changing but the arm still | Motor skipping steps: current, driver temperature or speed |
| `Hold` or `Alarm` | Pause, limit switch or E-stop; the log shows which |

Running the same job over USB instead of WiFi, and with the laser checkbox off, also narrows it down.

### Known limitations

- **Laser sensor:** with the laser enabled, every job starts with `M6 T100`. With `interlock: true`, FluidNC requires the
  INA219 `tool` sensor to detect the laser; otherwise it raises ALARM:17 and no laser job runs on
  the real robot.
- **No encoders:** FluidNC reports the commanded position, not a measured one. If a motor skips
  steps nobody notices; only a new homing restores the reference.
- **Approximate simulator:** it does not replicate FluidNC's planner (lookahead, junctions between
  segments); timings and paths in Simulation only are approximate.
- **3D lag:** about 250 ms, due to the status report interval.
- **Windows only:** the Qt path is hard-coded in `CMakeLists.txt`.

### To do in the code

- SVG vector loading (`src/cam/loaders/design_loader.cpp`).
- Offset toolpath generation (`src/gui/panels/cam_panel.cpp`).
- `SimulationController`: ToolPath and G-code to trajectory conversion and point-to-point motion
  (`src/simulation/simulation_controller.cpp`).

## Safety

This project moves a motorized arm with a real laser: wear laser safety glasses rated for the laser,
never leave it on unattended and keep the E-stop within reach.
