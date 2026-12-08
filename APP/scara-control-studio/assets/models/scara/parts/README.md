# Arm 3D models (STL) — not included

The app shows the arm in 3D using **79 STL meshes**, one per part. They come from the SCARA robot
designed by **Dejan at [How To Mechatronics](https://howtomechatronics.com/projects/scara-robot-how-to-build-your-own-arduino-based-robot/)**,
and they are **not distributed in this repository** out of respect for the author's rights.

Only `parts.json` is here: it lists every part (file name, group, joint, description and how it
moves). The STL files listed in it go in this same folder.

## Without the STL files

The app builds and runs normally:

- The 3D view draws the arm as a simplified line model (links and joints) instead of the full
  model.
- The **Explore** (*Explorar*) view has no parts to show.
- The tests that need the meshes are skipped with a message pointing here; all other tests run.

## Getting the STL files

### Project team

Unzip `piezas_app.zip` (from the team's shared CAD folder, `SolidWorks/exportaciones-app/`) into
this folder, so the `.stl` files sit next to `parts.json`. Then re-run CMake: the meshes are
embedded in the app at build time.

```bash
cd APP/scara-control-studio
# unzip piezas_app.zip into assets/models/scara/parts/
cmake -B build -S . -G "Visual Studio 17 2022"
cmake --build build --config Release
```

### Everyone else

1. Get the 3D model of the arm from the original source:
   [How To Mechatronics – SCARA robot](https://howtomechatronics.com/projects/scara-robot-how-to-build-your-own-arduino-based-robot/)
   (the article links to the 3D model and STL files).
2. Export **each part of the assembly** as a **binary STL in millimetres**, keeping the assembly
   coordinates (the drawing pose: arm extended along +X, Z up, origin on the J1 axis). Don't
   move parts to the origin.
3. Name each file as in the `file` field of `parts.json`, for example `base_base_1.stl` or
   `arm1_arm_1_1.stl`, and put them all in this folder.
4. Re-run CMake and build.

Our version of the arm has a few adaptations (laser instead of gripper, 3 axes), so some parts
may not match the original model exactly. The app loads whatever meshes it finds and reports any
missing file in its log.
