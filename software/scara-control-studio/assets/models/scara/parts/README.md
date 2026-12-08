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

The meshes are in `piezas_app.zip`, which is **not in this repository** (it contains the same
STL files). It is shared privately within the team: ask a team member for it.

Unzip it into this folder, so the `.stl` files sit next to `parts.json`. Then re-run CMake: the
meshes are embedded in the app at build time.

```bash
cd software/scara-control-studio
# unzip piezas_app.zip into assets/models/scara/parts/
cmake -B build -S . -G "Visual Studio 17 2022"
cmake --build build --config Release
```

### Everyone else

> [!WARNING]
> **The original files do not work as they are.** Even if you buy or download the model from
> How To Mechatronics, it is not ready for the app. The meshes here were made by re-working the
> CAD model by hand: re-orienting the parts on the Z axis and rebuilding the robot as one
> subassembly per moving body. You will have to do the same work.

1. **Get the model** from the original source:
   [How To Mechatronics – SCARA robot](https://howtomechatronics.com/projects/scara-robot-how-to-build-your-own-arduino-based-robot/)
   (the article links to the 3D model and STL files).
2. **Re-orient the parts on the Z axis.** In the app every part is placed in one common frame, the
   *drawing pose*:
   - Z axis pointing up, along the column.
   - Origin on the J1 (shoulder) rotation axis.
   - Arm fully extended along +X.
   - Units in millimetres.

   The parts in the original model are not laid out this way, so each one has to be moved and
   rotated into this frame.
3. **Rebuild the robot as four subassemblies**, one per body that moves as a unit. The app moves
   each subassembly with its own joint, so a part in the wrong subassembly moves the wrong way:

   | Subassembly | Parts | Moves with | `body` in `parts.json` | File prefix |
   |---|:---:|---|---|---|
   | `Sub_Base` | 16 | Nothing (fixed base) | `base` | `base_` |
   | `Sub_Columna_J1` | 29 | J1 rotation | `column` | `column_` |
   | `Sub_Brazo1_Z` | 22 | Z travel (and J1) | `arm1` | `arm1_` |
   | `Sub_Brazo2_J2` | 12 | J2 rotation (and J1, Z) | `arm2` | `arm2_` |

   The `group` field is only for the Explore view; what moves a part is its `body`.
4. **Export each part** of the assembly as a **binary STL in millimetres**, keeping the assembly
   coordinates. Don't move parts back to their own origin.
5. **Name each file** as in the `file` field of `parts.json`, for example `base_base_1.stl` or
   `arm1_arm_1_1.stl`, and put them all in this folder.
6. Re-run CMake and build.

Our version of the arm also has a few changes (laser instead of gripper, 3 axes), so some parts
may not match the original model exactly. The app loads whatever meshes it finds and reports any
missing file in its log.
