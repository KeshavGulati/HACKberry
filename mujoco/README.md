# HACKberry MuJoCo assets

## Quick start

Activate the system-Python environment from the workspace root:

```bash
source mujoco/venv-system/bin/activate
```

Use `venv-system` for the viewer and simulation. It avoids Wayland/OpenGL library conflicts caused by the older Linuxbrew Python 3.14 environment in `venv`.

Run the articulated right-hand simulation:

```bash
python mujoco/scripts/simulate.py
```

Viewer controls:

| Key | Action |
| --- | --- |
| `Space` | Toggle fully open and closed |
| `O` / `C` | Open / close the four long fingers |
| `Up` / `Down` | Adjust the closing command by 10% |
| `T` | Toggle the thumb |
| `L` | Lock / unlock the three grouped fingers at their current commands |
| `R` | Reset the simulation |

Run the automated grasp demonstration:

```bash
python mujoco/scripts/grasp_demo.py
```

The demo closes the hand around a **36 mm, 5 g box**, disables and retracts its support, and checks the unsupported grasp for two seconds. Success requires continuing hand/object contact, less than 10 mm of slip during the hold, and no fall. The current calibrated scene retains three contacts and slips approximately 5 mm. For a terminal-only regression test:

```bash
python mujoco/scripts/grasp_demo.py --headless
```

Change the object's body position, geometry, mass, and friction in `model/hackberry_grasp.xml`. If you move the object, also move `object_support` so its top initially supports the object's lowest point. Object size and placement matter: a heavier or differently shaped object may need different closure targets, fingertip friction, collision geometry, or thumb kinematics.

To inspect either complete hand without joints, run:

```bash
python mujoco/scripts/show_assembly.py --side right
python mujoco/scripts/show_assembly.py --side left
```

## Articulated model

`model/hackberry_right.xml` contains:

- All 35 right-hand visual meshes in their original STEP assembly poses
- Nine hinge degrees of freedom: two for each long finger and one for the thumb
- Nine position actuators organised into the firmware's three logical commands: index, grouped other fingers, and thumb
- Simplified capsule collision geometry and fingertip friction
- Estimated moving-link masses: 6 g proximal, 4 g distal, and 12 g thumb
- Servo force limits, joint damping, joint limits, and a fixed palm/forearm

The real HACKberry fingers use closed mechanical linkages. This model deliberately uses a **two-hinge approximation per long finger**, and the thumb uses one hinge. Pivot positions come from matching cylindrical CAD features; paired proximal pivots are averaged for the simplified joints. Consequently, this is suitable for initial control and contact experiments, but not for validating exact linkage forces or mechanical tolerances. An articulated left-hand model has not been generated yet.

Rebuild the XML after changing its generator:

```bash
python mujoco/scripts/build_model.py
```

Run the automated model tests and mesh validation:

```bash
python -m unittest discover -s mujoco/tests -v
python mujoco/scripts/validate_meshes.py
```

## Extracted rigid-link meshes

`meshes/` contains **70 binary STL meshes** extracted from the complete HACKberry STEP assemblies: 35 for the right hand and 35 for the left.

| Mesh group | Count per hand | Treatment |
| --- | ---: | --- |
| `socket` | 1 | All printed socket parts combined into one fixed mesh |
| `wrist` | 1 | All printed wrist parts combined into one fixed mesh |
| `palm` | 1 | All printed palm/hand-frame parts combined into one fixed mesh |
| `index` | 8 | One mesh per index-finger CAD component |
| `other_1`, `other_2`, `other_3` | 18 | Six separate component meshes for each repeated finger |
| `thumb` | 6 | One mesh per thumb CAD component |

The repeated-finger numbers `other_1` through `other_3` preserve the STEP occurrence order. They are **not** guaranteed to mean middle, ring, and little finger in that order.

Screws, bearings, electronics, batteries, and servo hardware were excluded. These are visual rigid-component meshes, not automatically inferred joint or collision models. Parts that are rigidly fastened within a finger can be welded into the same MuJoCo body later after the mechanism has been mapped.

## Coordinate convention

- Source STEP units: millimetres
- Exported STL units: **metres**
- MuJoCo mesh scale: use the default `1 1 1`; do **not** apply another `0.001` scale
- Mesh orientation: unchanged from the STEP assembly
- Mesh origin: centre of the link's assembly-axis-aligned bounding box

Each manifest records the transform required to reconstruct the original assembly:

- `meshes/link_manifest_right.json`
- `meshes/link_manifest_left.json`

For example, for link `right/index/r-i-01`:

```xml
<body name="right_index_r_i_01" pos="0.02774987 -0.13677765 0.00205888">
  <geom type="mesh" mesh="right_index_r_i_01"/>
</body>
```

The asset would be declared as:

```xml
<asset>
  <mesh name="right_index_r_i_01" file="right__index__r-i-01.stl"/>
</asset>
```

The exact full-precision position is available in the manifest. The body origins are currently bounding-box centres, **not measured joint pivots**. When adding hinge joints, move each body origin to its measured pivot and apply the corresponding translation to its mesh geometry.

## Validation and previews

All 70 meshes were loaded successfully by MuJoCo's mesh compiler. Their reconstructed assembly positions were also checked visually.

- `preview_right.png`
- `preview_left.png`

Re-run validation with:

```bash
mujoco/venv-system/bin/python mujoco/scripts/validate_meshes.py --preview
```

## Re-extraction

The extraction script uses OpenCascade through `cadquery-ocp` in the original CAD environment. Those optional extraction dependencies can be reinstalled with `mujoco/venv/bin/pip install cadquery-ocp vtk`; they are not needed to run the simulation. From the workspace root:

```bash
LD_LIBRARY_PATH="$PWD/mujoco/sysroot/usr/lib/x86_64-linux-gnu" \
  mujoco/venv/bin/python mujoco/scripts/extract_rigid_links.py \
  HACKberry/HACKberry_3Dmodel/STEP/HACKberry_R.stp \
  mujoco/meshes

LD_LIBRARY_PATH="$PWD/mujoco/sysroot/usr/lib/x86_64-linux-gnu" \
  mujoco/venv/bin/python mujoco/scripts/extract_rigid_links.py \
  HACKberry/HACKberry_3Dmodel/STEP/HACKberry_L.stp \
  mujoco/meshes
```

The default tessellation tolerances are 0.15 mm linear deflection and 0.35 radians angular deflection. The source STEP SHA-256 hashes and exact tessellation settings are stored in the manifests.

## Source and licensing

Source geometry:

- `HACKberry/HACKberry_3Dmodel/STEP/HACKberry_R.stp`
- `HACKberry/HACKberry_3Dmodel/STEP/HACKberry_L.stp`

The original HACKberry 3D data is attributed to **exiii** and listed in the upstream repository under **Creative Commons BY-NC-SA 4.0**. Preserve attribution and the applicable non-commercial/share-alike terms when distributing these derived meshes.
