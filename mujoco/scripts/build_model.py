#!/usr/bin/env python3
"""Build an articulated, visual-plus-collision HACKberry right-hand MJCF.

The four long fingers use a two-hinge approximation of the real closed-linkage
mechanism. Pivots are derived from matching cylindrical features in the STEP
assembly. The thumb uses one hinge. This is a useful control/contact model, not
an exact reconstruction of the mechanical four-bar linkages.
"""

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MESH_DIR = ROOT / "meshes"
OUTPUT = ROOT / "model" / "hackberry_right.xml"


def vec(values):
    return " ".join(f"{value:.9f}" for value in values)


def subtract(first, second):
    return [a - b for a, b in zip(first, second)]


def main():
    manifest = json.loads((MESH_DIR / "link_manifest_right.json").read_text())
    links = manifest["links"]

    mesh_assets = []
    for index, name in enumerate(links):
        mesh_assets.append(
            f'    <mesh name="mesh_{index}" file="{links[name]["file"]}"/>'
        )
    mesh_ids = {name: index for index, name in enumerate(links)}

    def visuals(names):
        geoms = []
        for name in names:
            origin = links[name]["origin_translation_m"]
            geoms.append(
                f'      <geom name="{name.replace("/", "_")}_visual" '
                f'class="visual" mesh="mesh_{mesh_ids[name]}" pos="{vec(origin)}"/>'
            )
        return geoms

    # Static geometry lives in one world-fixed body. Child finger positions are
    # therefore expressed directly in the original STEP assembly frame.
    static_geoms = visuals(["right/socket", "right/wrist", "right/palm"])

    finger_groups = {
        "index": {
            "base": [
                "right/index/r-i-02", "right/index/r-i-04",
                "right/index/r-i-05", "right/index/r-i-06",
                "right/index/r-i-07",
            ],
            "distal": [
                "right/index/r-i-01", "right/index/r-i-03",
                "right/index/r-i-other1",
            ],
            # Mean of the two proximal CAD pivots; distal pivot on R-I-02/04.
            "base_pivot": [0.02775, -0.094295, 0.0041145],
            "distal_pivot": [0.02775, -0.117300, 0.001100],
            "radius": 0.006,
        },
    }
    for finger in range(1, 4):
        prefix = f"right/other_{finger}"
        first = links[f"{prefix}/r-o-other1"]["origin_translation_m"]
        finger_groups[f"other_{finger}"] = {
            "base": [
                f"{prefix}/r-o-02", f"{prefix}/r-o-03",
                f"{prefix}/r-o-04", f"{prefix}/r-o-05",
            ],
            "distal": [f"{prefix}/r-o-01", f"{prefix}/r-o-other1"],
            "base_pivot": [first[0], -0.0925915, 0.003862],
            "distal_pivot": [first[0], -0.127507, 0.003876],
            "radius": 0.0055,
        }

    finger_bodies = []
    actuators = []
    joint_names = []

    for finger_name, group in finger_groups.items():
        base = group["base_pivot"]
        distal = group["distal_pivot"]
        child_offset = subtract(distal, base)
        distal_tip_y = min(
            links[name]["origin_translation_m"][1] + links[name]["bounds_min_m"][1]
            for name in group["distal"]
        ) + 0.004
        distal_tip = [distal[0], distal_tip_y, distal[2]]
        tip_offset = subtract(distal_tip, distal)
        mcp = f"{finger_name}_mcp"
        pip = f"{finger_name}_pip"
        joint_names.extend((mcp, pip))

        # Geom positions for visual meshes must be relative to their body frame.
        base_visuals = []
        for name in group["base"]:
            relative_origin = subtract(links[name]["origin_translation_m"], base)
            base_visuals.append(
                f'        <geom name="{name.replace("/", "_")}_visual" '
                f'class="visual" mesh="mesh_{mesh_ids[name]}" '
                f'pos="{vec(relative_origin)}"/>'
            )
        distal_visuals = []
        for name in group["distal"]:
            relative_origin = subtract(links[name]["origin_translation_m"], distal)
            distal_visuals.append(
                f'        <geom name="{name.replace("/", "_")}_visual" '
                f'class="visual" mesh="mesh_{mesh_ids[name]}" '
                f'pos="{vec(relative_origin)}"/>'
            )

        radius = group["radius"]
        body = f"""
    <body name="{finger_name}_proximal" pos="{vec(base)}">
      <joint name="{mcp}" class="finger_hinge" range="0 1.35"/>
{chr(10).join(base_visuals)}
      <geom name="{finger_name}_proximal_collision" class="collision"
            type="capsule" fromto="0 0 0 {vec(child_offset)}"
            size="{radius}" mass="0.006"/>
      <body name="{finger_name}_distal" pos="{vec(child_offset)}">
        <joint name="{pip}" class="finger_hinge" range="0 1.55"/>
{chr(10).join(distal_visuals)}
        <geom name="{finger_name}_distal_collision" class="collision"
              type="capsule" fromto="0 0 0 {vec(tip_offset)}"
              size="{radius * 1.05:.6f}" mass="0.004"/>
      </body>
    </body>"""
        finger_bodies.append(body)
        actuators.extend(
            (
                f'    <position name="{finger_name}_servo" joint="{mcp}" '
                f'class="servo" ctrlrange="0 1.35"/>',
                f'    <position name="{finger_name}_linkage_follower" joint="{pip}" '
                f'class="servo" ctrlrange="0 1.55"/>',
            )
        )

    thumb_names = [name for name in links if name.startswith("right/thumb/")]
    thumb_pivot = [0.0292, -0.034219, -0.042298]
    thumb_visuals = []
    for name in thumb_names:
        relative_origin = subtract(links[name]["origin_translation_m"], thumb_pivot)
        thumb_visuals.append(
            f'      <geom name="{name.replace("/", "_")}_visual" '
            f'class="visual" mesh="mesh_{mesh_ids[name]}" '
            f'pos="{vec(relative_origin)}"/>'
        )
    joint_names.append("thumb_cmc")
    actuators.append(
        '    <position name="thumb_servo" joint="thumb_cmc" '
        'class="servo" ctrlrange="-1.0 0"/>'
    )

    xml = f"""<mujoco model="hackberry_right">
  <compiler angle="radian" meshdir="../meshes" autolimits="true"/>
  <option timestep="0.001" gravity="0 0 -9.81" iterations="100"/>
  <size njmax="2000" nconmax="500"/>
  <statistic meansize="0.03"/>

  <default>
    <joint type="hinge" axis="1 0 0" damping="0.001" armature="0.00001"/>
    <position kp="1.0"/>
    <geom contype="0" conaffinity="0" group="2" rgba="0.75 0.78 0.82 1"/>
    <default class="visual">
      <geom type="mesh" contype="0" conaffinity="0" group="2"/>
    </default>
    <default class="collision">
      <geom contype="1" conaffinity="1" group="3"
            friction="0.9 0.02 0.002" solref="0.008 1" solimp="0.9 0.95 0.002"/>
    </default>
    <default class="finger_hinge">
      <joint limited="true"/>
    </default>
    <default class="servo">
      <position forcerange="-0.25 0.25"/>
    </default>
  </default>

  <visual>
    <global azimuth="135" elevation="-25" offwidth="1280" offheight="960"/>
    <rgba haze="0.12 0.14 0.17 1"/>
  </visual>

  <asset>
    <texture type="skybox" builtin="gradient" rgb1="0.12 0.14 0.17"
             rgb2="0.03 0.04 0.06" width="256" height="256"/>
    <material name="ground" rgba="0.18 0.20 0.24 1"/>
{chr(10).join(mesh_assets)}
  </asset>

  <worldbody>
    <light directional="true" pos="0 -0.3 0.4" dir="0 0.3 -1"
           diffuse="0.8 0.8 0.8" specular="0.2 0.2 0.2"/>
    <camera name="hand" pos="0.23 -0.28 0.20" xyaxes="0.75 0.65 0 -0.2 0.25 0.94"/>
    <geom name="floor" type="plane" size="0.6 0.6 0.02" pos="0 0 -0.20"
          material="ground"/>
    <body name="hackberry_fixed_assembly">
{chr(10).join(static_geoms)}
{chr(10).join(finger_bodies)}
      <body name="thumb" pos="{vec(thumb_pivot)}">
        <joint name="thumb_cmc" class="finger_hinge" range="-1.0 0"/>
{chr(10).join(thumb_visuals)}
        <geom name="thumb_collision" class="collision" type="capsule"
              fromto="0 0 0 -0.001 -0.043 -0.035" size="0.010" mass="0.012"/>
      </body>
    </body>
  </worldbody>

  <actuator>
{chr(10).join(actuators)}
  </actuator>
</mujoco>
"""
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(xml)
    print(f"Wrote {OUTPUT}")
    print(f"Meshes: {len(mesh_assets)}; joints: {len(joint_names)}; actuators: {len(actuators)}")


if __name__ == "__main__":
    main()
