#!/usr/bin/env python3
"""Display either complete HACKberry STEP assembly in the MuJoCo viewer."""

import argparse
import json
from pathlib import Path

import mujoco
import mujoco.viewer


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--side", choices=("right", "left"), default="right")
    args = parser.parse_args()

    mujoco_dir = Path(__file__).resolve().parents[1]
    mesh_dir = mujoco_dir / "meshes"
    manifest = json.loads((mesh_dir / f"link_manifest_{args.side}.json").read_text())

    assets = []
    bodies = []
    for index, (link_name, link) in enumerate(manifest["links"].items()):
        mesh_name = f"mesh_{index}"
        body_name = link_name.replace("/", "_")
        position = " ".join(str(value) for value in link["origin_translation_m"])
        assets.append(f'<mesh name="{mesh_name}" file="{link["file"]}"/>')
        bodies.append(
            f'<body name="{body_name}" pos="{position}">'
            f'<geom type="mesh" mesh="{mesh_name}" contype="0" conaffinity="0"/>'
            "</body>"
        )

    xml = f"""
    <mujoco model="hackberry_{args.side}_assembly">
      <compiler meshdir="{mesh_dir.resolve()}"/>
      <option gravity="0 0 0"/>
      <statistic meansize="0.03"/>
      <visual><global azimuth="135" elevation="-20"/></visual>
      <asset>{''.join(assets)}</asset>
      <worldbody>
        <light directional="true" pos="0 -0.3 0.4" dir="0 0.3 -1"/>
        {''.join(bodies)}
      </worldbody>
    </mujoco>
    """
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    mujoco.viewer.launch(model, data)


if __name__ == "__main__":
    main()
