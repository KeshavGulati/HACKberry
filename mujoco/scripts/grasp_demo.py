#!/usr/bin/env python3
"""Close HACKberry around a lightweight box, retract its support, and test the hold."""

import argparse
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

from hackberry_controller import HackberryController


def object_contacts(model, data):
    object_geom = model.geom("grasp_object_collision").id
    support_geom = model.geom("object_support_collision").id
    floor_geom = model.geom("floor").id
    count = 0
    for index in range(data.ncon):
        contact = data.contact[index]
        if object_geom not in (contact.geom1, contact.geom2):
            continue
        other = contact.geom2 if contact.geom1 == object_geom else contact.geom1
        if other not in (support_geom, floor_geom):
            count += 1
    return count


def run_grasp(model, data, controller, viewer=None):
    support_initial = data.mocap_pos[model.body("object_support").mocapid].copy()
    initial_object_position = data.xpos[model.body("grasp_object").id].copy()
    stages = (
        (0.5, "Settling object on support"),
        (1.0, "Closing hand"),
        (0.5, "Retracting support"),
        (2.0, "Testing unsupported grasp"),
    )

    unsupported_start_position = None
    for duration, label in stages:
        print(label, flush=True)
        if label == "Testing unsupported grasp":
            unsupported_start_position = data.xpos[model.body("grasp_object").id].copy()
        steps = int(duration / model.opt.timestep)
        if label == "Closing hand":
            controller.set_position(100)
            if controller.is_thumb_open:
                controller.toggle_thumb()
        if label == "Retracting support":
            # Disable support contacts before moving it so its downward motion
            # cannot artificially drag the object out of the grasp.
            model.geom_contype[model.geom("object_support_collision").id] = 0
            model.geom_conaffinity[model.geom("object_support_collision").id] = 0
        for step in range(steps):
            if label == "Retracting support":
                fraction = (step + 1) / steps
                data.mocap_pos[model.body("object_support").mocapid] = (
                    support_initial + [0.0, 0.0, -0.12 * fraction]
                )
            controller.advance(model.opt.timestep)
            controller.apply(data)
            mujoco.mj_step(model, data)
            if viewer is not None:
                viewer.sync()
                time.sleep(model.opt.timestep)

    object_position = data.xpos[model.body("grasp_object").id]
    acquisition_displacement = float(np.linalg.norm(object_position - initial_object_position))
    unsupported_slip = float(np.linalg.norm(object_position - unsupported_start_position))
    contacts = object_contacts(model, data)
    passed = unsupported_slip < 0.01 and object_position[2] > -0.10 and contacts > 0
    print(f"Total acquisition displacement: {acquisition_displacement * 1000:.1f} mm")
    print(f"Slip during unsupported hold: {unsupported_slip * 1000:.1f} mm")
    print(f"Object height: {object_position[2]:.4f} m")
    print(f"Hand/object contacts: {contacts}")
    print(f"Grasp result: {'PASS' if passed else 'FAIL'}")
    return passed


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--headless", action="store_true")
    args = parser.parse_args()

    model_path = Path(__file__).resolve().parents[1] / "model" / "hackberry_grasp.xml"
    model = mujoco.MjModel.from_xml_path(str(model_path))
    data = mujoco.MjData(model)
    controller = HackberryController(model)
    controller.apply(data)
    mujoco.mj_forward(model, data)

    if args.headless:
        raise SystemExit(0 if run_grasp(model, data, controller) else 1)

    print("The demo closes the hand, retracts the support, and checks the hold.")
    print("Close the viewer to exit after the result is printed.")
    with mujoco.viewer.launch_passive(model, data) as viewer:
        viewer.cam.lookat[:] = [0.005, -0.125, -0.025]
        viewer.cam.distance = 0.28
        viewer.cam.azimuth = 135
        viewer.cam.elevation = -20
        run_grasp(model, data, controller, viewer)
        while viewer.is_running():
            mujoco.mj_step(model, data)
            viewer.sync()
            time.sleep(model.opt.timestep)


if __name__ == "__main__":
    main()
