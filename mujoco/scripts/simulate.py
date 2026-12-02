#!/usr/bin/env python3
"""Interactive articulated HACKberry simulation."""

import argparse
import time
from pathlib import Path

import mujoco
import mujoco.viewer

from hackberry_controller import HackberryController

HELP = """
HACKberry controls
------------------
Space : toggle fully open / closed
O     : open index and grouped fingers
C     : close index and grouped fingers
Up    : increase closing command by 10
Down  : decrease closing command by 10
T     : toggle thumb open / closed
L     : lock / unlock the three grouped fingers
R     : reset simulation
Esc   : close viewer
"""


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--headless", action="store_true", help="Run a short validation without a viewer")
    parser.add_argument("--seconds", type=float, default=3.0)
    args = parser.parse_args()

    model_path = Path(__file__).resolve().parents[1] / "model" / "hackberry_right.xml"
    model = mujoco.MjModel.from_xml_path(str(model_path))
    data = mujoco.MjData(model)
    controller = HackberryController(model)
    controller.apply(data)

    if args.headless:
        controller.set_position(100)
        controller.toggle_thumb()
        steps = int(args.seconds / model.opt.timestep)
        for _ in range(steps):
            controller.advance(model.opt.timestep)
            controller.apply(data)
            mujoco.mj_step(model, data)
        names = [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, index)
                 for index in range(model.njnt)]
        print(f"Completed {steps} steps at {model.opt.timestep}s timestep")
        print("Joint positions:", dict(zip(names, data.qpos)))
        print("Warnings:", {index: int(data.warning[index].number)
                             for index in range(len(data.warning))
                             if data.warning[index].number})
        return

    print(HELP)

    def key_callback(keycode):
        if keycode == ord(" "):
            controller.set_position(0 if controller.requested_position > 50 else 100)
        elif keycode == ord("O"):
            controller.set_position(0)
        elif keycode == ord("C"):
            controller.set_position(100)
        elif keycode == 265:  # Up arrow in GLFW
            controller.nudge(10)
        elif keycode == 264:  # Down arrow in GLFW
            controller.nudge(-10)
        elif keycode == ord("T"):
            controller.toggle_thumb()
        elif keycode == ord("L"):
            controller.toggle_other_lock(data)
        elif keycode == ord("R"):
            mujoco.mj_resetData(model, data)
            controller.reset()
        controller.apply(data)

    with mujoco.viewer.launch_passive(model, data, key_callback=key_callback) as viewer:
        viewer.cam.lookat[:] = [0.0, -0.08, -0.02]
        viewer.cam.distance = 0.43
        viewer.cam.azimuth = 135
        viewer.cam.elevation = -25
        previous = time.perf_counter()
        while viewer.is_running():
            now = time.perf_counter()
            controller.advance(now - previous)
            previous = now
            controller.apply(data)
            mujoco.mj_step(model, data)
            viewer.sync()
            remaining = model.opt.timestep - (time.perf_counter() - now)
            if remaining > 0:
                time.sleep(remaining)


if __name__ == "__main__":
    main()
