import sys
import unittest
from pathlib import Path

import mujoco

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

from grasp_demo import object_contacts, run_grasp
from hackberry_controller import HackberryController


class HackberryGraspTest(unittest.TestCase):
    def test_lightweight_box_remains_held_after_support_retraction(self):
        model = mujoco.MjModel.from_xml_path(str(ROOT / "model" / "hackberry_grasp.xml"))
        data = mujoco.MjData(model)
        controller = HackberryController(model)
        controller.apply(data)
        mujoco.mj_forward(model, data)
        self.assertTrue(run_grasp(model, data, controller))
        self.assertGreater(object_contacts(model, data), 0)
        self.assertGreater(data.xpos[model.body("grasp_object").id, 2], -0.10)


if __name__ == "__main__":
    unittest.main()
