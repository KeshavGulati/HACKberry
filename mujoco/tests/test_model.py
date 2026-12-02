import sys
import unittest
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

from hackberry_controller import HackberryController


class HackberryModelTest(unittest.TestCase):
    def setUp(self):
        self.model = mujoco.MjModel.from_xml_path(str(ROOT / "model" / "hackberry_right.xml"))
        self.data = mujoco.MjData(self.model)
        self.controller = HackberryController(self.model)
        self.controller.apply(self.data)

    def test_expected_model_contents(self):
        self.assertEqual(self.model.nmesh, 35)
        self.assertEqual(self.model.njnt, 9)
        self.assertEqual(self.model.nu, 9)
        self.assertEqual(self.model.nq, 9)

    def test_close_and_reopen(self):
        for target, minimum, maximum in ((100, 1.0, None), (0, None, 0.02)):
            self.controller.set_position(target)
            for _ in range(2000):
                self.controller.advance(self.model.opt.timestep)
                self.controller.apply(self.data)
                mujoco.mj_step(self.model, self.data)
            self.assertTrue(np.isfinite(self.data.qpos).all())
            self.assertTrue(np.isfinite(self.data.qvel).all())
            if minimum is not None:
                self.assertGreater(self.data.qpos[self.model.joint("index_mcp").id], minimum)
                self.assertGreater(self.data.qpos[self.model.joint("index_pip").id], 1.2)
            if maximum is not None:
                for index in range(self.model.nq):
                    self.assertLess(abs(self.data.qpos[index]), maximum)

    def test_other_finger_lock_preserves_commands(self):
        for actuator in self.controller.others:
            self.data.ctrl[actuator] = 0.4
        self.controller.toggle_other_lock(self.data)
        locked = self.data.ctrl[self.controller.others].copy()
        self.controller.set_position(100)
        self.controller.advance(0.1)
        self.controller.apply(self.data)
        np.testing.assert_array_equal(self.data.ctrl[self.controller.others], locked)
        self.assertGreater(self.data.ctrl[self.controller.index[0]], 0.0)


if __name__ == "__main__":
    unittest.main()
