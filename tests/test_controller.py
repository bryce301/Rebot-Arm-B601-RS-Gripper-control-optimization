import unittest
from math import radians

from rs00_gripper_mpc.controller import GripperMPC
from rs00_gripper_mpc.tracking import DRIVE


class TeleopTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.ctl = GripperMPC(clock=lambda: self.now)

    def test_feedback_delay_is_compensated(self):
        self.assertAlmostEqual(self.ctl.update(radians(230), radians(100), 0.0, 0.0), DRIVE)
        self.now = 0.0055
        # The same feedback, now 5.5 ms old, during which the first command has acted.
        self.ctl.update(radians(230), radians(100), 0.0, 0.0)
        q, v = self.ctl.model.step(radians(100), 0.0, DRIVE, 0.0055)
        self.assertAlmostEqual(radians(self.ctl.info["state_deg"]), q)
        self.assertAlmostEqual(radians(self.ctl.info["state_deg_s"]), v)
        self.assertAlmostEqual(self.ctl.info["feedback_delay_ms"], 5.5)
        # Fresh feedback already contains the effect of earlier commands.
        self.ctl.update(radians(230), radians(101), 1.0, self.now)
        self.assertAlmostEqual(self.ctl.info["state_deg"], 101)

    def blocked(self, ctl, target, position, seconds):
        """Hold the gripper still at position while the leader asks for target."""
        modes = []
        for _ in range(round(seconds / 0.005)):
            self.now += 0.005
            torque = ctl.update(radians(target), radians(position), 0.0, self.now - 0.003)
            modes.append(ctl.info["mode"])
        return torque, modes

    def test_stall_becomes_gentle_hold_until_leader_opens(self):
        torque, modes = self.blocked(self.ctl, 0, 150, 0.2)
        self.assertEqual(modes[0], "mpc")
        self.assertEqual(modes[-1], "grip")
        self.assertLess(modes.index("grip") * 5, 80)
        self.assertAlmostEqual(torque, -0.2)
        self.assertAlmostEqual(self.ctl.info["contact_deg"], 150)
        # Still closed past the object: keep holding. Opened past it: track again.
        self.assertEqual(self.blocked(self.ctl, 149, 150, 0.1)[1][-1], "grip")
        torque, modes = self.blocked(self.ctl, 160, 150, 0.02)
        self.assertEqual(modes[-1], "mpc")
        self.assertGreater(torque, 1)

    def test_detection_can_be_disabled(self):
        ctl = GripperMPC(grip=None, clock=lambda: self.now)
        torque, modes = self.blocked(ctl, 0, 150, 0.3)
        self.assertEqual(set(modes), {"mpc"})
        self.assertAlmostEqual(torque, -DRIVE)

    def test_resting_near_target_is_not_contact(self):
        _, modes = self.blocked(self.ctl, 148, 150, 0.3)
        self.assertNotIn("grip", modes)

    def test_invalid_input(self):
        with self.assertRaises(ValueError):
            self.ctl.update(float("nan"), 1.0, 0.0, 0.0)


if __name__ == "__main__":
    unittest.main()
