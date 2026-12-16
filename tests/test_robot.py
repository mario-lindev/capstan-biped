"""Contact simulation tests. Skipped when the `sim` extra is not installed."""
import unittest

try:
    import numpy as np
    from capstan_biped import design as d, gait
    from capstan_biped.robot import Robot, leg_ik
except ImportError:
    gait = None


@unittest.skipIf(gait is None, "needs mujoco and numpy")
class RobotTests(unittest.TestCase):
    def test_model_mass_matches_budget(self):
        self.assertAlmostEqual(Robot("planar").mass, d.total_mass(6), places=3)

    def test_leg_ik_puts_the_foot_flat_where_asked(self):
        robot = Robot("planar")
        robot.set_pose([0, 0.45, 0.1], np.concatenate([leg_ik(0.05, -0.39, 0.1), leg_ik(-0.08, -0.35, 0.1)]))
        for body, (x, z) in zip(robot.feet, ((0.05, -0.39), (-0.08, -0.35))):
            self.assertTrue(np.allclose(robot.data.xpos[body][[0, 2]], (x, 0.45 + z), atol=1e-6))
            self.assertAlmostEqual(robot.data.xmat[body][8], 1, places=9)      # sole is level
        with self.assertRaises(ValueError): leg_ik(0, -0.5)

    def test_standing_carries_its_weight(self):
        log, result, _ = gait.run_stand(seconds=2.5)
        self.assertFalse(result["fell"])
        self.assertAlmostEqual(log.rows[-1]["force"].sum(), d.total_mass(6) * d.G, delta=1)

    def test_walk_reaches_the_planned_spot(self):
        log, result, plan = gait.run_walk(gait.Walk(steps=4))
        self.assertFalse(result["fell"])
        self.assertAlmostEqual(result["distance_m"], plan.steps_end[0], delta=0.02)
        self.assertGreater(log.column("slack").min(), 0)        # both spans stay taut

    def test_hop_leaves_the_ground(self):
        _, result = gait.run_leg("hop", hops=2)
        self.assertGreater(min(result["hop_heights_m"]), 0.015)

if __name__ == "__main__": unittest.main()
