import math
import unittest
from capstan_biped.model import Joint, Transmission
from capstan_biped.sim import simulate

class ModelTests(unittest.TestCase):
    def test_ratio_and_torque(self):
        tx = Transmission()
        self.assertAlmostEqual(tx.ratio, 8)
        self.assertAlmostEqual(tx.motor_to_joint_torque(1), 6.8)
        self.assertGreater(tx.torque_limit_nm, 0)
        self.assertLessEqual(tx.torque_limit_nm, 2 * tx.pretension_n * tx.joint_radius_m)
    def test_anchoring_moves_the_limit_off_the_rope(self):
        motor = Transmission().motor_to_joint_torque(Joint().motor_limit_nm)
        self.assertLess(Transmission().torque_limit_nm, motor)
        self.assertGreater(Transmission(anchored=True).torque_limit_nm, motor)
    def test_working_tension_caps_torque(self):
        tx = Transmission(anchored=True, pretension_n=400)
        self.assertAlmostEqual(tx.torque_limit_nm, 2 * 100 * .08)
    def test_invalid_parameters(self):
        for kwargs in ({"drive_radius_m": 0}, {"efficiency": 1.1}, {"pretension_n": 500}):
            with self.assertRaises(ValueError): Transmission(**kwargs)
        with self.assertRaises(ValueError): Joint(inertia_kg_m2=0)
        with self.assertRaises(ValueError): simulate(dt=0)
    def test_simulation_is_deterministic_and_bounded(self):
        trace = simulate(duration=1)
        self.assertEqual(trace, simulate(duration=1))
        limit = min(Transmission().torque_limit_nm, Transmission().motor_to_joint_torque(Joint().motor_limit_nm))
        self.assertTrue(all(math.isfinite(s.position_rad) and abs(s.applied_torque_nm) <= limit for s in trace))
        self.assertAlmostEqual(trace[-1].time_s, 1)
    def test_zero_reference_remains_at_rest(self):
        self.assertTrue(all(s.position_rad == 0 for s in simulate(duration=.1, amplitude=0)))

if __name__ == "__main__": unittest.main()
