import unittest
from capstan_biped import design as d


class DesignTests(unittest.TestCase):
    def test_mass_budget(self):
        for count in (6, 8):
            items = {i.name: i for i in d.mass_budget(count)}
            self.assertAlmostEqual(items["M8325s motor"].total_kg, count * 0.84)
            self.assertTrue(all(i.each_kg > 0 and i.source in ("published", "cad", "estimate") for i in items.values()))
        with self.assertRaises(ValueError): d.mass_budget(7)

    def test_rope_fits_the_drums(self):
        for spec in d.JOINTS:
            lay = d.rope_layout(spec)
            self.assertLess(lay.drive_width_m, 0.018)          # drum width in cad/build_parts.py
            self.assertLess(lay.fleet_angle_rad, 0.035)        # 2 degrees
        with self.assertRaises(ValueError): d.rope_layout(d.JointSpec("bad", 0, 1, 0.08))

    def test_continuous_current_is_within_the_controller_rating(self):
        worst = d.motor_current(d.DRIVE.motor_to_joint_torque(d.JOINT.motor_limit_nm))
        self.assertLess(worst, d.S1_HEAT_SPREADER_A)

if __name__ == "__main__": unittest.main()
