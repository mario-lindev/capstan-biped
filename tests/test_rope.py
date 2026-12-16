import math
import tempfile
import unittest
from pathlib import Path
from capstan_biped import bench
from capstan_biped.design import DRIVE
from capstan_biped.model import Transmission
from capstan_biped.rope import Rope, RopeDrive, simulate_elastic


def settle(drive, motor_nm, pretension=None, seconds=1.5):
    """Hold the joint still, ramp the motor up over a third of the time, then wait."""
    unit, dt = RopeDrive(drive=drive, pretension_n=pretension), 0.0001
    count = int(seconds / dt)
    for i in range(count):
        torque = unit.step(motor_nm * min(1, 3 * i / count), 0.0, 0.0, dt)
    return unit, torque


class RopeTests(unittest.TestCase):
    def test_static_torque_and_stretch_match_theory(self):
        unit, torque = settle(DRIVE, 1.0)
        self.assertAlmostEqual(torque, DRIVE.motor_to_joint_torque(1.0), places=3)
        stiffness = 2 * unit.rope.stiffness_n_m * DRIVE.joint_radius_m ** 2
        self.assertAlmostEqual(unit.deflection_rad, torque / stiffness, places=6)
        self.assertAlmostEqual(unit.tight_n + unit.slack_n, 2 * DRIVE.pretension_n, places=3)

    def test_slack_span_halves_the_stiffness(self):
        low = settle(DRIVE, 1.5, pretension=20)[0].deflection_rad
        high = settle(DRIVE, 2.0, pretension=20)[0].deflection_rad
        step = DRIVE.motor_to_joint_torque(0.5)
        self.assertAlmostEqual(step / (high - low), Rope().stiffness_n_m * DRIVE.joint_radius_m ** 2, delta=5)

    def test_free_rope_slips_and_anchored_rope_does_not(self):
        free = Transmission(anchored=False)
        self.assertEqual(settle(free, 2.0)[0].slip_m, 0)       # 13.6 N m, under the 14.6 N m bound
        self.assertGreater(settle(free, 2.5, seconds=0.2)[0].slip_m, 0)
        self.assertEqual(settle(DRIVE, 2.5)[0].slip_m, 0)

    def test_joint_tracks_and_stretch_is_small(self):
        trace = simulate_elastic(duration=1)
        self.assertLess(max(abs(s.target_rad - s.joint_rad) for s in trace), 0.02)
        self.assertLess(max(abs(s.deflection_rad) for s in trace), 0.01)

    def test_creep(self):
        rope = Rope(creep_per_decade=0.05)
        self.assertEqual(rope.pretension_after(150, 0), 150)
        self.assertAlmostEqual(rope.pretension_after(150, 540, reference_s=60), 142.5)
        with self.assertRaises(ValueError): rope.pretension_after(150, -1)

    def test_bad_inputs(self):
        with self.assertRaises(ValueError): Rope(ea_n=0)
        with self.assertRaises(ValueError): simulate_elastic(dt=0.01)
        with self.assertRaises(ValueError): simulate_elastic(amplitude=math.nan)


class BenchTests(unittest.TestCase):
    def test_fit_recovers_known_values(self):
        for tension in (60, 90, 120):
            result = bench.fit(bench.synthetic_rows(pretension_n=tension))
            self.assertAlmostEqual(result.span_stiffness_n_m, Rope().stiffness_n_m, delta=0.04 * Rope().stiffness_n_m)
            self.assertAlmostEqual(result.pretension_n, tension, delta=0.1 * tension)

    def test_pretension_is_not_invented(self):
        self.assertIsNone(bench.fit(bench.synthetic_rows(pretension_n=150, peak_nm=17)).pretension_n)

    def test_csv_round_trip_and_errors(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "log.csv"
            rows = bench.synthetic_rows()
            bench.write_csv(path, rows)
            self.assertEqual(bench.fit(bench.read_csv(path)), bench.fit(rows))
            path.write_text("a,b\n1,2\n")
            with self.assertRaises(ValueError): bench.read_csv(path)
        with self.assertRaises(ValueError): bench.fit([(0, 0, 0)] * 20)

if __name__ == "__main__": unittest.main()
