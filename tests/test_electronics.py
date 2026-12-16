import unittest
from struct import unpack

from capstan_biped import design as d, electronics as e


class ElectronicsTest(unittest.TestCase):
    def test_frame_matches_published_layout(self):
        frame = e.encode(4, "bus_voltage_current", 24.0, 1.5)
        self.assertEqual(frame.can_id, 0x97)          # 4 << 5 | 0x17
        self.assertEqual(e.decode(frame), (4, "bus_voltage_current", (24.0, 1.5)))

    def test_torque_command_scales_and_clips(self):
        axis = e.Axis("knee", "can0", 2, sign=-1)
        gain = d.DRIVE.ratio * d.DRIVE.efficiency
        self.assertAlmostEqual(unpack("<f", axis.torque_frame(gain).data)[0], -1.0, places=6)
        self.assertAlmostEqual(unpack("<f", axis.torque_frame(1e9).data)[0], -d.JOINT.motor_limit_nm, places=6)
        with self.assertRaises(ValueError):
            axis.torque_frame(float("nan"))

    def test_joint_angle(self):
        self.assertAlmostEqual(e.Axis("hip", "can0", 1, zero_turns=1.0).joint_angle(1.0 + d.DRIVE.ratio), 2 * 3.141592653589793)

    def test_bad_frames(self):
        with self.assertRaises(ValueError):
            e.encode(64, "estop")
        with self.assertRaises(ValueError):
            e.decode(e.Frame(0x09, b"\0\0"))
        with self.assertRaises(ValueError):
            e.decode(e.Frame(0x1E, b""))

    def test_bus_load(self):
        self.assertEqual(e.frame_bits(8), 135)        # longest standard frame
        self.assertLess(e.bus_load(500, 3), 0.75)
        self.assertGreater(e.bus_load(500, 6), 1.0)

    def test_every_axis_has_its_own_address(self):
        self.assertEqual(len({a.node for a in e.AXES}), 6)
        self.assertEqual({a.bus for a in e.AXES}, {"can0", "can1"})

    def test_rope_monitor(self):
        stretch = e.stretch_at(17.0, 0.22)
        watch = e.RopeMonitor()
        self.assertLess(stretch, watch.limit_rad)     # full torque must not trip it
        self.assertFalse(watch.update(0.5 + stretch, 0.5, 0.002))
        self.assertFalse(watch.update(0.60, 0.5, 0.002))
        self.assertTrue(watch.update(0.60, 0.5, 0.002))
        self.assertFalse(watch.update(0.5, 0.5, 0.002))

    def test_power_and_resistor(self):
        self.assertGreater(e.electrical_power(1.0, 0.0), 0)
        self.assertLess(e.electrical_power(1.0, -50.0), 0)
        low, high = e.brake_resistor_range(308)
        self.assertLess(low, 1.0)
        self.assertGreater(high, 1.0)


if __name__ == "__main__":
    unittest.main()
