# pi-daemon/tests/test_servo.py
import unittest
import sys
import os
from typing import cast
from unittest.mock import patch, MagicMock

sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from hal.servo import ServoController


class ServoTestBase(unittest.TestCase):
    """Builds a ServoController with the dynamixel_sdk fully mocked out.

    The SDK classes are patched at the hal.servo module level, so no serial
    port is opened and every write is captured instead of sent.
    """

    def setUp(self):
        patchers = [
            patch('hal.servo.PortHandler'),
            patch('hal.servo.PacketHandler'),
            patch('hal.servo.GroupSyncWrite'),
            patch('hal.servo.GroupSyncRead'),
        ]
        for p in patchers:
            p.start()
            self.addCleanup(p.stop)

        self.servo = ServoController(device_name='/dev/fake', servo_ids=[1, 2, 3, 4, 5])
        # patch() swapped GroupSyncWrite for a MagicMock, but the type checker
        # still sees the real class -- cast so .reset_mock()/.call_args_list resolve.
        self.writer = cast(MagicMock, self.servo.sync_writer)
        self.writer.reset_mock()

    def written(self):
        """Decode captured addParam calls into {dxl_id: (accel, vel, pos)}."""
        out = {}
        for call in self.writer.addParam.call_args_list:
            dxl_id, data = call.args
            b = bytes(data)
            self.assertEqual(len(b), 12, "SyncWrite payload must be exactly 12 bytes")
            out[dxl_id] = (
                int.from_bytes(b[0:4], 'little', signed=True),   # Profile Acceleration
                int.from_bytes(b[4:8], 'little', signed=True),   # Profile Velocity
                int.from_bytes(b[8:12], 'little', signed=True),  # Goal Position
            )
        return out


class TestTickConversion(ServoTestBase):
    def test_degrees_to_ticks(self):
        self.assertEqual(self.servo._convert_to_ticks(0.0, "deg"), 0)
        self.assertEqual(self.servo._convert_to_ticks(180.0, "deg"), 2048)

    def test_radians_to_ticks(self):
        import math
        self.assertEqual(self.servo._convert_to_ticks(math.pi, "rad"), 2048)

    def test_ticks_passthrough(self):
        self.assertEqual(self.servo._convert_to_ticks(1234, "ticks"), 1234)

    def test_clamped_to_hardware_limits(self):
        """Out-of-range angles must clamp, never wrap or overflow the servo."""
        self.assertEqual(self.servo._convert_to_ticks(360.0, "deg"), 4095)
        self.assertEqual(self.servo._convert_to_ticks(720.0, "deg"), 4095)
        self.assertEqual(self.servo._convert_to_ticks(-10.0, "deg"), 0)
        self.assertEqual(self.servo._convert_to_ticks(-720.0, "deg"), 0)

    def test_unknown_unit_raises(self):
        with self.assertRaises(ValueError):
            self.servo._convert_to_ticks(1.0, "furlongs")


class TestWriteGoals(ServoTestBase):
    def test_packet_layout_and_broadcast(self):
        """Each servo gets one 12-byte accel|vel|pos param, then one broadcast."""
        self.servo._write_goals({1: 180.0, 2: 90.0}, accel=300, vel=1500)

        self.assertEqual(self.written(), {
            1: (300, 1500, 2048),
            2: (300, 1500, 1024),
        })
        self.writer.txPacket.assert_called_once()

    def test_clears_stale_params_first(self):
        """clearParam must precede addParam or params leak between calls."""
        self.servo._write_goals({1: 0.0})
        self.writer.clearParam.assert_called_once()

    def test_negative_profile_values_survive_roundtrip(self):
        """Signed little-endian packing must round-trip negatives intact."""
        self.servo._write_goals({1: 0.0}, accel=-5, vel=-9)
        self.assertEqual(self.written()[1][:2], (-5, -9))


class TestSetServos(ServoTestBase):
    def test_uses_max_speed_profile(self):
        """set_servos must send accel=0/vel=0 (max speed), not a timed profile."""
        self.servo.set_servos(m1=180.0, m2=90.0, m3=0.0)
        for accel, vel, _pos in self.written().values():
            self.assertEqual((accel, vel), (0, 0))

    def test_maps_angles_to_first_three_ids(self):
        self.servo.set_servos(m1=180.0, m2=90.0, m3=45.0)
        w = self.written()
        self.assertEqual(set(w), {1, 2, 3})
        self.assertEqual(w[1][2], 2048)
        self.assertEqual(w[2][2], 1024)
        self.assertEqual(w[3][2], 512)


class TestGoTo(ServoTestBase):
    def test_uses_timed_profile(self):
        """go_to maps t_accel->Profile Accel and t_total->Profile Velocity."""
        self.servo.go_to(yaw=0.0, pitch=0.0, roll=0.0, t_total=2000, t_accel=500)
        for accel, vel, _pos in self.written().values():
            self.assertEqual((accel, vel), (500, 2000))

    def test_yaw_is_offset_by_180(self):
        """m3 is the yaw motor and carries a +180 deg mounting offset."""
        self.servo.go_to(yaw=10.0, pitch=0.0, roll=0.0, t_total=0, t_accel=0)
        expected = self.servo._convert_to_ticks(190.0, "deg")
        self.assertEqual(self.written()[3][2], expected)

    def test_returns_targets_for_router_reply(self):
        """router.py interpolates this return value into its 'ok' reply."""
        targets = self.servo.go_to(yaw=0.0, pitch=0.0, roll=0.0, t_total=0, t_accel=0)
        self.assertIsInstance(targets, dict)
        self.assertEqual(set(targets), {1, 2, 3})

    def test_symmetric_pose_gives_equal_crank_angles(self):
        """Zero pitch/roll is symmetric, so m1 and m2 must land on the same tick."""
        self.servo.go_to(yaw=0.0, pitch=0.0, roll=0.0, t_total=0, t_accel=0)
        w = self.written()
        self.assertEqual(w[1][2], w[2][2])

    def test_kinematic_limit_propagates(self):
        """An impossible pose must raise, not silently write garbage to the bus."""
        with self.assertRaises(ValueError):
            self.servo.go_to(yaw=0.0, pitch=85.0, roll=85.0, t_total=0, t_accel=0)
        self.writer.txPacket.assert_not_called()


class TestSetServosGoToEquivalence(ServoTestBase):
    def test_same_packet_for_same_angles(self):
        """Regression lock for the _write_goals dedup: both paths must agree.

        go_to(..., t=0) and set_servos() differ only in how targets are derived,
        so identical motor angles must produce byte-identical packets.
        """
        targets = self.servo.go_to(yaw=0.0, pitch=0.0, roll=0.0, t_total=0, t_accel=0)
        via_go_to = self.written()

        self.writer.reset_mock()
        self.servo.set_servos(m1=targets[1], m2=targets[2], m3=targets[3])
        via_set_servos = self.written()

        self.assertEqual(via_go_to, via_set_servos)


if __name__ == '__main__':
    unittest.main()
