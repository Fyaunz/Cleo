# pi-daemon/tests/test_solver.py
import unittest
import sys
import os

# Ensure the parent directory is in the path so we can import hal
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from hal.solver import KinematicSolver

class TestKinematicSolver(unittest.TestCase):
    def setUp(self):
        self.solver = KinematicSolver()

    def test_center_position(self):
        """When pitch and roll are 0, motor angles should be equal and deterministic."""
        m1, m2 = self.solver.get_motor_angles(pitch_deg=0.0, roll_deg=0.0)
        
        # Check that angles are valid numbers
        self.assertIsInstance(m1, float)
        self.assertIsInstance(m2, float)
        # In a perfectly symmetrical setup, 0 pitch/roll means left and right motors match
        self.assertAlmostEqual(m1, m2, places=2)

    def test_angle_unwrapping(self):
        """Ensure no negative angles are returned (wrapping check)."""
        # Test values that previously caused your phase jump/sign flip error
        m1, m2 = self.solver.get_motor_angles(pitch_deg=1.76, roll_deg=1.76)
        
        self.assertGreaterEqual(m1, 0.0)
        self.assertGreaterEqual(m2, 0.0)
        self.assertLess(m1, 360.0)
        self.assertLess(m2, 360.0)

    def test_kinematic_limit_protection(self):
        """Extreme impossible angles must raise a ValueError before touching hardware."""
        with self.assertRaises(ValueError):
            # 85 degree tilt is physically impossible with a 65mm rod and 20mm crank
            self.solver.get_motor_angles(pitch_deg=85.0, roll_deg=85.0)

if __name__ == '__main__':
    unittest.main()