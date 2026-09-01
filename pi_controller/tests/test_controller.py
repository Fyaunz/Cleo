# pi-daemon/tests/test_controller.py
import unittest
import time
import sys
import os

sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from hal.controller import KinematicController
from hal.solver import KinematicSolver

# Create a dummy Mock ServoController so we don't need real serial hardware connected to test threading
class MockServoController:
    def __init__(self):
        # Mirrors the real ServoController: KinematicController reuses this solver.
        self.solver = KinematicSolver()

    def set_servos(self, m1, m2, m3): pass
    def shutdown(self): pass

class TestKinematicController(unittest.TestCase):
    def test_thread_lifecycle_and_telemetry(self):
        mock_servo_controller = MockServoController()
        controller = KinematicController(servo_controller=mock_servo_controller, hz=50)
        
        # 1. Start the thread
        controller.start()
        time.sleep(0.1) # Let it spin up
        
        # 2. Check initial telemetry state
        initial_telemetry = controller.get_telemetry()
        self.assertIn('is_moving', initial_telemetry)
        self.assertFalse(initial_telemetry['is_moving']) # Should be idle
        
        # 3. Send a movement command to the thread
        print("Sending target to background thread...")
        controller.set_target(yaw=20.0, pitch=10.0, roll=0.0, v_max=100.0, a_max=200.0, j_max=1000.0)
        time.sleep(0.05) # Wait 50ms (2.5 control loops)
        
        # 4. Verify the thread caught the instruction and updated its state
        active_telemetry = controller.get_telemetry()
        self.assertTrue(active_telemetry['is_moving'], "Thread failed to activate Ruckig loop.")
        self.assertNotEqual(active_telemetry['pitch'], 0.0, "Trajectory math is stagnant.")
        
        # 5. Stop the thread cleanly (verifies 'del' calls run to clear nanobind instances)
        print("Stopping thread...")
        controller.stop()
        self.assertFalse(controller.thread.is_alive(), "Thread failed to terminate cleanly.") # type: ignore

if __name__ == '__main__':
    unittest.main()