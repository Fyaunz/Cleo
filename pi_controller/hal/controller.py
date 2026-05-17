# pi-daemon/hal/controller.py
import threading
import time
from ruckig import InputParameter, OutputParameter, Ruckig, Result

class KinematicController:
    def __init__(self, robot_head, hz=50):
        self.head = robot_head
        self.control_rate = 1.0 / hz
        
        self.running = False
        self.thread = None
        self.lock = threading.Lock()

        # --- Shared State ---
        # main.py writes to this, the loop reads from it
        self.target = {
            'yaw': 0.0, 'pitch': 0.0, 'roll': 0.0,
            'v': 1000.0, 'a': 2000.0, 'j': 10000.0
        }
        
        # The loop writes to this, main.py reads from it
        self.telemetry = {
            'm1': 180.0, 'm2': 180.0, 'm3': 180.0, 'timestamp': 0
        }

    def start(self):
        """Spins up the dedicated hardware thread."""
        self.running = True
        self.thread = threading.Thread(target=self._realtime_loop, daemon=True)
        self.thread.start()
        print(f"Kinematics Thread running at {int(1/self.control_rate)}Hz")

    def set_target(self, yaw, pitch, roll, v, a, j):
        """Thread-safe way for main.py to send new commands."""
        with self.lock:
            self.target['yaw'] = yaw
            self.target['pitch'] = pitch
            self.target['roll'] = roll
            self.target['v_max'] = v
            self.target['a_max'] = a
            self.target['j_max'] = j

    def get_telemetry(self):
        """Thread-safe way for main.py to read current hardware state."""
        with self.lock:
            return dict(self.telemetry) # Return a copy so it can't be mutated

    def _realtime_loop(self):
        """The isolated 50Hz control loop."""
        # 1. Initialize Ruckig inside the thread
        otg = Ruckig(3, self.control_rate)
        inp = InputParameter(3)
        out = OutputParameter(3)

        CENTER = 180.0
        
        # Assume starting centered
        inp.current_position = [CENTER, CENTER, CENTER]
        inp.current_velocity = [0.0, 0.0, 0.0]
        inp.current_acceleration = [0.0, 0.0, 0.0]

        while self.running:
            start_time = time.perf_counter()

            # --- A. READ TARGETS (Thread Safe) ---
            with self.lock:
                # Apply your kinematic mixing here
                target_m1 = CENTER + self.target['pitch'] + self.target['roll']
                target_m2 = CENTER + self.target['pitch'] - self.target['roll']
                target_m3 = CENTER + self.target['yaw']
                
                v, a, j = self.target['v_max'], self.target['a_max'], self.target['j_max']

            # --- B. UPDATE RUCKIG ---
            inp.target_position = [target_m1, target_m2, target_m3]
            inp.max_velocity = [v, v, v]
            inp.max_acceleration = [a, a, a]
            inp.max_jerk = [j, j, j]

            res = otg.update(inp, out)

            if res == Result.Working:
                # --- C. WRITE TO HARDWARE ---
                # This talks directly to the Dynamixel SDK
                self.head.set_servos(
                    m1=out.new_position[0],
                    m2=out.new_position[1],
                    m3=out.new_position[2]
                )
                
                # Feed output back to input for next tick
                out.pass_to_input(inp)

                # --- D. UPDATE TELEMETRY (Thread Safe) ---
                with self.lock:
                    self.telemetry['m1'] = out.new_position[0]
                    self.telemetry['m2'] = out.new_position[1]
                    self.telemetry['m3'] = out.new_position[2]
                    self.telemetry['timestamp'] = time.time()

            # --- E. TIMING MANAGEMENT ---
            # Calculate exactly how much time the math and hardware write took,
            # and sleep for ONLY the remaining time to perfectly hit 20ms.
            elapsed = time.perf_counter() - start_time
            sleep_time = self.control_rate - elapsed
            
            if sleep_time > 0:
                time.sleep(sleep_time)
            else:
                # If sleep_time is negative, your hardware write took too long!
                print(f"Kinematics Loop missed deadline by {-sleep_time*1000:.1f}ms")

    def stop(self):
        """Safely shuts down the motor thread."""
        self.running = False
        if self.thread:
            self.thread.join()