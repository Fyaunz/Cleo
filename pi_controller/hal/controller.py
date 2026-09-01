# pi-daemon/hal/controller.py
import threading
import time
from typing import Optional
from ruckig import InputParameter, OutputParameter, Ruckig, Result

class KinematicController:
    def __init__(self, servo_controller, hz=50, debug=False):
        self.servo_controller = servo_controller
        self.control_rate = 1.0 / hz
        # Reuse the solver owned by the ServoController (stateless, no need for a second instance)
        self.solver = servo_controller.solver
        self.debug = debug

        self.running = False
        self.thread = None
        self.lock = threading.Lock()

        # --- Shared State ---
        # main.py writes to this, the loop reads from it
        self.target = {
            'yaw': 0.0, 'pitch': 0.0, 'roll': 0.0,
            'v_max': 100.0, 'a_max': 400.0, 'j_max': 400.0, 'duration': None
        }
        
        # The loop writes to this, main.py reads from it
        self.telemetry = {
            'yaw': 180.0, 'pitch': 180.0, 'roll': 180.0, 'timestamp': 0, 'is_moving': False
        }

    def start(self):
        """Spins up the dedicated hardware thread."""
        self.running = True
        self.thread = threading.Thread(target=self._realtime_loop, daemon=True)
        self.thread.start()
        print(f"Kinematics Thread running at {int(1/self.control_rate)}Hz")

    def set_target(self, yaw, pitch, roll, v_max, a_max, j_max, duration=None):
        """Thread-safe way for main.py to send new commands."""
        with self.lock:
            self.target['yaw'] = yaw
            self.target['pitch'] = pitch
            self.target['roll'] = roll
            self.target['v_max'] = v_max
            self.target['a_max'] = a_max
            self.target['j_max'] = j_max
            self.target['duration'] = duration
            print("Target Updated!")

    def set_telemetry(self, 
                  yaw: Optional[float] = None, 
                  pitch: Optional[float] = None, 
                  roll: Optional[float] = None, 
                  is_moving: Optional[bool] = None):
    
        with self.lock:
            if yaw is not None:
                self.telemetry['yaw'] = yaw
                
            if pitch is not None:
                self.telemetry['pitch'] = pitch
                
            if roll is not None:
                self.telemetry['roll'] = roll
                
            if is_moving is not None:
                self.telemetry['is_moving'] = is_moving
            
            self.telemetry['timestamp'] = time.time()

    def get_telemetry(self) -> dict:
        """Thread-safe way for main.py to read current hardware state."""
        with self.lock:
            return dict(self.telemetry) # Return a copy so it can't be mutated

    def _realtime_loop(self):
        otg = Ruckig(3, self.control_rate)
        inp = InputParameter(3)
        out = OutputParameter(3)

        # Ruckig is now tracking Yaw, Pitch, Roll! Start at (0,0,0)
        inp.current_position = [0.0, 0.0, 0.0]
        inp.current_velocity = [0.0, 0.0, 0.0]
        inp.current_acceleration = [0.0, 0.0, 0.0]

        while self.running:
            start_time = time.perf_counter()

            # 1. Read Targets
            with self.lock:
                inp.target_position = [
                    self.target['yaw'], 
                    self.target['pitch'], 
                    self.target['roll']
                ]
                v, a, j = self.target['v_max'], self.target['a_max'], self.target['j_max']
                dur = self.target['duration']

            inp.max_velocity = [v, v, v]
            inp.max_acceleration = [a, a, a]
            inp.max_jerk = [j, j, j]
            if dur is not None and dur > 0.0:
                inp.minimum_duration = dur
            else:
                inp.minimum_duration = None
            # 2. Generate trajectory step for the Head Angles
            res = otg.update(inp, out)

            is_moving = (res == Result.Working)
            if is_moving:
                current_yaw = out.new_position[0]
                current_pitch = out.new_position[1]
                current_roll = out.new_position[2]

                try:
                    # Convert the interpolated Head Angle into Motor Angles
                    m1_angle, m2_angle = self.solver.get_motor_angles(
                        pitch_deg=current_pitch,
                        roll_deg=current_roll
                    )

                   # yaw angle
                    m3_angle = current_yaw + 180.0

                    # 4. Write to Hardware
                    self.servo_controller.set_servos(m1=m1_angle, m2=m2_angle, m3=m3_angle)
                    if self.debug:
                        print(f"OTG Step | Yaw: {current_yaw:.2f}°, Pitch: {current_pitch:.2f}°, Roll: {current_roll:.2f}° -> M1: {m1_angle:.2f}°, M2: {m2_angle:.2f}°, M3: {m3_angle:.2f}°")
                except ValueError as e:
                    # If Ruckig generated an angle that physically binds the robot,
                    # the solver will catch it. We can log it and safely skip the write.
                    print(f"Kinematic Limit Hit: {e}")

                out.pass_to_input(inp)

                # 5. Update Telemetry (position + moving state in one lock)
                self.set_telemetry(
                    yaw=current_yaw,
                    pitch=current_pitch,
                    roll=current_roll,
                    is_moving=is_moving,
                )
            else:
                self.set_telemetry(is_moving=is_moving)
      
            # Timing Management
            elapsed = time.perf_counter() - start_time
            sleep_time = self.control_rate - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)
        
    def stop(self):
        """Safely shuts down the motor thread.

        The join is what releases the loop's Ruckig objects: they are locals of
        _realtime_loop, and the thread is a daemon, so without this they are
        still alive when the interpreter tears the ruckig extension down and
        nanobind reports them as leaked instances.
        """
        self.running = False
        if self.thread and self.thread.is_alive():
            # One tick is control_rate seconds; anything beyond a few of those
            # means the loop is wedged in a servo write, so do not hang forever.
            self.thread.join(timeout=2.0)
            if self.thread.is_alive():
                print("Warning: kinematics thread did not stop within 2s")