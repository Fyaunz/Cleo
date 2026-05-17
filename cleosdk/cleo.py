# robot_sdk/client.py
from typing import Any, Optional
import numpy as np
from scipy.spatial.transform import Rotation as R
import cv2
import zmq

class RobotHead:
    def __init__(self, ip: str = "localhost", cmd_port=5555, telemetry_port=5556, video_port=5557):
        self.ip = ip
        self.context = zmq.Context()

        # 1. Command Socket (REQ)
        self.cmd_socket = self.context.socket(zmq.REQ)
        self.cmd_socket.connect(f"tcp://{self.ip}:{cmd_port}")
        
        # 2. Telemetry Socket (SUB)
        self.sub_socket = self.context.socket(zmq.SUB)
        self.sub_socket.connect(f"tcp://{self.ip}:{telemetry_port}")
        self.sub_socket.setsockopt_string(zmq.SUBSCRIBE, "")
        
        # 3. Video Socket (SUB)
        self.video_socket = self.context.socket(zmq.SUB)
        self.video_socket.connect(f"tcp://{self.ip}:{video_port}")
        self.video_socket.setsockopt_string(zmq.SUBSCRIBE, "")

        # Pollers for non-blocking reads
        self.poller = zmq.Poller()
        self.poller.register(self.sub_socket, zmq.POLLIN)
        
        self.video_poller = zmq.Poller()
        self.video_poller.register(self.video_socket, zmq.POLLIN)

        self._last_telemetry = None

        print(f"Commands: {cmd_port} | Telemetry: {telemetry_port} | Video: {video_port}")

    def _send_command(self, payload: dict) -> dict:
        """Internal helper to send JSON and wait for the Pi's reply."""
        self.cmd_socket.send_json(payload)
        return self.cmd_socket.recv_json() # type: ignore

    def move_absolute(self, servo_id: int, value: float, unit: str = "deg", time_ms: int = 1000):
        """Moves a single servo to an absolute position."""
        return self._send_command({
            "command": "move_abs",
            "id": servo_id,
            "value": value,
            "unit": unit,
            "total_time_ms": time_ms,
            "accel_time_ms": int(time_ms / 3) # Auto-calculate smooth acceleration
        })

    def move_relative(self, servo_id: int, delta: float, unit: str = "deg", time_ms: int = 1000):
        """Moves a servo relative to its current position."""
        return self._send_command({
            "command": "move_rel",
            "id": servo_id,
            "delta": delta,
            "unit": unit,
            "total_time_ms": time_ms,
            "accel_time_ms": int(time_ms / 3)
        })

    def go_to(self, positions: dict, unit: str = "deg", time_ms: int = 1000):
        """
        Moves multiple servos simultaneously. 
        Example: head.go_to({"1": 90, "2": 45})
        """
        return self._send_command({
            "command": "go_to",
            "positions": positions,
            "unit": unit,
            "total_time_ms": time_ms,
            "accel_time_ms": int(time_ms / 3)
        })

    def center(self, time_ms: int = 2000):
        """Centers the head smoothly."""
        return self._send_command({
            "command": "center_head",
            "total_time_ms": time_ms
        })
    
    def move_from_matrix(self, matrix: list, time_ms: int = 1000):
        """
        Accepts a 3x3 rotation matrix and moves the head to that orientation.
        """
        r = R.from_matrix(matrix)
        yaw, pitch, roll = r.as_euler('zyx', degrees=True)
        
        # 2. Pass the angles to our new Kinematics function
        return self.move_head(yaw=yaw, pitch=pitch, roll=roll, time_ms=time_ms)
    
    def move_head(self, yaw: float, pitch: float, roll: float = 0.0, time_ms: int = 1000):
        """
        Moves a 3-DOF differential head.
        Applies kinematic mixing for Pitch and Roll across two servos.
        Yaw (Pan) is handled by an independent base servo.
        """
        CENTER = 180.0
        
        # 1. Differential Mixing for Pitch and Roll
        # ID 1 = Left Motor, ID 2 = Right Motor
        # IMPORTANT: Depending on if your motors are facing inward or outward,
        # you will likely need to flip the + and - signs during testing!
        
        motor_left_angle = CENTER + pitch + roll
        motor_right_angle = CENTER + pitch - roll  # Notice the signs changed here!

        #ridgid body dynamics 161-163 Enclosure functions (RL Library)

        # 2. Independent Yaw (Pan)
        # ID 3 = Base Motor
        motor_pan_angle = CENTER + yaw

        # 3. Map to the hardware dictionary
        positions = {
            "1": motor_left_angle,
            "2": motor_right_angle,
            "3": motor_pan_angle
        }
        
        print(f"Kinematics | L-Motor: {motor_left_angle}°, R-Motor: {motor_right_angle}°, Base: {motor_pan_angle}°")

        # 4. Send the raw angles to the Raspberry Pi
        return self.go_to(positions, unit="deg", time_ms=time_ms)
    
    def move_head_ruckig(self, yaw: float, pitch: float, roll: float = 0.0, 
                         v_max: float = 3000, a_max: float = 8000, j_max: float = 40000):
        """
        Moves the 3-DOF differential head using the Ruckig OTG trajectory generator.
        v_max: Max velocity in ticks/sec
        a_max: Max acceleration in ticks/sec^2
        j_max: Max jerk in ticks/sec^3
        """
        CENTER = 180.0
        
        # 1. Differential Mixing for Pitch and Roll
        motor_left_angle = CENTER + pitch + roll
        motor_right_angle = CENTER + pitch - roll
        motor_pan_angle = CENTER + yaw

        positions = {
            "1": motor_left_angle,
            "2": motor_right_angle,
            "3": motor_pan_angle
        }
        
        return self._send_command({
            "command": "go_to_ruckig",
            "positions": positions,
            "unit": "deg",
            "v_max": v_max,
            "a_max": a_max,
            "j_max": j_max
        })
    
    def get_telemetry(self) -> Optional[dict[str, Any]]:
        """
        Fetches the absolute newest telemetry packet from the robot.
        Returns None if no data has ever been received.
        """
        while True:
            events = dict(self.poller.poll(0))
            if self.sub_socket in events:
                self._last_telemetry = self.sub_socket.recv_json()
            else:
                break   
        return self._last_telemetry # type: ignore
    
    def get_video_frame(self):
        """
        Fetches the newest video frame from cleo.
        Returns an OpenCV BGR image array, or None.
        """
        latest_frame_bytes = None
        
        # Socket Draining: Pull frames until the queue is empty to eliminate lag
        while True:
            events = dict(self.video_poller.poll(0))
            if self.video_socket in events:
                latest_frame_bytes = self.video_socket.recv()
            else:
                break

        if latest_frame_bytes:
            # Convert the raw bytes back into an OpenCV image
            nparr = np.frombuffer(latest_frame_bytes, np.uint8)
            frame = cv2.imdecode(nparr, cv2.IMREAD_COLOR)
            return frame
            
        return None

    def disconnect(self):
        """Closes the network connection cleanly."""
        self.cmd_socket.close()
        self.sub_socket.close()
        self.video_socket.close()