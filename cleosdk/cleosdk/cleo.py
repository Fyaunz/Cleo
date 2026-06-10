# robot_sdk/client.py
from typing import Any, Optional
import numpy as np
from scipy.spatial.transform import Rotation as R
import uuid
import cv2
import zmq
import time
import json

class RobotHead:
    def __init__(self, ip: str = "localhost", cmd_port=5555, telemetry_port=5556, video_port=5557):
        self.ip = ip
        self.cmd_port = cmd_port
        self.context = zmq.Context()

        self.client_id = str(uuid.uuid4()) 
        print(f"Initialized with Client ID: {self.client_id[-4:]}")

        # 1. Command Socket (REQ)
        self.cmd_socket = self.context.socket(zmq.REQ)
        self.cmd_socket.connect(f"tcp://{self.ip}:{cmd_port}")
        
        # 2. Telemetry Socket (SUB)
        self.telemetry_socket = self.context.socket(zmq.SUB)
        self.telemetry_socket.connect(f"tcp://{self.ip}:{telemetry_port}")
        self.telemetry_socket.setsockopt_string(zmq.SUBSCRIBE, "")
        
        # 3. Video Socket (SUB)
        self.video_socket = self.context.socket(zmq.SUB)
        self.video_socket.connect(f"tcp://{self.ip}:{video_port}")
        self.video_socket.setsockopt_string(zmq.SUBSCRIBE, "")

        # Pollers for non-blocking reads
        self.telemetry_poller = zmq.Poller()
        self.telemetry_poller.register(self.telemetry_socket, zmq.POLLIN)
        
        self.video_poller = zmq.Poller()
        self.video_poller.register(self.video_socket, zmq.POLLIN)

        self.cmd_poller = zmq.Poller()
        self.cmd_poller.register(self.cmd_socket, zmq.POLLIN)

        self._last_telemetry = None

        print(f"Commands: {cmd_port} | Telemetry: {telemetry_port} | Video: {video_port}")

    def _send_command(self, payload: dict, timeout_ms: int = 2000) -> dict:
        payload["client_id"] = self.client_id
        self.cmd_socket.send_json(payload)

        events = dict(self.cmd_poller.poll(timeout_ms))

        if self.cmd_socket in events:
            return self.cmd_socket.recv_json() # type: ignore
        else:
            print(f"Network Timeout...")
            self._reset_socket()
            return {}
        
    def _reset_socket(self):
        """Destroys the stuck socket, creates a new one, and UPDATES THE POLLER."""
        
        # Unregister the dead socket BEFORE closing it to prevent memory leaks
        self.cmd_poller.unregister(self.cmd_socket)
        
        self.cmd_socket.setsockopt(zmq.LINGER, 0)
        self.cmd_socket.close()
        
        self.cmd_socket = self.context.socket(zmq.REQ)
        self.cmd_socket.connect(f"tcp://{self.ip}:{self.cmd_port}")
        
        self.cmd_poller.register(self.cmd_socket, zmq.POLLIN)

    def _go_to(self, yaw: float, pitch: float, roll: float, time_ms: int = 1000):
        """
        Moves multiple servos simultaneously. 
        Example: head.go_to({"1": 90, "2": 45})
        """
        return self._send_command({
            "command": "go_to",
            "yaw": yaw,
            "pitch": pitch,
            "roll": roll,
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
        Moves the Head in all 3 DOF.
        """
        # 4. Send the raw angles to the Raspberry Pi
        return self._go_to(yaw, pitch, roll, time_ms=time_ms)
    
    def move_head_ruckig(self, yaw: float, pitch: float, roll: float, 
                         v_max: float = 100, a_max: float = 400, j_max: float = 400, duration=None, wait: bool = True):
        """
        Moves the 3-DOF differential head using the Ruckig OTG trajectory generator.
        v_max: Max velocity in ticks/sec
        a_max: Max acceleration in ticks/sec^2
        j_max: Max jerk in ticks/sec^3
        """
        
        payload = {
            "command": "go_to_ruckig",
            "yaw": yaw,
            "pitch": pitch,
            "roll": roll,
            "v_max": v_max,
            "a_max": a_max,
            "j_max": j_max
        }

        if duration is not None and duration > 0.0:
            payload["duration"] = duration

        self._send_command(payload)

        if wait:
            # 1. Give the Pi's 50Hz thread a tiny fraction of a second to register 
            # the new command and change its status to 'Working'
            time.sleep(0.1) 
            # 2. Poll the Pi at ~50Hz until it reports the movement is done
            while self.is_moving():
                time.sleep(0.02)

    def get_telemetry(self) -> Optional[dict[str, Any]]:
        """
        Fetches the absolute newest telemetry packet from the robot.
        Returns None if no data has ever been received.
        """
        events = dict(self.telemetry_poller.poll(3))
        if self.telemetry_socket in events:
            self._last_telemetry = self.telemetry_socket.recv_json()
        else:
            return None
        return self._last_telemetry # type: ignore
    
    def play_animation(self, filepath: str, initial_delay: float = 0.5, 
                       base_v: float = 1000, base_a: float = 5000, base_j: float = 20000):
        """
        Reads a JSON keyframe sequence exported from Blender and plays it back 
        """
        try:
            with open(filepath, 'r') as f:
                keyframes = json.load(f)
        except FileNotFoundError:
            print(f"Error: Animation file '{filepath}' not found.")
            return False
        except json.JSONDecodeError:
            print(f"Error: '{filepath}' is not a valid JSON file.")
            return False

        if not keyframes:
            print("Error: Empty animation file.")
            return False

        print(f"Playing animation: {filepath} ({len(keyframes)} keyframes)")

        # 1. Ease into the starting position
        start_pos = keyframes[0]
        self.move_head_ruckig(
            yaw=start_pos.get("yaw", 0.0), 
            pitch=start_pos.get("pitch", 0.0), 
            roll=start_pos.get("roll", 0.0), # Slower, smooth start
        )

        current_time = start_pos["time_sec"]

        # 2. Stream the remaining keyframes
        for i in range(1, len(keyframes)):
            kf = keyframes[i]
            delta_time = kf["time_sec"] - current_time
            print(f"Moving to Keyframe {i}/{len(keyframes)-1} | Time: {kf['time_sec']}s | Δt: {delta_time:.2f}s | Yaw: {kf.get('yaw', 0.0)}°, Pitch: {kf.get('pitch', 0.0)}°, Roll: {kf.get('roll', 0.0)}°")
            
            # Prevent negative sleep times if keyframes are stacked on the exact same frame
            if delta_time > 0:
                self.move_head_ruckig(
                    yaw=kf.get("yaw", 0.0), 
                    pitch=kf.get("pitch", 0.0), 
                    roll=kf.get("roll", 0.0),
                    v_max=base_v,
                    a_max=base_a,
                    j_max=base_j,
                    duration=delta_time,
                    wait=False
                )
                time.sleep(delta_time + 0.1) # Sleep for the duration minus a small buffer to ensure we start the next keyframe on time
            current_time = kf["time_sec"]

        print("Animation finished.")
        return True
    
    def upload_and_play(self, filepath: str):
        """
        Reads a 50Hz baked JSON animation and sends it to the Pi as one payload.
        The Pi will execute it locally with zero network latency.
        """
        import json

        try:
            with open(filepath, 'r') as f:
                frames = json.load(f)
        except FileNotFoundError:
            print(f"File {filepath} not found.")
            return False

        print(f"Uploading {len(frames)} frames to Robot...")
        
        # We attach the entire array to the network payload!
        response = self._send_command({
            "command": "upload_and_play",
            "frames": frames
        })
        
        print(f"Pi Response: {response}")
        return True

    def stop_animation(self):
        """Remotely aborts a playing animation on the Pi."""
        self._send_command({"command": "stop_animation"})
    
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
    
    def is_moving(self) -> bool:
        """Asks the Pi if the Ruckig trajectory is currently in progress."""
        response = self._send_command({"command": "is_moving"})
        status: bool = response.get("message", False)
        # Assuming your _send_command returns the data payload of the reply
        return bool(status)

    def disconnect(self):
        """Closes the network connection cleanly."""
        self._send_command({"command": "release_lock"})
        self.cmd_socket.close()
        self.telemetry_socket.close()
        self.video_socket.close()