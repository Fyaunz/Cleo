# pi-daemon/hal/servo.py
import math
from dynamixel_sdk import PortHandler, PacketHandler

class RobotHead:
    def __init__(self, device_name='/dev/cu.usbserial-FTAAMM58', baudrate=115200, servo_ids=[1, 2, 3, 4, 5]):
        self.servo_ids = servo_ids
        self.portHandler = PortHandler(device_name)
        self.packetHandler = PacketHandler(2.0)

        # Addresses
        self.ADDR_TORQUE_ENABLE = 64
        self.ADDR_DRIVE_MODE = 10
        self.ADDR_PROFILE_ACCEL = 108
        self.ADDR_PROFILE_VELOCITY = 112
        self.ADDR_GOAL_POSITION = 116
        self.ADDR_PRESENT_POSITION = 132

        # Hardware Limits (XL330)
        self.MIN_TICK = 0
        self.MAX_TICK = 4095

        if not self.portHandler.openPort() or not self.portHandler.setBaudRate(baudrate):
            raise Exception(f"Failed to initialize hardware on {device_name}")
        
        self._initialize_servos()

    def _initialize_servos(self):
        for dxl_id in self.servo_ids:
            self.packetHandler.write1ByteTxRx(self.portHandler, dxl_id, self.ADDR_TORQUE_ENABLE, 0)
            self.packetHandler.write1ByteTxRx(self.portHandler, dxl_id, self.ADDR_DRIVE_MODE, 4)
            self.packetHandler.write1ByteTxRx(self.portHandler, dxl_id, self.ADDR_TORQUE_ENABLE, 1)

    # --- Math Conversions ---
    def _convert_to_ticks(self, value: float, unit: str) -> int:
        """Converts human units to Dynamixel ticks (0-4095)."""
        if unit == "ticks":
            ticks = int(value)
        elif unit == "deg":
            ticks = int((value / 360.0) * 4096)
        elif unit == "rad":
            ticks = int((value / (2 * math.pi)) * 4096)
        else:
            raise ValueError(f"Unknown unit: {unit}")
        
        # Clamp to physical hardware limits to prevent breaking the servo
        return max(self.MIN_TICK, min(self.MAX_TICK, ticks))

    # --- Thread-Safe Hardware Writes ---
    def set_servos(self, m1: float, m2: float, m3: float):
        """
        Receives exact angles in degrees from the Kinematics Thread and 
        writes them instantly to the hardware, bypassing the onboard profiles.
        """
        # Map the values to the first three servo IDs
        targets = {
            self.servo_ids[0]: m1,
            self.servo_ids[1]: m2,
            self.servo_ids[2]: m3
        }
        
        for dxl_id, angle_deg in targets.items():
            target_ticks = self._convert_to_ticks(angle_deg, "deg")
            
            # Force hardware profiles to 0 (Step Instantly) because Ruckig is handling the S-Curve
            self.packetHandler.write4ByteTxRx(self.portHandler, dxl_id, self.ADDR_PROFILE_ACCEL, 0)
            self.packetHandler.write4ByteTxRx(self.portHandler, dxl_id, self.ADDR_PROFILE_VELOCITY, 0)
            
            # Send raw position
            self.packetHandler.write4ByteTxRx(self.portHandler, dxl_id, self.ADDR_GOAL_POSITION, target_ticks)

    # --- Absolute Movement ---
    def move_absolute(self, dxl_id: int, value: float, unit: str, t_total: int, t_accel: int):
        """Moves to a specific absolute position."""
        target_ticks = self._convert_to_ticks(value, unit)
        
        self.packetHandler.write4ByteTxRx(self.portHandler, dxl_id, self.ADDR_PROFILE_ACCEL, t_accel)
        self.packetHandler.write4ByteTxRx(self.portHandler, dxl_id, self.ADDR_PROFILE_VELOCITY, t_total)
        self.packetHandler.write4ByteTxRx(self.portHandler, dxl_id, self.ADDR_GOAL_POSITION, target_ticks)
        return target_ticks

    # --- Relative Movement ---
    def move_relative(self, dxl_id: int, delta: float, unit: str, t_total: int, t_accel: int):
        """Moves a specific amount relative to the current physical position."""
        current_ticks = self.get_single_position(dxl_id)
        if current_ticks is None:
            return None # Error reading hardware

        delta_ticks = self._convert_to_ticks(delta, unit) if unit == "ticks" else self._convert_to_ticks(delta + 180, unit) - 2048
        
        # In relative math, we just add the raw delta in ticks to the current position
        target_ticks = current_ticks + delta_ticks
        
        # Clamp it
        target_ticks = max(self.MIN_TICK, min(self.MAX_TICK, target_ticks))

        self.packetHandler.write4ByteTxRx(self.portHandler, dxl_id, self.ADDR_PROFILE_ACCEL, t_accel)
        self.packetHandler.write4ByteTxRx(self.portHandler, dxl_id, self.ADDR_PROFILE_VELOCITY, t_total)
        self.packetHandler.write4ByteTxRx(self.portHandler, dxl_id, self.ADDR_GOAL_POSITION, target_ticks)
        return target_ticks
    
    def go_to(self, target_positions: dict, unit: str, t_total: int, t_accel: int):
        """
        Moves multiple servos simultaneously to absolute positions.
        target_positions should be a dictionary mapping ID to value, e.g., {1: 90, 2: 45}
        """
        results = {}
        
        # Step 1: Set the time profiles for all targeted servos FIRST
        for dxl_id, value in target_positions.items():
            dxl_id = int(dxl_id) # Ensure ID is an integer
            if dxl_id in self.servo_ids:
                self.packetHandler.write4ByteTxRx(self.portHandler, dxl_id, self.ADDR_PROFILE_ACCEL, t_accel)
                self.packetHandler.write4ByteTxRx(self.portHandler, dxl_id, self.ADDR_PROFILE_VELOCITY, t_total)
        
        # Step 2: Trigger the movements sequentially
        # Because we write these back-to-back, they will start within a millisecond of each other
        for dxl_id, value in target_positions.items():
            dxl_id = int(dxl_id)
            if dxl_id in self.servo_ids:
                target_ticks = self._convert_to_ticks(value, unit)
                self.packetHandler.write4ByteTxRx(self.portHandler, dxl_id, self.ADDR_GOAL_POSITION, target_ticks)
                results[dxl_id] = target_ticks
                
        return results

    def get_single_position(self, dxl_id: int):
        """Helper to get just one motor's position in ticks."""
        position, result, error = self.packetHandler.read4ByteTxRx(
            self.portHandler, dxl_id, self.ADDR_PRESENT_POSITION)
        return position if result == 0 else None

    def get_telemetry(self) -> dict:
        telemetry = {}
        for dxl_id in self.servo_ids:
            pos = self.get_single_position(dxl_id)
            if pos is not None:
                telemetry[f"joint_{dxl_id}"] = pos
        return telemetry

    def shutdown(self):
        for dxl_id in self.servo_ids:
            self.packetHandler.write1ByteTxRx(self.portHandler, dxl_id, self.ADDR_TORQUE_ENABLE, 0)
        self.portHandler.closePort()