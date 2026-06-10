# pi-daemon/hal/servo.py
import math
from dynamixel_sdk import PortHandler, PacketHandler, GroupSyncWrite, GroupSyncRead
from .solver import KinematicSolver

class ServoController:
    def __init__(self, device_name='/dev/cu.usbserial-FTAAMM58', baudrate=2000000, servo_ids=[1, 2, 3, 4, 5]):
        self.servo_ids = servo_ids
        self.portHandler = PortHandler(device_name)
        self.packetHandler = PacketHandler(2.0)
        self.solver = KinematicSolver()

        # Addresses
        self.ADDR_TORQUE_ENABLE = 64
        self.ADDR_DRIVE_MODE = 10
        self.ADDR_PROFILE_ACCEL = 108
        self.ADDR_PROFILE_VELOCITY = 112
        self.ADDR_GOAL_POSITION = 116
        
        self.ADDR_PRESENT_POSITION = 132
        self.LEN_PRESENT_POSITION = 4

        # Hardware Limits (XL330)
        self.MIN_TICK = 0
        self.MAX_TICK = 4095

        if not self.portHandler.openPort() or not self.portHandler.setBaudRate(baudrate):
            raise Exception(f"Failed to initialize hardware on {device_name}")
        
        self.sync_writer = GroupSyncWrite(self.portHandler, self.packetHandler, self.ADDR_PROFILE_ACCEL, 12)
        self.groupSyncRead = GroupSyncRead(self.portHandler, self.packetHandler, self.ADDR_PRESENT_POSITION, self.LEN_PRESENT_POSITION)

        for dxl_id in self.servo_ids:
            if not self.groupSyncRead.addParam(dxl_id):
                print(f"Warning: Failed to add Motor {dxl_id} to SyncRead Group")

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
        Receives exact angles and 
        writes them to the hardware using GroupSyncWrite.
        """
        targets = {
            self.servo_ids[0]: m1,
            self.servo_ids[1]: m2,
            self.servo_ids[2]: m3
        }
        
        # 1. Clear the parameter list from the previous loop iteration
        self.sync_writer.clearParam()
        
        for dxl_id, angle_deg in targets.items():
            target_ticks = int(self._convert_to_ticks(angle_deg, "deg"))
            
            # 2. Convert integers to 4-byte arrays (little-endian, signed)
            accel_bytes = list((0).to_bytes(4, byteorder='little', signed=True))
            vel_bytes = list((0).to_bytes(4, byteorder='little', signed=True))
            pos_bytes = list(target_ticks.to_bytes(4, byteorder='little', signed=True))
            
            # 3. Concatenate the bytes: 4 (Accel) + 4 (Vel) + 4 (Pos) = 12 bytes
            param_data = accel_bytes + vel_bytes + pos_bytes
            
            self.sync_writer.addParam(dxl_id, param_data)
            
        # 5. Broadcast the packet to all servos simultaneously
        self.sync_writer.txPacket()
    
    def go_to(self, yaw: float, pitch: float, roll: float, t_total: int, t_accel: int):
        """
        Receives exact angles and 
        writes them to the hardware using GroupSyncWrite.
        """

        m1_angle, m2_angle = self.solver.get_motor_angles(
                        pitch_deg=pitch,
                        roll_deg=roll
                    )
        m3_angle = yaw + 180.0 

        targets = {
            self.servo_ids[0]: m1_angle, 
            self.servo_ids[1]: m2_angle,
            self.servo_ids[2]: m3_angle
        }

        
        # 1. Clear the parameter list from the previous loop iteration
        self.sync_writer.clearParam()
        
        for dxl_id, angle_deg in targets.items():
            target_ticks = int(self._convert_to_ticks(angle_deg, "deg"))
            
            # 2. Convert integers to 4-byte arrays (little-endian, signed)
            accel_bytes = list(t_accel.to_bytes(4, byteorder='little', signed=True))
            vel_bytes = list(t_total.to_bytes(4, byteorder='little', signed=True))
            pos_bytes = list(target_ticks.to_bytes(4, byteorder='little', signed=True))
            
            # 3. Concatenate the bytes: 4 (Accel) + 4 (Vel) + 4 (Pos) = 12 bytes
            param_data = accel_bytes + vel_bytes + pos_bytes
            
            self.sync_writer.addParam(dxl_id, param_data)
            
        # 5. Broadcast the packet to all servos simultaneously
        self.sync_writer.txPacket()

    def get_single_position(self, dxl_id: int):
        """Helper to get just one motor's position in ticks."""
        position, result, error = self.packetHandler.read4ByteTxRx(
            self.portHandler, dxl_id, self.ADDR_PRESENT_POSITION)
        return position if result == 0 else None

    def get_telemetry(self) -> dict:
        """
        Fetches the physical position of all servos simultaneously using GroupSyncRead.
        """
        telemetry = {}

        # 1. Fire the single broadcast request to the serial bus
        dxl_comm_result = self.groupSyncRead.txRxPacket()
        
        if dxl_comm_result != 0:
            # If the communication failed (e.g., loose wire), log it but don't crash
            # print(f"SyncRead Error: {self.packetHandler.getTxRxResult(dxl_comm_result)}")
            return telemetry

        # 2. Unpack the single response packet for each motor
        for dxl_id in self.servo_ids:
            # Verify the motor actually returned its specific data
            if self.groupSyncRead.isAvailable(dxl_id, self.ADDR_PRESENT_POSITION, self.LEN_PRESENT_POSITION):
                # Extract the 4-byte position data
                pos = self.groupSyncRead.getData(dxl_id, self.ADDR_PRESENT_POSITION, self.LEN_PRESENT_POSITION)
                telemetry[f"joint_{dxl_id}"] = pos
            else:
                # If a motor drops a packet, we just skip it for this tick. 
                # The kinematic loop will pick it up on the next 20ms cycle.
                pass 

        return telemetry

    def shutdown(self):
        for dxl_id in self.servo_ids:
            self.packetHandler.write1ByteTxRx(self.portHandler, dxl_id, self.ADDR_TORQUE_ENABLE, 0)
        self.portHandler.closePort()