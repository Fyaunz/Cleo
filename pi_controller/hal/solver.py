import numpy as np
import math

class KinematicSolver:
    def __init__(self):
        # --- YOUR ROBOT MEASUREMENTS (in millimeters) ---
        # Origin (0,0,0) is the rear pivot joint. 
        # X=Forward, Y=Left, Z=Up
        
        # Where do the rods attach to the head plate?
        self.P_LEFT = np.array([50.0, 30.0, 0.0])  
        self.P_RIGHT = np.array([50.0, -30.0, 0.0]) 

        # Where are the servo motor shafts located?
        self.S_LEFT = np.array([40.0, 30.0, -60.0])
        self.S_RIGHT = np.array([40.0, -30.0, -60.0])

        self.CRANK_LENGTH = 20.0  # Length of the servo horn (r)
        self.ROD_LENGTH = 65.0    # Length of the connecting rod (l)

    def get_motor_angles(self, pitch_deg: float, roll_deg: float):
        """Calculates exact servo angles for a given Head Pitch and Roll."""
        pitch_rad = math.radians(pitch_deg)
        roll_rad = math.radians(roll_deg)

        # Pitch rotates around Y-axis, Roll rotates around X-axis
        Rx = np.array([
            [1, 0, 0],
            [0, math.cos(roll_rad), -math.sin(roll_rad)],
            [0, math.sin(roll_rad), math.cos(roll_rad)]
        ])
        
        Ry = np.array([
            [math.cos(pitch_rad), 0, math.sin(pitch_rad)],
            [0, 1, 0],
            [-math.sin(pitch_rad), 0, math.cos(pitch_rad)]
        ])
        
        R = Ry @ Rx # Apply Roll, then Pitch

        # Find target points for the rod attachments
        T_left = R @ self.P_LEFT
        T_right = R @ self.P_RIGHT

        # 3. Solve closure equations
        alpha_left = self._solve_crank_angle(T_left, self.S_LEFT)
        alpha_right = self._solve_crank_angle(T_right, self.S_RIGHT)

        m1_deg = math.degrees(alpha_left)
        m2_deg = math.degrees(alpha_right)

        m1_cleaned = m1_deg % 360.0
        m2_cleaned = m2_deg % 360.0

        return m1_cleaned, m2_cleaned

    def _solve_crank_angle(self, target, servo_pos):
        """Solves A*cos(a) + B*sin(a) = C for a single linkage."""
        dx = target[0] - servo_pos[0]
        dy = target[1] - servo_pos[1]
        dz = target[2] - servo_pos[2]
        r = self.CRANK_LENGTH
        l = self.ROD_LENGTH

        A = 2 * r * dx
        B = 2 * r * dz
        C = (dx**2 + dy**2 + dz**2 + r**2) - l**2
        
        # Check if the requested angle is physically impossible (rod is too short)
        discriminant = A**2 + B**2 - C**2
        if discriminant < 0:
            raise ValueError("Kinematic Limit Reached! The rod would detach.")

        # Two possible solutions
        # t1 = (B + math.sqrt(discriminant)) / (A + C)
        # t2 = (B - math.sqrt(discriminant)) / (A + C)
        y = B + math.sqrt(discriminant)
        x = A + C
        
        alpha = 2 * math.atan2(y, x)
        return alpha