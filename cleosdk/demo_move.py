# demo_dual_mode.py
import time
import numpy as np
from scipy.spatial.transform import Rotation as R
from cleosdk.cleo import RobotHead

def main():
    # Connect to the Pi (Change "localhost" to your Pi's IP address if running on separate machines)
    head = RobotHead(ip="localhost")

    try:
        print("\n--- 1. Initialization ---")
        print("Centering Head...")
        head.center(time_ms=2000)
        time.sleep(2.5)

        print("\n--- 2. Rotation Matrix ---")
        print("Simulating an AI passing a 3x3 Rotation Matrix directly to the robot...")
        
        # We simulate an AI tracking a target that is 60 degrees Left and 40 degrees Up.
        # The AI generates a 3x3 orthogonal matrix:
        simulated_ai_rotation = R.from_euler('zyx', [20, 20, 20], degrees=True)
        target_matrix = simulated_ai_rotation.as_matrix()
        
        print(f"Generated Matrix:\n{np.round(target_matrix, 2)}")
        
        # The SDK completely handles translating this 3x3 grid of numbers into 
        # differential joint angles for the hardware!
        head.move_from_matrix(target_matrix, time_ms=2000)
        time.sleep(2.5)


        print("\n--- 3. Hardware Mode (Time-Based Profile) ---")
        
        # Look Up and Right
        head.move_head(yaw=90, pitch=0, roll=0, time_ms=1500)
        time.sleep(2.0)
        
        # Look Down and Left with a slight head tilt (roll)
        head.move_head(yaw=-45, pitch=20, roll=0, time_ms=1500)
        time.sleep(2.0)


        print("\n--- 4. Software Mode (Ruckig OTG) ---")
        print("Ruckig generates these waypoints at 100Hz. We can control the 'Jerk' (smoothness).")
        
        # Return to center using Ruckig with a HIGH jerk (Snappy, robotic movement)
        print("-> High Jerk")
        head.move_head_ruckig(
            yaw=45, pitch=10, roll=10, 
            v_max=100,  # Fast top speed
            a_max=400, # Fast acceleration
            j_max=400  # High Jerk (Snappy start/stop)
        )


        # Look around using Ruckig with a LOW jerk (Smooth, organic/biological movement)
        print("-> Low Jerk")
        head.move_head_ruckig(
            yaw=-45, pitch=0, roll=20, 
            v_max=100,  # Medium top speed
            a_max=400,  # Gradual acceleration
            j_max=400   # LOW Jerk (Very slow, easing start/stop)
        )


        print("\n--- 4. The Ruckig Override Advantage ---")
        print("Starting a 5-second movement...")
        head.move_head_ruckig(yaw=-90, pitch=20, roll=0, v_max=200, a_max=400, j_max=400, duration=None, wait=False)
        
        time.sleep(0.5) # Wait just 1 seconds...
        
        print("Interrupting mid-movement! Ruckig blends this perfectly without violently jerking.")
        # Notice we don't need to tell the previous command to stop. 
        # Sending a new Ruckig command instantly recalculates a smooth trajectory from the current physical velocity!
        head.move_head_ruckig(yaw=0, pitch=0, roll=0, v_max=3000, a_max=8000, j_max=30000, duration=None, wait=False)

    except KeyboardInterrupt:
        print("\nDemo interrupted by user.")
        
    finally:
        print("\nCleaning up...")
        # Use the reliable hardware mode to center the robot before shutting down
        head.center(time_ms=1500)
        time.sleep(2.0)
        head.disconnect()
        print("Done.")

if __name__ == "__main__":
    main()

# Blender -> Animationen 