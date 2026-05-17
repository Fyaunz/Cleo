# demo_dual_mode.py
import time
import numpy as np
from scipy.spatial.transform import Rotation as R
from cleo import RobotHead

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
        simulated_ai_rotation = R.from_euler('zyx', [90, 45, 100], degrees=True)
        target_matrix = simulated_ai_rotation.as_matrix()
        
        print(f"Generated Matrix:\n{np.round(target_matrix, 2)}")
        
        # The SDK completely handles translating this 3x3 grid of numbers into 
        # differential joint angles for the hardware!
        head.move_from_matrix(target_matrix, time_ms=2000)
        time.sleep(2.5)


        print("\n--- 3. Hardware Mode (Time-Based Profile) ---")
        
        # Look Up and Right
        head.move_head(yaw=90, pitch=90, roll=90, time_ms=1500)
        time.sleep(2.0)
        
        # Look Down and Left with a slight head tilt (roll)
        head.move_head(yaw=-45, pitch=-45, roll=-90, time_ms=1500)
        time.sleep(2.0)


        print("\n--- 4. Software Mode (Ruckig OTG) ---")
        print("Ruckig generates these waypoints at 50Hz. We can control the 'Jerk' (smoothness).")
        
        # Return to center using Ruckig with a HIGH jerk (Snappy, robotic movement)
        print("-> High Jerk")
        head.move_head_ruckig(
            yaw=0, pitch=0, roll=0, 
            v_max=4000,  # Fast top speed
            a_max=20000, # Fast acceleration
            j_max=60000  # High Jerk (Snappy start/stop)
        )
        time.sleep(10.0)

        # Look around using Ruckig with a LOW jerk (Smooth, organic/biological movement)
        print("-> Low Jerk")
        head.move_head_ruckig(
            yaw=90, pitch=70, roll=120, 
            v_max=4000,  # Medium top speed
            a_max=10000,  # Gradual acceleration
            j_max=1000   # LOW Jerk (Very slow, easing start/stop)
        )
        time.sleep(10.0)


        print("\n--- 4. The Ruckig Override Advantage ---")
        print("Starting a 5-second movement...")
        head.move_head_ruckig(yaw=-90, pitch=-90, roll=45, v_max=2000, a_max=2000, j_max=5000)
        
        time.sleep(1) # Wait just 1 seconds...
        
        print("Interrupting mid-movement! Ruckig blends this perfectly without violently jerking.")
        # Notice we don't need to tell the previous command to stop. 
        # Sending a new Ruckig command instantly recalculates a smooth trajectory from the current physical velocity!
        head.move_head_ruckig(yaw=0, pitch=0, roll=0, v_max=3000, a_max=8000, j_max=30000)
        time.sleep(2.0)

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