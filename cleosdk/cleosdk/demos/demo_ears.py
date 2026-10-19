# demo_ears.py -- the two ear end effectors, on both motion paths.
import time
from cleosdk import RobotHead


def main():
    head = RobotHead(ip="cleo.local")

    try:
        print("\n--- 1. Initialization ---")
        head.center_ears(time_ms=1000)
        time.sleep(2.0)

        print("\n--- 2. Hardware Mode (Time-Based Profile) ---")
        # Positive is the same physical direction on both sides: the mounting is
        # mirrored and the SDK hides that.
        print("-> Both ears forward")
        head.move_ears(ear_left=40, ear_right=40, time_ms=800)
        time.sleep(1.2)

        print("-> One ear alone (the other holds its pose)")
        head.move_ears(ear_left=-40, time_ms=800)
        time.sleep(1.2)

        print("\n--- 3. Software Mode (Ruckig OTG) ---")
        print("-> Snappy flick")
        head.move_ears_ruckig(ear_left=60, ear_right=60, v_max=400, a_max=3000, j_max=20000)

        print("-> Slow, organic settle")
        head.move_ears_ruckig(ear_left=150, ear_right=150, v_max=40, a_max=100, j_max=100)

        # Two separate Ruckig generators on the Pi, so neither retimes the other:
        # this returns when the ears land, with the neck still turning.
        head.move_ears_ruckig(ear_left=50, ear_right=-50, v_max=400, a_max=3000, j_max=20000)
        print(f"Ears done; head still moving: {head.is_moving()}")


    except KeyboardInterrupt:
        print("\nDemo interrupted by user.")

    finally:
        print("\nCleaning up...")
        head.center_ears(time_ms=800)
        head.disconnect()
        print("Done.")


if __name__ == "__main__":
    main()
