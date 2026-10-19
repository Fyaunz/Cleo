# demo/demo_animation.py
from cleosdk import RobotHead
import json
import os
import time

# Resolved next to this file, so the demo runs from any working directory
ANIMATION = os.path.join(os.path.dirname(__file__), "demosbaked_animation.json")
REPEATS = 1
# Matches PlaybackEngine on the Pi: 1 s ease to the first frame, then 100 Hz
EASE_IN_SEC, FRAME_SEC = 1.0, 0.01

def main():
    head = RobotHead(ip="cleo.local")

    with open(ANIMATION) as f:
        n_frames = len(json.load(f))
    # upload_and_play returns on receipt, so wait out the playback here
    play_time = EASE_IN_SEC + n_frames * FRAME_SEC

    try:
        head.center(time_ms=1500)
        time.sleep(2.0)
        print(f"\nPlaying back '{os.path.basename(ANIMATION)}' ({play_time:.1f}s) x{REPEATS}")
        for i in range(REPEATS):
            head.upload_and_play(ANIMATION)
            time.sleep(play_time)

    except KeyboardInterrupt:
        print("\nPlayback interrupted by user.")
        head.stop_animation()
    finally:
        head.center(time_ms=1500)
        head.disconnect()
        print("Done.")

if __name__ == "__main__":
    main()
