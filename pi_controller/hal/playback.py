# pi-daemon/hal/playback.py
import threading
import time

class PlaybackEngine:
    def __init__(self, servo_controller):
        """
        Manages the local 100Hz playback thread to stream frames 
        directly to the KinematicController.
        """
        self.servo_controller = servo_controller
        self.active = False
        self.thread = None

    def play(self, frames):
        """Spawns the background thread to play the animation."""
        # 1. Stop any currently running animation safely
        self.stop()
        
        # 2. Start the new thread
        self.active = True
        self.thread = threading.Thread(
            target=self._worker, 
            args=(frames,),
            daemon=True
        )
        self.thread.start()

    def stop(self):
        """Halts the animation and waits for the thread to close."""
        self.active = False
        if self.thread and self.thread.is_alive():
            self.thread.join()

    def _worker(self, frames):
        """The high-speed local loop running entirely in the Pi's RAM.

        Frames are streamed directly to the servos via go_to() rather than
        through the Ruckig realtime loop. The animations are pre-baked in
        Blender and sampled at 100Hz, so each frame is already the exact
        intended pose. Ruckig is a live trajectory planner that would re-plan
        velocity/acceleration between steps, distorting motion that is already
        correct -- so it is intentionally bypassed here.
        """
        frame_interval = 0.010 # 100Hz clock
        print(f"Local Playback Started: {len(frames)} frames.")

        # 1. Ease to the starting position
        start_frame = frames[0]
        self.servo_controller.go_to(
            yaw=start_frame['yaw'], pitch=start_frame['pitch'], roll=start_frame['roll'],
            t_total=100, t_accel=50
        )
        time.sleep(1.0) 

        # 2. The 100Hz streaming loop
        for frame in frames:
            if not self.active:
                print("Playback aborted by user.")
                break 
                
            start_tick = time.perf_counter()
            
            # Blast the target to the Kinematics Thread
            self.servo_controller.go_to(
                yaw=frame['yaw'], pitch=frame['pitch'], roll=frame['roll'],
                t_total=0, t_accel=0
            )
            
            elapsed = time.perf_counter() - start_tick
            sleep_time = frame_interval - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)

        self.active = False
        print("Local Playback Complete.")