# pi-daemon/main.py
import time
import zmq
from hal.servo import ServoController
from hal.controller import KinematicController
from hal.playback import PlaybackEngine
from network.session import SessionManager
from network.command import CommandListener
from network.telemetry import TelemetryPublisher
from network.video import VideoStreamer
from network.router import route_command

def main():
    context = zmq.Context()

    servo_controller = ServoController(device_name='/dev/cu.usbserial-FTAAMM58', servo_ids=[1, 2, 3])

    session_manager = SessionManager(timeout_sec=30.0)

    cmd_listener = CommandListener(context, port=5555)
    telemetry_pub = TelemetryPublisher(context, port=5556)

    kinematic_controller = KinematicController(servo_controller=servo_controller, hz=100)
    kinematic_controller.start()

    playback = PlaybackEngine(servo_controller=servo_controller)

    video_pub = VideoStreamer(context, port=5557, camera_index=0)
    video_pub.start()

    print("Cleo Daemon Running (Ruckig Enabled).")
    TELEMETRY_RATE = 1.0 / 20 
    last_telemetry_time = time.time()

    try:
        while True:
            # --- A. Handle Incoming Network Commands ---
            command_msg = cmd_listener.get_command()
            if command_msg:
                route_command(command_msg=command_msg,
                              cmd_listener=cmd_listener,
                              session_manager=session_manager,
                              servo_controller=servo_controller,
                              controller=kinematic_controller,
                              playback_engine=playback)

            # --- B. Handle Outgoing Telemetry ---
            current_time = time.time()
            if current_time - last_telemetry_time >= TELEMETRY_RATE:
                current_state = kinematic_controller.get_telemetry()
                telemetry_pub.publish(current_state)
                last_telemetry_time = current_time

            time.sleep(0.005)

    except KeyboardInterrupt:
        print("\nShutting down...")
    finally:
        servo_controller.shutdown()
        video_pub.stop()
        playback.stop()
        # context.term()

if __name__ == "__main__":
    main()