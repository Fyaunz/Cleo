# pi-daemon/main.py
import time
import zmq
from hal.servo import RobotHead
from hal.controller import KinematicController
from network.command import CommandListener
from network.telemetry import TelemetryPublisher
from network.video import VideoStreamer
from network.router import route_command

def main():
    context = zmq.Context()

    head = RobotHead(device_name='/dev/cu.usbserial-FTAAMM58', servo_ids=[1, 2, 3])
    cmd_listener = CommandListener(context, port=5555)
    telemetry_pub = TelemetryPublisher(context, port=5556)

    controller = KinematicController(robot_head=head, hz=50)
    controller.start()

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
                # Pass the message, the listener (for replies), and the subsystems
                route_command(command_msg, head, cmd_listener, controller)

            # --- B. Handle Outgoing Telemetry ---
            current_time = time.time()
            if current_time - last_telemetry_time >= TELEMETRY_RATE:
                current_state = controller.get_telemetry()
                telemetry_pub.publish(current_state)
                last_telemetry_time = current_time

            time.sleep(0.005)

    except KeyboardInterrupt:
        print("\nShutting down...")
    finally:
        head.shutdown()
        video_pub.stop()
        # context.term()

if __name__ == "__main__":
    main()