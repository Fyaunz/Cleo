# demo_track.py -- face detection on the head's camera, optionally followed by the head.
"""
    python -m cleosdk.demos.demo_track           # display only, the head stays still
    python -m cleosdk.demos.demo_track --move    # the head follows the largest face
"""
import cv2
import sys
import time
import os
from cleosdk import RobotHead

# Tuning Parameter: P-Gain
# Converts "Pixel Error" into "Degrees of Movement"
P_GAIN = 0.02
# Pixel error below which the head holds still, so it doesn't jitter on a centred face
DEADBAND_PX = 20
# Flip if the head turns away from the face instead of towards it
YAW_SIGN, PITCH_SIGN = -1.0, -1.0
YAW_LIMIT, PITCH_LIMIT = 45.0, 20.0
# Minimum time between move commands: each one is a network round trip
SEND_INTERVAL = 0.05
START_PITCH = -10.0


def clamp(value, limit):
    return max(-limit, min(limit, value))


def main():
    move = "--move" in sys.argv[1:]
    head = RobotHead(ip="cleo.local")

    # The daemon keeps the camera off until a client asks for it.
    head.start_video()

    # Load the Face Detection AI
    haarcascade_path = os.path.join(os.path.dirname(cv2.__file__), "data", "haarcascade_frontalface_default.xml")
    face_cascade = cv2.CascadeClassifier(haarcascade_path)

    # Start from a known pose; the target below is tracked locally from here
    if move:
        head.move_head_ruckig(yaw=0.0, pitch=START_PITCH, roll=0.0)
        time.sleep(1.5)
    target_yaw, target_pitch = 0.0, START_PITCH
    last_send = 0.0

    print("ZeroMQ Tracking Started." if move else "Display only -- pass --move to let the head follow.")
    print("Looking for faces... Press 'q' to quit.")

    try:
        while True:
            frame = head.get_video_frame()

            # asynchronous, might occasionally get None
            if frame is None:
                if cv2.waitKey(10) & 0xFF == ord('q'):
                    break
                continue

            # Setup Dimensions
            height, width, _ = frame.shape
            center_x, center_y = int(width / 2), int(height / 2)

            # Process Image
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            faces = face_cascade.detectMultiScale(gray, 1.1, 5, minSize=(30, 30))

            # Center UI
            cv2.line(frame, (center_x - 15, center_y), (center_x + 15, center_y), (0, 255, 0), 2)
            cv2.line(frame, (center_x, center_y - 15), (center_x, center_y + 15), (0, 255, 0), 2)

            # Handle Detections
            if len(faces) > 0:
                # Target the largest face, which is usually the closest person
                (x, y, w, h) = max(faces, key=lambda f: f[2] * f[3])
                face_center_x = int(x + w / 2)
                face_center_y = int(y + h / 2)

                # Target UI
                cv2.rectangle(frame, (x, y), (x + w, y + h), (255, 0, 0), 2)
                cv2.circle(frame, (face_center_x, face_center_y), 4, (0, 0, 255), -1)
                cv2.line(frame, (center_x, center_y), (face_center_x, face_center_y), (0, 255, 255), 1)

                # Distance from center -> Error
                error_x = face_center_x - center_x
                error_y = center_y - face_center_y

                # Step the target towards the face and let Ruckig chase it. Without
                # --move the head never turns, so the error never shrinks: accumulating
                # it would only run the target into its limits.
                if move and abs(error_x) > DEADBAND_PX:
                    target_yaw = clamp(target_yaw + YAW_SIGN * error_x * P_GAIN, YAW_LIMIT)
                if move and abs(error_y) > DEADBAND_PX:
                    target_pitch = clamp(target_pitch + PITCH_SIGN * error_y * P_GAIN, PITCH_LIMIT)

                now = time.monotonic()
                if move and now - last_send >= SEND_INTERVAL:
                    head.move_head_ruckig(target_yaw, target_pitch, 0.0, wait=False)
                    last_send = now

                if not move:
                    status_text = f"Offset x: {error_x:+d} px | y: {error_y:+d} px"
                    cv2.putText(frame, status_text, (20, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)

            # Display Target
            if move:
                status_text = f"Yaw: {target_yaw:+.1f} | Pitch: {target_pitch:+.1f}"
                cv2.putText(frame, status_text, (20, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)

            # Show the Result
            cv2.imshow("Cleo SDK - ZeroMQ Face Tracking", frame)

            # Break loop on 'q'
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break

    except KeyboardInterrupt:
        print("\nStopping Demo...")
    finally:
        cv2.destroyAllWindows()
        if move:
            head.center()
        head.disconnect()

if __name__ == "__main__":
    main()
