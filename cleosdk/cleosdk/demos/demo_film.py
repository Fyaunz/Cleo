# demo_film.py -- a filmable run: greeting, ear play, head tilts, camera with face boxes.
"""
    python -m cleosdk.demos.demo_film
    python -m cleosdk.demos.demo_film "Hello, I am Cleo."

The camera view is shown with face detection, which never drives the head. The
sequence runs in its own thread so the video never stalls on a command; press
'q' to stop.
"""
import os
import sys
import tempfile
import threading
import time

import cv2

from cleosdk import RobotHead
from cleosdk.demos.demo_audio import TTS_RATE, beep, render_tts

GREETING = "Hallo, ich bin Cleo. Schoen, dich kennenzulernen."
# Pause before the first move and after the last, so the cut has room either side
LEAD_IN_SEC, LEAD_OUT_SEC = 3.0, 3.0


class Stopped(Exception):
    pass


def choreography(head, text, stop):
    def pause(seconds):
        if stop.wait(seconds):
            raise Stopped

    def step(name):
        if stop.is_set():
            raise Stopped
        print(f"[{time.strftime('%H:%M:%S')}] {name}")

    step("Centering")
    head.center(time_ms=1500)
    head.center_ears(time_ms=1000)
    pause(LEAD_IN_SEC)

    # --- 1. Greeting --------------------------------------------------------
    step("Greeting")
    head.start_audio(mic=False, speaker=True)
    with tempfile.TemporaryDirectory() as tmp:
        path = os.path.join(tmp, "greeting.wav")
        if render_tts(text, path):
            head.play_wav(path, wait=True)
        else:
            print("No system TTS found (say / espeak-ng) -- beeping instead.")
            head.play_audio(beep(), rate=TTS_RATE, wait=True)
    pause(1.0)

    # --- 2. Ears ------------------------------------------------------------
    step("Ears: both forward")
    head.move_ears(ear_left=40, ear_right=40, time_ms=800)
    pause(1.2)

    step("Ears: one alone")
    head.move_ears(ear_left=-40, time_ms=800)
    pause(1.2)

    step("Ears: snappy flick")
    head.move_ears_ruckig(ear_left=60, ear_right=60, v_max=400, a_max=3000, j_max=20000)

    step("Ears: slow settle")
    head.move_ears_ruckig(ear_left=150, ear_right=150, v_max=60, a_max=200, j_max=200)

    step("Ears: asymmetric")
    head.move_ears_ruckig(ear_left=50, ear_right=-50, v_max=400, a_max=3000, j_max=20000)
    pause(1.0)

    # --- 3. Head tilts, ears at 90 ------------------------------------------
    step("Ears to 90")
    head.move_ears_ruckig(ear_left=90, ear_right=90, v_max=150, a_max=600, j_max=2000)
    pause(0.5)

    # Roll stays inside the linkage's reachable ~22 deg
    tilts = [
        ("Tilt left", 0.0, 0.0, 15.0),
        ("Tilt right", 0.0, 0.0, -15.0),
        ("Level", 0.0, 0.0, 0.0),
        ("Nod down", 0.0, 10.0, 0.0),
        ("Nod up", 0.0, -10.0, 0.0),
        ("Curious tilt", 20.0, -5.0, 12.0),
        ("Level", 0.0, 0.0, 0.0),
    ]
    for name, yaw, pitch, roll in tilts:
        step(f"Head: {name}")
        head.move_head_ruckig(yaw, pitch, roll, v_max=60, a_max=200, j_max=400)
        pause(0.6)

    step("Ears to neutral")
    head.center_ears(time_ms=1000)
    pause(LEAD_OUT_SEC)
    step("Sequence done -- press 'q' to quit")


def main():
    text = " ".join(sys.argv[1:]) or GREETING
    head = RobotHead(ip="cleo.local")

    # The daemon keeps the camera off until a client asks for it.
    head.start_video()

    haarcascade_path = os.path.join(os.path.dirname(cv2.__file__), "data", "haarcascade_frontalface_default.xml")
    face_cascade = cv2.CascadeClassifier(haarcascade_path)

    # From here the worker owns the command socket; this thread only reads video.
    stop = threading.Event()
    errors = []

    def run():
        try:
            choreography(head, text, stop)
        except Stopped:
            print("Sequence stopped.")
        except Exception as e:  # surfaced on the main thread after the join
            errors.append(e)
            stop.set()

    worker = threading.Thread(target=run, daemon=True)
    worker.start()

    print("Press 'q' in the video window to quit.")

    try:
        while not (stop.is_set() and errors):
            frame = head.get_video_frame()
            if frame is not None:
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                faces = face_cascade.detectMultiScale(gray, 1.1, 5, minSize=(30, 30))
                for (x, y, w, h) in faces:
                    cv2.rectangle(frame, (x, y), (x + w, y + h), (255, 0, 0), 2)
                    cv2.circle(frame, (int(x + w / 2), int(y + h / 2)), 4, (0, 0, 255), -1)
                cv2.imshow("Cleo - Camera", frame)

            if cv2.waitKey(5) & 0xFF == ord('q'):
                break

    except KeyboardInterrupt:
        print("\nStopping...")
    finally:
        stop.set()
        worker.join()
        cv2.destroyAllWindows()
        head.center(time_ms=1500)
        head.center_ears(time_ms=1000)
        head.disconnect()
        for e in errors:
            print(f"Sequence failed: {e}")


if __name__ == "__main__":
    main()
