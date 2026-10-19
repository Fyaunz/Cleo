# demo_conversation.py -- the offline German voice loop from audio/tts.py, run through the robot.
"""Listen on the robot's microphone, answer through its speaker, react with the head.

    python -m cleosdk.demos.demo_conversation                  # talk to the robot
    python -m cleosdk.demos.demo_conversation --ip 192.168.1.50
    python -m cleosdk.demos.demo_conversation --follow         # turn towards the speaker
    python -m cleosdk.demos.demo_conversation --model ~/vosk-de

Recognition is Vosk, offline, on the machine running this -- same model as
`audio/tts.py`, found there by default. What changes is where the audio comes
from and goes to: the microphone is the ReSpeaker on the head (`get_audio_chunk`,
already the 16kHz mono Vosk wants) and the answer is played on the head's speaker
(`play_wav`) instead of this laptop's, so the robot is what speaks.

Say "hallo", "test", "wackel", "schau links" / "schau rechts", "guck mich an",
or "tschüss" to end. --follow additionally turns the head towards whoever is
talking while it listens; it is opt-in because it energises the servos, and it
needs --offset measured once for how the array is mounted (see demo_audio).

Needs `vosk` on the client machine -- it is a demo dependency, not an SDK one.
"""
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time

import numpy as np

from cleosdk import CleoError, RobotHead

try:
    from vosk import KaldiRecognizer, Model, SetLogLevel
except ImportError:
    Model = None

# audio/models in the repo, three levels up from cleosdk/cleosdk/demos/
DEFAULT_MODEL = os.path.normpath(os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "audio", "models"))

LEVEL_PITCH = -10.0     # where the head rests between answers
NOD_PITCH = 10.0
YAW_LIMIT = 40.0


def german_voice() -> str:
    """The first German system voice, or "" to leave the default alone."""
    if not shutil.which("say"):
        return ""
    listing = subprocess.run(["say", "-v", "?"], capture_output=True, text=True).stdout
    match = re.search(r"^(.+?)\s{2,}de_DE", listing, re.MULTILINE)
    return match.group(1).strip() if match else ""


def render_tts(text: str, path: str, voice: str) -> bool:
    """Renders `text` to a 16-bit WAV. False if the machine has no TTS.

    pyttsx3 -- what audio/tts.py used -- is deliberately not here: runAndWait()
    plays on this machine, and save_to_file() writes AIFF on macOS.
    """
    if shutil.which("say"):  # macOS
        command = ["say", "-o", path, "--data-format=LEI16@22050",
                   "--file-format=WAVE"]
        if voice:
            command += ["-v", voice]
        command.append(text)
    elif shutil.which("espeak-ng") or shutil.which("espeak"):  # Linux, the Pi
        engine = shutil.which("espeak-ng") or "espeak"
        command = [engine, "-v", "de", "-w", path, text]
    else:
        return False

    subprocess.run(command, check=True)
    return True


def speak(head: RobotHead, text: str, voice: str):
    """Says `text` on the robot's speaker and returns once it has been heard."""
    print(f"\n[Cleo]: {text}")
    with tempfile.TemporaryDirectory() as tmp:
        path = os.path.join(tmp, "speech.wav")
        if not render_tts(text, path, voice):
            print("(no system TTS found -- install espeak-ng, or run this on macOS)")
            return
        head.play_wav(path, wait=True)


def drain_mic(head: RobotHead, seconds: float = 0.4):
    """Throws away what the microphone captured of the robot's own voice.

    The speaker is a hand's width from the array, so every answer is also an
    utterance the recogniser would otherwise transcribe and reply to.
    """
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        head.get_audio_chunk(timeout_ms=50)


def mono(chunk) -> bytes:
    """The block as the single channel Vosk expects."""
    if chunk.channels == 1:
        return chunk.pcm
    return np.ascontiguousarray(chunk.samples[:, 0]).tobytes()


def head_yaw(angle: int, offset: float) -> float:
    """Maps an array angle (0-180, centred on whichever way it faces) to a yaw."""
    return max(-YAW_LIMIT, min(YAW_LIMIT, (90.0 - angle) + offset))


def listen(head: RobotHead, recognizer, follow: bool, offset: float) -> str:
    """Blocks until the recogniser has a finished utterance, and returns it.

    Vosk decides where an utterance ends, so this feeds it blocks as they arrive
    rather than recording a fixed window the way audio/tts.py's
    `recognizer.listen(timeout=5)` did -- the robot's microphone is a stream, and
    consuming it promptly is what keeps the Pi from dropping blocks.
    """
    print("\nListening...", flush=True)
    last_move, last_yaw = 0.0, None

    while True:
        chunk = head.get_audio_chunk(timeout_ms=200)
        if chunk is None:
            continue

        if recognizer.AcceptWaveform(mono(chunk)):
            text = json.loads(recognizer.Result()).get("text", "")
            if text:
                return text
            continue

        partial = json.loads(recognizer.PartialResult()).get("partial", "")
        if partial:
            print(f"\r  ...{partial[-60:]}", end="", flush=True)

        # Turn towards a direction that is both current and new. `speech` is the
        # load-bearing half: the board holds its last angle through silence.
        if not (follow and chunk.direction and chunk.direction.speech):
            continue

        target = head_yaw(chunk.direction.angle, offset)
        now = time.monotonic()
        if now - last_move < 0.5 or (last_yaw is not None and abs(target - last_yaw) < 8):
            continue

        last_move, last_yaw = now, target
        head.move_head_ruckig(yaw=target, pitch=LEVEL_PITCH, roll=0.0, wait=False)


def nod(head: RobotHead):
    head.move_head_ruckig(yaw=0.0, pitch=NOD_PITCH, roll=0.0, duration=0.4)
    head.move_head_ruckig(yaw=0.0, pitch=LEVEL_PITCH, roll=0.0, duration=0.4)


def wiggle_ears(head: RobotHead):
    """A flick of both ears, skipped on a head that has none configured."""
    try:
        head.move_ears_ruckig(ear_left=45, ear_right=45, v_max=400, a_max=3000, j_max=20000)
        head.move_ears_ruckig(ear_left=0, ear_right=0, v_max=400, a_max=3000, j_max=20000)
    except CleoError as e:
        print(f"(no ears: {e})")


def respond(head: RobotHead, text: str, voice: str) -> bool:
    """Acts on one recognised utterance. False ends the conversation."""
    print(f"\n[Du]: {text}")

    # "tschüss" is the dependable one: a small German model hears "stopp" as
    # "shop" about as often as not.
    if any(word in text for word in ("tschüss", "wiedersehen", "stop", "exit")):
        speak(head, "Ich bin müde, bis zum nächsten Mal!", voice)
        head.move_head_ruckig(yaw=0.0, pitch=25.0, roll=0.0, duration=1.2)
        return False

    if "hallo" in text:
        nod(head)
        speak(head, "Hallo! Wie geht es dir?", voice)
    elif "test" in text:
        speak(head, "Das hier ist ein Test.", voice)
    elif "wackel" in text or "ohren" in text:
        wiggle_ears(head)
        speak(head, "Meine Ohren funktionieren.", voice)
    elif "links" in text:
        head.move_head_ruckig(yaw=30.0, pitch=LEVEL_PITCH, roll=0.0, duration=1.0)
        speak(head, "Ich schaue nach links.", voice)
    elif "rechts" in text:
        head.move_head_ruckig(yaw=-30.0, pitch=LEVEL_PITCH, roll=0.0, duration=1.0)
        speak(head, "Ich schaue nach rechts.", voice)
    elif "guck mich an" in text or "schau mich an" in text or "mitte" in text:
        head.move_head_ruckig(yaw=0.0, pitch=LEVEL_PITCH, roll=0.0, duration=1.0)
        speak(head, "Ich schaue dich an.", voice)
    else:
        # A tilt reads as puzzlement, which is what this branch means.
        head.move_head_ruckig(yaw=0.0, pitch=LEVEL_PITCH, roll=12.0, duration=0.6)
        speak(head, f"Ich habe {text} verstanden, "
                    "aber ich habe keine spezifische Antwort dafür.", voice)
        head.move_head_ruckig(yaw=0.0, pitch=LEVEL_PITCH, roll=0.0, duration=0.6)

    return True


def main():
    ip, model_path = "cleo.local", os.environ.get("CLEO_VOSK_MODEL", DEFAULT_MODEL)
    follow, offset = False, 0.0
    args = iter(sys.argv[1:])
    for arg in args:
        if arg == "--ip":
            ip = next(args)
        elif arg == "--model":
            model_path = os.path.expanduser(next(args))
        elif arg == "--follow":
            follow = True
        elif arg == "--offset":
            offset = float(next(args))
        else:
            print(f"Unknown argument: {arg}")
            return 2

    if Model is None:
        print("This demo needs Vosk: pip install vosk (it is a demo dependency, "
              "not an SDK one).")
        return 1
    if not os.path.isdir(model_path):
        print(f"No Vosk model at {model_path} -- pass --model or set CLEO_VOSK_MODEL.")
        return 1

    SetLogLevel(-1)  # the decoder's own chatter would bury the transcript
    print(f"Loading the language model from {model_path} ...")
    model = Model(model_path)
    voice = german_voice()
    print(f"TTS voice: {voice or 'system default'}")

    head = RobotHead(ip=ip)

    # The daemon keeps the ReSpeaker closed until a client asks for it, and
    # reports the format it settled on -- which is what the recogniser is built
    # for, rather than assuming 16kHz.
    fmt = head.start_audio()
    rate = int(fmt.get("mic_rate", 16000))
    print(f"Mic: {rate}Hz x{fmt.get('mic_channels')} | "
          f"Speaker: {fmt.get('speaker_rate')}Hz x{fmt.get('speaker_channels')}")

    recognizer = KaldiRecognizer(model, rate)

    try:
        head.move_head_ruckig(yaw=0.0, pitch=LEVEL_PITCH, roll=0.0, duration=1.5)
        speak(head, "System initialisiert. Ich höre zu.", voice)

        running = True
        while running:
            # Reset after speaking, not before: the recogniser has been fed the
            # robot's own voice and would carry it into the next utterance.
            drain_mic(head)
            recognizer.Reset()
            running = respond(head, listen(head, recognizer, follow, offset), voice)

    except KeyboardInterrupt:
        print("\nStopping...")
    finally:
        head.stop_audio()
        head.center()
        head.disconnect()

    return 0


if __name__ == "__main__":
    sys.exit(main())
