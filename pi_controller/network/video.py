# pi-daemon/network/video.py
"""JPEG frames from the head's camera, published to whoever asks for them.

Two sources, because the Pi's camera and a development laptop's webcam are not
reachable the same way:

    rpicam   `rpicam-vid --codec mjpeg` in a subprocess, with this process
             reading finished JPEGs off its stdout. The Pi path.
    cv2      cv2.VideoCapture, encoding each frame with cv2.imencode. USB
             webcams, and macOS during development.

Why a subprocess on the Pi rather than a library: the Camera Module is owned by
libcamera, and the Python route to it (picamera2) needs the libcamera bindings,
which ship only as distro packages built against the distro's CPython and its
glibc. They are not importable from the Nix-built interpreter devenv provides,
and `pip install picamera2` does not help -- the PyPI package deliberately does
not carry the bindings. A pipe has no ABI, so the entire camera stack stays
inside the Debian binary and this side only reads bytes. That keeps one
environment for the dev machine and the Pi.

It also happens to be cheaper: rpicam-vid emits JPEG already, so the Pi path
publishes frames verbatim and never runs cv2.imencode at all.

Which source is used is decided at start(), not at construction, so a camera
plugged in after boot is still found. CLEO_CAMERA=rpicam|cv2 pins it.
"""
import os
import select
import shutil
import subprocess
import threading
import time
from collections import deque

import zmq

try:
    import cv2
except ImportError:
    # Optional, and only for the cv2 source. A Pi deployment driving the CSI
    # camera through rpicam-vid needs no OpenCV at all; asking for backend
    # "cv2" without it is the one thing that fails, and it says so.
    cv2 = None

# Both sources produce this. Small on purpose: these frames cross a network.
FRAME_WIDTH = 640
FRAME_HEIGHT = 480
FRAME_RATE = 30
JPEG_QUALITY = 80

# rpicam-vid was called libcamera-vid before Bookworm renamed the tools, and
# the old name is still a symlink on plenty of installs. Try both.
RPICAM_BINARIES = ("rpicam-vid", "libcamera-vid")

# How long start() waits for the first JPEG before calling the camera broken.
# The first frame costs a sensor mode switch and AGC/AWB convergence, which is
# comfortably under a second on a Camera Module 3; the rest of this budget is
# for a Pi Zero under load. Well inside the SDK's start_video timeout.
FIRST_FRAME_TIMEOUT = 5.0

# One read syscall's worth. A 640x480 q80 JPEG is roughly 40-60 kB, so this
# pulls a frame in a couple of reads without ever blocking on a full one.
READ_SIZE = 65536

# A desync (or a source that turns out not to be MJPEG at all) must not grow the
# buffer without limit. Far above any single frame at this resolution.
MAX_FRAME_BYTES = 4 * 1024 * 1024

_SOI = b"\xff\xd8"  # start of image
_EOI = b"\xff\xd9"  # end of image


def find_rpicam() -> str | None:
    """Path to the rpicam-vid binary, or None if this machine has no such thing.

    CLEO_RPICAM_BIN overrides the search, which is how the tests point this at a
    fake camera and how a Pi with the tools installed somewhere unusual is told
    where to look.
    """
    override = os.environ.get("CLEO_RPICAM_BIN")
    if override:
        return override

    for name in RPICAM_BINARIES:
        path = shutil.which(name)
        if path:
            return path
    return None


class _MjpegBuffer:
    """Reassembles the JPEGs in an MJPEG byte stream.

    rpicam-vid writes complete JPEGs back to back with no container and no
    frame lengths, so the only framing available is the markers inside the
    format itself: FFD8 opens an image, FFD9 closes it. Every literal FF in the
    entropy-coded data is byte-stuffed as FF 00, so a bare FFD9 really is the
    end of a frame.
    """

    def __init__(self, max_frame_bytes: int = MAX_FRAME_BYTES):
        self._buf = bytearray()
        self._max_frame_bytes = max_frame_bytes

    def feed(self, chunk: bytes) -> None:
        self._buf += chunk

    def take(self) -> bytes | None:
        """The next complete frame, or None if one has not arrived yet."""
        start = self._buf.find(_SOI)
        if start < 0:
            # No frame can begin in what we are holding -- except that the last
            # byte may be the FF of a marker split across two reads.
            del self._buf[:max(0, len(self._buf) - 1)]
            return None

        end = self._buf.find(_EOI, start + 2)
        if end < 0:
            # Keep the buffer anchored at the SOI so the partial frame survives
            # until the rest of it turns up, and drop anything before it.
            del self._buf[:start]
            if len(self._buf) > self._max_frame_bytes:
                print(f"Video: no JPEG end marker in {len(self._buf)} bytes, resyncing.")
                self._buf.clear()
            return None

        frame = bytes(self._buf[start:end + 2])
        del self._buf[:end + 2]
        return frame


class _RpicamSource:
    """The CSI camera, via rpicam-vid writing MJPEG to a pipe."""

    name = "rpicam"

    def __init__(self, binary: str, camera_index: int = 0):
        self.binary = binary
        self.camera_index = camera_index
        self._proc = None
        self._buffer = _MjpegBuffer()
        self._stderr_tail = deque(maxlen=10)
        self._stderr_thread = None
        self._first_frame = None

    def _argv(self) -> list[str]:
        return [
            self.binary,
            "--camera", str(self.camera_index),
            "--codec", "mjpeg",
            "--width", str(FRAME_WIDTH),
            "--height", str(FRAME_HEIGHT),
            "--framerate", str(FRAME_RATE),
            "--quality", str(JPEG_QUALITY),
            # 0 means run until we kill it; the default stops after 5 seconds.
            "--timeout", "0",
            "--nopreview",
            # Push each frame out as it is encoded instead of letting it sit in
            # a stdio buffer, which is the difference between ~30 ms and a
            # third of a second of latency on the wire.
            "--flush",
            "--output", "-",
        ]

    def open(self) -> None:
        """Spawns the camera process and waits for it to produce a frame.

        Raises if it dies or stays silent. Waiting for a real frame rather than
        just a successful spawn is the point: rpicam-vid exits with a message on
        stderr when there is no camera, and a bare Popen() would succeed anyway
        and leave the client subscribed to a socket nothing ever publishes on.
        """
        # bufsize=0 keeps stdout a raw pipe, so a read returns whatever has
        # arrived instead of waiting to fill a buffer.
        self._proc = subprocess.Popen(
            self._argv(),
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            bufsize=0,
        )

        # rpicam-vid is chatty on stderr, and a full stderr pipe blocks the
        # whole process. Drain it, keeping the tail for the error message.
        self._stderr_thread = threading.Thread(
            target=self._drain_stderr, args=(self._proc.stderr,), daemon=True)
        self._stderr_thread.start()

        deadline = time.monotonic() + FIRST_FRAME_TIMEOUT
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                self.close()
                raise RuntimeError(
                    f"{os.path.basename(self.binary)} produced no frame in "
                    f"{FIRST_FRAME_TIMEOUT:.0f}s{self._stderr_hint()}")

            chunk = self._read(timeout=remaining)
            if chunk is None:
                continue
            if not chunk:
                returncode = self._proc.poll()
                self.close()
                raise RuntimeError(
                    f"{os.path.basename(self.binary)} exited "
                    f"({returncode}) without sending a frame{self._stderr_hint()}")

            self._buffer.feed(chunk)
            frame = self._buffer.take()
            if frame is not None:
                self._first_frame = frame
                return

    def frames(self):
        # The frame open() already pulled off the pipe to prove the camera works
        # is a real one; publish it rather than throwing away the wait.
        if self._first_frame is not None:
            frame, self._first_frame = self._first_frame, None
            yield frame

        while True:
            chunk = self._read()
            if not chunk:
                # EOF: the camera process exited, or interrupt() killed it.
                return
            self._buffer.feed(chunk)
            while (frame := self._buffer.take()) is not None:
                yield frame

    def interrupt(self) -> None:
        """Unblocks a grabber thread parked in read().

        A pipe read has no timeout, so unlike the cv2 source this one cannot be
        stopped by clearing a flag -- the thread would sit in the read until the
        camera happened to send something. Killing the process closes the write
        end and the read returns EOF. Safe to call from another thread.
        """
        if self._proc and self._proc.poll() is None:
            self._proc.terminate()

    def close(self) -> None:
        proc, self._proc = self._proc, None
        if proc is None:
            return

        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=2.0)

        # Let the drain finish before the pipe goes away: closing it underneath
        # the reader loses the last lines, which are the ones worth having.
        if self._stderr_thread:
            self._stderr_thread.join(timeout=1.0)

        for pipe in (proc.stdout, proc.stderr):
            if pipe:
                pipe.close()

    def _read(self, timeout: float | None = None) -> bytes | None:
        """Up to READ_SIZE bytes: b'' at EOF, None if the timeout expired first."""
        if self._proc is None:
            return b""  # close() got here first; EOF is the honest answer.

        stdout = self._proc.stdout
        if timeout is not None:
            ready, _, _ = select.select([stdout], [], [], timeout)
            if not ready:
                return None
        return stdout.read(READ_SIZE)

    def _drain_stderr(self, stderr) -> None:
        try:
            for line in stderr:
                text = line.decode(errors="replace").strip()
                if text:
                    self._stderr_tail.append(text)
        except (ValueError, OSError):
            # close() pulled the pipe out from under us. Nothing to report.
            pass

    def _stderr_hint(self) -> str:
        """Whatever the camera said on its way out, for the error message.

        Both callers close() first, so the process is gone and the drain thread
        is about to see EOF -- but "about to" is a race, and the one line that
        explains the failure ("no cameras available") is exactly the line that
        would be missing. Wait for the drain to finish before giving up on it.
        """
        if self._stderr_thread:
            self._stderr_thread.join(timeout=1.0)
        if not self._stderr_tail:
            return ""
        return ": " + " | ".join(self._stderr_tail)


class _Cv2Source:
    """A V4L2 / AVFoundation camera, via OpenCV. USB webcams and the Mac."""

    name = "cv2"

    def __init__(self, camera_index: int = 0):
        self.camera_index = camera_index
        self.cap = None

    def open(self) -> None:
        cap = cv2.VideoCapture(self.camera_index)
        if not cap.isOpened():
            cap.release()
            raise RuntimeError(f"Failed to open camera index {self.camera_index}")

        # Lower resolution to ensure low-latency network streaming
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_WIDTH)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_HEIGHT)
        self.cap = cap

    def frames(self):
        while True:
            ret, frame = self.cap.read()
            if ret:
                ok, buffer = cv2.imencode(
                    ".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
                if ok:
                    yield buffer.tobytes()

            # Limit to ~30 FPS to prevent overwhelming the network. The rpicam
            # source needs no equivalent: --framerate paces the pipe for us.
            time.sleep(1 / FRAME_RATE)

    def interrupt(self) -> None:
        """Nothing to do: cap.read() returns within a frame time on its own.

        Releasing the capture here instead would be releasing it underneath a
        thread that is inside read(), which is not something OpenCV survives.
        stop() joins the thread and the loop releases it on the way out.
        """

    def close(self) -> None:
        cap, self.cap = self.cap, None
        if cap is not None:
            cap.release()


class VideoStreamer:
    """Publishes JPEG frames on a PUB socket, but only while a client wants them.

    The daemon builds this at boot and leaves it idle: grabbing and encoding
    frames nobody subscribes to costs the Pi real CPU, and it keeps the camera
    LED off until someone actually asks. start_video/stop_video drive it.
    """

    def __init__(self, context: zmq.Context, port: int = 5557, camera_index: int = 0,
                 backend: str | None = None):
        self.socket = context.socket(zmq.PUB)
        self.socket.bind(f"tcp://*:{port}")
        self.camera_index = camera_index
        # "auto" resolves at start(), so a camera plugged in after the daemon
        # booted is still found and construction stays free of side effects.
        self.backend = backend or os.environ.get("CLEO_CAMERA", "auto")
        self.running = False
        self.thread = None
        self.source = None
        # start/stop arrive on the daemon's main loop, one at a time, but the
        # lock keeps that from being an assumption the class depends on.
        self._lock = threading.Lock()
        print(f"Video Publisher bound to port {port} "
              f"(Camera: {camera_index}, backend: {self.backend}, idle)")

    @property
    def is_streaming(self) -> bool:
        return self.running

    def _make_source(self):
        backend = self.backend
        if backend == "auto":
            backend = "rpicam" if find_rpicam() else "cv2"

        if backend == "rpicam":
            binary = find_rpicam()
            if binary is None:
                raise RuntimeError(
                    "No rpicam-vid or libcamera-vid on PATH. Install rpicam-apps, "
                    "or set CLEO_CAMERA=cv2 for a USB camera.")
            return _RpicamSource(binary, self.camera_index)

        if backend == "cv2":
            if cv2 is None:
                raise RuntimeError("CLEO_CAMERA=cv2 but opencv-python is not installed.")
            return _Cv2Source(self.camera_index)

        raise RuntimeError(f"Unknown camera backend {backend!r}, expected rpicam, cv2 or auto.")

    def start(self) -> bool:
        """Opens the camera and starts the grabber thread.

        Returns True if this call started the stream, False if it was already
        running, and raises if the camera will not open -- the client asked for
        video and has to hear that it did not get any. Opening here rather than
        inside the thread is what makes that failure reportable; it stalls the
        main loop for as long as the camera takes to enumerate, once, on demand.
        """
        with self._lock:
            if self.running:
                return False

            # Raises on failure, having cleaned up after itself, so a failed
            # start leaves the streamer exactly as idle as it was before.
            source = self._make_source()
            source.open()

            self.source = source
            self.running = True
            self.thread = threading.Thread(target=self._stream_loop, args=(source,), daemon=True)
            self.thread.start()
            print(f"Video stream started ({source.name}).")
            return True

    def _stream_loop(self, source):
        try:
            for frame in source.frames():
                if not self.running:
                    break
                self.socket.send(frame)
        except Exception as exc:  # noqa: BLE001 -- a dying camera must not be silent
            print(f"Video stream ended on error: {exc}")
        finally:
            # Release even if the loop dies on an exception, or the next start()
            # finds the device still busy and the camera stays dark for good.
            source.close()
            # A source that ended by itself (camera unplugged, process killed)
            # leaves the streamer idle rather than claiming to stream, so the
            # next start_video opens a fresh one instead of returning "already
            # running" and publishing nothing.
            self.running = False

    def stop(self) -> bool:
        """Stops the grabber and releases the camera.

        Returns True if this call stopped a running stream, False if there was
        nothing to stop. Holds the lock across the join so a start() racing in
        cannot reopen the camera while the old thread still owns it.
        """
        with self._lock:
            if not self.running:
                return False

            self.running = False
            source, self.source = self.source, None
            thread, self.thread = self.thread, None
            if source:
                source.interrupt()
            if thread:
                thread.join(timeout=2.0)
            print("Video stream stopped.")
            return True
