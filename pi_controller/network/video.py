# pi-daemon/network/video.py
import cv2
import zmq
import threading
import time

class VideoStreamer:
    """Publishes JPEG frames on a PUB socket, but only while a client wants them.

    The daemon builds this at boot and leaves it idle: grabbing and encoding
    frames nobody subscribes to costs the Pi real CPU, and it keeps the camera
    LED off until someone actually asks. start_video/stop_video drive it.
    """

    def __init__(self, context: zmq.Context, port: int = 5557, camera_index: int = 0):
        self.socket = context.socket(zmq.PUB)
        self.socket.bind(f"tcp://*:{port}")
        self.camera_index = camera_index
        self.running = False
        self.thread = None
        # start/stop arrive on the daemon's main loop, one at a time, but the
        # lock keeps that from being an assumption the class depends on.
        self._lock = threading.Lock()
        print(f"Video Publisher bound to port {port} (Camera: {camera_index}, idle)")

    @property
    def is_streaming(self) -> bool:
        return self.running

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

            cap = cv2.VideoCapture(self.camera_index)
            if not cap.isOpened():
                cap.release()
                raise RuntimeError(f"Failed to open camera index {self.camera_index}")

            # Lower resolution to ensure low-latency network streaming
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

            self.running = True
            self.thread = threading.Thread(target=self._stream_loop, args=(cap,), daemon=True)
            self.thread.start()
            print("Video stream started.")
            return True

    def _stream_loop(self, cap):
        try:
            while self.running:
                ret, frame = cap.read()
                if ret:
                    # 1. Compress the raw frame to a JPEG (80% quality)
                    _, buffer = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 80])

                    # 2. Send the raw bytes over ZeroMQ
                    self.socket.send(buffer.tobytes())

                # Limit to ~30 FPS to prevent overwhelming the network
                time.sleep(1/30)
        finally:
            # Release even if the loop dies on an exception, or the next start()
            # finds the device still busy and the camera stays dark for good.
            cap.release()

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
            thread, self.thread = self.thread, None
            if thread:
                thread.join(timeout=2.0)
            print("Video stream stopped.")
            return True
