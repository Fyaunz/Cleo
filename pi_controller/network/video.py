# pi-daemon/network/video.py
import cv2
import zmq
import threading
import time

class VideoStreamer:
    def __init__(self, context: zmq.Context, port: int = 5557, camera_index: int = 0):
        self.socket = context.socket(zmq.PUB)
        self.socket.bind(f"tcp://*:{port}")
        self.camera_index = camera_index
        self.running = False
        self.thread = None
        print(f"Video Publisher bound to port {port} (Camera: {camera_index})")

    def start(self):
        """Starts the camera grabber in a background thread."""
        self.running = True
        self.thread = threading.Thread(target=self._stream_loop, daemon=True)
        self.thread.start()

    def _stream_loop(self):
        # Index 0 is usually the built-in Mac webcam. 
        cap = cv2.VideoCapture(self.camera_index)
        
        if not cap.isOpened():
            print(f"Failed to open camera index {self.camera_index}")
            return

        # Lower resolution to ensure low-latency network streaming
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

        while self.running:
            ret, frame = cap.read()
            if ret:
                # 1. Compress the raw frame to a JPEG (80% quality)
                _, buffer = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
                
                # 2. Send the raw bytes over ZeroMQ
                self.socket.send(buffer.tobytes())
            
            # Limit to ~30 FPS to prevent overwhelming the network
            time.sleep(1/30) 

        cap.release()

    def stop(self):
        """Safely shuts down the camera thread."""
        self.running = False
        if self.thread:
            self.thread.join()