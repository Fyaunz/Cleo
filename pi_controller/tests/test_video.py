# pi-daemon/tests/test_video.py
import unittest
import sys
import os
from unittest.mock import MagicMock, patch

sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from network.video import VideoStreamer


class VideoStreamerTestBase(unittest.TestCase):
    """Exercises the real thread with cv2 and ZMQ mocked out."""

    def setUp(self):
        patcher = patch("network.video.cv2")
        self.cv2 = patcher.start()
        self.addCleanup(patcher.stop)

        self.cap = MagicMock()
        self.cap.isOpened.return_value = True
        self.cap.read.return_value = (True, MagicMock())
        self.cv2.VideoCapture.return_value = self.cap
        self.cv2.imencode.return_value = (True, MagicMock())

        self.streamer = VideoStreamer(MagicMock(), port=5557, camera_index=0)
        self.addCleanup(self.streamer.stop)


class TestExplicitStart(VideoStreamerTestBase):
    def test_construction_leaves_the_camera_closed(self):
        """The daemon builds this at boot; nothing may touch the camera yet."""
        self.cv2.VideoCapture.assert_not_called()
        self.assertFalse(self.streamer.is_streaming)

    def test_start_opens_the_camera_and_publishes(self):
        self.assertTrue(self.streamer.start())
        self.assertTrue(self.streamer.is_streaming)
        self.cv2.VideoCapture.assert_called_once_with(0)

    def test_second_start_does_not_open_a_second_camera(self):
        self.streamer.start()
        self.assertFalse(self.streamer.start(), "a redundant start claimed it started the stream")
        self.cv2.VideoCapture.assert_called_once()

    def test_unopenable_camera_raises_instead_of_failing_silently(self):
        """The router turns this into an error reply; a quiet thread death would
        leave the client waiting forever for frames that never come."""
        self.cap.isOpened.return_value = False

        with self.assertRaises(RuntimeError):
            self.streamer.start()

        self.assertFalse(self.streamer.is_streaming)
        self.cap.release.assert_called_once()


class TestStop(VideoStreamerTestBase):
    def test_stop_releases_the_camera(self):
        self.streamer.start()
        thread = self.streamer.thread

        self.assertTrue(self.streamer.stop())
        self.assertFalse(self.streamer.is_streaming)
        self.assertFalse(thread.is_alive(), "grabber thread outlived stop()")
        self.cap.release.assert_called_once()

    def test_stopping_an_idle_streamer_is_harmless(self):
        """main.py's finally block calls this whether or not video ever ran."""
        self.assertFalse(self.streamer.stop())

    def test_stream_can_be_restarted(self):
        """One client stops the stream, the next one asks for it again."""
        self.streamer.start()
        self.streamer.stop()

        self.assertTrue(self.streamer.start())
        self.assertEqual(self.cv2.VideoCapture.call_count, 2)


if __name__ == '__main__':
    unittest.main()
