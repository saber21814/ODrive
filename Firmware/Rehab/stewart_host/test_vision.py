import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from vision import BallTracker, CameraSample, read_imu


class SensorTest(unittest.TestCase):
    def test_imu_requires_fresh_finite_atomic_sample(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / "imu.json"
            now = 1_000_000_000
            self.assertIsNone(read_imu(path, now_ns=now))
            sample = {"timestamp_ns": now - 10_000_000, "roll_deg": 1.25, "pitch_deg": -2.5}

            def read():
                path.write_text(json.dumps(sample), encoding="utf-8")
                return read_imu(path, now_ns=now)

            reading = read()
            self.assertAlmostEqual(reading.roll_rad, math.radians(1.25))
            self.assertAlmostEqual(reading.pitch_rad, math.radians(-2.5))
            sample["pitch_deg"] = float("inf")
            self.assertIsNone(read())
            sample["pitch_deg"] = 0
            sample["timestamp_ns"] = now - 150_000_001
            self.assertIsNone(read())
            sample["timestamp_ns"] = now + 1
            self.assertIsNone(read())

    def test_camera_snapshot_freshness(self):
        frame = CameraSample(10, (0.1, 0.1), (0, 0), 0.99, b"", 0.0125)
        self.assertTrue(frame.fresh(10.01))
        self.assertFalse(frame.fresh(10.16))
        self.assertFalse(frame.fresh(9.99))
        missing = CameraSample(10, None, None, 0, b"", 0.0125)
        self.assertFalse(missing.fresh(10.01))

    def test_calibrated_marker_projection_and_visual_loss(self):
        try:
            import cv2
            import numpy as np
        except ImportError:
            self.skipTest("optional OpenCV dependency not present")
        if not hasattr(getattr(cv2, "aruco", None), "ArucoDetector"):
            self.skipTest("OpenCV ArUco detector not present")

        config = {
            "camera_matrix": [[1000, 0, 320], [0, 1000, 240], [0, 0, 1]],
            "distortion": [0] * 5, "image_size": [640, 480], "ball_radius_m": 0.0125,
            "markers_xy_m": {0: [-0.14, -0.14], 1: [0.14, -0.14], 2: [0.14, 0.14], 3: [-0.14, 0.14]},
            "hsv_lower": [5, 100, 100], "hsv_upper": [30, 255, 255],
        }
        frame = np.full((480, 640, 3), 245, dtype=np.uint8)
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        for tag, (x, y) in config["markers_xy_m"].items():
            px, py = round(320 + 1000 * x), round(240 - 1000 * y)
            marker = cv2.aruco.generateImageMarker(dictionary, tag, 30)
            frame[py - 15:py + 15, px - 15:px + 15, :] = marker[:, :, None]
        with_ball = frame.copy()
        cv2.circle(with_ball, (350, 220), 12, (0, 160, 255), -1)

        tracker = BallTracker(config)
        found = tracker.track(with_ball, 10.0)
        self.assertIsNotNone(found.xy_m)
        self.assertAlmostEqual(found.xy_m[0], 0.03, delta=0.002)
        self.assertAlmostEqual(found.xy_m[1], 0.02, delta=0.002)
        self.assertTrue(found.preview_ppm.startswith(b"P6\n"))
        cv2.circle(with_ball, (300, 270), 12, (0, 160, 255), -1)
        self.assertIsNone(tracker.track(with_ball, 10.03).xy_m)
        self.assertIsNone(tracker.track(frame, 10.06).xy_m)
