"""Camera and IMU inputs for the Stewart platform desktop application."""

from dataclasses import dataclass
import json
import math
from pathlib import Path
from threading import Event, Lock, Thread
import time


VISION_MAX_AGE_S = 0.15
IMU_MAX_AGE_S = 0.15


@dataclass(frozen=True)
class ImuReading:
    roll_rad: float
    pitch_rad: float


def read_imu(path, *, now_ns=None):
    """Read the latest atomically published sample from an external sensor."""
    try:
        sample = json.loads(Path(path).read_text(encoding="utf-8"))
        now_ns = time.time_ns() if now_ns is None else now_ns
        timestamp_ns = sample["timestamp_ns"]
        if type(timestamp_ns) is not int or not 0 <= now_ns - timestamp_ns <= IMU_MAX_AGE_S * 1e9:
            return None
        angles = [sample["roll_deg"], sample["pitch_deg"]]
        if not all(type(angle) in (int, float) and math.isfinite(angle) and abs(angle) <= 90 for angle in angles):
            return None
        return ImuReading(*(math.radians(angle) for angle in angles))
    except (OSError, ValueError, TypeError, KeyError, OverflowError):
        return None


@dataclass(frozen=True)
class CameraSample:
    captured_s: float
    xy_m: tuple | None
    velocity_m_s: tuple | None
    confidence: float
    preview_ppm: bytes
    ball_radius_m: float

    def fresh(self, now=None):
        age = (time.monotonic() if now is None else now) - self.captured_s
        return self.xy_m is not None and 0 <= age <= VISION_MAX_AGE_S


class BallTracker:
    """Map a color-tracked ball from a calibrated image to the deck XY frame."""

    def __init__(self, config):
        import cv2
        import numpy as np

        self.cv, self.np = cv2, np
        self.matrix = np.asarray(config["camera_matrix"], dtype=float)
        self.distortion = np.asarray(config["distortion"], dtype=float).reshape(-1)
        if (self.matrix.shape != (3, 3) or not np.isfinite(self.matrix).all() or
                self.matrix[0, 0] <= 0 or self.matrix[1, 1] <= 0 or
                len(self.distortion) not in (4, 5, 8, 12, 14) or not np.isfinite(self.distortion).all()):
            raise ValueError("相机内参与畸变参数无效")
        self.image_size = tuple(config["image_size"])
        if len(self.image_size) != 2 or any(type(size) is not int or size <= 0 for size in self.image_size):
            raise ValueError("相机标定分辨率无效")
        self.radius = float(config["ball_radius_m"])
        if not math.isfinite(self.radius) or self.radius <= 0:
            raise ValueError("小球半径无效")
        self.markers = {int(key): tuple(value) for key, value in config["markers_xy_m"].items()}
        coords = np.asarray(list(self.markers.values()), dtype=np.float32)
        if (len(coords) < 4 or coords.shape[1:] != (2,) or not np.isfinite(coords).all() or
                len(set(self.markers.values())) != len(coords) or cv2.contourArea(cv2.convexHull(coords)) <= 0):
            raise ValueError("需要至少四个不同位置的盘面标记")
        self.bounds = cv2.convexHull(coords)
        self.low = self._hsv(config["hsv_lower"])
        self.high = self._hsv(config["hsv_upper"])
        if np.any(self.low > self.high):
            raise ValueError("HSV 下限须小于或等于上限")
        self.area_min, self.area_max = map(float, config.get("ball_area_px", (24, 20000)))
        if not 0 < self.area_min < self.area_max < math.inf:
            raise ValueError("小球图像面积范围无效")
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.detector = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())
        self.previous = None
        self.velocity = None

    def _hsv(self, value):
        if (len(value) != 3 or any(type(v) is not int or not 0 <= v <= limit
                                   for v, limit in zip(value, (179, 255, 255)))):
            raise ValueError("HSV 阈值无效")
        return self.np.asarray(value, dtype=self.np.uint8)

    def _pose(self, frame):
        cv, np = self.cv, self.np
        corners, ids, _ = self.detector.detectMarkers(cv.cvtColor(frame, cv.COLOR_BGR2GRAY))
        if ids is None:
            return None
        pixels, positions = [], []
        used = set()
        for tag, number in zip(corners, ids[:, 0]):
            if number in self.markers and number not in used:
                # Marker diagonals intersect at the perspective-correct center.
                points = np.column_stack((tag.reshape(4, 2), np.ones(4)))
                center = np.cross(np.cross(points[0], points[2]), np.cross(points[1], points[3]))
                if abs(center[-1]) > 1e-9:
                    pixels.append(center[:2] / center[-1])
                    positions.append((*self.markers[number], 0.0))
                    used.add(number)
        if len(pixels) < 4:
            return None
        pixels, positions = np.asarray(pixels), np.asarray(positions)
        if cv.contourArea(cv.convexHull(pixels.astype(np.float32))) <= 100:
            return None
        good, rvec, tvec = cv.solvePnP(positions, pixels, self.matrix, None, flags=cv.SOLVEPNP_IPPE)
        if not good:
            return None
        predicted, _ = cv.projectPoints(positions, rvec, tvec, self.matrix, None)
        if np.linalg.norm(predicted[:, 0, :] - pixels, axis=1).max() > 3:
            return None
        rotation, _ = cv.Rodrigues(rvec)
        origin = -rotation.T @ tvec.ravel()
        if (rotation @ positions.T + tvec)[2].min() <= 0 or origin[2] <= self.radius:
            return None
        return rotation, origin

    def _ball(self, frame, pose):
        cv, np = self.cv, self.np
        hsv = cv.cvtColor(frame, cv.COLOR_BGR2HSV)
        mask = cv.inRange(hsv, self.low, self.high)
        mask = cv.morphologyEx(mask, cv.MORPH_OPEN, np.ones((3, 3), np.uint8))
        contours, _ = cv.findContours(mask, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)
        rotation, origin = pose
        matches = []
        for contour in contours:
            area = cv.contourArea(contour)
            perimeter = cv.arcLength(contour, True)
            if not self.area_min <= area <= self.area_max or perimeter <= 0:
                continue
            circularity = min(1.0, 4 * math.pi * area / perimeter**2)
            if circularity < 0.50:
                continue
            moment = cv.moments(contour)
            pixel = moment["m10"] / moment["m00"], moment["m01"] / moment["m00"]
            ray = rotation.T @ np.linalg.solve(self.matrix, (*pixel, 1))
            if abs(ray[2]) < 1e-8:
                continue
            scale = (self.radius - origin[2]) / ray[2]
            point = origin + scale * ray
            xy = tuple(map(float, point[:2]))
            if (scale > 0 and np.isfinite(point).all() and
                    cv.pointPolygonTest(self.bounds, xy, True) >= -self.radius):
                matches.append((xy, circularity, pixel))
        return matches[0] if len(matches) == 1 else None

    def track(self, frame, captured_s):
        cv, np = self.cv, self.np
        if frame.shape[1::-1] != self.image_size:
            raise ValueError("实际相机分辨率与标定不一致")
        frame = cv.undistort(frame, self.matrix, self.distortion)
        pose = self._pose(frame)
        found = self._ball(frame, pose) if pose is not None else None
        xy, confidence = None, 0.0
        if found:
            xy, confidence, pixel = found
            if self.previous is not None:
                old_time, old_xy = self.previous
                dt = captured_s - old_time
                if 0 < dt <= VISION_MAX_AGE_S:
                    instant = (np.asarray(xy) - old_xy) / dt
                    self.velocity = instant if self.velocity is None else 0.4 * self.velocity + 0.6 * instant
                else:
                    self.velocity = None
            self.previous = captured_s, np.asarray(xy)
            cv.circle(frame, tuple(round(value) for value in pixel), 12, (0, 225, 255), 2)
        else:
            self.previous = self.velocity = None
        width = min(frame.shape[1], 440)
        height = round(width * frame.shape[0] / frame.shape[1])
        preview = cv.resize(frame, (width, height), interpolation=cv.INTER_AREA)
        rgb = cv.cvtColor(preview, cv.COLOR_BGR2RGB)
        ppm = f"P6\n{width} {height}\n255\n".encode("ascii") + rgb.tobytes()
        return CameraSample(captured_s, xy, None if self.velocity is None else tuple(self.velocity),
                            confidence, ppm, self.radius)


class CameraWorker:
    def __init__(self, config_path):
        self.config_path = Path(config_path)
        self.lock = Lock()
        self.done = Event()
        self.sample, self.error = None, None
        self.thread = Thread(target=self._capture, daemon=True, name="stewart-camera")

    def start(self):
        self.thread.start()

    def snapshot(self):
        with self.lock:
            return self.sample, self.error

    def close(self):
        self.done.set()

    def _capture(self):
        camera = None
        try:
            config = json.loads(self.config_path.read_text(encoding="utf-8"))
            if config.get("calibrated") is not True:
                raise ValueError("需要已完成的相机标定")
            tracker = BallTracker(config)
            cv = tracker.cv
            camera = cv.VideoCapture(int(config["camera_index"]))
            for property_id, value in zip((cv.CAP_PROP_FRAME_WIDTH, cv.CAP_PROP_FRAME_HEIGHT), tracker.image_size):
                camera.set(property_id, value)
            if not camera.isOpened():
                raise RuntimeError("无法打开相机")
            while not self.done.is_set():
                ok, frame = camera.read()
                if not ok:
                    raise RuntimeError("相机读取中断")
                sample = tracker.track(frame, time.monotonic())
                with self.lock:
                    self.sample = sample
        except Exception as error:
            with self.lock:
                self.error = str(error)
                self.sample = None
        finally:
            if camera is not None:
                camera.release()
