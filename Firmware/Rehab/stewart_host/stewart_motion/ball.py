"""Planar ball trajectory and delayed vision feedback. Distances in metres."""

from dataclasses import dataclass
import math

import numpy as np
from scipy.interpolate import CubicSpline

from .model import ConfigurationError


ROLLING_GRAVITY = 5 / 7 * 9.80665


class Contour:
    """Circle or measured convex polygon ordered around the plate boundary."""

    def __init__(self, radius, points=None):
        self.radius = float(radius)
        self.vertices = None
        if points is not None:
            vertices = np.asarray(points, dtype=float)
            if (vertices.ndim != 2 or vertices.shape[0] < 3 or vertices.shape[1] != 2
                    or not np.all(np.isfinite(vertices))):
                raise ConfigurationError("Plate contour must contain at least three finite XY vertices")
            edges = np.roll(vertices, -1, axis=0) - vertices
            lengths = np.linalg.norm(edges, axis=1)
            if np.any(lengths <= 1e-9):
                raise ConfigurationError("Plate contour contains duplicate vertices")
            normals = np.column_stack((-edges[:, 1], edges[:, 0])) / lengths[:, None]
            next_edges = np.roll(edges, -1, axis=0)
            cross = edges[:, 0] * next_edges[:, 1] - edges[:, 1] * next_edges[:, 0]
            if np.all(cross < -1e-9):
                self.__init__(radius, vertices[::-1])
                return
            distances = np.sum((vertices[None, :, :] - vertices[:, None, :]) * normals[:, None, :], axis=2)
            if np.any(cross <= 1e-9) or np.any(distances < -1e-9):
                raise ConfigurationError("Plate contour must be ordered and strictly convex")
            self.vertices, self.normals = vertices, normals
        elif not math.isfinite(self.radius) or self.radius <= 0:
            raise ConfigurationError("Plate radius must be positive")

    def distance(self, xy):
        """Return signed distance and an inward normal at the closest boundary."""
        xy = np.asarray(xy, dtype=float)
        if self.vertices is None:
            norm = np.linalg.norm(xy)
            inward = -xy / norm if norm else np.array([-1., 0.])
            return self.radius - norm, inward
        distances = np.sum((xy - self.vertices) * self.normals, axis=1)
        nearest = int(np.argmin(distances))
        return float(distances[nearest]), self.normals[nearest]

    def outline(self):
        if self.vertices is not None:
            return self.vertices.copy()
        angle = np.linspace(0., 2 * np.pi, 100, endpoint=False)
        return self.radius * np.column_stack((np.cos(angle), np.sin(angle)))

    def inside_polygon(self, offset):
        vertices = []
        constants = np.sum(self.vertices * self.normals, axis=1) + offset
        for i in range(len(constants)):
            previous = (i - 1) % len(constants)
            lines = self.normals[[previous, i]]
            vertices.append(np.linalg.solve(lines, constants[[previous, i]]))
        if any(self.distance(xy)[0] + 1e-9 < offset for xy in vertices):
            raise ConfigurationError("Plate is too small for the requested edge margin")
        return np.asarray(vertices)


class BallPath:
    def __init__(self, contour, pattern, margin, circle_radius):
        self.pattern = pattern
        self.radius = None
        self.spline = None
        self.center = np.zeros(2) if contour.vertices is None else np.mean(contour.vertices, axis=0)
        if contour.distance(self.center)[0] <= margin:
            raise ConfigurationError("The ball cannot safely fit at the path centre")
        if pattern == "center":
            self.length = 0.
        elif pattern == "circle" or contour.vertices is None:
            self.radius = contour.distance(self.center)[0] - margin if pattern == "edge" else circle_radius
            if not 0 < self.radius <= contour.distance(self.center)[0] - margin:
                raise ConfigurationError("Requested circle exceeds the inner plate boundary")
            self.length = 2 * math.pi * self.radius
        else:
            vertices = contour.inside_polygon(margin)
            rounded = []
            for i, vertex in enumerate(vertices):
                entry = .15 * vertices[i - 1] + .85 * vertex
                exit_ = .85 * vertex + .15 * vertices[(i + 1) % len(vertices)]
                for u in np.linspace(0., 1., 9):
                    rounded.append((1 - u)**2 * entry + 2 * (1 - u) * u * vertex + u*u * exit_)
                # Keep middle points on long sides so the spline cannot cut across them.
                rounded.extend(np.linspace(exit_, .85 * vertices[(i + 1) % len(vertices)] + .15 * vertex, 12)[1:-1])
            points = np.asarray(rounded + [rounded[0]])
            distances = np.r_[0., np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
            self.length = float(distances[-1])
            self.spline = CubicSpline(distances, points, bc_type="periodic")
            if min(contour.distance(xy)[0] for xy in self.outline(1000)) < margin - .001:
                raise ConfigurationError("Rounded path exceeds the inside contour")

    def evaluate(self, distance):
        """Return position and two derivatives with respect to path distance."""
        if self.pattern == "center":
            return self.center.copy(), np.zeros(2), np.zeros(2)
        if self.spline is not None:
            s = distance % self.length
            return self.spline(s), self.spline(s, 1), self.spline(s, 2)
        angle = distance / self.radius
        rad = np.array([math.cos(angle), math.sin(angle)])
        return self.center + self.radius * rad, np.array([-rad[1], rad[0]]), -rad / self.radius

    def outline(self, n=120):
        if not self.length:
            return [tuple(self.center)]
        return [tuple(self.evaluate(s)[0]) for s in np.linspace(0., self.length, n, endpoint=False)]


@dataclass(frozen=True)
class BallCommand:
    roll_rad: float
    pitch_rad: float
    target_m: tuple
    clearance_m: float | None
    status: str
    laps: int


class BallController:
    @classmethod
    def from_config(cls, config, pattern="edge", *, require_measured=False, speed_m_s=None, circle_radius_m=None):
        return cls(config.get("ball", {}), pattern, require_measured=require_measured,
                   speed_m_s=speed_m_s, circle_radius_m=circle_radius_m)

    def __init__(self, config, pattern, *, require_measured, speed_m_s, circle_radius_m):
        if pattern not in ("center", "circle", "edge"):
            raise ConfigurationError("Unknown ball pattern")
        if require_measured and not config.get("measured", False):
            raise ConfigurationError("Plate contour and ball parameters must be measured")
        if require_measured and not {"ball_radius_m", "vision_uncertainty_m", "max_vision_age_s", "braking_m_s2"} <= config.keys():
            raise ConfigurationError("Ball radius, vision error, delay and braking calibration are required")
        if require_measured and not (config.get("contour_m") or "plate_radius_m" in config):
            raise ConfigurationError("Measured circle radius or polygon is required")
        self.contour = Contour(config.get("plate_radius_m", .19), config.get("contour_m"))
        self.ball_radius = float(config.get("ball_radius_m", .0125))
        self.uncertainty = float(config.get("vision_uncertainty_m", .006))
        self.max_age = float(config.get("max_vision_age_s", .16))
        self.brake = float(config.get("braking_m_s2", .32))
        self.tilt = math.radians(float(config.get("max_tilt_deg", 5.)))
        self.speed = float(config.get("speed_m_s", .075) if speed_m_s is None else speed_m_s)
        self.drag = float(config.get("drag_s_inv", .28))
        self.kp = float(config.get("kp_s_inv2", 1.7))
        self.kd = float(config.get("kd_s_inv", 1.7))
        circle_radius = float(config.get("circle_radius_m", .052) if circle_radius_m is None else circle_radius_m)
        if not all(math.isfinite(v) and v > 0 for v in (self.ball_radius, self.uncertainty, self.max_age,
                                                       self.brake, self.tilt, self.speed, self.drag, circle_radius,
                                                       self.kp, self.kd)):
            raise ConfigurationError("Ball controller parameters must be finite and positive")
        if self.tilt > math.pi / 6 or self.brake > ROLLING_GRAVITY * math.sin(self.tilt) * math.cos(self.tilt):
            raise ConfigurationError("Ball braking estimate exceeds the configured tilt capability")
        self.static_margin = self.ball_radius + self.uncertainty
        self.path_margin = self.static_margin + self.stopping_distance(self.speed) + .014
        self.path = BallPath(self.contour, pattern, self.path_margin, circle_radius)
        self.path_m = tuple(self.path.outline())
        self.outline_m = tuple(map(tuple, self.contour.outline()))
        self.previous_angle = None
        self.travel_angle = 0.
        self.laps = 0

    def stopping_distance(self, speed):
        return speed * self.max_age + speed**2 / (2 * self.brake)

    def reference(self, t):
        initial = 2.
        t = max(t, 0.)
        u = min(t / initial, 1.)
        distance = self.speed * (initial * (u**3 - .5*u**4) + max(t - initial, 0.))
        rate = self.speed * u*u*(3 - 2*u)
        acceleration = self.speed * 6 * u*(1-u) / initial
        p, tangent, curvature = self.path.evaluate(distance)
        return p, rate * tangent, rate**2 * curvature + acceleration * tangent

    def _count_laps(self, point, target):
        if self.path.length and np.linalg.norm(target - point) < .024:
            delta = point - self.path.center
            angle = math.atan2(delta[1], delta[0])
            if self.previous_angle is not None:
                self.travel_angle += (angle - self.previous_angle + math.pi) % (2*math.pi) - math.pi
                self.laps = max(self.laps, int(self.travel_angle / (2*math.pi)))
            self.previous_angle = angle
        else:
            self.previous_angle = None

    def step(self, t_s, xy_m, velocity_m_s, *, age_s=0.):
        p, v, a = self.reference(t_s)
        xy, velocity = np.asarray(xy_m, dtype=float), np.asarray(velocity_m_s, dtype=float)
        if (xy.shape != (2,) or velocity.shape != (2,) or not np.isfinite(xy).all()
                or not np.isfinite(velocity).all() or not 0 <= age_s <= self.max_age):
            self.previous_angle = None
            return BallCommand(0., 0., tuple(p), None, "vision_lost", self.laps)
        distance, _ = self.contour.distance(xy)
        clearance = distance - self.ball_radius
        if clearance <= 0.:
            self.previous_angle = None
            return BallCommand(0., 0., tuple(p), clearance, "outside", self.laps)
        projected = xy + age_s * velocity
        predicted_distance, inward = self.contour.distance(projected)
        outgoing = max(0., -float(np.dot(velocity, inward)))
        limit = self.static_margin + self.stopping_distance(outgoing)
        status = "tracking"
        if predicted_distance <= limit + .004:
            status = "recovering"
            self.previous_angle = None
            command = inward * min(self.brake + self.drag*outgoing,
                                    .2 + 20 * max(0., limit + .004 - predicted_distance)) - 2. * velocity
        else:
            # Preview the known reference to compensate for measured observation latency.
            a += self.kp * (p - projected) + self.kd * (v - velocity) + self.drag * v
            command = a
            self._count_laps(xy, p)
        # In the plate frame gravity rolls toward +X for +pitch and -Y for +roll.
        ax, ay = command
        pitch, roll = ax / ROLLING_GRAVITY, -ay / ROLLING_GRAVITY
        scale = min(1., self.tilt / max(math.hypot(pitch, roll), 1e-12))
        return BallCommand(roll * scale, pitch * scale, tuple(p), clearance, status, self.laps)
