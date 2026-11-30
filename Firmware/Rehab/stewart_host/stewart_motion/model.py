"""SI units internally. Rotations map platform-local coordinates into base frame."""
from dataclasses import dataclass
from copy import deepcopy
from pathlib import Path
import json
import numpy as np
from scipy.spatial.transform import Rotation


class ConfigurationError(ValueError):
    pass


class PlanRejected(ValueError):
    pass


def six(value, name):
    a = np.broadcast_to(np.asarray(value, dtype=float), (6,)).copy()
    if not np.all(np.isfinite(a)):
        raise ConfigurationError(f"{name}: values must be finite")
    return a


def load_config(path):
    with Path(path).open(encoding="utf-8-sig") as f:
        data = json.load(f, parse_constant=lambda value: (_ for _ in ()).throw(ConfigurationError(f"Nonfinite JSON constant: {value}")))
    return normalize_config(data) if isinstance(data, dict) and "controller" in data else data


def normalize_config(config):
    c = deepcopy(config)
    # Old result snapshots remain replayable when stop-monitor fields are added.
    for key, value in {"stop_velocity_threshold_mm_s": .05, "stop_settle_s": .1, "stop_timeout_s": 5}.items():
        c.setdefault("controller", {}).setdefault(key, value)
    return c


def validate_config(config):
    def scalar(group, key):
        value = config.get(group, {}).get(key)
        if isinstance(value, bool) or not isinstance(value, (int, float, np.number)) or not np.isfinite(value):
            raise ConfigurationError(f"{group}.{key} must be a finite number")
        return value
    def finite_tree(value, path="config"):
        if isinstance(value, dict):
            for key, child in value.items():
                finite_tree(child, path+"."+key)
        elif isinstance(value, list):
            for child in value:
                finite_tree(child, path)
        elif isinstance(value, (int, float, np.number)) and not np.isfinite(value):
            raise ConfigurationError(f"{path}: nonfinite parameter")
    finite_tree(config)
    for group, keys in {
        "controller": ["tracking_trip_mm", "tracking_trip_persistence_s", "feedback_timeout_s", "stop_velocity_threshold_mm_s", "stop_settle_s", "stop_timeout_s"],
        "simulation": ["control_dt_s", "integration_dt_s"],
        "limits": ["condition_warning", "condition_reject"],
        "feedback": ["fg_mm_per_count"]
    }.items():
        for key in keys:
            if scalar(group, key) <= 0:
                raise ConfigurationError(f"{group}.{key} must be positive")
    for group, keys in {
        "controller": ["position_kp_s_inv"],
        "actuator": ["command_delay_s", "velocity_time_constant_s", "minimum_effective_speed_mm_s", "backlash_mm"],
        "feedback": ["noise_std_mm", "quantization_mm", "fg_startup_s"]
    }.items():
        for key in keys:
            if scalar(group, key) < 0:
                raise ConfigurationError(f"{group}.{key} must be nonnegative")
    if config["limits"]["condition_warning"] >= config["limits"]["condition_reject"]:
        raise ConfigurationError("Condition warning must be less than rejection threshold")
    fault_time = config["simulation"].get("fault_start_s")
    if fault_time is not None and fault_time < 0:
        raise ConfigurationError("fault_start_s must be nonnegative or null")


def _axis_vectors(value, name):
    axes = np.asarray(value, dtype=float)
    if (axes.shape != (6, 3) or not np.isfinite(axes).all()
            or not np.allclose(np.linalg.norm(axes, axis=1), 1., rtol=0, atol=1e-4)):
        raise ConfigurationError(f"{name} must contain six unit vectors")
    return axes / np.linalg.norm(axes, axis=1)[:, None]


def _dot_each(left, right):
    return np.einsum("ij,ij->i", left, right)


def _point_segment_distance(point, start, direction, length_squared):
    offset = point - start
    fraction = np.clip(_dot_each(offset, direction) / length_squared, 0., 1.)
    return np.linalg.norm(offset - fraction[:, None] * direction, axis=1)


def _segment_clearances(bases, tops, first, second):
    """Closest finite centreline distances between indexed rod pairs."""
    start1, start2 = bases[first], bases[second]
    end1, end2 = tops[first], tops[second]
    u, v = end1 - start1, end2 - start2
    w = start1 - start2
    a, b, c = _dot_each(u, u), _dot_each(u, v), _dot_each(v, v)
    d, e = _dot_each(u, w), _dot_each(v, w)
    determinant = a * c - b*b
    valid = determinant > (a * c) * 1e-12
    s = np.divide(b*e - c*d, determinant, out=np.zeros_like(d), where=valid)
    t = np.divide(a*e - b*d, determinant, out=np.zeros_like(d), where=valid)
    interior = valid & (s >= 0.) & (s <= 1.) & (t >= 0.) & (t <= 1.)
    separation = w + s[:, None]*u - t[:, None]*v
    return np.minimum.reduce((
        np.where(interior, np.linalg.norm(separation, axis=1), np.inf),
        _point_segment_distance(start1, start2, v, c),
        _point_segment_distance(end1, start2, v, c),
        _point_segment_distance(start2, start1, u, a),
        _point_segment_distance(end2, start1, u, a),
    ))


class JointEnvelope:
    """Measured axial joint cones and conservative cylindrical rod capsules."""

    def __init__(self, envelope):
        if not isinstance(envelope, dict):
            raise ConfigurationError("Joint envelope must be an object")
        try:
            self.base_axes = _axis_vectors(envelope["base_joint_axes"], "base_joint_axes")
            self.top_axes = _axis_vectors(envelope["top_joint_axes"], "top_joint_axes")
            base_angle = six(envelope["base_max_angle_deg"], "base_max_angle_deg")
            top_angle = six(envelope["top_max_angle_deg"], "top_max_angle_deg")
            radius_mm = six(envelope["rod_radius_mm"], "rod_radius_mm")
            margin_mm = np.asarray(envelope["rod_pair_margin_mm"], dtype=float)
            if margin_mm.shape not in ((), (6, 6)):
                raise ValueError("rod_pair_margin_mm must be a scalar or a 6 x 6 matrix")
            margin_mm = np.broadcast_to(margin_mm, (6, 6))
        except (KeyError, TypeError, ValueError) as error:
            raise ConfigurationError(f"Invalid joint envelope: {error}") from error
        if (np.any(base_angle <= 0.) or np.any(base_angle >= 90.)
                or np.any(top_angle <= 0.) or np.any(top_angle >= 90.)):
            raise ConfigurationError("Joint cone angles must lie between 0 and 90 degrees")
        if (np.any(radius_mm <= 0.) or not np.isfinite(margin_mm).all() or np.any(margin_mm < 0.)
                or not np.allclose(margin_mm, margin_mm.T, rtol=0., atol=1e-9)):
            raise ConfigurationError("Rod radii must be positive and pair clearances symmetric and nonnegative")
        self.base_cosine = np.cos(np.deg2rad(base_angle))
        self.top_cosine = np.cos(np.deg2rad(top_angle))
        self.first, self.second = np.triu_indices(6, k=1)
        self.clearance = (radius_mm[self.first] + radius_mm[self.second] + margin_mm[self.first, self.second]) / 1000.

    def problem(self, bases, tops, rotation):
        rod_vectors = tops - bases
        length = np.linalg.norm(rod_vectors, axis=1)
        if np.any(length <= 1e-12) or not np.isfinite(length).all():
            return "invalid rod length in joint envelope"
        directions = rod_vectors / length[:, None]
        base_exceeded = np.flatnonzero(_dot_each(directions, self.base_axes) < self.base_cosine - 1e-12)
        if base_exceeded.size:
            return f"base joint angle exceeded on rod {base_exceeded[0] + 1}"
        top_exceeded = np.flatnonzero(_dot_each(-directions @ rotation, self.top_axes) < self.top_cosine - 1e-12)
        if top_exceeded.size:
            return f"top joint angle exceeded on rod {top_exceeded[0] + 1}"
        pairs = _segment_clearances(bases, tops, self.first, self.second)
        close = np.flatnonzero(pairs < self.clearance - 1e-12)
        if close.size:
            pair = close[0]
            return f"rod collision clearance exceeded between rods {self.first[pair] + 1} and {self.second[pair] + 1}"
        return None


@dataclass
class Pose:
    position: np.ndarray
    rotation: np.ndarray

    def copy(self):
        return Pose(self.position.copy(), self.rotation.copy())


class Platform:
    def __init__(self, config, require_measured=False):
        config = normalize_config(config)
        validate_config(config)
        self.config = config
        g, c, limits = config["geometry"], config["calibration"], config["limits"]
        b = []
        for a in np.deg2rad(g["base_medians_deg"]):
            u = np.array([np.cos(a), np.sin(a)])
            v = np.array([-np.sin(a), np.cos(a)])
            for sign in (-1, 1):
                xy = g["median_radius_mm"] * u + sign * g["side_offset_mm"] * v
                b.append([*xy, 0])
        b = np.asarray(b, dtype=float)
        r_install = Rotation.from_euler("z", -g["top_clockwise_rotation_deg"], degrees=True).as_matrix()
        # Installation offset is baked into local anchor coordinates once.
        p = b @ r_install.T
        if g.get("base_joint_xyz_mm") is not None:
            b = np.asarray(g["base_joint_xyz_mm"], dtype=float)
        if g.get("top_joint_xyz_mm") is not None:
            p = np.asarray(g["top_joint_xyz_mm"], dtype=float)
        if b.shape != (6, 3) or p.shape != (6, 3) or not np.isfinite([b, p]).all():
            raise ConfigurationError("Anchor arrays must be finite 6x3 coordinates")
        self.B, self.P = b / 1000, p / 1000
        raw_pair = g["top_for_base_one_based"]
        if sorted(raw_pair) != [1, 2, 3, 4, 5, 6]:
            raise ConfigurationError("Pairing must be a permutation of 1..6")
        self.pairing = np.asarray(raw_pair, dtype=int) - 1
        self.Paired = self.P[self.pairing]
        self.scale = float(np.sqrt(np.mean(np.sum(self.Paired ** 2, axis=1))))
        if self.scale < 1e-6:
            raise ConfigurationError("Degenerate platform anchor geometry")
        lo, hi = c.get("joint_center_min_mm"), c.get("joint_center_max_mm")
        if (lo is None) != (hi is None):
            raise ConfigurationError("Both assembled joint-center limits must be provided together")
        self.measured = lo is not None and hi is not None
        if require_measured and not self.measured:
            raise ConfigurationError("Assembled joint-center lengths are UNMEASURED; demo cannot pass real geometry checks")
        envelope = config.get("envelope")
        if require_measured and envelope is None:
            raise ConfigurationError("Measured joint axes, cone angles and rod collision clearances are required")
        self.envelope = JointEnvelope(envelope) if envelope is not None else None
        source = c if self.measured else config["demo"]
        self.hard_min = six(source["joint_center_min_mm"], "minimum center length") / 1000
        self.hard_max = six(source["joint_center_max_mm"], "maximum center length") / 1000
        margin = six(limits["software_margin_mm"], "margin") / 1000
        if np.any(self.hard_min <= 0) or np.any(margin < 0):
            raise ConfigurationError("Lengths must be positive and margins nonnegative")
        self.low, self.high = self.hard_min + margin, self.hard_max - margin
        if np.any(self.low >= self.high):
            raise ConfigurationError("Length range is empty after software margins")
        self.vmax = six(limits["max_speed_mm_s"], "speed") / 1000
        self.amax = six(limits["max_acceleration_mm_s2"], "acceleration") / 1000
        if np.any(self.vmax <= 0) or np.any(self.amax <= 0):
            raise ConfigurationError("Speed and acceleration limits must be positive")
        h = c.get("home_height_mm")
        if h is None:
            # A deterministic balanced height for the default symmetric model.
            # Custom noncoplanar models require an explicitly measured home height.
            d = np.linalg.norm(self.Paired[:, :2] - self.B[:, :2], axis=1)
            mid = (self.hard_min + self.hard_max) / 2
            if np.any(mid <= d) or np.any(abs(self.B[:, 2]) > 1e-12) or np.any(abs(self.Paired[:, 2]) > 1e-12):
                raise ConfigurationError("Supply home_height_mm for this geometry")
            h = float(np.median(np.sqrt(mid ** 2 - d ** 2))) * 1000
        self.home = Pose(np.array([0., 0., float(h) / 1000]), np.eye(3))
        reason = self.pose_problem(self.home)
        if reason:
            raise ConfigurationError("Home pose: " + reason)

    def inverse(self, pose):
        return np.linalg.norm(pose.position + self.Paired @ pose.rotation.T - self.B, axis=1)

    def jacobian(self, pose, normalized=False):
        r = self.Paired @ pose.rotation.T
        legs = pose.position + r - self.B
        length = np.linalg.norm(legs, axis=1)
        if np.any(length < 1e-12):
            raise ValueError("Zero-length leg")
        u = legs / length[:, None]
        j = np.c_[u, np.cross(r, u)]
        if normalized:
            j[:, 3:] /= self.scale
        return j

    def condition(self, pose):
        return float(np.linalg.cond(self.jacobian(pose, normalized=True)))

    def pose_problem(self, pose):
        length = self.inverse(pose)
        if not np.isfinite(length).all():
            return "nonfinite inverse kinematics"
        if np.any(length < self.low - 1e-10) or np.any(length > self.high + 1e-10):
            return "joint-center length outside configured software range"
        if self.condition(pose) > self.config["limits"]["condition_reject"]:
            return "near-singular normalized velocity Jacobian"
        return self.envelope_problem(pose)

    def envelope_problem(self, pose):
        if self.envelope is None:
            return None
        tops = pose.position + self.Paired @ pose.rotation.T
        return self.envelope.problem(self.B, tops, pose.rotation)

    def forward(self, lengths, previous, max_iterations=20):
        """Damped local Newton solve on SE(3), retaining the previous solution branch.

        Returns (pose_or_None, max_length_residual_m, iterations).
        Never substitutes target pose after a failed solve.
        """
        target = np.asarray(lengths, dtype=float)
        if target.shape != (6,) or not np.isfinite(target).all() or np.any(target <= 0):
            return None, float("inf"), 0
        p = previous.copy()
        for iteration in range(max_iterations + 1):
            if not np.isfinite(p.position).all() or not np.isfinite(p.rotation).all() or np.any(self.inverse(p) < 1e-12):
                return None, float("inf"), iteration
            residual = target - self.inverse(p)
            error = float(np.max(np.abs(residual)))
            if error < 1e-9:
                if self.condition(p) > self.config["limits"]["condition_reject"]:
                    return None, error, iteration
                return p, error, iteration
            if iteration == max_iterations:
                break
            j = self.jacobian(p, normalized=True)
            delta = np.linalg.lstsq(j, residual / self.scale, rcond=1e-10)[0]
            if not np.isfinite(delta).all():
                break
            # Translation is normalized by characteristic length; rotation in radians.
            delta *= min(1., .2 / max(np.linalg.norm(delta), 1e-12))
            accepted = False
            for damping in (1., .5, .25, .125, .0625):
                d = delta * damping
                candidate = Pose(p.position + self.scale * d[:3], Rotation.from_rotvec(d[3:]).as_matrix() @ p.rotation)
                if np.linalg.norm(target - self.inverse(candidate)) < np.linalg.norm(residual):
                    p = candidate
                    accepted = True
                    break
            if not accepted:
                break
        return None, float(np.max(abs(target - self.inverse(p)))), iteration

    def metadata(self):
        return {
            "length_source": "USER_CALIBRATION" if self.measured else "ASSUMED_DEMO",
            "real_platform_verified": False,
            "unverified": [name for name, flag in [
                ("joint-center limits", self.measured),
                ("joint angles", self.config["limits"]["joint_angles_verified"]),
                ("body collisions", self.config["limits"]["body_collisions_verified"]),
                ("actuator performance", self.config["limits"]["performance_measured"])] if not flag]
                + ["load dynamics and structural deformation"],
            "home_height_mm": float(self.home.position[2] * 1000),
            "home_lengths_mm": (self.inverse(self.home) * 1000).tolist(),
            "base_xyz_mm": (self.B * 1000).tolist(),
            "top_xyz_mm": (self.P * 1000).tolist(),
            "top_for_base_one_based": (self.pairing + 1).tolist(),
            "home_normalized_condition": self.condition(self.home)
        }
