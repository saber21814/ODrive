"""Rest-to-rest task-space paths and full-path sampled preflight checks."""
from dataclasses import dataclass
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
from .model import Pose, PlanRejected


def blend(u):
    u = np.clip(u, 0, 1)
    return 10*u**3 - 15*u**4 + 6*u**5


def offset_pose(platform, xyz_mm=(0, 0, 0), rpy_deg=(0, 0, 0)):
    return Pose(platform.home.position + np.asarray(xyz_mm)/1000,
                Rotation.from_euler("xyz", rpy_deg, degrees=True).as_matrix())


@dataclass
class Trajectory:
    times: np.ndarray
    position: np.ndarray
    rotation: np.ndarray
    lengths: np.ndarray
    velocity: np.ndarray
    acceleration: np.ndarray
    time_scale: float

    def pose(self, index):
        return Pose(self.position[index], self.rotation[index])


def waypoints(platform, name="six_dof", cycles=100):
    home = platform.home
    if name == "six_dof":
        poses = [home]
        for i in range(6):
            for sign in (1, -1):
                x, r = np.zeros(3), np.zeros(3)
                if i < 3:
                    x[i] = sign * 10
                else:
                    r[i-3] = sign * 3
                poses += [offset_pose(platform, x, r), home]
        poses += [offset_pose(platform, [8, -6, 8], [2, -2, 2]), home]
        return poses, 1.5
    if name == "repeat":
        if cycles < 1:
            raise ValueError("cycles must be positive")
        return [home] + [p for _ in range(cycles) for p in
                         (offset_pose(platform, [0, 0, 10], [1, 0, 0]), home)], 1.
    if name == "unreachable":
        return [home, offset_pose(platform, [0, 0, 1000])], 1.
    return [home, offset_pose(platform, [8, 0, 12], [2, -2, 2]),
            offset_pose(platform, [-8, 0, -8], [-2, 2, -2]), home], 2.


def _sample(poses, seconds, dt):
    n = max(2, int(np.ceil(seconds / dt)))
    positions, rotations = [], []
    for start, end in zip(poses[:-1], poses[1:]):
        s = blend(np.arange(n) / n)
        positions.extend(start.position + s[:, None] * (end.position-start.position))
        slerp = Slerp([0., 1.], Rotation.from_matrix([start.rotation, end.rotation]))
        rotations.extend(slerp(s).as_matrix())
    positions.append(poses[-1].position)
    rotations.append(poses[-1].rotation)
    # One second of final hold lets the response and errors be observed.
    for _ in range(max(1, round(1 / dt))):
        positions.append(poses[-1].position)
        rotations.append(poses[-1].rotation)
    return np.asarray(positions), np.asarray(rotations)


def plan(platform, name="six_dof", cycles=100, custom_poses=None, segment_s=None):
    dt = float(platform.config["simulation"]["control_dt_s"])
    if not np.isfinite(dt) or dt <= 0:
        raise ValueError("control_dt_s must be positive")
    if custom_poses is None:
        poses, seconds = waypoints(platform, name, cycles)
    else:
        poses, seconds = custom_poses, 2.
    if segment_s is not None:
        seconds = float(segment_s)
    if len(poses) < 2 or not np.isfinite(seconds) or seconds <= 0:
        raise ValueError("At least two poses and positive segment duration are required")
    if (np.linalg.norm(poses[0].position-platform.home.position) > 1e-9 or
            Rotation.from_matrix(poses[0].rotation@platform.home.rotation.T).magnitude() > 1e-9):
        raise PlanRejected("Trajectory must start at the configured home pose; include a transition from home")
    scale = 1.
    for attempt in range(8):
        pos, rot = _sample(poses, seconds * scale, dt)
        length = np.linalg.norm(pos[:, None, :] + np.einsum("nij,kj->nki", rot, platform.Paired)
                                - platform.B[None, :, :], axis=2)
        if np.any(length < platform.low) or np.any(length > platform.high) or not np.isfinite(length).all():
            raise PlanRejected("Full-path length preflight failed; slowing down cannot repair geometric infeasibility")
        for p, r in zip(pos, rot):
            pose = Pose(p, r)
            if platform.condition(pose) > platform.config["limits"]["condition_reject"]:
                raise PlanRejected("Full-path singularity preflight failed")
            problem = platform.envelope_problem(pose)
            if problem:
                raise PlanRejected(f"Full-path joint/collision preflight failed: {problem}")
        velocity = np.gradient(length, dt, axis=0, edge_order=2)
        acceleration = np.gradient(velocity, dt, axis=0, edge_order=2)
        factor = max(float(np.max(abs(velocity) / platform.vmax)),
                     float(np.sqrt(np.max(abs(acceleration) / platform.amax))))
        if factor <= 1. + 1e-6:
            return Trajectory(np.arange(len(pos))*dt, pos, rot, length, velocity, acceleration, scale)
        scale *= factor * 1.02
    raise PlanRejected("Unable to time-scale trajectory within speed/acceleration limits")
