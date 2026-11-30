"""Common level-lift planning and the interactive virtual six-rod plant."""

from collections import deque
from copy import copy
import math
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .ball import BallController, ROLLING_GRAVITY
from .model import Platform, Pose, PlanRejected, load_config
from .sim import Actuators
from .trajectory import plan


DEFAULT_CONFIG = Path(__file__).with_name("platform.json")


def level_trajectory(platform, lift_mm=10., lift_speed_mm_s=10., *, initial_pose=None):
    """Return a rest-to-rest vertical trajectory starting at a level actual pose."""
    distance, speed = float(lift_mm), float(lift_speed_mm_s)
    if not math.isfinite(distance) or not math.isfinite(speed) or speed <= 0. or distance == 0.:
        raise PlanRejected("Height change must be nonzero and lift speed must be positive")
    source = platform.home if initial_pose is None else initial_pose
    roll, pitch, yaw = Rotation.from_matrix(source.rotation).as_euler("xyz")
    if max(abs(roll), abs(pitch)) > math.radians(.5):
        raise PlanRejected("Level lift requires a starting tilt no greater than 0.5°")
    start = copy(platform)
    start.home = source.copy()
    target = Pose(source.position + np.array([0., 0., distance / 1000.]),
                  Rotation.from_euler("z", yaw).as_matrix())
    return plan(start, custom_poses=[start.home, target], segment_s=max(.25, 1.875 * abs(distance) / speed))


def trajectory_sample(trajectory, elapsed_s):
    """Interpolate six commanded lengths and velocities at any elapsed time."""
    elapsed_s = float(elapsed_s)
    if not math.isfinite(elapsed_s):
        raise ValueError("Trajectory time must be finite")
    time = np.clip(elapsed_s, trajectory.times[0], trajectory.times[-1])
    upper = int(np.searchsorted(trajectory.times, time, side="right"))
    if upper >= len(trajectory.times):
        return trajectory.lengths[-1].copy(), np.zeros(6)
    lower = upper - 1
    weight = (time - trajectory.times[lower]) / (trajectory.times[upper] - trajectory.times[lower])
    lengths = (1 - weight) * trajectory.lengths[lower] + weight * trajectory.lengths[upper]
    velocity = (1 - weight) * trajectory.velocity[lower] + weight * trajectory.velocity[upper]
    return lengths, velocity


class Simulation:
    """Advance a delayed Stewart plant and rolling sphere at a fixed 50 Hz."""

    control_dt = .02
    integration_dt = .004
    _slope_rate = math.radians(10.)
    _settle_time = .15

    def __init__(self, config_path=None, mode="lift", *, lift_mm=10., lift_speed_mm_s=10.,
                 ball_pattern="edge", fault=None, fault_at_s=1., visual_delay_s=.06,
                 ball_speed_m_s=None, circle_radius_m=None):
        if mode not in ("lift", "ball"):
            raise ValueError("Unknown simulation mode")
        if fault not in (None, "stuck", "network", "vision"):
            raise ValueError("Unknown fault injection")
        if not math.isfinite(fault_at_s) or fault_at_s < 0.:
            raise ValueError("Fault time must be finite and nonnegative")
        if not math.isfinite(visual_delay_s) or not 0. <= visual_delay_s <= 2.:
            raise ValueError("Vision delay must be between 0 and two seconds")
        self.platform = Platform(load_config(config_path or DEFAULT_CONFIG))
        self.plant = Actuators(self.platform)
        self.pose = self.platform.home.copy()
        self.target = self.plant.position.copy()
        self.mode = mode
        self.lift = None
        self.controller = None
        self.ball, self.ball_velocity, self.ball_target = None, None, None
        self.ball_visible = False
        self.edge_clearance = None
        self.laps = 0
        self.vision = deque()
        self.vision_sample = None
        self.vision_delay = visual_delay_s
        self.tilt = np.zeros(2)
        self.fault, self.fault_at = fault, fault_at_s
        self.time, self._carry = 0., 0.
        self.status, self.message = "running", "模拟运行"
        self._terminal = None
        self._leveling = False
        self._stop_since, self._settled, self._tracking_bad_s = 0., 0., 0.
        if mode == "lift":
            self.lift = level_trajectory(self.platform, lift_mm, lift_speed_mm_s)
        else:
            self.controller = BallController.from_config(self.platform.config, ball_pattern,
                                                         speed_m_s=ball_speed_m_s, circle_radius_m=circle_radius_m)
            # Start just inside the programmed path. Centre mode includes a visible disturbance.
            self.ball = np.array(self.controller.path_m[0], dtype=float)
            if ball_pattern == "center":
                self.ball += np.array([.020, -.016])
            self.ball_velocity = np.zeros(2)
            self.ball_target = self.controller.path_m[0]
            self.edge_clearance = self.controller.contour.distance(self.ball)[0] - self.controller.ball_radius
            self.ball_visible = True
            self.vision_sample = (0., self.ball.copy(), self.ball_velocity.copy())

    def _injecting(self, name):
        return self.fault == name and self.time + 1e-12 >= self.fault_at

    def stop(self):
        if self.status == "running":
            self._begin_stop("stopped", "用户停止", level=self.mode == "ball")

    def _begin_stop(self, terminal, message, *, level=False):
        if self.status not in ("running", "stopping"):
            return
        self.status, self.message = "stopping", message
        self._terminal, self._leveling = terminal, level
        self._stop_since, self._settled = self.time, 0.
        self.target = self.plant.position.copy()
        self.plant.abort(self.time)

    def _ball_setpoint(self):
        if not self._injecting("vision"):
            self.vision.append((self.time, self.ball.copy(), self.ball_velocity.copy()))
        while self.vision and self.vision[0][0] <= self.time - self.vision_delay + 1e-12:
            self.vision_sample = self.vision.popleft()
        stamp, xy, velocity = self.vision_sample
        result = self.controller.step(self.time, xy, velocity, age_s=self.time - stamp)
        self.ball_target, self.edge_clearance, self.laps = result.target_m, result.clearance_m, result.laps
        self.ball_visible = result.status != "vision_lost"
        if result.status in ("vision_lost", "outside"):
            self._begin_stop("fault", "视觉反馈丢失" if result.status == "vision_lost" else "小球超出盘面",
                             level=True)
            return np.zeros(6)
        self.message = "减速并向内收球" if result.status == "recovering" else "模拟滚球"
        return self._tilt_setpoint(result.roll_rad, result.pitch_rad)

    def _tilt_setpoint(self, roll, pitch):
        delta = np.array([roll, pitch]) - self.tilt
        factor = min(1., self._slope_rate * self.control_dt / max(np.linalg.norm(delta), 1e-12))
        next_tilt = self.tilt + delta * factor
        pose = Pose(self.platform.home.position,
                    Rotation.from_euler("xyz", [*next_tilt, 0.]).as_matrix())
        problem = self.platform.pose_problem(pose)
        if problem:
            self._begin_stop("fault", problem)
            return np.zeros(6)
        target = self.platform.inverse(pose)
        step = target - self.target
        self.tilt = next_tilt
        self.target = target
        return step / self.control_dt

    def _advance_ball(self):
        if self.ball is None:
            return
        # Gravity components in the tilted tray frame with solid-sphere rolling inertia.
        acceleration = -(self.pose.rotation.T @ np.array([0., 0., ROLLING_GRAVITY]))[:2]
        dt, drag = self.control_dt, self.controller.drag
        self.ball += dt * (self.ball_velocity + .5 * dt * (acceleration - drag * self.ball_velocity))
        self.ball_velocity += dt * (acceleration - drag * self.ball_velocity)
        actual = self.controller.contour.distance(self.ball)[0] - self.controller.ball_radius
        self.edge_clearance = actual
        if actual <= 0. and self.status == "running":
            self._begin_stop("fault", "小球超过安全边界", level=True)

    def _advance(self):
        dt = self.control_dt
        if self.status == "running" and self._injecting("network"):
            self._begin_stop("fault", "六杆反馈链路超时")
        feedforward = None
        if self.status == "running":
            if self.mode == "lift":
                self.target, feedforward = trajectory_sample(self.lift, self.time + dt)
            else:
                feedforward = self._ball_setpoint()
        if self.status == "stopping" and self._leveling and self.pose is not None:
            feedforward = self._tilt_setpoint(0., 0.)
        if feedforward is not None and (self.status == "running" or self._leveling):
            error = self.target - self.plant.position
            # A 10 mm lift must detect a much smaller failed leg before its endpoint.
            if np.max(abs(error)) > .002:
                self._tracking_bad_s += dt
            else:
                self._tracking_bad_s = 0.
            if self._tracking_bad_s >= .2 and self.status == "running":
                self._begin_stop("fault", "六杆跟踪超差")
            else:
                # Use the original actuator response, including deadband and reversal play.
                command = np.clip(feedforward + 8. * error, -self.platform.vmax, self.platform.vmax)
                if self._leveling and np.max(abs(self.tilt)) <= 1e-10 and np.max(abs(error)) < .0003:
                    self._leveling = False
                    self.plant.abort(self.time)
                else:
                    self.plant.submit(self.time, command)
        for k in range(round(dt / self.integration_dt)):
            self.plant.integrate(self.time + k * self.integration_dt, self.integration_dt,
                                 stuck=self._injecting("stuck"))
            if self.plant.hit_limit.any() and self.status == "running":
                self._begin_stop("fault", "模拟推杆触及物理限位")
        self.time += dt
        solution, _, _ = self.platform.forward(self.plant.position, self.pose)
        if solution is None and self.status == "running":
            self._begin_stop("fault", "六杆正解无有效位姿")
        elif solution is not None:
            self.pose = solution
        self._advance_ball()
        if self.status == "running" and self.lift is not None and self.time >= self.lift.times[-1]:
            error = abs(self.pose.position[2] - self.lift.position[-1, 2])
            if error <= .001:
                self._begin_stop("complete", "水平升降到位")
            else:
                self._begin_stop("fault", "升降高度未达到定位要求")
        if self.status == "stopping":
            if not self._leveling and np.max(abs(self.plant.output_velocity)) < .0001:
                self._settled += dt
            else:
                self._settled = 0.
            if self._settled >= self._settle_time and self.time - self._stop_since >= self.plant.delay:
                self.status = self._terminal
            elif self.time - self._stop_since >= 5.:
                self.plant.abort(self.time)
                self.status, self.message = "fault", self.message + "，停止未确认"

    def step(self, dt_s=.02):
        dt_s = float(dt_s)
        if not math.isfinite(dt_s) or dt_s < 0.:
            raise ValueError("Simulation step must be finite and nonnegative")
        self._carry += dt_s
        while self._carry + 1e-12 >= self.control_dt and self.status in ("running", "stopping"):
            self._advance()
            self._carry -= self.control_dt
        return self.snapshot()

    def snapshot(self):
        angles = Rotation.from_matrix(self.pose.rotation).as_euler("xyz")
        return {
            "time_s": self.time, "status": self.status, "message": self.message,
            "target_lengths_m": tuple(self.target), "actual_lengths_m": tuple(self.plant.position),
            "height_m": float(self.pose.position[2]), "roll_rad": float(angles[0]),
            "pitch_rad": float(angles[1]), "yaw_rad": float(angles[2]),
            "ball_xy_m": tuple(self.ball) if self.ball_visible else None, "target_ball_xy_m": self.ball_target,
            "ball_path_m": self.controller.path_m if self.controller is not None else (),
            "edge_clearance_m": self.edge_clearance, "laps": self.laps,
            "contour_m": self.controller.outline_m if self.controller is not None else ()
        }
