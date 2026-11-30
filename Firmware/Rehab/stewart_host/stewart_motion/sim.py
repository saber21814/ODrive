"""Kinematic actuator-error simulator. No force equilibrium or hardware output."""
from collections import deque
from copy import deepcopy
from dataclasses import dataclass
import numpy as np
from scipy.spatial.transform import Rotation
from .model import Platform, Pose, six
from .trajectory import plan


SCENARIOS = ("six_dof", "combined", "repeat", "delay", "slow_axis", "stuck",
             "feedback_freeze", "feedback_dropout", "fg", "unreachable")


def scenario_config(config, scenario, ideal=False):
    c = deepcopy(config)
    if scenario == "delay":
        c["actuator"]["command_delay_s"] = .1
    if scenario == "slow_axis":
        c["actuator"]["speed_scale"] = six(c["actuator"]["speed_scale"], "speed_scale").tolist()
        c["actuator"]["speed_scale"][0] = .7
    if scenario == "fg":
        c["feedback"]["mode"] = "fg"
    if ideal:
        c["actuator"].update(command_delay_s=0, velocity_time_constant_s=0,
                             minimum_effective_speed_mm_s=0, backlash_mm=0)
        c["feedback"].update(mode="ideal", noise_std_mm=0, quantization_mm=0)
    return c


class Actuators:
    def __init__(self, platform):
        self.platform = platform
        a = platform.config["actuator"]
        self.position = platform.inverse(platform.home)
        self.motor_position = self.position.copy()
        self.velocity = np.zeros(6)
        self.output_velocity = np.zeros(6)
        self.delay = float(a["command_delay_s"])
        self.tau = float(a["velocity_time_constant_s"])
        self.deadzone = float(a["minimum_effective_speed_mm_s"]) / 1000
        self.backlash = float(a["backlash_mm"]) / 1000
        scale = six(a["speed_scale"], "speed_scale")
        if min(self.delay, self.tau, self.deadzone, self.backlash) < 0 or np.any(scale <= 0):
            raise ValueError("Actuator parameters must be nonnegative; speed_scale must be positive")
        self.vmax = platform.vmax * scale
        self.queue = deque()
        self.current_command = np.zeros(6)
        self.hit_limit = np.zeros(6, dtype=bool)

    def submit(self, time, command):
        self.queue.append((time + self.delay, np.asarray(command).copy()))

    def abort(self, time):
        # Cancel not-yet-applied ordinary motion. Preserve physical command latency:
        # the presently applied command remains until the zero request arrives.
        self.queue.clear()
        self.queue.append((time + self.delay, np.zeros(6)))

    def integrate(self, time, dt, stuck=False):
        while self.queue and self.queue[0][0] <= time + 1e-12:
            _, self.current_command = self.queue.popleft()
        desired = np.clip(self.current_command, -self.vmax, self.vmax)
        desired = np.where(abs(desired) < self.deadzone, 0., desired)
        response = desired-self.velocity if self.tau == 0 else (desired-self.velocity)*(-np.expm1(-dt/self.tau))
        self.velocity += np.clip(response, -self.platform.amax*dt, self.platform.amax*dt)
        if stuck:
            self.velocity[0] = 0
        previous = self.position.copy()
        self.motor_position += self.velocity * dt
        # Backlash play operator: output follows only after taking up the clearance.
        half = self.backlash / 2
        self.position = np.clip(self.position, self.motor_position-half, self.motor_position+half)
        if stuck:
            self.position[0] = previous[0]
            self.motor_position[0] = previous[0]
        self.hit_limit = ((self.position < self.platform.hard_min) | (self.position > self.platform.hard_max))
        if self.hit_limit.any():
            self.position = np.clip(self.position, self.platform.hard_min, self.platform.hard_max)
            self.motor_position[self.hit_limit] = self.position[self.hit_limit]
            self.velocity[self.hit_limit] = 0
        self.output_velocity = (self.position-previous)/dt


class Feedback:
    def __init__(self, config, initial, seed):
        self.settings = config["feedback"]
        self.rng = np.random.default_rng(seed)
        self.value = initial.copy()
        self.previous_motor = initial.copy()
        self.estimate = initial.copy()
        self.phase = np.zeros(6)
        self.count = np.zeros(6, dtype=np.int64)
        self.last_direction = np.zeros(6)
        self.previous_active = np.zeros(6, dtype=bool)
        self.start_time = np.full(6, -1e6)
        self.timestamp = 0.
        if self.settings["mode"] not in ("ideal", "position", "fg"):
            raise ValueError("Unknown feedback mode")
        if self.settings["fg_mm_per_count"] <= 0:
            raise ValueError("fg_mm_per_count must be positive")
        if self.settings["fg_startup_mode"] not in ("suppress", "virtual"):
            raise ValueError("fg_startup_mode must be suppress or virtual")

    def sample(self, t, dt, plant, command, fault_kind=None):
        direction = np.sign(command)
        restart = (direction != 0) & ((direction != self.last_direction) | ~self.previous_active)
        self.start_time[restart] = t
        active = direction != 0
        self.last_direction[active] = direction[active]
        self.previous_active = active.copy()
        startup = (t-self.start_time) < self.settings["fg_startup_s"]
        motion = abs(plant.motor_position-self.previous_motor)
        self.previous_motor = plant.motor_position.copy()
        if self.settings["fg_startup_mode"] == "virtual":
            motion = np.where(startup, abs(command)*dt, motion)
        else:
            motion = np.where(startup, 0., motion)
        step = self.settings["fg_mm_per_count"] / 1000
        self.phase += motion/step
        pulses = np.floor(self.phase).astype(np.int64)
        self.phase -= pulses
        self.count += pulses
        # FG has no independent direction channel: estimator uses command direction.
        self.estimate += pulses * step * self.last_direction
        if fault_kind == "dropout":
            return np.full(6, np.nan), False, self.timestamp
        if fault_kind == "freeze":
            return self.value.copy(), True, self.timestamp
        mode = self.settings["mode"]
        if mode == "ideal":
            value = plant.position.copy()
        elif mode == "fg":
            value = self.estimate.copy()
        else:
            value = plant.position + self.rng.normal(0, self.settings["noise_std_mm"]/1000, 6)
            quantum = self.settings["quantization_mm"]/1000
            if quantum > 0:
                value = np.round(value/quantum)*quantum
        self.value, self.timestamp = value, t
        return value.copy(), True, t


@dataclass
class SimulationResult:
    config: dict
    metadata: dict
    trajectory: object
    arrays: dict
    events: list
    summary: dict


def simulate(config, scenario="six_dof", ideal=False, cycles=100, seed=None,
             custom_poses=None, segment_s=None, progress=None):
    if scenario not in SCENARIOS:
        raise ValueError(f"Unknown scenario {scenario}")
    c = scenario_config(config, scenario, ideal)
    platform = Platform(c)
    c = platform.config
    dt, sub = c["simulation"]["control_dt_s"], c["simulation"]["integration_dt_s"]
    if sub <= 0 or sub > dt or abs(dt/sub-round(dt/sub)) > 1e-9:
        raise ValueError("integration_dt_s must divide control_dt_s exactly")
    nsub = round(dt/sub)
    actual_seed = c["simulation"]["seed"] if seed is None else int(seed)
    c["simulation"]["seed"] = actual_seed
    trajectory = plan(platform, scenario, cycles, custom_poses, segment_s)
    plant = Actuators(platform)
    sensor = Feedback(c, plant.position, actual_seed)
    planned_n = len(trajectory.times)
    n = planned_n + int(np.ceil(c["controller"]["stop_timeout_s"]/dt)) + 2
    arrays = {name: np.full((n, width), np.nan) for name, width in [
        ("target_length", 6), ("true_length", 6), ("feedback_length", 6),
        ("target_velocity", 6), ("target_acceleration", 6), ("command_velocity", 6), ("applied_velocity", 6), ("true_velocity", 6),
        ("target_position", 3), ("target_rpy", 3), ("actual_position", 3),
        ("actual_rpy", 3), ("fg_count", 6)]}
    arrays.update(time=np.arange(n)*dt, state=np.empty(n, dtype="U20"),
                  position_error=np.full(n, np.nan), orientation_error=np.full(n, np.nan),
                  fk_residual=np.full(n, np.nan), condition=np.full(n, np.nan),
                  feedback_age=np.zeros(n), feedback_valid=np.zeros(n, dtype=bool),
                  feedback_fresh=np.zeros(n, dtype=bool))
    state, events, last_pose = "RUNNING", [], platform.home.copy()
    reference_index, tracking_since = 0, None
    command = np.zeros(6)
    ctl = c["controller"]
    if ctl["position_kp_s_inv"] < 0 or ctl["tracking_trip_mm"] <= 0:
        raise ValueError("Invalid controller gains or tracking threshold")
    fault_start = c["simulation"].get("fault_start_s")
    if fault_start is None:
        fault_start = min(2., trajectory.times[-1] * .35)
    last_feedback = plant.position.copy()
    hard_hit_since_log = False
    stopped_since = None
    stop_started = None
    condition_warning_issued = False

    def stop(reason, t):
        nonlocal state, stop_started
        if state == "RUNNING":
            state = "STOPPING"
            stop_started = t
            plant.abort(t)
            events.append({"time_s": float(t), "event": reason, "action": "cancel queued motion; zero request retains command latency and actuator dynamics"})

    for k, t in enumerate(arrays["time"]):
        if state == "RUNNING":
            reference_index = min(k, planned_n-1)
        reference = trajectory.pose(reference_index)
        desired = trajectory.lengths[reference_index]
        feedforward = trajectory.velocity[reference_index] if state == "RUNNING" else np.zeros(6)
        kind = None
        if t >= fault_start:
            kind = {"feedback_freeze": "freeze", "feedback_dropout": "dropout"}.get(scenario)
        observed, valid, timestamp = sensor.sample(t, dt, plant, command, kind)
        if valid and np.isfinite(observed).all():
            last_feedback = observed.copy()
        age = t-timestamp
        if age >= ctl["feedback_timeout_s"] - 1e-12:
            stop("FEEDBACK_TIMEOUT", t)
        if hard_hit_since_log:
            stop("PHYSICAL_LENGTH_LIMIT", t)
        if np.any(plant.position < platform.low) or np.any(plant.position > platform.high):
            stop("ACTUAL_SOFTWARE_LENGTH_LIMIT", t)
        pose, residual, _ = platform.forward(plant.position, last_pose)
        if pose is None:
            stop("FORWARD_KINEMATICS_INVALID", t)
        else:
            last_pose = pose
            arrays["actual_position"][k] = pose.position
            arrays["actual_rpy"][k] = Rotation.from_matrix(pose.rotation).as_euler("xyz")
            arrays["position_error"][k] = np.linalg.norm(pose.position-reference.position)
            arrays["orientation_error"][k] = Rotation.from_matrix(pose.rotation @ reference.rotation.T).magnitude()
            arrays["condition"][k] = platform.condition(pose)
            if arrays["condition"][k] >= c["limits"]["condition_warning"] and not condition_warning_issued:
                condition_warning_issued = True
                events.append({"time_s": float(t), "event": "CONDITION_WARNING", "action": "diagnostic normalized-Jacobian warning; no physical safety conclusion"})
        if np.max(abs(desired-last_feedback)) > ctl["tracking_trip_mm"]/1000:
            if tracking_since is None:
                tracking_since = t
        else:
            tracking_since = None
        if tracking_since is not None and t-tracking_since >= ctl["tracking_trip_persistence_s"]-1e-12:
            stop("TRACKING_ERROR", t)
        if state == "RUNNING":
            command = np.clip(feedforward + ctl["position_kp_s_inv"]*(desired-last_feedback), -platform.vmax, platform.vmax)
        else:
            command = np.zeros(6)
            feedforward = np.zeros(6)
            if state == "STOPPING":
                within_tolerance = (np.max(abs(plant.velocity))*1000 < ctl["stop_velocity_threshold_mm_s"]
                                    and not plant.queue and np.max(abs(plant.current_command)) == 0)
                stopped_since = t if within_tolerance and stopped_since is None else stopped_since if within_tolerance else None
                if stopped_since is not None and t-stopped_since >= ctl["stop_settle_s"]-1e-12:
                    state = "FAULT"
                    events.append({"time_s": float(t), "event": "STOP_WITHIN_TOLERANCE", "action": "speed below configured threshold for dwell interval; fault latched, not exact zero or mechanical lock"})
                elif t-stop_started >= ctl["stop_timeout_s"]-1e-12:
                    state = "STOP_INCOMPLETE"
                    events.append({"time_s": float(t), "event": "STOP_TIMEOUT", "action": "simulation stop criterion not reached; report remaining motion"})
        for name, value in [("target_length", desired), ("true_length", plant.position),
                            ("feedback_length", observed), ("target_velocity", feedforward),
                            ("target_acceleration", trajectory.acceleration[reference_index] if state == "RUNNING" else np.zeros(6)),
                            ("command_velocity", command), ("applied_velocity", plant.current_command), ("true_velocity", plant.output_velocity),
                            ("target_position", reference.position),
                            ("target_rpy", Rotation.from_matrix(reference.rotation).as_euler("xyz")),
                            ("fg_count", sensor.count)]:
            arrays[name][k] = value
        arrays["state"][k] = state
        arrays["fk_residual"][k] = residual
        arrays["feedback_age"][k] = age
        arrays["feedback_valid"][k] = valid
        arrays["feedback_fresh"][k] = valid and age < ctl["feedback_timeout_s"]-1e-12
        if state == "RUNNING":
            plant.submit(t, command)
        if state == "STOP_INCOMPLETE" or (k >= planned_n-1 and state != "STOPPING"):
            break
        hard_hit_since_log = False
        if k < n-1:
            for j in range(nsub):
                ts = t+j*sub
                plant.integrate(ts, sub, stuck=(scenario == "stuck" and ts >= fault_start))
                hard_hit_since_log |= bool(plant.hit_limit.any())
        if progress and k % max(1, int(5/dt)) == 0:
            progress(min(1., k/(planned_n-1)), state)
    arrays = {name: values[:k+1] for name, values in arrays.items()}
    if progress:
        progress(1., state)
    leg_error = arrays["true_length"]-arrays["target_length"]
    summary = {
        "scenario": scenario, "ideal": ideal, "seed": actual_seed,
        "status": "COMPLETED" if state == "RUNNING" else state,
        "duration_s": float(arrays["time"][-1]), "planned_duration_s": float(trajectory.times[-1]), "samples": len(arrays["time"]),
        "trajectory_time_scale": trajectory.time_scale,
        "leg_error_max_mm": float(np.max(abs(leg_error))*1000),
        "leg_error_rms_mm": float(np.sqrt(np.mean(leg_error**2))*1000),
        "position_error_max_mm": float(np.nanmax(arrays["position_error"])*1000),
        "orientation_error_max_deg": float(np.rad2deg(np.nanmax(arrays["orientation_error"]))),
        "final_leg_error_mm": (leg_error[-1]*1000).tolist(),
        "fk_invalid_samples": int(np.isnan(arrays["actual_position"][:, 0]).sum()),
        "max_normalized_condition": float(np.nanmax(arrays["condition"])),
        "events": events,
        "final_true_velocity_mm_s": (arrays["true_velocity"][-1]*1000).tolist(),
        "zero_request_applied": bool(not plant.queue and np.all(plant.current_command == 0)) if stop_started is not None else None,
        "metrics_note": "Errors after STOPPING compare actual state with the frozen reference. No physical accuracy or load capacity certification."
    }
    return SimulationResult(c, platform.metadata(), trajectory, arrays, events, summary)
