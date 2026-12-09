import math
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from stewart_motion import (
    BallController, ConfigurationError, DEFAULT_CONFIG, PlanRejected, Platform,
    Pose, Simulation, level_trajectory, load_config, trajectory_sample,
)
from stewart_motion.model import _segment_clearances


class PlatformMotionTests(unittest.TestCase):
    def test_real_platform_requires_measured_joint_and_collision_envelope(self):
        cfg = load_config(DEFAULT_CONFIG)
        cfg["calibration"].update(joint_center_min_mm=None, joint_center_max_mm=None,
                                  home_height_mm=None, source="UNMEASURED")
        platform = Platform(cfg)
        cfg["calibration"].update(
            joint_center_min_mm=cfg["demo"]["joint_center_min_mm"],
            joint_center_max_mm=cfg["demo"]["joint_center_max_mm"],
            home_height_mm=1000 * platform.home.position[2],
        )
        with self.assertRaisesRegex(ConfigurationError, "Measured joint axes"):
            Platform(cfg, require_measured=True)

        rods = platform.home.position + platform.Paired - platform.B
        directions = rods / np.linalg.norm(rods, axis=1)[:, None]
        cfg["envelope"] = dict(base_joint_axes=directions.tolist(), top_joint_axes=(-directions).tolist(),
                               base_max_angle_deg=.3, top_max_angle_deg=10., rod_radius_mm=10.,
                               rod_pair_margin_mm=2.)
        measured = Platform(cfg, require_measured=True)
        self.assertIsNone(measured.pose_problem(measured.home))
        with self.assertRaisesRegex(PlanRejected, "base joint angle"):
            level_trajectory(measured, 10.)
        cfg["envelope"].update(base_max_angle_deg=10., top_max_angle_deg=.3)
        top_limited = Platform(cfg, require_measured=True)
        with self.assertRaisesRegex(PlanRejected, "top joint angle"):
            level_trajectory(top_limited, 10.)
        cfg["envelope"].update(rod_radius_mm=60.)
        with self.assertRaisesRegex(ConfigurationError, "rod collision clearance"):
            Platform(cfg, require_measured=True)

    def test_segment_clearance_matches_crossing_and_parallel_rod_cases(self):
        starts = np.array([[-1., 0., 0.], [0., -1., 0.], [-.5, 2., 0.], [2., 0., 0.]])
        ends = np.array([[1., 0., 0.], [0., 1., 0.], [.5, 2., 0.], [3., 0., 0.]])
        np.testing.assert_allclose(
            _segment_clearances(starts, ends, np.array([0, 0, 0]), np.array([1, 2, 3])),
            [0., 2., 1.],
        )

    def test_level_lift_tracks_ten_millimetres(self):
        sim = Simulation()
        home = sim.snapshot()["height_m"]
        for _ in range(200):
            state = sim.step()
            self.assertLessEqual(abs(state["roll_rad"]), math.radians(.5))
            self.assertLessEqual(abs(state["pitch_rad"]), math.radians(.5))
        self.assertEqual(state["status"], "complete")
        self.assertAlmostEqual(state["height_m"] - home, .010, delta=.001)

    def test_level_lift_starts_at_measured_pose_and_bounds_the_path(self):
        platform = Platform(load_config(DEFAULT_CONFIG))
        start = Pose(platform.home.position + [0., 0., .005],
                     Rotation.from_euler("xyz", [.1, -.1, 2.], degrees=True).as_matrix())
        trajectory = level_trajectory(platform, 10., 5., initial_pose=start)
        length, _ = trajectory_sample(trajectory, 0.)
        np.testing.assert_allclose(length, platform.inverse(start))
        np.testing.assert_allclose(trajectory.position[-1] - start.position, [0., 0., .010])
        self.assertAlmostEqual(Rotation.from_matrix(trajectory.rotation[-1]).as_euler("xyz", degrees=True)[2], 2.)
        with self.assertRaises(PlanRejected):
            level_trajectory(platform, 500.)

    def test_stuck_rod_and_network_loss_stop_the_move(self):
        for fault in ("stuck", "network"):
            with self.subTest(fault=fault):
                sim = Simulation(fault=fault, fault_at_s=.8)
                home = sim.snapshot()["height_m"]
                state = sim.step(6.)
                self.assertEqual(state["status"], "fault")
                self.assertLess(state["height_m"] - home, .009)
                self.assertLess(np.max(abs(sim.plant.output_velocity)), .0001)

    def test_stop_button_settles_without_resuming(self):
        sim = Simulation()
        sim.step(.8)
        sim.stop()
        state = sim.step(3.)
        self.assertEqual(state["status"], "stopped")
        self.assertEqual(sim.step(1.)["height_m"], state["height_m"])

    def test_ball_centre_settles_and_small_circle_tracks(self):
        centred = Simulation(mode="ball", ball_pattern="center").step(8.)
        self.assertEqual(centred["status"], "running")
        self.assertLess(math.hypot(*centred["ball_xy_m"]), .003)
        circle = Simulation(mode="ball", ball_pattern="circle").step(9.)
        self.assertEqual(circle["status"], "running")
        self.assertGreaterEqual(circle["laps"], 1)
        self.assertLess(np.linalg.norm(np.subtract(circle["ball_xy_m"], circle["target_ball_xy_m"])), .015)

    def test_ball_rolls_ten_outer_laps_with_delayed_vision_and_positive_clearance(self):
        sim = Simulation(mode="ball", ball_pattern="edge", visual_delay_s=.06)
        minimum = math.inf
        for _ in range(800):
            state = sim.step(.20)
            self.assertEqual(state["status"], "running")
            minimum = min(minimum, state["edge_clearance_m"])
            self.assertAlmostEqual(state["height_m"], sim.platform.home.position[2], delta=.001)
            if state["laps"] >= 10:
                break
        self.assertEqual(state["laps"], 10)
        self.assertGreater(minimum, .025)

    def test_lost_vision_levels_and_stops(self):
        sim = Simulation(mode="ball", fault="vision", fault_at_s=2.)
        state = sim.step(7.)
        self.assertEqual(state["status"], "fault")
        self.assertIn("视觉反馈丢失", state["message"])
        self.assertIsNone(state["ball_xy_m"])
        self.assertLess(math.hypot(state["roll_rad"], state["pitch_rad"]), math.radians(.5))

    def test_measured_convex_outline_and_edge_recovery(self):
        cfg = load_config(DEFAULT_CONFIG)
        with self.assertRaises(ConfigurationError):
            BallController.from_config(cfg, require_measured=True)
        vertices = [[-.18, -.14], [.18, -.14], [.18, .14], [-.18, .14]]
        cfg["ball"].update(measured=True, contour_m=vertices)
        control = BallController.from_config(cfg, require_measured=True)
        self.assertGreater(len(control.path_m), 4)
        for point in control.path_m:
            self.assertGreater(control.contour.distance(point)[0], control.static_margin)
        recover = control.step(0., (.163, 0.), (.05, 0.))
        self.assertEqual(recover.status, "recovering")
        self.assertLess(recover.pitch_rad, 0.)
        self.assertEqual(control.step(0., (.181, 0.), (0., 0.)).status, "outside")
        self.assertEqual(control.step(0., (0., 0.), (0., 0.), age_s=1.).status, "vision_lost")


if __name__ == "__main__":
    unittest.main()
