"""Exercise the actual PGM matching methods without ROS or robot hardware."""

import ast
import math
from pathlib import Path
import types
import unittest
from unittest.mock import Mock

import numpy as np
from scipy import fft, ndimage, spatial


SCRIPT = (Path(__file__).resolve().parents[2] /
          "src/application/lqy_sentry_nav/scripts/navigation/lqy_initial_pose.py")


def load_matching_methods():
    tree = ast.parse(SCRIPT.read_text(encoding="utf-8"), filename=str(SCRIPT))
    functions = [node for node in tree.body if isinstance(node, ast.FunctionDef)
                 and node.name in ("normalize_angle", "rotate")]
    original = next(node for node in tree.body if isinstance(node, ast.ClassDef)
                    and node.name == "PgmInitialPose")
    names = {"_select_vertical_structure", "_occupied_points", "_rasterize",
             "_coarse_candidates", "_refine", "_solve_alignment"}
    methods = [node for node in original.body if isinstance(node, ast.FunctionDef)
               and node.name in names]
    cls = ast.ClassDef(name="MatchingMethods", bases=[], keywords=[], body=methods,
                       decorator_list=[])
    module = ast.fix_missing_locations(ast.Module(body=functions + [cls], type_ignores=[]))
    namespace = {"math": math, "np": np, "ndimage": ndimage, "fft": fft,
                 "spatial": spatial}
    exec(compile(module, str(SCRIPT), "exec"), namespace)
    return namespace


class RelocalizationMathTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.impl = load_matching_methods()

    def matcher(self):
        node = self.impl["MatchingMethods"]()
        node.yaw_step_deg = 15.0
        node.min_vertical_cells = 50
        node.min_within_20_ratio = 0.75
        node.max_median_distance = 0.10
        node.reject_ambiguous = True
        node.ambiguity_within_ratio_margin = 0.015
        node.ambiguity_median_margin = 0.015
        node.ambiguity_translation_separation = 0.50
        node.ambiguity_yaw_separation = math.radians(12.0)
        node.get_logger = lambda: types.SimpleNamespace(info=lambda message: None)
        node.map_yaml = "unused-in-synthetic-test"
        return node

    def test_vertical_structure_requires_multiple_heights(self):
        node = self.matcher()
        points = np.array([[0.02, 0.02, z] for z in (0.0, 0.2, 0.4)] +
                          [[1.02, 0.02, z] for z in (0.0, 0.01, 0.02)])
        selected = node._select_vertical_structure(points)
        self.assertEqual(selected.shape, (1, 2))
        np.testing.assert_allclose(selected[0], [0.04, 0.04])

    def test_asymmetric_map_alignment_with_large_yaw(self):
        node = self.matcher()
        rng = np.random.default_rng(31)
        occupied = np.zeros((65, 72), dtype=bool)
        selected = rng.choice(occupied.size, size=350, replace=False)
        occupied.flat[selected] = True
        resolution = 0.10
        origin = np.array([-3.2, -2.7, 0.0])
        node._load_map = lambda _: (occupied, resolution, origin)
        target = node._occupied_points(occupied, resolution, origin)
        expected_yaw = math.radians(165.0)
        expected_translation = np.array([1.1, -0.7])
        scan = self.impl["rotate"](target - expected_translation, -expected_yaw)
        points = np.vstack([np.column_stack((scan, np.full(len(scan), z)))
                            for z in (0.0, 0.2, 0.4)])
        result, count = node._solve_alignment(points)
        self.assertGreaterEqual(count, 180)
        self.assertLess(abs(self.impl["normalize_angle"](result["yaw"] - expected_yaw)),
                        math.radians(5.0))
        self.assertLess(np.linalg.norm(result["translation"] - expected_translation), 0.20)
        self.assertGreater(result["within_20"], 0.90)

    def test_partial_scan_with_outliers_and_rotated_origin(self):
        node = self.matcher()
        rng = np.random.default_rng(722)
        occupied = rng.random((120, 100)) < .025
        origin = np.array([-5., 1., .31])
        node._load_map = Mock(return_value=(occupied, .10, origin))
        target = node._occupied_points(occupied, .10, origin)
        yaw, xy = math.radians(-105.) + origin[2], np.array([1.2, -1.6])
        partial = self.impl["rotate"](target[:220] - xy, -yaw)
        scan = np.vstack((partial, rng.uniform(-4, 4, (25, 2))))
        points = np.vstack([np.column_stack((scan, np.full(len(scan), z)))
                            for z in (0.0, 0.2, 0.4)])
        for _ in range(2):
            result, _ = node._solve_alignment(points)
            self.assertLess(abs(self.impl["normalize_angle"](result["yaw"] - yaw)), .02)
            self.assertLess(np.linalg.norm(result["translation"] - xy), .06)
        node._load_map.assert_called_once()

    def test_ambiguous_candidates_are_rejected(self):
        node = self.matcher()
        node._load_map = lambda _: (np.ones((3, 3), dtype=bool), 1.0, np.zeros(3))
        node._select_vertical_structure = lambda _: np.zeros((200, 2))
        node._coarse_candidates = lambda *args: [0, 1]
        node._refine = lambda source, target, candidate: {
            "yaw": candidate * math.pi, "translation": np.array([candidate * 2.0, 0.0]),
            "within_20": 0.95, "median": 0.03, "objective": 0.001,
        }
        with self.assertRaisesRegex(RuntimeError, "ambiguous"):
            node._solve_alignment(np.zeros((1, 3)))


class RelocalizationRetryTest(unittest.TestCase):
    def setUp(self):
        tree = ast.parse(SCRIPT.read_text(encoding="utf-8"))
        original = next(node for node in tree.body if isinstance(node, ast.ClassDef)
                        and node.name == "PgmInitialPose")
        methods = [node for node in original.body if isinstance(node, ast.FunctionDef)
                   and node.name in ("_on_cloud", "_check_timeout", "_failed_attempt", "_solve")]
        cls = ast.ClassDef(name="RetryMethods", bases=[], keywords=[], body=methods,
                           decorator_list=[])
        module = ast.fix_missing_locations(ast.Module(body=[cls], type_ignores=[]))
        self.now = 0.0
        self.shutdown = Mock()
        scope = {"np": np, "math": math,
                 "time": types.SimpleNamespace(monotonic=lambda: self.now, sleep=lambda _: None),
                 "rclpy": types.SimpleNamespace(try_shutdown=self.shutdown),
                 "point_cloud2": types.SimpleNamespace(read_points_numpy=lambda msg, **kw: msg),
                 "threading": types.SimpleNamespace(Thread=lambda target, **kw:
                     types.SimpleNamespace(start=target))}
        exec(compile(module, str(SCRIPT), "exec"), scope)
        self.node = scope["RetryMethods"]()
        for key, value in dict(clouds=[], scan_frame="odom", solve_started=False,
                               received_scans=0, waiting_for_subscriber=False,
                               finished=False, succeeded=False, retry_at=None, attempt=1,
                               started_at=0.0, wait_timeout_sec=15.0, retry_on_failure=True,
                               retry_delay_sec=3.0, input_topic="/registered_scan",
                               required_messages=5, publish_initial_pose=False).items():
            setattr(self.node, key, value)
        self.node.get_logger = lambda: types.SimpleNamespace(
            info=Mock(), warn=Mock(), error=Mock())

    def test_pgm_wait_reports_the_actual_blocker(self):
        node = self.node
        self.now = 20.
        node.initial_pose_pub = types.SimpleNamespace(topic_name="/initialpose")
        node.clouds = [None] * 3
        node._failed_attempt = Mock()
        for count, waiting, message in [(0, False, "No point clouds"),
                                        (9, True, "no subscriber on /initialpose"),
                                        (9, False, "usable 3/5")]:
            node.received_scans, node.waiting_for_subscriber = count, waiting
            node._check_timeout()
            self.assertIn(message, node._failed_attempt.call_args.args[0])

    def test_low_confidence_retries_fresh_scans_without_finishing(self):
        self.node.clouds = [np.ones((1, 3))]
        self.node._solve_alignment = Mock(side_effect=RuntimeError("confidence is too low"))
        self.node._solve()
        self.assertFalse(self.node.finished)
        self.assertFalse(self.node.succeeded)
        self.shutdown.assert_not_called()
        self.node._on_cloud(None)  # Retry delay must reject incoming/stale data.
        self.now = 2.9
        self.node._check_timeout()
        self.assertEqual(len(self.node.clouds), 1)
        self.now = 3.1
        self.node._check_timeout()
        self.assertEqual(self.node.clouds, [])
        self.assertEqual(self.node.attempt, 2)
        self.assertFalse(self.node.solve_started)
        self.assertEqual(self.node.started_at, self.now)
        self.node._solve_alignment = Mock(return_value=(
            {"within_20": .9, "median": .02}, 200))
        self.node._robot_pose_from_map_to_scan = lambda _: (np.array([1., 2.]), .2)
        self.node.clouds = [np.full((2, 3), 7.)]
        self.node._solve()
        np.testing.assert_array_equal(self.node._solve_alignment.call_args.args[0],
                                      np.full((2, 3), 7.))
        self.assertTrue(self.node.succeeded)
        self.assertTrue(self.node.finished)
        self.shutdown.assert_called_once()

    def test_missing_scans_retry_resets_collection_deadline(self):
        self.now = 16.0
        self.node.received_scans = 1
        self.node.clouds = [np.ones((1, 3))]
        self.node._check_timeout()
        self.assertEqual(self.node.retry_at, 19.0)
        self.shutdown.assert_not_called()
        self.now = 19.1
        self.node._check_timeout()
        self.assertEqual(self.node.clouds, [])
        self.now = 20.0
        self.node._check_timeout()
        self.assertIsNone(self.node.retry_at)
        self.assertFalse(self.node.finished)

    def test_one_shot_diagnostic_can_still_fail_with_nonzero_exit(self):
        self.node.retry_on_failure = False
        self.node._failed_attempt("invalid candidate")
        self.assertTrue(self.node.finished)
        self.assertFalse(self.node.succeeded)
        self.shutdown.assert_called_once()


if __name__ == "__main__":
    unittest.main()
