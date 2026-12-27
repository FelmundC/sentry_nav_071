"""Offline coverage for the actual dispatcher and its launch configuration."""
from concurrent.futures import Future
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / "src/lqy_sentry_nav"
NAV = BASE / "lqy_nav_bringup"
sys.path.insert(0, str(NAV / "tools"))
from compose_nav_params import compose
sys.path.insert(0, str(BASE / "lqy_sentry_nav/scripts"))
from rm071_command_nav import CommandRouter, load_targets


class CommandTest(unittest.TestCase):
    def setUp(self):
        self.calls, self.events = [], []
        self.router = CommandRouter({"0": (0, 1), "1": (3, 4), "2": (7.12, 1.52), "4": None},
                                    self.send, lambda *args: self.events.append(args))

    def send(self, target):
        self.calls.append(target)
        self.response, self.result = Future(), Future()
        self.handle = Mock(accepted=True)
        self.handle.get_result_async.return_value = self.result
        self.handle.cancel_goal_async.return_value = Future()
        return self.response

    def accept(self):
        self.response.set_result(self.handle)
        self.router.tick(True)

    def finish(self, status):
        self.result.set_result(SimpleNamespace(status=status))
        self.router.tick(True)

    def test_no_sequence_on_start_or_arrival(self):
        self.router.tick(True)
        self.assertFalse(self.calls)
        self.router.command("2\n")
        self.router.tick(False)
        self.assertEqual(self.events[-1][0], "waiting_ready")
        self.router.tick(True)
        self.accept()
        self.finish(4)
        for _ in range(3):
            self.router.command("2")
            self.router.tick(True)
        self.assertEqual(self.calls, [(7.12, 1.52)])
        self.assertEqual(self.events[-1][0], "arrived")

    def test_preemption_during_accept_and_cancel_uses_only_last_number(self):
        self.router.command("1")
        self.router.tick(True)
        self.router.command("2")
        self.accept()
        self.handle.cancel_goal_async.assert_called_once()
        self.router.command("0")
        self.router.tick(True)
        self.assertEqual(self.calls, [(3, 4)])
        self.finish(5)
        self.assertEqual(self.calls, [(3, 4), (0, 1)])
        self.accept()
        self.router.command("-1")
        self.router.tick(True)
        self.finish(5)
        self.assertEqual(self.events[-1], ("idle", None, None, None))

    def test_unrecognized_input_does_not_cancel_or_retarget(self):
        self.router.command("0")
        self.router.tick(True)
        self.accept()
        for bad in ["", "99", "10.0", "1 2", "1x", "+1"]:
            self.assertFalse(self.router.command(bad))
            self.router.tick(True)
        self.handle.cancel_goal_async.assert_not_called()
        self.assertEqual(self.calls, [(0, 1)])

    def test_loss_of_localization_cancels_and_requeues(self):
        self.router.command("1")
        self.router.tick(True)
        self.accept()
        self.router.tick(False)
        self.result.set_result(SimpleNamespace(status=5))
        self.router.tick(False)
        self.assertEqual(self.events[-1][0], "waiting_ready")
        self.router.tick(True)
        self.assertEqual(self.calls, [(3, 4), (3, 4)])

    def test_missing_home_failure_and_rearm(self):
        self.router.command("4")
        self.router.tick(True)
        self.assertEqual(self.events[-1][0], "missing_home")
        self.router.command("1")
        self.router.tick(True)
        self.accept()
        self.finish(6)
        self.router.tick(True)
        self.assertEqual(self.events[-1][0], "failed")
        self.router.command("-1")
        self.router.command("1")
        self.router.tick(True)
        self.assertEqual(self.calls, [(3, 4), (3, 4)])
        self.response.set_result(Mock(accepted=False))
        self.router.tick(True)
        self.assertEqual(self.events[-1][0], "rejected")

    def test_wait_reason_changes_without_repeating_identical_logs(self):
        self.router.command("1")
        self.router.tick(False, "localization_not_ready")
        self.router.tick(False, "localization_not_ready")
        self.router.tick(False, "tf_stale")
        self.assertEqual([e[3] for e in self.events if e[0] == "waiting_ready"],
                         ["localization_not_ready", "tf_stale"])

    def test_arrival_while_canceling_does_not_send_goal_twice(self):
        self.router.command("1")
        self.router.tick(True)
        self.accept()
        self.router.tick(False, "tf_stale")
        self.finish(4)
        self.router.tick(True)
        self.assertEqual(self.events[-1], ("arrived", "1", None, "action_status=4"))
        self.assertEqual(len(self.calls), 1)

    def test_abort_reports_nav2_error_without_replaying(self):
        self.router.command("2")
        self.router.tick(True)
        self.accept()
        self.router.tick(False, "localization_timeout")
        self.result.set_result(SimpleNamespace(status=6, result=SimpleNamespace(
            error_code=42, error_msg="path blocked")))
        self.router.tick(True)
        self.assertEqual(self.events[-1], ("failed", "2", None, "action_status=6 error_code=42 path blocked"))
        self.assertEqual(len(self.calls), 1)

    def test_mapping_start_and_map_center_are_independent(self):
        with TemporaryDirectory() as d:
            p = Path(d) / "map.yaml"
            p.with_suffix(".pgm").write_bytes(b"P5\n8 4\n255\n" + bytes(32))
            p.write_text("image: map.pgm\nresolution: 0.5\norigin: [1, 3, 1.5707963267948966]\n")
            config = ROOT / "config/navigation_targets.yaml"
            table = load_targets(config, p)
            self.assertIsNone(table["0"])
            self.assertAlmostEqual(table["1"][0], 0.)
            self.assertAlmostEqual(table["1"][1], 5.)
            self.assertEqual(table["2"], (7.12, 1.52))
            p.write_text(p.read_text() + "mapping_start: {frame_id: map, position: [-1, 4]}\n")
            self.assertEqual(load_targets(config, p)["0"], (-1, 4))

    def test_consistent_footprints_and_behavior_tree(self):
        params = yaml.safe_load(compose(NAV / "config/reality/params"))
        control = params["controller_server"]["ros__parameters"]
        planner = params["planner_server"]["ros__parameters"]["GridBased"]
        local = control["FollowPath"]
        self.assertEqual(local["clearance"], planner["clearance"])
        self.assertEqual([local["translation_" + term] for term in ("kp", "ki", "kd")],
                         [4., 0., 0.])
        self.assertEqual(local["tracking_allowance"], .007)
        for key in ("local_costmap", "global_costmap"):
            grid = params[key][key]["ros__parameters"]
            self.assertEqual(grid["robot_radius"], .32)
            self.assertTrue(grid["track_unknown_space"])
            self.assertGreater(grid["inflation_layer"]["inflation_radius"],
                               grid["robot_radius"] + planner["clearance"])
        tree = ET.parse(NAV / "behavior_trees/navigate_command.xml")
        checker = tree.find(".//FollowPath").attrib["goal_checker_id"]
        self.assertIn(checker, control["goal_checker_plugins"])
        self.assertLess(local["final_stop_distance"], control[checker]["xy_goal_tolerance"])
        self.assertLessEqual(local["braking_decel"],
                             -params["velocity_smoother"]["ros__parameters"]["max_decel"][0])
        for f in ["rm_navigation_reality_launch.py", "map_simulation_launch.py"]:
            source = (NAV / "launch" / f).read_text(encoding="utf-8")
            self.assertIn('executable="rm071_command_nav.py"', source)
            self.assertIn('"--config", target_config, "--map-yaml"', source)
