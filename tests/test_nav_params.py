"""Check the same parameter assembly that colcon installs."""

from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

import yaml

BRINGUP = Path(__file__).resolve().parents[1] / "src/pb2025_sentry_nav/pb2025_nav_bringup"
sys.path.insert(0, str(BRINGUP / "tools"))
from compose_nav_params import compose


class NavParamsTest(unittest.TestCase):
    def test_complete_configuration(self):
        directory = BRINGUP / "config/reality/params"
        for path in directory.glob("*.yaml"):
            self.assertTrue(path.read_text(encoding="utf-8").startswith("# "), path)
        params = yaml.safe_load(compose(directory))
        expected = """
            livox_ros_driver2 point_lio loam_interface sensor_scan_generation
            terrain_analysis terrain_analysis_ext fake_vel_transform rm071_pgm_initial_pose
            small_gicp_relocalization pointcloud_to_laserscan slam_toolbox bt_navigator
            controller_server local_costmap global_costmap map_server map_saver
            planner_server smoother_server behavior_server waypoint_follower
            velocity_smoother pb_teleop_twist_joy_node
        """
        self.assertTrue(set(expected.split()) <= params.keys())
        self.assertIn("$(find-pkg-share pb2025_nav_bringup)",
                      params["livox_ros_driver2"]["ros__parameters"]["user_config_path"])
        self.assertIn("<robot_namespace>", str(params["local_costmap"]))
        self.assertIn("<robot_namespace>", str(params["global_costmap"]))

    def test_duplicate_node_reports_both_files(self):
        with TemporaryDirectory() as tmp:
            for name in ("first.yaml", "second.yaml"):
                (Path(tmp) / name).write_text("point_lio: {ros__parameters: {}}", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "point_lio.*first.yaml.*second.yaml"):
                compose(Path(tmp))
