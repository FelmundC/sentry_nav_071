"""Check the same parameter assembly that colcon installs."""

from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
import xml.etree.ElementTree as ET

import yaml

BRINGUP = Path(__file__).resolve().parents[2] / "src/application/lqy_nav_bringup"
sys.path.insert(0, str(BRINGUP / "tools"))
from lqy_compose_params import compose


class NavParamsTest(unittest.TestCase):
    def test_complete_configuration(self):
        directory = BRINGUP / "config/params"
        for path in directory.rglob("*.yaml"):
            self.assertTrue(path.read_text(encoding="utf-8").startswith("# "), path)
        params = yaml.safe_load(compose(directory))
        expected = """
            livox_ros_driver2 point_lio loam_interface sensor_scan_generation
            terrain_analysis terrain_analysis_ext fake_vel_transform rm071_pgm_initial_pose
            small_gicp_relocalization pointcloud_to_laserscan slam_toolbox bt_navigator
            controller_server local_costmap global_costmap map_server map_saver
            planner_server smoother_server behavior_server waypoint_follower
            velocity_smoother lqy_teleop_twist_joy_node
        """
        self.assertTrue(set(expected.split()) <= params.keys())
        behavior = params["bt_navigator"]["ros__parameters"]
        for path in (params["livox_ros_driver2"]["ros__parameters"]["user_config_path"],
                     behavior["default_nav_to_pose_bt_xml"], behavior["default_nav_through_poses_bt_xml"]):
            prefix = "$(find-pkg-share lqy_nav_bringup)/"
            self.assertTrue(path.startswith(prefix), path)
            self.assertTrue((BRINGUP / path.removeprefix(prefix)).is_file(), path)
        self.assertIn("<robot_namespace>", str(params["local_costmap"]))
        self.assertIn("<robot_namespace>", str(params["global_costmap"]))

    def test_configured_navigation_plugins_are_registered(self):
        plugins = {c.get("name", c.get("type")) for xml in (BRINGUP.parents[1] / "navigation").glob("lqy_*/*.xml")
                   for c in ET.parse(xml).iter("class")}
        params = yaml.safe_load(compose(BRINGUP / "config/params"))
        for server, key in (("planner_server", "GridBased"), ("controller_server", "FollowPath")):
            self.assertIn(params[server]["ros__parameters"][key]["plugin"], plugins)
        for name in ("local_costmap", "global_costmap"):
            layers = params[name][name]["ros__parameters"]
            self.assertIn(layers["intensity_voxel_layer"]["plugin"], plugins)

    def test_duplicate_node_reports_both_files(self):
        with TemporaryDirectory() as tmp:
            for group in ("mapping", "navigation"):
                folder = Path(tmp) / group
                folder.mkdir()
                (folder / "nodes.yaml").write_text("point_lio: {ros__parameters: {}}", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "point_lio.*mapping.*nodes.yaml.*navigation.*nodes.yaml"):
                compose(Path(tmp))
