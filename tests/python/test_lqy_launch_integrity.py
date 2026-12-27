import ast
import builtins
from pathlib import Path
import re
import symtable
import unittest
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[2]
NAV = ROOT / "src/application"
LAUNCH = NAV / "lqy_nav_bringup/launch/lqy_hardware.launch.py"


class LaunchIntegrityTest(unittest.TestCase):
    def setUp(self):
        self.source = LAUNCH.read_text(encoding="utf-8")
        self.tree = ast.parse(self.source, filename=str(LAUNCH))

    def test_launch_has_no_undefined_globals(self):
        table = symtable.symtable(self.source, str(LAUNCH), "exec")
        known = set(table.get_identifiers()) | set(dir(builtins))
        function = next(child for child in table.get_children()
                        if child.get_name() == "generate_launch_description")
        missing = sorted(symbol.get_name() for symbol in function.get_symbols()
                         if symbol.is_global() and symbol.is_referenced()
                         and symbol.get_name() not in known)
        self.assertEqual(missing, [])

    def test_all_launch_configurations_are_declared(self):
        configurations = set()
        declared = set()
        for node in ast.walk(self.tree):
            if not isinstance(node, ast.Call) or not isinstance(node.func, ast.Name):
                continue
            if not node.args or not isinstance(node.args[0], ast.Constant):
                continue
            if node.func.id == "LaunchConfiguration":
                configurations.add(node.args[0].value)
            elif node.func.id == "DeclareLaunchArgument":
                declared.add(node.args[0].value)
        self.assertEqual(configurations - declared, set())

    def test_hardware_requires_explicit_map_paths(self):
        required = {node.args[0].value for node in ast.walk(self.tree)
                    if isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
                    and node.func.id == "DeclareLaunchArgument"
                    and not any(kw.arg == "default_value" for kw in node.keywords)}
        self.assertTrue({"map", "prior_pcd_file"} <= required)

    def test_relocalization_builds_with_vendored_gicp(self):
        package = ROOT / "src/localization/small_gicp_relocalization"
        cmake = (package / "CMakeLists.txt").read_text(encoding="utf-8")
        path = re.search(r'set\(LOCAL_SMALL_GICP_DIR "([^"]+)"', cmake)[1]
        resolved = Path(path.replace("${CMAKE_CURRENT_SOURCE_DIR}", str(package))).resolve()
        self.assertEqual(resolved, ROOT / "third_party/small_gicp")
        self.assertTrue((resolved / "CMakeLists.txt").is_file())

    def test_installed_local_scripts_exist(self):
        package = NAV / "lqy_sentry_nav"
        cmake = (package / "CMakeLists.txt").read_text(encoding="utf-8")
        paths = re.findall(r"\bscripts/([\w./]+\.py)", cmake)
        files = (package / "scripts").rglob("*.py")
        self.assertCountEqual(paths, [p.relative_to(package / "scripts").as_posix() for p in files])
        scripts = [Path(path).name for path in paths]
        self.assertEqual(len(scripts), len(set(scripts)), "Duplicate installed executable name")
        launched = set()
        for launch in LAUNCH.parent.glob("*.launch.py"):
            for node in ast.walk(ast.parse(launch.read_text(encoding="utf-8"))):
                if not isinstance(node, ast.Call) or not isinstance(node.func, ast.Name) or node.func.id != "Node":
                    continue
                values = {kw.arg: kw.value.value for kw in node.keywords
                          if isinstance(kw.value, ast.Constant)}
                if values.get("package") == "lqy_sentry_nav":
                    launched.add(values["executable"])
                    if values["executable"] == "lqy_command_router.py":
                        self.assertEqual(values["name"], "rm071_command_nav")
        self.assertEqual(launched, set(scripts))

    def test_launch_files_and_systemd_references(self):
        bringup = LAUNCH.parents[1]
        model = ROOT / "src/robot/lqy_robot_description"
        for launch in (bringup / "launch").glob("*.py"):
            self.assertRegex(launch.name, r"^lqy_[a-z0-9_]+\.launch\.py$")
            for file in re.findall(r'([\w]+\.launch\.py|[\w]+\.rviz)', launch.read_text(encoding="utf-8")):
                folder = "rviz" if file.endswith(".rviz") else "launch"
                self.assertTrue((bringup / folder / file).is_file() or (model / folder / file).is_file(),
                                f"{launch.name} refers to missing {file}")
        unit = (ROOT / "deploy/systemd/lqy_navigation.service").read_text(encoding="utf-8")
        workdir = re.search(r"^WorkingDirectory=(.+)$", unit, re.MULTILINE)[1]
        for command in ("ExecStartPre", "ExecStart"):
            script = re.search(rf"^{command}=/bin/bash (.+)$", unit, re.MULTILINE)[1]
            self.assertTrue((ROOT / Path(script).relative_to(workdir)).is_file(), script)

    def test_ros_package_names_are_unique(self):
        names = [ET.parse(path).getroot().findtext("name")
                 for path in (ROOT / "src").rglob("package.xml")]
        self.assertEqual(len(names), len(set(names)))
        for required in ("explore_lite", "lqy_nav_bringup", "point_lio", "lqy_robot_description",
                         "lqy_sentry_nav", "lqy_nav2_plugins", "lqy_omni_pid_pursuit_controller",
                         "small_gicp_relocalization", "livox_ros_driver2"):
            self.assertIn(required, names)

    def test_local_package_and_plugin_install_names(self):
        for manifest in (ROOT / "src").rglob("lqy_*/package.xml"):
            directory = manifest.parent
            name = ET.parse(manifest).findtext("name")
            self.assertEqual(name, directory.name)
            cmake = (directory / "CMakeLists.txt").read_text(encoding="utf-8")
            self.assertIn(f"project({name})", cmake)
            for xml in directory.glob("*.xml"):
                for lib in ET.parse(xml).iter("library"):
                    self.assertIn(xml.name, cmake)
                    target = lib.get("path")
                    self.assertIn(f"add_library({target} ", cmake.replace("${PROJECT_NAME}", name))

    def test_sentry_lidar_mount_relative_to_ground(self):
        path = ROOT / "src/robot/lqy_robot_description/resource/xmacro/lqy_sentry_robot.sdf.xmacro"
        model = ET.parse(path).getroot()
        chassis_height = float(next(item.get("value") for item in model.iter("xmacro_define_value")
                                    if item.get("name") == "chassis_height"))
        lidar = next(item for item in model.iter("xmacro_block") if item.get("name") == "livox")
        self.assertEqual(lidar.get("parent"), "chassis")
        x, y, z, roll, pitch, yaw = map(float, lidar.get("pose").split())
        self.assertAlmostEqual(x, -0.07)
        self.assertAlmostEqual(y, 0.0)
        self.assertAlmostEqual(chassis_height + z, 0.52)
        self.assertAlmostEqual(roll, 3.14)
        self.assertAlmostEqual(pitch, 0.0)
        self.assertAlmostEqual(yaw, 0.0)


if __name__ == "__main__":
    unittest.main()
