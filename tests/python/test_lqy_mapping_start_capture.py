"""Exercise the actual map recorder's first-pose capture and map conversion."""

import ast
import math
from pathlib import Path
import sys
import types
import unittest


SCRIPTS = Path(__file__).resolve().parents[2] / "src/application/lqy_sentry_nav/scripts/mapping"
sys.path.insert(0, str(SCRIPTS))
import lqy_map_recorder as recorder

SCRIPT = Path(recorder.__file__)


class MappingStartCaptureTest(unittest.TestCase):
    def adapter(self):
        tree = ast.parse(SCRIPT.read_text(encoding="utf-8"))
        original = next(node for node in ast.walk(tree) if isinstance(node, ast.ClassDef)
                        and node.name == "MapRecorder")
        method = next(node for node in original.body if isinstance(node, ast.FunctionDef)
                      and node.name == "update_start")
        cls = ast.ClassDef(name="Adapter", bases=[], keywords=[], body=[method], decorator_list=[])
        module = ast.fix_missing_locations(ast.Module(body=[cls], type_ignores=[]))
        scope = {"math": math, "Time": lambda: None, "TransformException": LookupError,
                 "transform_mapping_start": recorder.transform_mapping_start}
        exec(compile(module, str(SCRIPT), "exec"), scope)
        node = scope["Adapter"]()
        node.start_odom_position = None
        node.start_odom_stamp_ns = None
        node.mapping_start = None
        node.latest = types.SimpleNamespace(header=types.SimpleNamespace(frame_id="map"))
        node.get_clock = lambda: types.SimpleNamespace(now=lambda: types.SimpleNamespace(nanoseconds=10_000_000_000))
        node.get_logger = lambda: types.SimpleNamespace(info=lambda _message: None)
        node.robot = (1.0, 2.0, 0.0)
        node.offset = (10.0, -5.0, 0.0)
        node.stamp = 10

        def lookup(parent, child, _time):
            xyz = node.robot if parent == "odom" else node.offset
            rotation = (0.0, 0.0, 0.0, 1.0) if parent == "odom" else (0.0, 0.0, math.sin(math.pi/4), math.cos(math.pi/4))
            return types.SimpleNamespace(
                header=types.SimpleNamespace(stamp=types.SimpleNamespace(sec=node.stamp, nanosec=0)),
                transform=types.SimpleNamespace(translation=types.SimpleNamespace(x=xyz[0], y=xyz[1], z=xyz[2]),
                                                rotation=types.SimpleNamespace(x=rotation[0], y=rotation[1],
                                                                               z=rotation[2], w=rotation[3])))

        node.tf_buffer = types.SimpleNamespace(lookup_transform=lookup)
        return node

    def test_robot_motion_never_overwrites_start_but_map_alignment_is_updated(self):
        node = self.adapter()
        node.update_start()
        self.assertEqual(node.start_odom_position, (1.0, 2.0, 0.0))
        self.assertAlmostEqual(node.mapping_start["position"][0], 8.0)
        self.assertAlmostEqual(node.mapping_start["position"][1], -4.0)
        node.robot = (100.0, 200.0, 0.0)
        node.offset = (12.0, -3.0, 0.0)
        node.update_start()
        self.assertEqual(node.start_odom_position, (1.0, 2.0, 0.0))
        self.assertAlmostEqual(node.mapping_start["position"][0], 10.0)
        self.assertAlmostEqual(node.mapping_start["position"][1], -2.0)

    def test_start_is_captured_before_slam_produces_a_map(self):
        node = self.adapter()
        map_message = node.latest
        node.latest = None
        node.update_start()
        self.assertEqual(node.start_odom_position, (1.0, 2.0, 0.0))
        self.assertIsNone(node.mapping_start)
        node.latest = map_message
        node.robot = (100.0, 200.0, 0.0)
        node.update_start()
        self.assertAlmostEqual(node.mapping_start["position"][0], 8.0)

    def test_static_map_odom_tf_has_zero_stamp(self):
        node = self.adapter()
        message, node.latest = node.latest, None
        node.update_start()
        node.latest = message
        node.stamp = 0
        node.update_start()
        self.assertAlmostEqual(node.mapping_start["position"][0], 8.0)

    def test_stale_tf_cannot_define_a_new_mapping_start(self):
        node = self.adapter()
        node.stamp = 5
        node.update_start()
        self.assertIsNone(node.start_odom_position)
        self.assertIsNone(node.mapping_start)


if __name__ == "__main__":
    unittest.main()
