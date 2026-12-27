#!/usr/bin/env python3
"""One MCU command selects one Nav2 goal. No automatic sequence or dwell."""
import argparse
import json
import math
from pathlib import Path
import signal
import sys
import time

import cv2
import yaml


class TargetLoader(yaml.SafeLoader):
    """Reject duplicate keys before YAML can silently replace a destination."""

    def construct_mapping(self, node, deep=False):
        self.flatten_mapping(node)
        mapping = {}
        for key_node, value_node in node.value:
            key = self.construct_object(key_node, deep=True)
            if key in mapping:
                raise ValueError(f"Duplicate key {key!r} in target config at line {key_node.start_mark.line + 1}")
            mapping[key] = self.construct_object(value_node, deep=deep)
        return mapping


def load_targets(config, map_yaml):
    with Path(config).open(encoding="utf-8") as stream:
        document = yaml.load(stream, Loader=TargetLoader)
    if not isinstance(document, dict) or not isinstance(document.get("targets"), dict) or not document["targets"]:
        raise ValueError(f"{config}: expected a non-empty targets mapping")
    table = document["targets"]
    with Path(map_yaml).open(encoding="utf-8") as stream:
        metadata = yaml.safe_load(stream)
    if not isinstance(metadata, dict):
        raise ValueError(f"{map_yaml}: expected map metadata")
    goals = {}
    for number, value in table.items():
        if type(number) is not int or number < 0:
            raise ValueError(f"Expected a non-negative integer command, got {number!r}")
        if value == "mapping_start":
            start = metadata.get("mapping_start", {})
            if not start:
                # Older maps have no recorded home. Never invent (0, 0).
                goals[str(number)] = None
                continue
            if not isinstance(start, dict) or start.get("frame_id") != "map":
                raise ValueError("mapping_start must be in map coordinates")
            value = start["position"]
        elif value == "map_center":
            image = Path(map_yaml).parent / Path(metadata["image"]).expanduser()
            grid = cv2.imread(str(image), cv2.IMREAD_GRAYSCALE)
            if grid is None:
                raise ValueError(f"Cannot read map image {image}")
            height, width = grid.shape
            x, y, yaw = map(float, metadata["origin"][:3])
            half = float(metadata["resolution"]) * 0.5
            value = [x + half * (width * math.cos(yaw) - height * math.sin(yaw)),
                     y + half * (width * math.sin(yaw) + height * math.cos(yaw))]
        if not (isinstance(value, list) and len(value) == 2 and
                all(type(v) in (float, int) and math.isfinite(v) for v in value)):
            raise ValueError(f"Command {number}: expected mapping_start, map_center or [x, y]")
        goals[str(number)] = tuple(map(float, value))
    return goals


class CommandRouter:
    """Single-threaded dispatcher. Only one Nav2 action can own the vehicle."""

    def __init__(self, targets, send, report):
        self.targets, self.send, self.report = targets, send, report
        self.wanted = self.active = None
        self.pending = self.handle = self.result = self.cancel = None
        self.last_state = None
        self.state("idle")

    def state(self, phase, reason=None):
        value = (phase, self.wanted, self.active, reason)
        if self.last_state != value:
            self.last_state = value
            self.report(*value)

    def command(self, text):
        key = text.strip()
        if key == "-1":
            if self.wanted is None:
                return True
            self.wanted = None
        elif key not in self.targets:
            return False
        elif key != self.wanted:
            self.wanted = key
        else:
            return True
        self.state("queued" if self.wanted is not None else "stopping")
        return True

    def tick(self, ready, reason=None):
        if self.pending is not None:
            if not self.pending.done():
                return
            handle = self.pending.result()
            self.pending = None
            if not handle.accepted:
                rejected, self.active = self.active, None
                if rejected == self.wanted:
                    self.state("rejected", "nav2_goal_rejected")
                    return
            else:
                self.handle = handle
                self.result = handle.get_result_async()

        if self.handle is not None:
            if self.result.done():
                response = self.result.result()
                code = response.status
                finished, canceled = self.active, self.cancel is not None
                self.active = self.handle = self.result = self.cancel = None
                if finished == self.wanted and not (canceled and code == 5):
                    # A cancel request can race with arrival or an abort. Only a
                    # confirmed cancellation should requeue the same target.
                    phase = {4: "arrived", 5: "canceled"}.get(code, "failed")
                    detail = f"action_status={code}"
                    result = getattr(response, "result", None)
                    if getattr(result, "error_code", 0):
                        detail += f" error_code={result.error_code}"
                    if getattr(result, "error_msg", ""):
                        detail += f" {result.error_msg}"
                    self.state(phase, detail)
                    return
            else:
                if self.cancel is not None:
                    if self.cancel.done() and not self.cancel.result().goals_canceling:
                        self.state("cancel_pending", "nav2_cancel_not_acknowledged")
                    return
                if self.active != self.wanted or not ready:
                    self.cancel = self.handle.cancel_goal_async()
                    self.state("canceling", reason if self.active == self.wanted else
                               ("stop_requested" if self.wanted is None else "target_changed"))
                else:
                    self.state("navigating")
                return

        if self.wanted is None:
            self.state("idle")
        elif self.last_state[0] in ("arrived", "failed", "rejected", "canceled"):
            return  # a held command is not a new task
        elif self.targets[self.wanted] is None:
            self.state("missing_home", "map_has_no_mapping_start")
        elif not ready:
            self.state("waiting_ready", reason)
        else:
            self.active = self.wanted
            self.pending = self.send(self.targets[self.active])
            self.state("sending")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", required=True)
    parser.add_argument("--map-yaml", required=True)
    parser.add_argument("--check", action="store_true")
    args, ros_args = parser.parse_known_args()
    try:
        targets = load_targets(args.config, args.map_yaml)
    except (OSError, ValueError, TypeError, KeyError, yaml.YAMLError) as exc:
        print(f"Cannot load navigation targets ({args.config}, map {args.map_yaml}): {exc}", file=sys.stderr)
        return 2
    if args.check:
        print(json.dumps(targets))
        return 0

    import rclpy
    from ament_index_python.packages import get_package_share_directory
    from lifecycle_msgs.msg import State
    from lifecycle_msgs.srv import GetState
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from rclpy.signals import SignalHandlerOptions
    from rclpy.time import Time
    from std_msgs.msg import Bool, String
    from tf2_ros import Buffer, TransformException, TransformListener

    class Navigator(Node):
        def __init__(self):
            super().__init__("rm071_command_nav")
            self.client = ActionClient(self, NavigateToPose, "navigate_to_pose")
            self.buffer = Buffer()
            self.listener = TransformListener(self.buffer, self)
            self.tree = str(Path(get_package_share_directory("lqy_nav_bringup")) /
                            "behavior_trees/lqy_command.xml")
            self.lifecycle = self.create_client(GetState, "bt_navigator/get_state")
            self.request = None
            self.next_query = self.loc_until = self.active_until = 0.
            self.loc_ready = None
            self.lifecycle_state = None
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.status_pub = self.create_publisher(String, "command_nav/status", qos)
            self.router = CommandRouter(targets, self.send, self.report)
            self.create_subscription(Bool, "localization_ready", self.localization, qos)
            self.create_subscription(String, "/app/nav_command", self.receive, 10)
            self.get_logger().info(f"Listening for MCU commands. Map targets: {targets}")

        def receive(self, msg):
            if not self.router.command(msg.data):
                self.get_logger().warning(f"Ignored unknown navigation command {msg.data!r}",
                                          throttle_duration_sec=2.0)

        def localization(self, msg):
            self.loc_ready = msg.data
            self.loc_until = time.monotonic() + 2.

        def blocked_by(self):
            now = time.monotonic()
            if self.request is not None and self.request.done():
                self.lifecycle_state = self.request.result().current_state
                self.active_until = now + 2.
                self.request = None
            if now >= self.next_query and self.lifecycle.service_is_ready():
                if self.request is not None:
                    self.lifecycle.remove_pending_request(self.request)
                self.request = self.lifecycle.call_async(GetState.Request())
                self.next_query = now + 1.
            if self.loc_ready is None:
                return "localization_no_message"
            if now >= self.loc_until:
                return "localization_timeout"
            if not self.loc_ready:
                return "localization_not_ready"
            if self.lifecycle_state is None or now >= self.active_until:
                return "bt_navigator_state_unavailable"
            if self.lifecycle_state.id != State.PRIMARY_STATE_ACTIVE:
                return f"bt_navigator_{self.lifecycle_state.label}"
            if not self.client.server_is_ready():
                return "navigate_to_pose_unavailable"
            try:
                tf = self.buffer.lookup_transform("map", "gimbal_yaw_fake", Time())
            except TransformException as exc:
                self.get_logger().warning(f"TF map <- gimbal_yaw_fake: {exc}", throttle_duration_sec=2.0)
                return "tf_unavailable"
            age = (self.get_clock().now().nanoseconds - Time.from_msg(tf.header.stamp).nanoseconds) / 1e9
            if age < -0.2:
                return "tf_in_future"
            if age > 1.0:
                return "tf_stale"
            return None

        def send(self, xy):
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = "map"
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose.position.x, goal.pose.pose.position.y = xy
            goal.pose.pose.orientation.w = 1.0
            goal.behavior_tree = self.tree
            return self.client.send_goal_async(goal)

        def report(self, phase, requested, active, reason):
            text = json.dumps(dict(state=phase, requested=requested, active=active,
                                   target=targets.get(requested), reason=reason))
            self.status_pub.publish(String(data=text))
            logger = self.get_logger()
            if phase in ("rejected", "failed", "missing_home"):
                logger.error(text)
            elif phase in ("cancel_pending", "canceled"):
                logger.warning(text)
            else:
                logger.info(text)

    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    node = Navigator()
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=0.05)
            if not stopping:
                reason = node.blocked_by() if node.router.wanted is not None else None
                node.router.tick(reason is None, reason)
    finally:
        deadline = time.monotonic() + 3.
        while rclpy.ok() and node.router.active is not None and time.monotonic() < deadline:
            node.router.command("-1")
            node.router.tick(False)
            rclpy.spin_once(node, timeout_sec=0.05)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
