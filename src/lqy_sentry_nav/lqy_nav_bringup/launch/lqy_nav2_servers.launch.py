# Copyright 2025 Lihan Chen
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.


import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode, ParameterFile
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    # Get the launch directory
    bringup_dir = get_package_share_directory("lqy_nav_bringup")

    namespace = LaunchConfiguration("namespace")
    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")
    params_file = LaunchConfiguration("params_file")
    use_composition = LaunchConfiguration("use_composition")
    container_name = LaunchConfiguration("container_name")
    container_name_full = (namespace, "/", container_name)
    use_respawn = LaunchConfiguration("use_respawn")
    log_level = LaunchConfiguration("log_level")
    forward_only_enabled = LaunchConfiguration("forward_only_enabled")

    # Create our own temporary YAML files that include substitutions
    param_substitutions = {
        "use_sim_time": use_sim_time,
        "autostart": autostart,
        "forward_only_enabled": forward_only_enabled,
    }

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites=param_substitutions,
            convert_types=True,
        ),
        allow_substs=True,
    )

    stdout_linebuf_envvar = SetEnvironmentVariable(
        "RCUTILS_LOGGING_BUFFERED_STREAM", "1"
    )

    colorized_output_envvar = SetEnvironmentVariable("RCUTILS_COLORIZED_OUTPUT", "1")

    declare_namespace_cmd = DeclareLaunchArgument(
        "namespace", default_value="", description="Top-level namespace"
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation (Gazebo) clock if true",
    )

    declare_params_file_cmd = DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(
            bringup_dir, "config", "reality", "nav2_params.yaml"
        ),
        description="Full path to the ROS2 parameters file to use for all launched nodes",
    )

    declare_autostart_cmd = DeclareLaunchArgument(
        "autostart",
        default_value="true",
        description="Automatically startup the nav2 stack",
    )

    declare_use_composition_cmd = DeclareLaunchArgument(
        "use_composition",
        default_value="False",
        description="Use composed bringup if True",
    )

    declare_container_name_cmd = DeclareLaunchArgument(
        "container_name",
        default_value="nav2_container",
        description="the name of container that nodes will load in if use composition",
    )

    declare_use_respawn_cmd = DeclareLaunchArgument(
        "use_respawn",
        default_value="False",
        description="Whether to respawn if a node crashes. Applied when composition is disabled.",
    )

    declare_log_level_cmd = DeclareLaunchArgument(
        "log_level", default_value="info", description="log level"
    )
    declare_forward_only_enabled_cmd = DeclareLaunchArgument(
        "forward_only_enabled",
        default_value="False",
        description="Disable lateral velocity and keep the chassis facing forward",
    )

    start_terrain_analysis_cmd = Node(
        package="terrain_analysis",
        executable="terrainAnalysis",
        name="terrain_analysis",
        output="screen",
        respawn=use_respawn,
        respawn_delay=2.0,
        arguments=["--ros-args", "--log-level", log_level],
        parameters=[configured_params],
    )

    start_terrain_analysis_ext_cmd = Node(
        package="terrain_analysis_ext",
        executable="terrainAnalysisExt",
        name="terrain_analysis_ext",
        output="screen",
        respawn=use_respawn,
        respawn_delay=2.0,
        arguments=["--ros-args", "--log-level", log_level],
        parameters=[configured_params],
    )

    # Executable and component variants must have the same velocity pipeline.
    pipeline = [("cmd_vel", "cmd_vel_controller")]
    servers = [
        ("nav2_controller", "controller_server", "nav2_controller::ControllerServer", pipeline),
        ("nav2_smoother", "smoother_server", "nav2_smoother::SmootherServer", []),
        ("nav2_planner", "planner_server", "nav2_planner::PlannerServer", []),
        ("nav2_behaviors", "behavior_server", "behavior_server::BehaviorServer", pipeline),
        ("nav2_bt_navigator", "bt_navigator", "nav2_bt_navigator::BtNavigator", pipeline),
        ("nav2_waypoint_follower", "waypoint_follower", "nav2_waypoint_follower::WaypointFollower", []),
        ("nav2_velocity_smoother", "velocity_smoother", "nav2_velocity_smoother::VelocitySmoother",
         pipeline + [("cmd_vel_smoothed", "cmd_vel_nav2_result")]),
    ]
    drivers = [
        ("loam_interface", "loam_interface", "loam_interface::LoamInterfaceNode", []),
        ("sensor_scan_generation", "sensor_scan_generation",
         "sensor_scan_generation::SensorScanGenerationNode", []),
        ("fake_vel_transform", "fake_vel_transform", "fake_vel_transform::FakeVelTransform", []),
    ]
    processes, components = [], []
    for package, name, plugin, remappings in drivers + servers:
        spec = dict(package=package, name=name, parameters=[configured_params], remappings=remappings)
        executable = name + "_node" if name == package else name
        processes.append(Node(
            **spec, executable=executable, output="screen", respawn=use_respawn,
            respawn_delay=2.0, arguments=["--ros-args", "--log-level", log_level]))
        components.append(ComposableNode(**spec, plugin=plugin))

    manager = dict(
        package="nav2_lifecycle_manager", name="lifecycle_manager_navigation",
        parameters=[{"use_sim_time": use_sim_time, "autostart": autostart,
                     "node_names": [name for _, name, _, _ in servers]}],
    )
    processes.append(Node(**manager, executable="lifecycle_manager", output="screen",
                          arguments=["--ros-args", "--log-level", log_level]))
    components.append(ComposableNode(**manager, plugin="nav2_lifecycle_manager::LifecycleManager"))
    load_nodes = GroupAction(condition=UnlessCondition(use_composition), actions=processes)
    load_composable_nodes = LoadComposableNodes(
        condition=IfCondition(use_composition), target_container=container_name_full,
        composable_node_descriptions=components,
    )

    # Create the launch description and populate
    ld = LaunchDescription()

    # Set environment variables
    ld.add_action(stdout_linebuf_envvar)
    ld.add_action(colorized_output_envvar)

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_use_composition_cmd)
    ld.add_action(declare_container_name_cmd)
    ld.add_action(declare_use_respawn_cmd)
    ld.add_action(declare_log_level_cmd)
    ld.add_action(declare_forward_only_enabled_cmd)
    # Add the actions to launch all of the navigation nodes
    ld.add_action(start_terrain_analysis_cmd)
    ld.add_action(start_terrain_analysis_ext_cmd)
    ld.add_action(load_nodes)
    ld.add_action(load_composable_nodes)

    return ld
