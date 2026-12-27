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

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("prior_pcd_file", description="Saved Point-LIO PCD path"),
        Node(
            package="small_gicp_relocalization",
            executable="small_gicp_relocalization_node",
            output="screen",
            remappings=[("/tf", "tf"), ("/tf_static", "tf_static")],
            parameters=[{
                "base_frame": "base_footprint",
                "robot_base_frame": "gimbal_yaw",
                "lidar_frame": "front_mid360",
                "prior_pcd_file": ParameterValue(LaunchConfiguration("prior_pcd_file"), value_type=str),
                "input_cloud_topic": "registered_scan",
            }],
        ),
    ])
