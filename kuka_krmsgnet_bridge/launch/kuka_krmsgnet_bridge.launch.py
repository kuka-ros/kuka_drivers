# Copyright 2026 KUKA Hungaria Kft.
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
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config",
                default_value=[
                    FindPackageShare("kuka_krmsgnet_bridge"),
                    "/config/kuka_krmsgnet_bridge.yaml",
                ],
                description="KRMsgNet bridge parameter file",
            ),
            Node(
                package="kuka_krmsgnet_bridge",
                executable="kuka_krmsgnet_bridge_node",
                name="kuka_krmsgnet_bridge",
                output="screen",
                parameters=[LaunchConfiguration("config")],
            ),
        ]
    )
