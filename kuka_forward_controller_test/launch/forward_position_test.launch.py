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

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument("driver_version", default_value="mxa_rsi"),
        DeclareLaunchArgument("controller_ip", default_value="0.0.0.0"),
        DeclareLaunchArgument("client_port", default_value="59152"),
        DeclareLaunchArgument("rsi_xml_config_file", default_value=""),
        DeclareLaunchArgument("namespace", default_value=""),
        DeclareLaunchArgument(
            "forward_controller_config",
            default_value=str(
                Path(__file__).resolve().parents[1] / "config" / "forward_position_controller.yaml"
            ),
            description="Forward controller type, joint names, and interface configuration.",
        ),
    ]
    driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("kuka_rsi_driver"), "launch", "startup.launch.py"]
            )
        ),
        launch_arguments={
            name: LaunchConfiguration(name)
            for name in (
                "driver_version",
                "controller_ip",
                "client_port",
                "rsi_xml_config_file",
                "namespace",
            )
        }.items(),
    )
    forward_spawner = Node(
        namespace=LaunchConfiguration("namespace"),
        package="controller_manager",
        executable="spawner",
        arguments=[
            "forward_position_controller",
            "-c",
            "controller_manager",
            "--inactive",
            "--param-file",
            LaunchConfiguration("forward_controller_config"),
        ],
    )
    return LaunchDescription(arguments + [driver, forward_spawner])
