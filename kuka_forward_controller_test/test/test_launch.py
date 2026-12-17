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

import pytest
import yaml
from controller_manager.controller_manager_services import (
    get_parameter_from_param_files,
    get_params_files_with_controller_parameters,
)


CONFIG_DIR = Path(__file__).resolve().parents[1] / "config"
DRIVER_CONFIG_DIR = Path(__file__).resolve().parents[2] / "kuka_rsi_driver" / "config"
CONTROLLER_NAME = "joint_trajectory_controller"


@pytest.mark.parametrize("version", ["rsi_only", "extended"])
def test_controller_manager_configuration(version):
    filename = f"ros2_controller_config_{version}.yaml"
    with (CONFIG_DIR / filename).open() as stream:
        config = yaml.safe_load(stream)
    with (DRIVER_CONFIG_DIR / filename).open() as stream:
        original = yaml.safe_load(stream)
    manager = config["/**/controller_manager"]["ros__parameters"]
    assert (
        manager[CONTROLLER_NAME]["type"] == "forward_command_controller/ForwardCommandController"
    )
    manager[CONTROLLER_NAME] = original["/**/controller_manager"]["ros__parameters"][
        CONTROLLER_NAME
    ]
    assert config == original


@pytest.mark.parametrize("namespace", ["/", "/cell"])
@pytest.mark.parametrize("external_axis", [False, True])
def test_spawner_finds_position_parameters(namespace, external_axis):
    suffix = "_6_axis_kl" if external_axis else ""
    files = [str(CONFIG_DIR / f"joint_trajectory_controller_config{suffix}.yaml")]
    assert get_params_files_with_controller_parameters(
        None, CONTROLLER_NAME, namespace, files
    ) == (files)
    joints = [f"joint_{i}" for i in range(1, 7)]
    if external_axis:
        joints.insert(0, "rail_joint_1")
    assert (
        get_parameter_from_param_files(None, CONTROLLER_NAME, namespace, files, "joints") == joints
    )
    assert (
        get_parameter_from_param_files(None, CONTROLLER_NAME, namespace, files, "interface_name")
        == "position"
    )


@pytest.mark.parametrize(
    "filename",
    [
        "kuka_event_broadcaster_config.yaml",
        "kuka_control_mode_handler_config.yaml",
        "kuka_kss_message_handler_config.yaml",
        "kuka_brake_test_controller_config.yaml",
        "gpio_controller_config.yaml",
        "joint_impedance_controller_config.yaml",
    ],
)
def test_other_controller_config_matches_driver(filename):
    with (CONFIG_DIR / filename).open() as stream:
        config = yaml.safe_load(stream)
    with (DRIVER_CONFIG_DIR / filename).open() as stream:
        original = yaml.safe_load(stream)
    assert config == original
