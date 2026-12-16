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

import importlib.util
from pathlib import Path

import pytest
from controller_manager.controller_manager_services import (
    get_parameter_from_param_files,
    get_params_files_with_controller_parameters,
)


PACKAGE_DIR = Path(__file__).resolve().parents[1]
CONTROLLER_NAME = "forward_position_controller"
CONFIG_FILE = str(PACKAGE_DIR / "config" / "forward_position_controller.yaml")


@pytest.mark.parametrize("namespace", ["/", "/cell"])
def test_spawner_finds_controller_parameters(namespace):
    files = [CONFIG_FILE]
    assert get_params_files_with_controller_parameters(
        None, CONTROLLER_NAME, namespace, files
    ) == (files)
    assert get_parameter_from_param_files(None, CONTROLLER_NAME, namespace, files, "type") == (
        "forward_command_controller/ForwardCommandController"
    )
    assert get_parameter_from_param_files(None, CONTROLLER_NAME, namespace, files, "joints") == [
        f"joint_{i}" for i in range(1, 7)
    ]
    assert (
        get_parameter_from_param_files(None, CONTROLLER_NAME, namespace, files, "interface_name")
        == "position"
    )


def test_forward_controller_is_spawned_inactive(monkeypatch):
    spec = importlib.util.spec_from_file_location(
        "forward_test_launch", PACKAGE_DIR / "launch" / "forward_position_test.launch.py"
    )
    launch_file = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch_file)
    monkeypatch.setattr(launch_file, "LaunchDescription", lambda actions: actions)
    monkeypatch.setattr(
        launch_file, "IncludeLaunchDescription", lambda source, **kwargs: ("driver", kwargs)
    )
    monkeypatch.setattr(launch_file, "Node", lambda **kwargs: kwargs)

    actions = launch_file.generate_launch_description()
    driver = next(action for action in actions if isinstance(action, tuple))
    spawner = next(action for action in actions if isinstance(action, dict))
    assert driver[0] == "driver"
    assert spawner["package"] == "controller_manager"
    assert spawner["executable"] == "spawner"
    assert spawner["arguments"][0] == CONTROLLER_NAME
    assert "--inactive" in spawner["arguments"]
    assert "--param-file" in spawner["arguments"]
