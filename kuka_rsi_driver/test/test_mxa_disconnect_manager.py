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

import threading
import time
import unittest

import launch
import launch_ros.actions
import launch_testing.actions
import launch_testing.markers
import pytest
import rclpy
from controller_manager_msgs.srv import SetHardwareComponentState, SwitchController
from kuka_driver_interfaces.msg import HardwareEvent
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rclpy.executors import SingleThreadedExecutor


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    return launch.LaunchDescription(
        [
            launch_ros.actions.Node(
                package="kuka_rsi_driver",
                executable="robot_manager_node_extended",
                namespace=version,
                parameters=[{"driver_version": version}],
            )
            for version in ("mxa_rsi", "eki_rsi")
        ]
        + [launch_testing.actions.ReadyToTest()]
    )


class ControllerManagerDouble:
    def __init__(self, namespace):
        self.node = rclpy.create_node("controller_manager", namespace=namespace)
        self.node.declare_parameter("update_rate", 250)
        self.hardware_name = f"{namespace}_kr6_r700_2"
        self.state = State.PRIMARY_STATE_UNCONFIGURED
        self.requests = []
        self.services = [
            self.node.create_service(
                SetHardwareComponentState, "controller_manager/set_hardware_component_state", self.set
            ),
            self.node.create_service(
                SwitchController, "controller_manager/switch_controller", self.switch
            ),
        ]
        self.publisher = self.node.create_publisher(
            HardwareEvent, "event_broadcaster/hardware_event", 10
        )

    def set(self, request, response):
        self.requests.append(request.target_state.id)
        response.ok = request.name == self.hardware_name
        if response.ok:
            self.state = request.target_state.id
        response.state = State(id=self.state)
        return response

    def switch(self, request, response):
        response.ok = True
        return response


class TestMxaDisconnectManager(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.clients = {name: ControllerManagerDouble(name) for name in ("mxa_rsi", "eki_rsi")}
        cls.executor = SingleThreadedExecutor()
        for client in cls.clients.values():
            cls.executor.add_node(client.node)
        cls.thread = threading.Thread(target=cls.executor.spin)
        cls.thread.start()

    @classmethod
    def tearDownClass(cls):
        cls.executor.shutdown()
        cls.thread.join()
        for client in cls.clients.values():
            client.node.destroy_node()
        rclpy.shutdown()

    def call(self, namespace, service_type, name, request):
        node = self.clients[namespace].node
        client = node.create_client(service_type, f"/{namespace}/robot_manager/{name}")
        try:
            self.assertTrue(client.wait_for_service(timeout_sec=10))
            future = client.call_async(request)
            deadline = time.monotonic() + 10
            while not future.done() and time.monotonic() < deadline:
                time.sleep(0.01)
            self.assertTrue(future.done())
            return future.result()
        finally:
            node.destroy_client(client)

    def transition(self, namespace, transition):
        response = self.call(
            namespace,
            ChangeState,
            "change_state",
            ChangeState.Request(transition=Transition(id=transition)),
        )
        self.assertTrue(response.success)

    def state(self, namespace):
        return self.call(namespace, GetState, "get_state", GetState.Request()).current_state.id

    def await_state(self, namespace, expected):
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            if self.state(namespace) == expected:
                return
            time.sleep(0.05)
        self.assertEqual(self.state(namespace), expected)

    def test_disconnect_cleans_up_and_reconfigures(self):
        namespace = "mxa_rsi"
        client = self.clients[namespace]
        self.transition(namespace, Transition.TRANSITION_CONFIGURE)
        self.transition(namespace, Transition.TRANSITION_ACTIVATE)
        deadline = time.monotonic() + 5
        while client.publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertGreater(client.publisher.get_subscription_count(), 0)
        client.requests.clear()
        client.publisher.publish(HardwareEvent(event=7))
        self.await_state(namespace, State.PRIMARY_STATE_UNCONFIGURED)
        self.assertEqual(client.requests, [State.PRIMARY_STATE_INACTIVE, State.PRIMARY_STATE_UNCONFIGURED])

        self.transition(namespace, Transition.TRANSITION_CONFIGURE)
        client.publisher.publish(HardwareEvent(event=7))
        self.await_state(namespace, State.PRIMARY_STATE_UNCONFIGURED)
        self.transition(namespace, Transition.TRANSITION_CONFIGURE)
        self.transition(namespace, Transition.TRANSITION_ACTIVATE)
        self.transition(namespace, Transition.TRANSITION_DEACTIVATE)
        self.transition(namespace, Transition.TRANSITION_CLEANUP)

    def test_eki_ignores_mxa_disconnect(self):
        namespace = "eki_rsi"
        client = self.clients[namespace]
        self.transition(namespace, Transition.TRANSITION_CONFIGURE)
        self.transition(namespace, Transition.TRANSITION_ACTIVATE)
        deadline = time.monotonic() + 5
        while client.publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertGreater(client.publisher.get_subscription_count(), 0)
        client.publisher.publish(HardwareEvent(event=7))
        time.sleep(0.3)
        self.assertEqual(self.state(namespace), State.PRIMARY_STATE_ACTIVE)
        self.transition(namespace, Transition.TRANSITION_DEACTIVATE)
        self.transition(namespace, Transition.TRANSITION_CLEANUP)
