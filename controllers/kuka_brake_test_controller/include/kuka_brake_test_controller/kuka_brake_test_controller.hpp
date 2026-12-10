// Copyright 2026 KUKA Hungaria Kft.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef KUKA_BRAKE_TEST_CONTROLLER__KUKA_BRAKE_TEST_CONTROLLER_HPP_
#define KUKA_BRAKE_TEST_CONTROLLER__KUKA_BRAKE_TEST_CONTROLLER_HPP_

#include <atomic>
#include <memory>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "kuka/external-control-sdk/common/irobot.h"
#include "kuka/external-control-sdk/kss/brake_test.h"
#include "kuka_driver_interfaces/srv/brake_test.hpp"
#include "pluginlib/class_list_macros.hpp"

#include "kuka_brake_test_controller/kuka_brake_test_controller_parameters.hpp"
#include "kuka_brake_test_controller/visibility_control.h"

namespace kuka_controllers
{

class KukaBrakeTestController : public controller_interface::ControllerInterface
{
public:
  KUKA_BRAKE_TEST_CONTROLLER_PUBLIC controller_interface::CallbackReturn on_init() override;

  KUKA_BRAKE_TEST_CONTROLLER_PUBLIC controller_interface::InterfaceConfiguration
  command_interface_configuration() const override;

  KUKA_BRAKE_TEST_CONTROLLER_PUBLIC controller_interface::InterfaceConfiguration
  state_interface_configuration() const override;

  KUKA_BRAKE_TEST_CONTROLLER_PUBLIC controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  KUKA_BRAKE_TEST_CONTROLLER_PUBLIC controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  KUKA_BRAKE_TEST_CONTROLLER_PUBLIC controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  KUKA_BRAKE_TEST_CONTROLLER_PUBLIC controller_interface::CallbackReturn on_shutdown(
    const rclcpp_lifecycle::State & previous_state) override;

  KUKA_BRAKE_TEST_CONTROLLER_PUBLIC controller_interface::CallbackReturn on_error(
    const rclcpp_lifecycle::State & previous_state) override;

  KUKA_BRAKE_TEST_CONTROLLER_PUBLIC controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  using BrakeTestService = kuka_driver_interfaces::srv::BrakeTest;

  struct RobotState
  {
    std::atomic<bool> command_buffer{false};
    std::atomic<bool> emergency_stop{false};
    std::atomic<kuka::external::control::OperationMode> operation_mode{
      kuka::external::control::OperationMode::UNSPECIFIED};
    std::atomic<kuka::external::control::kss::BrakeTestStatus> latest_status{};
  };

  KUKA_BRAKE_TEST_CONTROLLER_LOCAL std::string ComposeInterfaceName(
    const std::string & robot_prefix, const std::string & interface_group,
    const std::string & interface_name) const;
  KUKA_BRAKE_TEST_CONTROLLER_LOCAL void HandleBrakeTestRequest(
    const std::shared_ptr<BrakeTestService::Request> request,
    const std::shared_ptr<BrakeTestService::Response> response);

  using Params = kuka_brake_test_controller::Params;
  using ParamListener = kuka_brake_test_controller::ParamListener;

  Params params_;
  std::atomic<bool> active_{false};
  std::vector<std::string> robot_prefixes_;
  std::vector<RobotState> robot_states_;
  rclcpp::Service<BrakeTestService>::SharedPtr brake_test_service_;
};

}  // namespace kuka_controllers

#endif  // KUKA_BRAKE_TEST_CONTROLLER__KUKA_BRAKE_TEST_CONTROLLER_HPP_
