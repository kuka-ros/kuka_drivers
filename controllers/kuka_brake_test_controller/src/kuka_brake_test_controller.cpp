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

#include "kuka_brake_test_controller/kuka_brake_test_controller.hpp"

#include <algorithm>
#include <chrono>
#include <exception>
#include <functional>

#include "kuka_drivers_core/hardware_interface_types.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/rclcpp.hpp"

namespace kuka_controllers
{

namespace
{

using BrakeTestState = kuka::external::control::kss::BrakeTestState;

}  // namespace

controller_interface::CallbackReturn KukaBrakeTestController::on_init()
{
  try
  {
    auto param_listener = std::make_shared<ParamListener>(get_node());
    params_ = param_listener->get_params();
  }
  catch (const std::exception & ex)
  {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to initialize parameters: %s", ex.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  robot_prefixes_ = params_.robot_prefixes;
  if (robot_prefixes_.empty())
  {
    RCLCPP_ERROR(get_node()->get_logger(), "At least one robot prefix is required");
    return controller_interface::CallbackReturn::ERROR;
  }
  // Construct the final size at once because RobotState's atomics are not movable for resize().
  robot_states_ = std::vector<RobotState>(robot_prefixes_.size());
  return controller_interface::CallbackReturn::SUCCESS;
}

std::string KukaBrakeTestController::ComposeInterfaceName(
  const std::string & robot_prefix, const std::string & interface_group,
  const std::string & interface_name) const
{
  return robot_prefix.empty() ? interface_group + "/" + interface_name
                              : robot_prefix + "_" + interface_group + "/" + interface_name;
}

controller_interface::InterfaceConfiguration
KukaBrakeTestController::command_interface_configuration() const
{
  std::vector<std::string> interface_names;
  for (const auto & robot_prefix : robot_prefixes_)
  {
    interface_names.push_back(ComposeInterfaceName(
      robot_prefix, hardware_interface::COMMAND_PREFIX, hardware_interface::BRAKE_TEST_REQUEST));
  }
  return controller_interface::InterfaceConfiguration{
    controller_interface::interface_configuration_type::INDIVIDUAL, interface_names};
}

controller_interface::InterfaceConfiguration
KukaBrakeTestController::state_interface_configuration() const
{
  std::vector<std::string> interface_names;
  for (const auto & robot_prefix : robot_prefixes_)
  {
    interface_names.push_back(ComposeInterfaceName(
      robot_prefix, hardware_interface::STATE_PREFIX, hardware_interface::EMERGENCY_STOP));
    interface_names.push_back(ComposeInterfaceName(
      robot_prefix, hardware_interface::STATE_PREFIX, hardware_interface::OPERATION_MODE));
    interface_names.push_back(ComposeInterfaceName(
      robot_prefix, hardware_interface::STATE_PREFIX, hardware_interface::BRAKE_TEST_STATE));
    interface_names.push_back(ComposeInterfaceName(
      robot_prefix, hardware_interface::STATE_PREFIX, hardware_interface::BRAKE_TEST_ERROR_CODE));
  }
  return controller_interface::InterfaceConfiguration{
    controller_interface::interface_configuration_type::INDIVIDUAL, interface_names};
}

controller_interface::CallbackReturn KukaBrakeTestController::on_configure(
  const rclcpp_lifecycle::State &)
{
  brake_test_service_ = get_node()->create_service<BrakeTestService>(
    "~/brake_test", std::bind(
                      &KukaBrakeTestController::HandleBrakeTestRequest, this, std::placeholders::_1,
                      std::placeholders::_2));
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn KukaBrakeTestController::on_activate(
  const rclcpp_lifecycle::State &)
{
  for (size_t index = 0; index < robot_states_.size(); ++index)
  {
    robot_states_[index].command_buffer.store(false);
    if (!command_interfaces_[index].set_value(0.0))
    {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to reset brake-test command interface");
      return controller_interface::CallbackReturn::ERROR;
    }
  }
  RCLCPP_INFO(get_node()->get_logger(), "Brake-test controller activated");
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn KukaBrakeTestController::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  for (size_t index = 0; index < robot_states_.size(); ++index)
  {
    robot_states_[index].command_buffer.store(false);
    if (!command_interfaces_[index].set_value(0.0))
    {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to reset brake-test command interface");
      return controller_interface::CallbackReturn::ERROR;
    }
  }
  RCLCPP_INFO(get_node()->get_logger(), "Brake-test controller deactivated");
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type KukaBrakeTestController::update(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  const auto state_interfaces_per_robot = state_interfaces_.size() / robot_states_.size();
  for (size_t index = 0; index < robot_states_.size(); ++index)
  {
    auto & robot_state = robot_states_[index];
    const auto state_interface_offset = index * state_interfaces_per_robot;
    const auto previous_status = robot_state.latest_status.load();
    robot_state.emergency_stop.store(
      static_cast<bool>(state_interfaces_[state_interface_offset].get_optional().value_or(1.0)));
    robot_state.operation_mode.store(static_cast<kuka::external::control::OperationMode>(
      state_interfaces_[state_interface_offset + 1].get_optional().value_or(
        static_cast<double>(kuka::external::control::OperationMode::UNSPECIFIED))));
    robot_state.latest_status.store(
      {static_cast<BrakeTestState>(
         state_interfaces_[state_interface_offset + 2].get_optional().value_or(
           static_cast<double>(previous_status.state))),
       static_cast<int32_t>(state_interfaces_[state_interface_offset + 3].get_optional().value_or(
         static_cast<double>(previous_status.error_code)))});

    const double command_value = robot_state.command_buffer.load() ? 1.0 : 0.0;
    if (!command_interfaces_[index].set_value(command_value))
    {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to write brake-test command interface");
      return controller_interface::return_type::ERROR;
    }
  }
  return controller_interface::return_type::OK;
}

void KukaBrakeTestController::HandleBrakeTestRequest(
  const std::shared_ptr<BrakeTestService::Request> request,
  const std::shared_ptr<BrakeTestService::Response> response)
{
  RCLCPP_INFO(
    get_node()->get_logger(), "Received brake-test request for robot prefix '%s'",
    request->robot_prefix.c_str());
  const auto set_response =
    [this, request, response](
      const kuka::external::control::kss::BrakeTestStatus & status, std::string message)
  {
    response->state = static_cast<uint8_t>(status.state);
    response->error_code = status.error_code;
    response->message = message;

    const auto format = "Brake-test result for robot prefix '%s': %s (error code: %d)";
    if (status.state == BrakeTestState::SUCCEEDED)
    {
      RCLCPP_INFO(
        get_node()->get_logger(), format, request->robot_prefix.c_str(), message.c_str(),
        status.error_code);
    }
    else
    {
      RCLCPP_WARN(
        get_node()->get_logger(), format, request->robot_prefix.c_str(), message.c_str(),
        status.error_code);
    }
  };

  if (get_lifecycle_id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
  {
    set_response({}, "Brake-test controller is inactive");
    return;
  }

  const auto robot_it =
    std::find(robot_prefixes_.begin(), robot_prefixes_.end(), request->robot_prefix);
  if (robot_it == robot_prefixes_.end())
  {
    set_response({}, "Unknown robot_prefix");
    return;
  }

  const auto robot_index = std::distance(robot_prefixes_.begin(), robot_it);
  auto & robot_state = robot_states_[robot_index];
  auto status = robot_state.latest_status.load();
  if (robot_state.emergency_stop.load())
  {
    set_response({}, "Emergency stop is active");
    return;
  }
  if (robot_state.operation_mode.load() != kuka::external::control::OperationMode::EXT)
  {
    set_response({}, "Robot is not in EXT operation mode");
    return;
  }
  if (kuka::external::control::kss::IsPending(status.state))
  {
    set_response({}, "A brake test is already running");
    return;
  }

  rclcpp::Rate rate(50.0);
  robot_state.command_buffer.store(false);
  const auto deadline =
    std::chrono::steady_clock::now() + std::chrono::duration<double>(params_.timeout);

  while (status.state != BrakeTestState::IDLE &&
         get_lifecycle_id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE && rclcpp::ok())
  {
    if (std::chrono::steady_clock::now() >= deadline)
    {
      set_response({}, "Brake-test operation timed out while waiting for status reset");
      return;
    }
    status = robot_state.latest_status.load();
    rate.sleep();
  }

  if (get_lifecycle_id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE || !rclcpp::ok())
  {
    set_response({}, "Brake-test controller deactivated");
    return;
  }

  robot_state.command_buffer.store(true);

  while (get_lifecycle_id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE && rclcpp::ok())
  {
    status = robot_state.latest_status.load();
    if (kuka::external::control::kss::IsFinished(status.state))
    {
      break;
    }
    if (std::chrono::steady_clock::now() >= deadline)
    {
      robot_state.command_buffer.store(false);
      set_response(
        {}, kuka::external::control::kss::IsPending(status.state)
              ? "Brake-test operation timed out while waiting for completion"
              : "Brake-test operation timed out while waiting for acknowledgement");
      return;
    }
    rate.sleep();
  }

  robot_state.command_buffer.store(false);
  if (get_lifecycle_id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE || !rclcpp::ok())
  {
    set_response({}, "Brake-test controller deactivated");
    return;
  }
  set_response(
    status, std::string{"Brake test "} +
              std::string{kuka::external::control::kss::BrakeTestStateToString(status.state)});
}

}  // namespace kuka_controllers

PLUGINLIB_EXPORT_CLASS(
  kuka_controllers::KukaBrakeTestController, controller_interface::ControllerInterface)
