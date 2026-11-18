// Copyright 2026 KUKA Hungaria Kft.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "kuka_update_start_controller/kuka_update_start_controller.hpp"

#include <exception>
#include <memory>
#include <string>

#include "kuka_drivers_core/hardware_interface_types.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace kuka_controllers
{
controller_interface::CallbackReturn UpdateStartController::on_init()
{
  try
  {
    auto param_listener =
      std::make_shared<kuka_update_start_controller::ParamListener>(get_node());
    params_ = param_listener->get_params();
  }
  catch (const std::exception & ex)
  {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to initialize parameters: %s", ex.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn UpdateStartController::on_configure(
  const rclcpp_lifecycle::State &)
{
  interpolation_count_ = 0;
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
UpdateStartController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & robot_prefix : params_.robot_prefixes)
  {
    const auto prefix = robot_prefix.empty() ? "" : robot_prefix + "_";
    config.names.emplace_back(
      prefix + hardware_interface::CONFIG_PREFIX + "/" +
      hardware_interface::INTERPOLATION_START_COUNT);
  }
  return config;
}

controller_interface::InterfaceConfiguration
UpdateStartController::state_interface_configuration() const
{
  return {controller_interface::interface_configuration_type::NONE, {}};
}

controller_interface::CallbackReturn UpdateStartController::on_activate(
  const rclcpp_lifecycle::State &)
{
  if (command_interfaces_.size() != params_.robot_prefixes.size())
  {
    RCLCPP_ERROR(
      get_node()->get_logger(), "Expected %zu start counter interfaces, got %zu",
      params_.robot_prefixes.size(), command_interfaces_.size());
    return controller_interface::CallbackReturn::ERROR;
  }
  interpolation_count_ = 0;
  return SetCount() ? controller_interface::CallbackReturn::SUCCESS
                    : controller_interface::CallbackReturn::ERROR;
}

controller_interface::return_type UpdateStartController::update(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  ++interpolation_count_;
  return SetCount() ? controller_interface::return_type::OK
                    : controller_interface::return_type::ERROR;
}

bool UpdateStartController::SetCount()
{
  bool all_counts_set = true;
  for (auto & command_interface : command_interfaces_)
  {
    if (!command_interface.set_value(static_cast<double>(interpolation_count_)))
    {
      RCLCPP_WARN_THROTTLE(
        get_node()->get_logger(), *get_node()->get_clock(), 5000,
        "Failed to set interpolation_start_count command interface '%s'",
        command_interface.get_name().c_str());
      all_counts_set = false;
    }
  }
  return all_counts_set;
}
}  // namespace kuka_controllers

PLUGINLIB_EXPORT_CLASS(
  kuka_controllers::UpdateStartController, controller_interface::ControllerInterface)
