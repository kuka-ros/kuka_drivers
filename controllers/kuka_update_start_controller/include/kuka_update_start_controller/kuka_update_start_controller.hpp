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

#ifndef KUKA_UPDATE_START_CONTROLLER__KUKA_UPDATE_START_CONTROLLER_HPP_
#define KUKA_UPDATE_START_CONTROLLER__KUKA_UPDATE_START_CONTROLLER_HPP_

#include <cstdint>

#include "controller_interface/controller_interface.hpp"
#include "kuka_update_start_controller/kuka_update_start_controller_parameters.hpp"
#include "kuka_update_start_controller/visibility_control.h"

namespace kuka_controllers
{
class UpdateStartController : public controller_interface::ControllerInterface
{
public:
  KUKA_UPDATE_START_CONTROLLER_PUBLIC controller_interface::CallbackReturn on_init() override;
  KUKA_UPDATE_START_CONTROLLER_PUBLIC controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State &) override;
  KUKA_UPDATE_START_CONTROLLER_PUBLIC controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State &) override;

  KUKA_UPDATE_START_CONTROLLER_PUBLIC controller_interface::InterfaceConfiguration
  command_interface_configuration() const override;
  KUKA_UPDATE_START_CONTROLLER_PUBLIC controller_interface::InterfaceConfiguration
  state_interface_configuration() const override;
  KUKA_UPDATE_START_CONTROLLER_PUBLIC controller_interface::return_type update(
    const rclcpp::Time &, const rclcpp::Duration &) override;

private:
  bool SetCount();

  kuka_update_start_controller::Params params_;
  uint32_t interpolation_count_{0};
};
}  // namespace kuka_controllers

#endif  // KUKA_UPDATE_START_CONTROLLER__KUKA_UPDATE_START_CONTROLLER_HPP_
