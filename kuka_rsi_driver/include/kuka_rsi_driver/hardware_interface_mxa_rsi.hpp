// Copyright 2025 KUKA Hungaria Kft.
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

#ifndef KUKA_RSI_DRIVER__HARDWARE_INTERFACE_MXA_RSI_HPP_
#define KUKA_RSI_DRIVER__HARDWARE_INTERFACE_MXA_RSI_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "kuka/external-control-sdk/kss/brake_test.h"
#include "kuka/external-control-sdk/kss/mxa/robot_interface.h"
#include "kuka_drivers_core/control_mode.hpp"
#include "kuka_rsi_driver/visibility_control.h"

#include "hardware_interface_rsi_base.hpp"

using hardware_interface::return_type;
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
using InitializationData = kuka::external::control::kss::InitializationData;
using RsiCycleTime = kuka::external::control::kss::CycleTime;

namespace kuka_rsi_driver
{
class KukaMxaRsiHardwareInterface : public kuka_rsi_driver::KukaRSIHardwareInterfaceBase
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(KukaMxaRsiHardwareInterface)

  KUKA_RSI_DRIVER_PUBLIC KukaMxaRsiHardwareInterface()
  : KukaRSIHardwareInterfaceBase("KukaMxaRsiHardwareInterface")
  {
  }

  KUKA_RSI_DRIVER_PUBLIC ~KukaMxaRsiHardwareInterface() override;

  KUKA_RSI_DRIVER_PUBLIC
  CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

  KUKA_RSI_DRIVER_PUBLIC
  std::vector<hardware_interface::InterfaceDescription>
  export_unlisted_command_interface_descriptions() override;

  KUKA_RSI_DRIVER_PUBLIC
  std::vector<hardware_interface::InterfaceDescription>
  export_unlisted_state_interface_descriptions() override;

  KUKA_RSI_DRIVER_PUBLIC CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;

  KUKA_RSI_DRIVER_PUBLIC
  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;

  KUKA_RSI_DRIVER_PUBLIC
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;

  KUKA_RSI_DRIVER_PUBLIC
  CallbackReturn on_error(const rclcpp_lifecycle::State &) override;

  KUKA_RSI_DRIVER_PUBLIC
  return_type read(const rclcpp::Time &, const rclcpp::Duration &) override;

  KUKA_RSI_DRIVER_PUBLIC
  return_type write(const rclcpp::Time &, const rclcpp::Duration &) override;

  KUKA_RSI_DRIVER_PUBLIC void mxa_init(const InitializationData &);
  KUKA_RSI_DRIVER_PUBLIC void mxa_disconnected();
  KUKA_RSI_DRIVER_PUBLIC void set_server_event(kuka_drivers_core::HardwareEvent) override;

private:
  KUKA_RSI_DRIVER_LOCAL kuka::external::control::Status PrepareRsiStart(
    std::chrono::steady_clock::time_point deadline) override;
  KUKA_RSI_DRIVER_LOCAL const char * CheckActivationStatus(bool ready_to_reply) override;
  KUKA_RSI_DRIVER_LOCAL bool CheckJointCommandInterfaces(
    const hardware_interface::ComponentInfo & joint) const override;
  KUKA_RSI_DRIVER_LOCAL bool CheckJointStateInterfaces(
    const hardware_interface::ComponentInfo & joint) const override;
  KUKA_RSI_DRIVER_LOCAL void Read(const int64_t request_timeout) override;
  KUKA_RSI_DRIVER_LOCAL void RequestMotionStop();
  KUKA_RSI_DRIVER_LOCAL void CheckMotionStatus();

  static constexpr std::size_t kImpedanceDof = 6;

  KUKA_RSI_DRIVER_LOCAL void CreateRobotInstance(
    const kuka::external::control::kss::Configuration &) override;

  InitSequenceReport init_report_;
  std::mutex init_mtx_;
  std::condition_variable init_cv_;

  std::array<std::size_t, kImpedanceDof> impedance_joint_indices_{};
  bool impedance_control_enabled_{false};
  bool external_axes_present_{false};

  bool verify_robot_model_ = false;
  std::atomic<bool> motion_fault_{false};
  std::atomic<bool> link_lost_{false};
  bool stop_pending_ = false;
  std::chrono::milliseconds configure_timeout_{1000};
  std::chrono::milliseconds activate_timeout_{5000};
  std::chrono::milliseconds read_timeout_{12};

  bool previous_brake_test_request_ = false;
};
}  // namespace kuka_rsi_driver

#endif  // KUKA_RSI_DRIVER__HARDWARE_INTERFACE_MXA_RSI_HPP_
