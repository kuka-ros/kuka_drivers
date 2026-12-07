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

#ifndef KUKA_RSI_DRIVER__ROBOT_STATUS_MANAGER_HPP_
#define KUKA_RSI_DRIVER__ROBOT_STATUS_MANAGER_HPP_

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "hardware_interface/hardware_component_interface.hpp"
#include "kuka_drivers_core/hardware_interface_types.hpp"

#include "kuka/external-control-sdk/kss/status_update.h"

namespace kuka_rsi_driver
{

class StatusInterfaces
{
public:
  StatusInterfaces & operator=(const kuka::external::control::kss::StatusUpdate & update)
  {
    control_mode_ = static_cast<double>(update.control_mode_);
    cycle_time_ = static_cast<double>(update.cycle_time_);
    drives_powered_ = static_cast<double>(update.drives_powered_);
    emergency_stop_ = static_cast<double>(update.emergency_stop_);
    guard_stop_ = static_cast<double>(update.guard_stop_);
    in_motion_ = static_cast<double>(update.in_motion_);
    motion_possible_ = static_cast<double>(update.motion_possible_);
    operation_mode_ = static_cast<double>(update.operation_mode_);
    robot_stopped_ = static_cast<double>(update.robot_stopped_);
    brake_test_due_ = static_cast<double>(update.brake_test_requested_);
    brake_test_warning_ = static_cast<double>(update.brake_test_warning_);
    return *this;
  }

  void RegisterStateInterfaces(
    std::vector<hardware_interface::InterfaceDescription> & state_interfaces,
    const std::string & interface_prefix)
  {
    for (const auto & [name, member] : interface_data_)
    {
      hardware_interface::InterfaceInfo info;
      info.name = name;
      info.data_type = "double";
      info.initial_value = std::to_string(this->*member);
      state_interfaces.emplace_back(interface_prefix + hardware_interface::STATE_PREFIX, info);
    }
  }

  void UpdateStateInterfaces(
    hardware_interface::HardwareComponentInterface & hardware,
    const std::unordered_map<std::string, hardware_interface::InterfaceDescription> &
      state_interfaces,
    const std::string & interface_prefix)
  {
    const auto prefix = interface_prefix + hardware_interface::STATE_PREFIX + "/";
    for (const auto & [name, member] : interface_data_)
    {
      hardware.set_state(state_interfaces.at(prefix + name).get_name(), this->*member);
    }
  }

  bool IsOperationModeExt() const
  {
    return static_cast<uint8_t>(operation_mode_) ==
           static_cast<uint8_t>(kuka::external::control::OperationMode::EXT);
  }

  bool DrivesPowered() const { return static_cast<bool>(drives_powered_); }

  bool IsEmergencyStopActive() const { return static_cast<bool>(emergency_stop_); }

  bool IsGuardStopActive() const { return static_cast<bool>(guard_stop_); }

  bool IsMotionPossible() const { return static_cast<bool>(motion_possible_); }

private:
  double control_mode_ = 0.0;
  double cycle_time_ = 0.0;
  double drives_powered_ = 0.0;
  double emergency_stop_ = 0.0;
  double guard_stop_ = 0.0;
  double in_motion_ = 0.0;
  double motion_possible_ = 0.0;
  double operation_mode_ = 0.0;
  double robot_stopped_ = 0.0;
  double brake_test_due_ = 0.0;
  double brake_test_warning_ = 0.0;

  inline static constexpr std::pair<const char *, double StatusInterfaces::*> interface_data_[] = {
    {hardware_interface::CONTROL_MODE, &StatusInterfaces::control_mode_},
    {hardware_interface::CYCLE_TIME, &StatusInterfaces::cycle_time_},
    {hardware_interface::DRIVES_POWERED, &StatusInterfaces::drives_powered_},
    {hardware_interface::EMERGENCY_STOP, &StatusInterfaces::emergency_stop_},
    {hardware_interface::GUARD_STOP, &StatusInterfaces::guard_stop_},
    {hardware_interface::IN_MOTION, &StatusInterfaces::in_motion_},
    {hardware_interface::MOTION_POSSIBLE, &StatusInterfaces::motion_possible_},
    {hardware_interface::OPERATION_MODE, &StatusInterfaces::operation_mode_},
    {hardware_interface::ROBOT_STOPPED, &StatusInterfaces::robot_stopped_},
    {hardware_interface::BRAKE_TEST_DUE, &StatusInterfaces::brake_test_due_},
    {hardware_interface::BRAKE_TEST_WARNING, &StatusInterfaces::brake_test_warning_}};
};

class StatusManager
{
public:
  void RegisterStateInterfaces(
    std::vector<hardware_interface::InterfaceDescription> & state_interfaces,
    const std::string & interface_prefix)
  {
    std::lock_guard<std::mutex> lck{status_mtx_};
    status_interfaces_.RegisterStateInterfaces(state_interfaces, interface_prefix);
  }

  void SetStatusInterfaces(const kuka::external::control::kss::StatusUpdate & update)
  {
    std::lock_guard<std::mutex> lck{status_mtx_};
    status_interfaces_ = update;
    has_status_ = true;
    status_cv_.notify_all();
  }

  void Reset()
  {
    std::lock_guard<std::mutex> lck{status_mtx_};
    status_interfaces_ = StatusInterfaces{};
    has_status_ = false;
    telegram_count_ = 0;
  }

  void NoteTelegram()
  {
    std::lock_guard<std::mutex> lock{status_mtx_};
    ++telegram_count_;
    status_cv_.notify_all();
  }

  bool WaitForFreshStatus(std::chrono::steady_clock::time_point deadline)
  {
    std::unique_lock<std::mutex> lock{status_mtx_};
    // The hook precedes parsing. The second telegram confirms the first was processed.
    const auto target = telegram_count_ + 2;
    return status_cv_.wait_until(
      lock, deadline, [this, target] { return has_status_ && telegram_count_ >= target; });
  }

  StatusInterfaces GetStatus()
  {
    std::lock_guard<std::mutex> lck{status_mtx_};
    return status_interfaces_;
  }

  void UpdateStateInterfaces(
    hardware_interface::HardwareComponentInterface & hardware,
    const std::unordered_map<std::string, hardware_interface::InterfaceDescription> &
      state_interfaces,
    const std::string & interface_prefix)
  {
    std::lock_guard<std::mutex> lck{status_mtx_};
    status_interfaces_.UpdateStateInterfaces(hardware, state_interfaces, interface_prefix);
  }

  bool IsKrcInExtMode()
  {
    std::lock_guard<std::mutex> lck{status_mtx_};
    return status_interfaces_.IsOperationModeExt();
  }

  bool DrivesPowered()
  {
    std::lock_guard<std::mutex> lck{status_mtx_};
    return status_interfaces_.DrivesPowered();
  }

  bool IsEmergencyStopActive()
  {
    std::lock_guard<std::mutex> lck{status_mtx_};
    return status_interfaces_.IsEmergencyStopActive();
  }

  bool IsMotionPossible()
  {
    std::lock_guard<std::mutex> lck{status_mtx_};
    return status_interfaces_.IsMotionPossible();
  }

private:
  StatusInterfaces status_interfaces_;
  std::mutex status_mtx_;
  std::condition_variable status_cv_;
  uint64_t telegram_count_ = 0;
  bool has_status_ = false;
};

}  // namespace kuka_rsi_driver

#endif  // KUKA_RSI_DRIVER__ROBOT_STATUS_MANAGER_HPP_
