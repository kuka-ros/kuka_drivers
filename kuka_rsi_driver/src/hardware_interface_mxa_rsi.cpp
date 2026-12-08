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

#include <chrono>
#include <regex>
#include <thread>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

#include "kuka_drivers_core/hardware_interface_types.hpp"
#include "kuka_rsi_driver/event_observers.hpp"
#include "kuka_rsi_driver/hardware_interface_mxa_rsi.hpp"

namespace kuka_rsi_driver
{

CallbackReturn KukaMxaRsiHardwareInterface::on_init(const hardware_interface::HardwareInfo & info)
{
  if (KukaRSIHardwareInterfaceBase::on_init(info) != CallbackReturn::SUCCESS)
  {
    return CallbackReturn::ERROR;
  }

  RCLCPP_INFO(logger_, "Controller IP: %s", info_.hardware_parameters.at("controller_ip").c_str());

  auto it = info_.hardware_parameters.find("verify_robot_model");
  verify_robot_model_ = (it != info_.hardware_parameters.end() && it->second == "True");
  RCLCPP_INFO(
    logger_, "Robot model verification: %s", verify_robot_model_ ? "enabled" : "disabled");

  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::InterfaceDescription>
KukaMxaRsiHardwareInterface::export_unlisted_command_interface_descriptions()
{
  auto command_interfaces =
    KukaRSIHardwareInterfaceBase::export_unlisted_command_interface_descriptions();
  for (const auto & name : {hardware_interface::CONTROL_MODE, hardware_interface::CYCLE_TIME})
  {
    hardware_interface::InterfaceInfo info;
    info.name = name;
    info.data_type = "double";
    info.initial_value = "0";
    command_interfaces.emplace_back(interface_prefix_ + hardware_interface::CONFIG_PREFIX, info);
  }

  hardware_interface::InterfaceInfo brake_test_request;
  brake_test_request.name = hardware_interface::BRAKE_TEST_REQUEST;
  brake_test_request.data_type = "double";
  brake_test_request.initial_value = "0";
  command_interfaces.emplace_back(
<<<<<<< HEAD
    hardware_interface::CONFIG_PREFIX, hardware_interface::CONTROL_MODE,
    &control_state_.hw_control_mode_command);

  command_interfaces.emplace_back(
    hardware_interface::CONFIG_PREFIX, hardware_interface::CYCLE_TIME,
    &control_state_.cycle_time_command);

=======
    interface_prefix_ + hardware_interface::COMMAND_PREFIX, brake_test_request);
>>>>>>> 5328d25 (BrakeTest, KRMsgNet, other improvements (#16))
  return command_interfaces;
}

std::vector<hardware_interface::InterfaceDescription>
KukaMxaRsiHardwareInterface::export_unlisted_state_interface_descriptions()
{
  auto state_interfaces =
    KukaRSIHardwareInterfaceBase::export_unlisted_state_interface_descriptions();

  control_state_.status_manager.RegisterStateInterfaces(state_interfaces);

  for (const auto & name :
       {hardware_interface::BRAKE_TEST_STATE, hardware_interface::BRAKE_TEST_ERROR_CODE})
  {
    hardware_interface::InterfaceInfo info;
    info.name = name;
    info.data_type = "double";
    info.initial_value = "0";
    state_interfaces.emplace_back(interface_prefix_ + hardware_interface::STATE_PREFIX, info);
  }

  return state_interfaces;
}

CallbackReturn KukaMxaRsiHardwareInterface::on_configure(const rclcpp_lifecycle::State &)
{
  {
    std::lock_guard<std::mutex> lk{init_mtx_};
    init_report_ = {};
  }

  // mxA server does not store control mode / cycle time, initialize with default
  initialize_command_interfaces(
    kuka_drivers_core::ControlMode::JOINT_POSITION_CONTROL, RsiCycleTime::RSI_4MS);
  set_command(
    interface_prefix_ + hardware_interface::COMMAND_PREFIX + "/" +
      hardware_interface::BRAKE_TEST_REQUEST,
    0.0);
  previous_brake_test_request_ = false;

  kuka::external::control::kss::Configuration mxa_config;
  mxa_config.installed_interface =
    kuka::external::control::kss::Configuration::InstalledInterface::MXA_RSI;
  mxa_config.kli_ip_address = info_.hardware_parameters.at("controller_ip");
  mxa_config.client_ip = info_.hardware_parameters.at("client_ip");
  mxa_config.client_port = std::stoi(info_.hardware_parameters.at("client_port"));
  mxa_config.mxa_client_port = std::stoi(info_.hardware_parameters.at("mxa_client_port"));

  if (!SetupRobot(
        mxa_config, std::make_unique<EventObserver>(this),
        std::make_unique<MxaEventHandlerExtension>(this)))
  {
    return CallbackReturn::ERROR;
  }

  auto status = robot_ptr_->RegisterStatusResponseHandler(
    std::make_unique<StatusUpdateHandler>(this, &control_state_.status_manager));
  if (status.return_code != kuka::external::control::ReturnCode::OK)
  {
    RCLCPP_ERROR(logger_, "Registering status response handler failed: %s", status.message);
    robot_ptr_.reset();
    return CallbackReturn::ERROR;
  }

  // Wait for the response to arrive from the controller
  std::unique_lock<std::mutex> lk{init_mtx_};
  if (!init_cv_.wait_for(
        lk, std::chrono::seconds(1), [this] { return init_report_.sequence_complete; }))
  {
    RCLCPP_ERROR(
      logger_,
      "Timed out waiting for the mxAutomation server at %s; verify that it sends initialization "
      "data to client port %d",
      mxa_config.kli_ip_address.c_str(), mxa_config.mxa_client_port);
    lk.unlock();
    robot_ptr_.reset();
    return CallbackReturn::ERROR;
  }
  const auto init_report = init_report_;
  lk.unlock();

  if (verify_robot_model_)
  {
    if (!init_report.ok)
    {
      RCLCPP_ERROR(
        logger_, "The driver is incompatible with the current hardware and software setup: %s",
        init_report.reason.c_str());
      robot_ptr_.reset();
      return CallbackReturn::ERROR;
    }
    RCLCPP_INFO(logger_, "The driver is compatible with the current hardware and software setup");
  }
  else
  {
    RCLCPP_INFO(logger_, "Robot model verification is disabled, proceeding with the connection.");
  }

  RCLCPP_INFO(
    logger_, "Network setup successful - Controller: %s, mxA port: %d, RSI listening on %s:%d",
    mxa_config.kli_ip_address.c_str(), mxa_config.mxa_client_port, mxa_config.client_ip.c_str(),
    mxa_config.client_port);

  return CallbackReturn::SUCCESS;
}

CallbackReturn KukaMxaRsiHardwareInterface::on_activate(const rclcpp_lifecycle::State & state)
{
  return KukaRSIHardwareInterfaceBase::extended_activation(state);
}

CallbackReturn KukaMxaRsiHardwareInterface::on_deactivate(const rclcpp_lifecycle::State & state)
{
  return KukaRSIHardwareInterfaceBase::extended_deactivation(state);
}

return_type KukaMxaRsiHardwareInterface::read(
  const rclcpp::Time & time, const rclcpp::Duration & duration)
{
  control_state_.status_manager.UpdateStateInterfaces(
    *this, unlisted_state_interfaces_, interface_prefix_);

  const bool brake_test_requested = get_command(
                                      interface_prefix_ + hardware_interface::COMMAND_PREFIX + "/" +
                                      hardware_interface::BRAKE_TEST_REQUEST) != 0.0;
  if (brake_test_requested != previous_brake_test_request_)
  {
    if (brake_test_requested)
    {
      const auto result = robot_ptr_->RequestBrakeTest();
      if (
        result.return_code != kuka::external::control::ReturnCode::OK &&
        result.return_code != kuka::external::control::ReturnCode::WARN)
      {
        RCLCPP_ERROR(logger_, "Brake-test request failed: %s", result.message);
      }
    }
    else
    {
      robot_ptr_->ResetBrakeTestStatus();
    }
  }
  previous_brake_test_request_ = brake_test_requested;

  const auto brake_test_status = robot_ptr_->GetBrakeTestStatus();
  set_state(
    interface_prefix_ + hardware_interface::STATE_PREFIX + "/" +
      hardware_interface::BRAKE_TEST_STATE,
    static_cast<double>(brake_test_status.state));
  set_state(
    interface_prefix_ + hardware_interface::STATE_PREFIX + "/" +
      hardware_interface::BRAKE_TEST_ERROR_CODE,
    static_cast<double>(brake_test_status.error_code));

  return KukaRSIHardwareInterfaceBase::read(time, duration);
}

void KukaMxaRsiHardwareInterface::mxa_init(const InitializationData & init_data)
{
  if (init_data.GetTotalAxisCount() == 0)
  {
    RCLCPP_WARN(
      logger_,
      "Skipping robot model verification, as it is not supported for mxA versions below 4.0");
    init_report_ = {true, true, ""};
  }
  else
  {
    std::lock_guard<std::mutex> lk{init_mtx_};
    if (info_.joints.size() != init_data.GetTotalAxisCount())
    {
      std::ostringstream oss;
      oss << "Mismatch in axis count: Driver expects " << info_.joints.size()
          << ", but mxAutomation server reported " << init_data.GetTotalAxisCount();
      init_report_ = {true, false, oss.str()};
    }
    else
    {
      init_report_ = {true, true, ""};
    }
  }
  init_cv_.notify_one();
}

void KukaMxaRsiHardwareInterface::Read(const int64_t request_timeout)
{
  if (control_state_.status_manager.IsEmergencyStopActive())
  {
    RCLCPP_ERROR(logger_, "Emergency stop detected!");
    set_server_event(kuka_drivers_core::HardwareEvent::ERROR);
  }
  else if (!control_state_.status_manager.DrivesPowered())
  {
    RCLCPP_ERROR(logger_, "Drives are not powered!");
    set_server_event(kuka_drivers_core::HardwareEvent::ERROR);
  }
  else if (
    !control_state_.status_manager.IsMotionPossible() &&
    this->lifecycle_state_.id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
  {
    RCLCPP_ERROR(logger_, "Motion is not possible");
    set_server_event(kuka_drivers_core::HardwareEvent::ERROR);
  }

  KukaRSIHardwareInterfaceBase::Read(request_timeout);
}

void KukaMxaRsiHardwareInterface::CreateRobotInstance(
  const kuka::external::control::kss::Configuration & config)
{
  robot_ptr_ = std::make_unique<kuka::external::control::kss::mxa::Robot>(config);
}

}  // namespace kuka_rsi_driver

PLUGINLIB_EXPORT_CLASS(
  kuka_rsi_driver::KukaMxaRsiHardwareInterface, hardware_interface::SystemInterface)
