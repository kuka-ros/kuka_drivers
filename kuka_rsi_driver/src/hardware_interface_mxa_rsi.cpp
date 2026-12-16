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

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <limits>
#include <regex>
#include <string>
#include <thread>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

#include "kuka_drivers_core/hardware_interface_types.hpp"
#include "kuka_drivers_core/joint_interface_validator.hpp"
#include "kuka_rsi_driver/hardware_interface_mxa_rsi.hpp"
#include "kuka_rsi_driver/rsi_event_observers.hpp"

namespace kuka_rsi_driver
{
namespace
{

class MxaEventHandlerExtension : public kuka::external::control::kss::IEventHandlerExtension
{
public:
  explicit MxaEventHandlerExtension(KukaMxaRsiHardwareInterface * hw_interface)
  : logger_(rclcpp::get_logger("KukaMxaRsiHardwareInterface")), hw_interface_(hw_interface)
  {
  }

  void OnConnected(const kuka::external::control::kss::InitializationData & init_data) override
  {
    hw_interface_->set_server_event(kuka_drivers_core::HardwareEvent::COMMAND_ACCEPTED);
    RCLCPP_INFO(logger_, "Client successfully established a connection to the mxAutomation server");
    hw_interface_->mxa_init(init_data);
  }

private:
  const rclcpp::Logger logger_;
  KukaMxaRsiHardwareInterface * hw_interface_;
};

bool IsExternalJoint(const hardware_interface::ComponentInfo & joint)
{
  const auto external_param = joint.parameters.find("is_external");
  return external_param != joint.parameters.end() && external_param->second == "true";
}

}  // namespace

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

  const auto impedance_param = info_.hardware_parameters.find("impedance_control_enabled");
  impedance_control_enabled_ =
    impedance_param != info_.hardware_parameters.end() && impedance_param->second == "true";
  external_axes_present_ = std::any_of(info_.joints.begin(), info_.joints.end(), IsExternalJoint);
  if (impedance_control_enabled_ && external_axes_present_)
  {
    RCLCPP_WARN(logger_, "Joint impedance is disabled because the system contains external axes");
  }

  if (impedance_control_enabled_)
  {
    // Send impedance values in the same internal-axis order as the RSI joint configuration.
    std::size_t arm_joint_count = 0;
    for (std::size_t joint_index = 0; joint_index < info_.joints.size(); ++joint_index)
    {
      if (!IsExternalJoint(info_.joints[joint_index]))
      {
        if (arm_joint_count < impedance_joint_indices_.size())
        {
          impedance_joint_indices_[arm_joint_count] = joint_index;
        }
        ++arm_joint_count;
      }
    }
    if (arm_joint_count != impedance_joint_indices_.size())
    {
      RCLCPP_ERROR(
        logger_, "Impedance requires %zu arm joints, but %zu were configured",
        impedance_joint_indices_.size(), arm_joint_count);
      return CallbackReturn::ERROR;
    }
    stiffness_commands_.fill(std::numeric_limits<double>::quiet_NaN());
    damping_commands_.fill(std::numeric_limits<double>::quiet_NaN());
    commanded_position_states_.fill(std::numeric_limits<double>::quiet_NaN());
  }

  int axis_group_id = 1;
  const auto axis_group_param = info_.hardware_parameters.find("mxa_axis_group_id");
  if (axis_group_param != info_.hardware_parameters.end())
  {
    const auto & value = axis_group_param->second;
    const auto result = std::from_chars(value.data(), value.data() + value.size(), axis_group_id);
    if (
      result.ec != std::errc{} || result.ptr != value.data() + value.size() || axis_group_id < 1 ||
      axis_group_id > 5)
    {
      RCLCPP_ERROR(
        logger_, "mxa_axis_group_id must be an integer from 1 to 5: '%s'", value.c_str());
      return CallbackReturn::ERROR;
    }
  }
  auto axis_group =
    std::make_shared<kuka::external::control::kss::mxa::AxisGroupReservation>(axis_group_id);
  if (!axis_group->IsValid())
  {
    RCLCPP_ERROR(logger_, "mxA axis group %d is already reserved", axis_group_id);
    return CallbackReturn::ERROR;
  }
  axis_group_ = std::move(axis_group);

  return CallbackReturn::SUCCESS;
}

bool KukaMxaRsiHardwareInterface::CheckJointCommandInterfaces(
  const hardware_interface::ComponentInfo & joint) const
{
  std::vector<std::string> expected_interfaces = {
    hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY,
    hardware_interface::HW_IF_EFFORT};
  const auto impedance_param = info_.hardware_parameters.find("impedance_control_enabled");
  if (
    impedance_param != info_.hardware_parameters.end() && impedance_param->second == "true" &&
    !IsExternalJoint(joint))
  {
    expected_interfaces.push_back(hardware_interface::HW_IF_STIFFNESS);
    expected_interfaces.push_back(hardware_interface::HW_IF_DAMPING);
  }
  return kuka_drivers_core::urdf_validator::ValidateJointCommandInterfaces(
    joint, expected_interfaces, logger_);
}

bool KukaMxaRsiHardwareInterface::CheckJointStateInterfaces(
  const hardware_interface::ComponentInfo & joint) const
{
  std::vector<std::string> expected_interfaces = {
    hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY,
    hardware_interface::HW_IF_EFFORT};
  const auto impedance_param = info_.hardware_parameters.find("impedance_control_enabled");
  if (
    impedance_param != info_.hardware_parameters.end() && impedance_param->second == "true" &&
    !IsExternalJoint(joint))
  {
    expected_interfaces.push_back(hardware_interface::HW_IF_COMMANDED_POSITION);
  }
  return kuka_drivers_core::urdf_validator::ValidateJointStateInterfaces(
    joint, expected_interfaces, logger_);
}

std::vector<hardware_interface::CommandInterface>
KukaMxaRsiHardwareInterface::export_command_interfaces()
{
  auto command_interfaces = KukaRSIHardwareInterfaceBase::export_command_interfaces();
  if (impedance_control_enabled_)
  {
    for (std::size_t axis = 0; axis < kImpedanceDof; ++axis)
    {
      const auto & joint_name = info_.joints[impedance_joint_indices_[axis]].name;
      command_interfaces.emplace_back(
        joint_name, hardware_interface::HW_IF_STIFFNESS, &stiffness_commands_[axis]);
      command_interfaces.emplace_back(
        joint_name, hardware_interface::HW_IF_DAMPING, &damping_commands_[axis]);
    }
  }

  command_interfaces.emplace_back(
    hardware_interface::CONFIG_PREFIX, hardware_interface::CONTROL_MODE,
    &control_state_.hw_control_mode_command);

  command_interfaces.emplace_back(
    hardware_interface::CONFIG_PREFIX, hardware_interface::CYCLE_TIME,
    &control_state_.cycle_time_command);

  command_interfaces.emplace_back(
    hardware_interface::COMMAND_PREFIX, hardware_interface::BRAKE_TEST_REQUEST,
    &brake_test_request_);
  return command_interfaces;
}

std::vector<hardware_interface::StateInterface>
KukaMxaRsiHardwareInterface::export_state_interfaces()
{
  auto state_interfaces = KukaRSIHardwareInterfaceBase::export_state_interfaces();
  if (impedance_control_enabled_)
  {
    for (std::size_t axis = 0; axis < kImpedanceDof; ++axis)
    {
      state_interfaces.emplace_back(
        info_.joints[impedance_joint_indices_[axis]].name,
        hardware_interface::HW_IF_COMMANDED_POSITION, &commanded_position_states_[axis]);
    }
  }

  control_state_.status_manager.RegisterStateInterfaces(state_interfaces);

  state_interfaces.emplace_back(
    hardware_interface::STATE_PREFIX, hardware_interface::BRAKE_TEST_STATE, &brake_test_state_);
  state_interfaces.emplace_back(
    hardware_interface::STATE_PREFIX, hardware_interface::BRAKE_TEST_ERROR_CODE,
    &brake_test_error_code_);

  return state_interfaces;
}

CallbackReturn KukaMxaRsiHardwareInterface::on_configure(const rclcpp_lifecycle::State &)
{
  {
    std::lock_guard<std::mutex> lk{init_mtx_};
    init_report_ = {};
  }

  // mxA server does not store control mode / cycle time, initialize with default
  constexpr auto default_cycle_time = RsiCycleTime::RSI_4MS;
  initialize_command_interfaces(
    kuka_drivers_core::ControlMode::JOINT_POSITION_CONTROL, default_cycle_time);
  brake_test_request_ = 0.0;
  brake_test_state_ = 0.0;
  brake_test_error_code_ = 0.0;
  previous_brake_test_request_ = false;

  kuka::external::control::kss::Configuration mxa_config;
  mxa_config.installed_interface =
    kuka::external::control::kss::Configuration::InstalledInterface::MXA_RSI;
  mxa_config.kli_ip_address = info_.hardware_parameters.at("controller_ip");
  mxa_config.client_ip = info_.hardware_parameters.at("client_ip");
  mxa_config.client_port = std::stoi(info_.hardware_parameters.at("client_port"));
  mxa_config.mxa_client_port = std::stoi(info_.hardware_parameters.at("mxa_client_port"));
  mxa_config.mxa_client_send_port = std::stoi(info_.hardware_parameters.at("mxa_client_send_port"));
  mxa_config.mxa_axis_group = axis_group_;

  if (!SetupRobot(
        mxa_config, std::make_unique<EventObserver>(this),
        std::make_unique<MxaEventHandlerExtension>(this)))
  {
    return CallbackReturn::ERROR;
  }

  // The command interface already caches the default, but the SDK starts at UNSPECIFIED.
  auto status = robot_ptr_->SetCycleTime(default_cycle_time);
  if (status.return_code != kuka::external::control::ReturnCode::OK)
  {
    RCLCPP_ERROR(logger_, "Initializing mxA RSI cycle time failed: %s", status.message);
    robot_ptr_.reset();
    return CallbackReturn::ERROR;
  }

  status = robot_ptr_->RegisterStatusResponseHandler(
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
        lk, std::chrono::milliseconds(1500), [this] { return init_report_.sequence_complete; }))
  {
    RCLCPP_ERROR(
      logger_,
      "Timed out waiting for compatible mxAutomation initialization from %s on client port %d; "
      "check connectivity and preceding errors",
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
    logger_,
    "Network setup successful - Controller: %s, mxA receive port: %d, mxA send port: %d, "
    "RSI listening on %s:%d",
    mxa_config.kli_ip_address.c_str(), mxa_config.mxa_client_port, mxa_config.mxa_client_send_port,
    mxa_config.client_ip.c_str(), mxa_config.client_port);

  return CallbackReturn::SUCCESS;
}

CallbackReturn KukaMxaRsiHardwareInterface::on_activate(const rclcpp_lifecycle::State & state)
{
  // Impedance must be applied before the robot is active; the controller locks
  // the values once RSI streaming starts.
  const auto control_mode =
    static_cast<kuka_drivers_core::ControlMode>(control_state_.hw_control_mode_command);
  RCLCPP_INFO(
    logger_, "mxA activation: control mode=%d, impedance enabled=%s",
    static_cast<int>(control_mode), impedance_control_enabled_ ? "true" : "false");
  if (control_mode == kuka_drivers_core::ControlMode::JOINT_IMPEDANCE_CONTROL)
  {
    if (external_axes_present_)
    {
      RCLCPP_ERROR(logger_, "Joint impedance cannot be activated when external axes are present");
      return CallbackReturn::ERROR;
    }

    if (!impedance_control_enabled_)
    {
      RCLCPP_ERROR(logger_, "Joint impedance requested, but impedance_control_enabled is false");
      return CallbackReturn::ERROR;
    }

    const auto invalid_value = [](double value)
    { return !std::isfinite(value) || value < 0.0 || value > std::numeric_limits<float>::max(); };
    const std::vector<double> stiffness_commands(
      stiffness_commands_.begin(), stiffness_commands_.end());
    const std::vector<double> damping_commands(damping_commands_.begin(), damping_commands_.end());
    for (std::size_t axis = 0; axis < kImpedanceDof; ++axis)
    {
      const auto stiffness = stiffness_commands[axis];
      const auto damping = damping_commands[axis];
      if (invalid_value(stiffness) || invalid_value(damping) || damping > 1.0)
      {
        RCLCPP_ERROR(
          logger_, "Invalid impedance command for %s: stiffness=%g, damping=%g",
          info_.joints[impedance_joint_indices_[axis]].name.c_str(), stiffness, damping);
        return CallbackReturn::ERROR;
      }
    }

    RCLCPP_INFO(
      logger_, "Sending impedance via mxA TechFunction 4 for %zu axes", stiffness_commands.size());
    for (std::size_t axis = 0; axis < stiffness_commands.size(); ++axis)
    {
      RCLCPP_INFO(
        logger_, "Impedance A%zu: stiffness=%g, damping=%g", axis + 1, stiffness_commands[axis],
        damping_commands[axis]);
    }

    auto status = robot_ptr_->SetImpedance(stiffness_commands, damping_commands);
    if (status.return_code != kuka::external::control::ReturnCode::OK)
    {
      RCLCPP_ERROR(logger_, "Setting impedance failed: %s", status.message);
      return CallbackReturn::ERROR;
    }
    RCLCPP_INFO(logger_, "Impedance parameters applied");
  }

  return KukaRSIHardwareInterfaceBase::extended_activation(state);
}

CallbackReturn KukaMxaRsiHardwareInterface::on_deactivate(const rclcpp_lifecycle::State & state)
{
  return KukaRSIHardwareInterfaceBase::extended_deactivation(state);
}

return_type KukaMxaRsiHardwareInterface::read(
  const rclcpp::Time & time, const rclcpp::Duration & duration)
{
  control_state_.status_manager.UpdateStateInterfaces();

  if (impedance_control_enabled_)
  {
    for (std::size_t axis = 0; axis < kImpedanceDof; ++axis)
    {
      commanded_position_states_[axis] =
        interface_data_.position_commands[impedance_joint_indices_[axis]];
    }
  }

  if (robot_ptr_)
  {
    const bool brake_test_requested = brake_test_request_ != 0.0;
    if (brake_test_requested && !previous_brake_test_request_)
    {
      const auto result = robot_ptr_->RequestBrakeTest();
      if (
        result.return_code != kuka::external::control::ReturnCode::OK &&
        result.return_code != kuka::external::control::ReturnCode::WARN)
      {
        RCLCPP_ERROR(logger_, "Brake-test request failed: %s", result.message);
      }
    }
    else if (!brake_test_requested && previous_brake_test_request_)
    {
      robot_ptr_->ResetBrakeTestStatus();
    }
    previous_brake_test_request_ = brake_test_requested;

    const auto brake_test_status = robot_ptr_->GetBrakeTestStatus();
    brake_test_state_ = static_cast<double>(brake_test_status.state);
    brake_test_error_code_ = static_cast<double>(brake_test_status.error_code);
  }

  return KukaRSIHardwareInterfaceBase::read(time, duration);
}

void KukaMxaRsiHardwareInterface::mxa_init(const InitializationData & init_data)
{
  std::lock_guard<std::mutex> lk{init_mtx_};
  if (init_data.GetTotalAxisCount() == 0)
  {
    RCLCPP_WARN(
      logger_,
      "Skipping robot model verification, as it is not supported for mxA versions below 4.0");
    init_report_ = {true, true, ""};
  }
  else
  {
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
