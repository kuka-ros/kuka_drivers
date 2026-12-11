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
using Clock = std::chrono::steady_clock;
using kuka::external::control::ReturnCode;
using kuka::external::control::kss::BrakeTestState;
using kuka_drivers_core::HardwareEvent;

const char * MotionInhibitor(const StatusInterfaces & status, bool require_drives)
{
  if (status.IsEmergencyStopActive())
  {
    return "emergency stop is active";
  }
  if (status.IsGuardStopActive())
  {
    return "guard stop is active";
  }
  if (!status.IsOperationModeExt())
  {
    return "controller is not in EXT";
  }
  if (require_drives && !status.DrivesPowered())
  {
    return "drives are not powered";
  }
  if (require_drives && !status.IsMotionPossible())
  {
    return "motion is not possible";
  }
  return nullptr;
}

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

  void OnDisconnected() override { hw_interface_->mxa_disconnected(); }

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

KukaMxaRsiHardwareInterface::~KukaMxaRsiHardwareInterface()
{
  robot_ptr_.reset();  // Join the SDK worker before destroying the callback targets.
}

CallbackReturn KukaMxaRsiHardwareInterface::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (KukaRSIHardwareInterfaceBase::on_init(params) != CallbackReturn::SUCCESS)
  {
    return CallbackReturn::ERROR;
  }

  RCLCPP_INFO(logger_, "Controller IP: %s", info_.hardware_parameters.at("controller_ip").c_str());

  auto it = info_.hardware_parameters.find("verify_robot_model");
  verify_robot_model_ = (it != info_.hardware_parameters.end() && it->second == "True");
  RCLCPP_INFO(
    logger_, "Robot model verification: %s", verify_robot_model_ ? "enabled" : "disabled");

  for (const auto & [name, timeout] :
       {std::pair{"configure_timeout_ms", &configure_timeout_},
        std::pair{"activate_timeout_ms", &activate_timeout_},
        std::pair{"read_timeout_ms", &read_timeout_}})
  {
    const auto parameter = info_.hardware_parameters.find(name);
    if (parameter == info_.hardware_parameters.end())
    {
      continue;
    }
    const auto & text = parameter->second;
    int value = 0;
    const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), value);
    if (error != std::errc{} || end != text.data() + text.size() || value <= 0)
    {
      RCLCPP_ERROR(logger_, "%s must be a positive integer in milliseconds", name);
      return CallbackReturn::ERROR;
    }
    *timeout = std::chrono::milliseconds(value);
  }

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
  }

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
    interface_prefix_ + hardware_interface::COMMAND_PREFIX, brake_test_request);
  return command_interfaces;
}

std::vector<hardware_interface::InterfaceDescription>
KukaMxaRsiHardwareInterface::export_unlisted_state_interface_descriptions()
{
  auto state_interfaces =
    KukaRSIHardwareInterfaceBase::export_unlisted_state_interface_descriptions();

  control_state_.status_manager.RegisterStateInterfaces(state_interfaces, interface_prefix_);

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
  const auto deadline = Clock::now() + configure_timeout_;
  robot_ptr_.reset();
  control_state_.status_manager.Reset();
  link_lost_ = false;
  motion_fault_ = false;
  stop_pending_ = false;
  set_server_event(HardwareEvent::HARDWARE_EVENT_UNSPECIFIED);
  {
    std::lock_guard<std::mutex> lk{init_mtx_};
    init_report_ = {};
  }

  // mxA server does not store control mode / cycle time, initialize with default
  constexpr auto default_cycle_time = RsiCycleTime::RSI_4MS;
  initialize_command_interfaces(
    kuka_drivers_core::ControlMode::JOINT_POSITION_CONTROL, default_cycle_time);
  // The new SDK instance has not received the default cycle time yet.
  control_state_.prev_cycle_time = RsiCycleTime::UNSPECIFIED;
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
        std::make_unique<MxaEventHandlerExtension>(this),
        std::make_unique<StatusUpdateHandler>(nullptr, &control_state_.status_manager)))
  {
    robot_ptr_.reset();
    return CallbackReturn::FAILURE;
  }

  // Wait for the response to arrive from the controller
  std::unique_lock<std::mutex> lk{init_mtx_};
  const bool initialized = init_cv_.wait_until(
    lk, deadline, [this] { return init_report_.sequence_complete || link_lost_; });
  const auto init_report = init_report_;
  lk.unlock();
  if (!initialized || link_lost_ || Clock::now() >= deadline)
  {
    RCLCPP_ERROR(
      logger_,
      "Timed out waiting for the mxAutomation server at %s; verify that it sends initialization "
      "data to client port %d",
      mxa_config.kli_ip_address.c_str(), mxa_config.mxa_client_port);
    robot_ptr_.reset();
    return CallbackReturn::FAILURE;
  }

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

CallbackReturn KukaMxaRsiHardwareInterface::on_activate(const rclcpp_lifecycle::State &)
{
  const auto deadline = Clock::now() + activate_timeout_;
  auto & status_manager = control_state_.status_manager;
  if (link_lost_)
  {
    RCLCPP_ERROR(logger_, "Cannot activate: mxAutomation link is lost");
    return CallbackReturn::ERROR;
  }
  const auto brake_test = robot_ptr_->GetBrakeTestStatus().state;
  if (
    brake_test == BrakeTestState::REQUESTED || brake_test == BrakeTestState::PREPARING ||
    brake_test == BrakeTestState::RUNNING)
  {
    RCLCPP_ERROR(logger_, "Cannot activate while a brake test is pending or running");
    return CallbackReturn::FAILURE;
  }
  if (stop_pending_ && !robot_ptr_->IsRsiProgramCancelled())
  {
    RCLCPP_ERROR(logger_, "Cannot activate: RSI cancellation is still pending");
    return CallbackReturn::FAILURE;
  }
  stop_pending_ = false;
  const auto status_deadline = std::min(deadline, Clock::now() + std::chrono::milliseconds(100));
  if (!status_manager.WaitForFreshStatus(status_deadline) || link_lost_)
  {
    RCLCPP_ERROR(logger_, "Cannot activate: no fresh mxAutomation status");
    return CallbackReturn::FAILURE;
  }
  if (const auto * cause = MotionInhibitor(status_manager.GetStatus(), false))
  {
    RCLCPP_ERROR(logger_, "Cannot activate: %s", cause);
    return CallbackReturn::FAILURE;
  }
  // Impedance must be applied before the robot is active; the controller locks
  // the values once RSI streaming starts.
  const auto control_mode = static_cast<kuka_drivers_core::ControlMode>(get_command(
    interface_prefix_ + hardware_interface::CONFIG_PREFIX + "/" +
    hardware_interface::CONTROL_MODE));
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
    std::vector<double> stiffness_commands;
    std::vector<double> damping_commands;
    stiffness_commands.reserve(kImpedanceDof);
    damping_commands.reserve(kImpedanceDof);
    for (const auto joint_index : impedance_joint_indices_)
    {
      const auto prefix = info_.joints[joint_index].name + "/";
      const auto stiffness = get_command(prefix + hardware_interface::HW_IF_STIFFNESS);
      const auto damping = get_command(prefix + hardware_interface::HW_IF_DAMPING);
      if (invalid_value(stiffness) || invalid_value(damping) || damping > 1.0)
      {
        RCLCPP_ERROR(
          logger_, "Invalid impedance command for %s: stiffness=%g, damping=%g",
          info_.joints[joint_index].name.c_str(), stiffness, damping);
        return CallbackReturn::ERROR;
      }
      stiffness_commands.push_back(stiffness);
      damping_commands.push_back(damping);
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

  if (link_lost_ || Clock::now() >= deadline)
  {
    RCLCPP_ERROR(logger_, "Cannot activate: mxAutomation link lost or activation timed out");
    return CallbackReturn::FAILURE;
  }
  if (const auto * cause = CheckActivationStatus(false))
  {
    RCLCPP_ERROR(logger_, "Cannot activate: %s", cause);
    return CallbackReturn::FAILURE;
  }
  ResetDiagnostics();
  runtime_state_.msg_received = false;
  const auto result = ActivateRsi(deadline);
  if (result != CallbackReturn::SUCCESS)
  {
    RequestMotionStop();
  }
  return result;
}

kuka::external::control::Status KukaMxaRsiHardwareInterface::PrepareRsiStart(
  Clock::time_point deadline)
{
  const auto prepare_status = robot_ptr_->PrepareRsiSession(deadline);
  if (prepare_status.return_code != ReturnCode::OK)
  {
    return prepare_status;
  }
  if (link_lost_)
  {
    return {ReturnCode::ERROR, "mxAutomation link was lost before the RSI start request"};
  }
  if (Clock::now() >= deadline)
  {
    return {ReturnCode::TIMEOUT, "timed out before the RSI start request"};
  }
  motion_fault_ = false;
  return prepare_status;
}

const char * KukaMxaRsiHardwareInterface::CheckActivationStatus(bool ready_to_reply)
{
  if (link_lost_)
  {
    return ready_to_reply ? "mxAutomation link was lost while starting RSI"
                          : "mxAutomation link was lost while powering the drives";
  }
  if (const auto * cause =
        MotionInhibitor(control_state_.status_manager.GetStatus(), ready_to_reply))
  {
    return cause;
  }
  if (ready_to_reply && motion_fault_)
  {
    return "mxAutomation reported a stop or error while starting RSI";
  }
  return nullptr;
}

CallbackReturn KukaMxaRsiHardwareInterface::on_deactivate(const rclcpp_lifecycle::State & state)
{
  if (motion_fault_ || link_lost_)
  {
    RequestMotionStop();
    return CallbackReturn::SUCCESS;
  }
  return KukaRSIHardwareInterfaceBase::extended_deactivation(state);
}

CallbackReturn KukaMxaRsiHardwareInterface::on_error(const rclcpp_lifecycle::State & state)
{
  if (robot_ptr_ && runtime_state_.is_active)
  {
    RequestMotionStop();
  }
  return on_cleanup(state);
}

return_type KukaMxaRsiHardwareInterface::read(
  const rclcpp::Time & time, const rclcpp::Duration & duration)
{
  if (link_lost_)
  {
    RCLCPP_ERROR(logger_, "mxAutomation link lost; configure the hardware again to reconnect");
    return return_type::ERROR;
  }
  if (!robot_ptr_)
  {
    return return_type::OK;
  }
  if (stop_pending_ && robot_ptr_->IsRsiProgramCancelled())
  {
    stop_pending_ = false;
  }
  if (impedance_control_enabled_)
  {
    for (const auto joint_index : impedance_joint_indices_)
    {
      const auto prefix = info_.joints[joint_index].name + "/";
      set_state(
        prefix + hardware_interface::HW_IF_COMMANDED_POSITION,
        get_command(prefix + hardware_interface::HW_IF_POSITION));
    }
  }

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

  CheckMotionStatus();
  return KukaRSIHardwareInterfaceBase::read(time, duration);
}

void KukaMxaRsiHardwareInterface::Read(const int64_t)
{
  if (!motion_fault_)
  {
    KukaRSIHardwareInterfaceBase::Read(read_timeout_.count());
  }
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

void KukaMxaRsiHardwareInterface::mxa_disconnected()
{
  std::lock_guard<std::mutex> lock{init_mtx_};
  link_lost_ = true;
  init_cv_.notify_one();
}

void KukaMxaRsiHardwareInterface::set_server_event(HardwareEvent event)
{
  if (event == HardwareEvent::ERROR || event == HardwareEvent::CONTROL_STOPPED)
  {
    motion_fault_ = true;
  }
  KukaRSIHardwareInterfaceBase::set_server_event(event);
}

void KukaMxaRsiHardwareInterface::CheckMotionStatus()
{
  const auto status = control_state_.status_manager.GetStatus();
  if (!runtime_state_.is_active && !status.IsEmergencyStopActive() && !status.IsGuardStopActive())
  {
    return;
  }
  if (const auto * cause = MotionInhibitor(status, runtime_state_.is_active);
      cause && !motion_fault_.exchange(true))
  {
    RCLCPP_ERROR(logger_, "Stopping RSI: %s", cause);
    KukaRSIHardwareInterfaceBase::set_server_event(HardwareEvent::ERROR);
  }
}

return_type KukaMxaRsiHardwareInterface::write(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  if (link_lost_ && runtime_state_.is_active)
  {
    return return_type::ERROR;
  }
  if (!runtime_state_.is_active)
  {
    return return_type::OK;
  }
  CheckMotionStatus();
  if (motion_fault_)
  {
    return return_type::DEACTIVATE;
  }
  if (WriteCycle())
  {
    return return_type::OK;
  }
  set_server_event(HardwareEvent::ERROR);
  return return_type::DEACTIVATE;
}

void KukaMxaRsiHardwareInterface::RequestMotionStop()
{
  runtime_state_.is_active = false;
  runtime_state_.msg_received = false;
  diagnostics_state_.interpolation_count_initialized = false;
  stop_pending_ = true;
  const auto cancel = robot_ptr_->RequestRsiProgramCancel();
  if (cancel.return_code != ReturnCode::OK)
  {
    RCLCPP_ERROR(logger_, "Could not request RSI cancellation: %s", cancel.message);
  }
  const auto drives = robot_ptr_->TurnOffDrives();
  if (drives.return_code != ReturnCode::OK)
  {
    RCLCPP_ERROR(logger_, "Could not request drives off: %s", drives.message);
  }
}

void KukaMxaRsiHardwareInterface::CreateRobotInstance(
  const kuka::external::control::kss::Configuration & config)
{
  robot_ptr_ = std::make_unique<kuka::external::control::kss::mxa::Robot>(config);
}

}  // namespace kuka_rsi_driver

PLUGINLIB_EXPORT_CLASS(
  kuka_rsi_driver::KukaMxaRsiHardwareInterface, hardware_interface::SystemInterface)
