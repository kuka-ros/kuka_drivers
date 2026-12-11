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

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>

#include "gtest/gtest.h"
#include "hardware_interface/hardware_component.hpp"
#include "kuka/external-control-sdk/utils/os-core-udp-communication/socket.h"
#include "kuka_drivers_core/hardware_interface_types.hpp"
#include "kuka_rsi_driver/hardware_interface_mxa_rsi.hpp"
#include "kuka_rsi_driver/hardware_interface_rsi_only.hpp"

namespace
{
using kuka::external::control::ReturnCode;
using kuka::external::control::Status;
using lifecycle_msgs::msg::State;
namespace kss = kuka::external::control::kss;

int GetEphemeralUdpPort()
{
  const int fd = socket(AF_INET, SOCK_DGRAM, 0);
  if (fd < 0)
  {
    return 0;
  }

  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  address.sin_port = 0;
  if (bind(fd, reinterpret_cast<sockaddr *>(&address), sizeof(address)) < 0)
  {
    close(fd);
    return 0;
  }

  socklen_t address_length = sizeof(address);
  if (getsockname(fd, reinterpret_cast<sockaddr *>(&address), &address_length) < 0)
  {
    close(fd);
    return 0;
  }

  const int port = ntohs(address.sin_port);
  close(fd);
  return port;
}

struct LinkState
{
  ReturnCode receive_result = ReturnCode::OK;
  ReturnCode send_result = ReturnCode::OK;
  ReturnCode start_result = ReturnCode::OK;
  ReturnCode turn_on_result = ReturnCode::OK;
  int receives = 0;
  int sends = 0;
  int stops = 0;
  int cancels = 0;
  int turn_ons = 0;
  int turn_offs = 0;
  int destroyed = 0;
  int client_port = 0;
  std::chrono::milliseconds last_receive_timeout{0};
  bool disconnect_during_receive = false;
  bool report_drives_powered_on = true;
  bool probe_queued_request_after_start = false;
  bool queued_request_received_at_start = false;
};

class FakeRobot : public kss::rsi::Robot
{
public:
  FakeRobot(const kss::Configuration & config, std::shared_ptr<LinkState> link)
  : Robot(config), link_(std::move(link))
  {
    status.Reset();
    status.control_mode_ = kuka::external::control::ControlMode::JOINT_POSITION_CONTROL;
    status.cycle_time_ = kss::CycleTime::RSI_4MS;
    status.operation_mode_ = kuka::external::control::OperationMode::EXT;
    status.drives_powered_ = true;
    status.motion_possible_ = true;
  }

  ~FakeRobot() override { ++link_->destroyed; }

  Status Setup() override
  {
    if (!endpoint_.Setup(config_.client_ip, config_.client_port))
    {
      return {ReturnCode::ERROR, "injected endpoint setup failure"};
    }
    if (extension)
    {
      extension->OnConnected(kss::InitializationData{});
    }
    return {ReturnCode::OK};
  }

  Status RegisterEventHandler(std::unique_ptr<kuka::external::control::EventHandler> &&) override
  {
    return {ReturnCode::OK};
  }

  Status RegisterEventHandlerExtension(
    std::unique_ptr<kss::IEventHandlerExtension> && handler) override
  {
    extension = std::move(handler);
    return {ReturnCode::OK};
  }

  Status RegisterStatusResponseHandler(
    std::unique_ptr<kss::IStatusUpdateHandler> && handler) override
  {
    status_handler = std::move(handler);
    status_handler->OnStatusUpdateReceived(status);
    return {ReturnCode::OK};
  }

  Status SetCycleTime(kss::CycleTime) override { return {ReturnCode::OK}; }
  Status StartControlling(kuka::external::control::ControlMode) override
  {
    if (link_->probe_queued_request_after_start)
    {
      link_->probe_queued_request_after_start = false;
      const auto request_active = endpoint_.IsRequestActive();
      const auto request_queued = endpoint_.ReceiveOrTimeout(std::chrono::milliseconds(1));
      link_->queued_request_received_at_start = request_active || request_queued;
    }
    return {link_->start_result, "injected start result"};
  }

  bool ReceivePendingRequest()
  {
    return endpoint_.ReceiveOrTimeout(std::chrono::milliseconds(100));
  }

  Status ReceiveMotionState(std::chrono::milliseconds timeout) override
  {
    ++link_->receives;
    link_->last_receive_timeout = timeout;
    if (link_->disconnect_during_receive)
    {
      extension->OnDisconnected();
    }
    return {link_->receive_result, "injected receive result"};
  }

  Status SendControlSignal() override
  {
    ++link_->sends;
    return {link_->send_result, "injected send result"};
  }

  Status StopControlling() override
  {
    ++link_->stops;
    return {ReturnCode::OK};
  }

  Status CancelRsiProgram() override
  {
    ++link_->cancels;
    return {ReturnCode::OK};
  }

  Status TurnOnDrives() override
  {
    ++link_->turn_ons;
    if (link_->turn_on_result == ReturnCode::ERROR)
    {
      return {link_->turn_on_result, "injected turn-on result"};
    }
    if (link_->report_drives_powered_on)
    {
      SetDrives(true);
    }
    return {link_->turn_on_result};
  }
  Status TurnOffDrives() override
  {
    ++link_->turn_offs;
    SetDrives(false);
    return {ReturnCode::OK};
  }

  std::unique_ptr<kss::IEventHandlerExtension> extension;
  std::unique_ptr<kss::IStatusUpdateHandler> status_handler;
  kss::StatusUpdate status;

private:
  Status SetDrives(bool powered)
  {
    status.drives_powered_ = powered;
    status_handler->OnStatusUpdateReceived(status);
    return {ReturnCode::OK};
  }

  std::shared_ptr<LinkState> link_;
};

class TestHardware : public kuka_rsi_driver::KukaMxaRsiHardwareInterface
{
public:
  std::shared_ptr<LinkState> link = std::make_shared<LinkState>();
  FakeRobot * robot = nullptr;

private:
  void CreateRobotInstance(const kss::Configuration & config) override
  {
    auto instance = std::make_unique<FakeRobot>(config, link);
    robot = instance.get();
    robot_ptr_ = std::move(instance);
  }
};

class TestRsiOnlyHardware : public kuka_rsi_driver::KukaRSIHardwareInterface
{
public:
  explicit TestRsiOnlyHardware(std::shared_ptr<LinkState> link) : link_(std::move(link)) {}

private:
  void CreateRobotInstance(const kss::Configuration & config) override
  {
    robot_ptr_ = std::make_unique<FakeRobot>(config, link_);
  }

  std::shared_ptr<LinkState> link_;
};

class LinkLifecycle : public testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override { InitializeHardware(); }

  void InitializeHardware(const std::string & read_timeout_ms = "")
  {
    auto impl = std::make_unique<TestHardware>();
    hardware = impl.get();
    link = hardware->link;
    link->client_port = GetEphemeralUdpPort();
    ASSERT_GT(link->client_port, 0);
    component = std::make_unique<hardware_interface::HardwareComponent>(std::move(impl));

    hardware_interface::HardwareComponentParams params{};
    params.clock = std::make_shared<rclcpp::Clock>();
    params.hardware_info.name = "test_robot";
    params.hardware_info.type = "system";
    params.hardware_info.is_async = false;
    params.hardware_info.rw_rate = 250;
    params.hardware_info.hardware_parameters = {
      {"controller_ip", "127.0.0.1"},
      {"client_ip", "127.0.0.1"},
      {"client_port", std::to_string(link->client_port)},
      {"mxa_client_port", "49153"}};
    if (!read_timeout_ms.empty())
    {
      params.hardware_info.hardware_parameters["read_timeout_ms"] = read_timeout_ms;
    }
    hardware_interface::ComponentInfo gpio;
    gpio.name = "gpio";
    gpio.type = "gpio";
    params.hardware_info.gpios.push_back(gpio);

    ASSERT_EQ(component->initialize(params).id(), State::PRIMARY_STATE_UNCONFIGURED);
    component->export_state_interfaces();
    component->export_command_interfaces();
    ASSERT_EQ(component->configure().id(), State::PRIMARY_STATE_INACTIVE);
  }

  void SetDrivesPowered(bool powered)
  {
    hardware->robot->status.drives_powered_ = powered;
    hardware->robot->status_handler->OnStatusUpdateReceived(hardware->robot->status);
  }

  return_type Read()
  {
    return component->read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.004));
  }
  return_type Write()
  {
    return component->write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.004));
  }

  TestHardware * hardware;
  std::shared_ptr<LinkState> link;
  std::unique_ptr<hardware_interface::HardwareComponent> component;
};

TEST_F(LinkLifecycle, RsiTimeoutDeactivatesAndKeepsMxaStatusLive)
{
  ASSERT_EQ(component->activate().id(), State::PRIMARY_STATE_ACTIVE);
  EXPECT_EQ(link->last_receive_timeout, std::chrono::seconds(5));
  const auto sends = link->sends;
  link->receive_result = ReturnCode::TIMEOUT;
  EXPECT_EQ(Read(), return_type::OK);
  EXPECT_EQ(link->last_receive_timeout, std::chrono::milliseconds(12));
  EXPECT_EQ(Write(), return_type::DEACTIVATE);
  EXPECT_EQ(component->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(link->sends, sends);
  EXPECT_EQ(link->stops, 0);
  EXPECT_EQ(link->destroyed, 0);

  const auto receives = link->receives;
  hardware->robot->status.emergency_stop_ = true;
  hardware->robot->status.guard_stop_ = true;
  hardware->robot->status_handler->OnStatusUpdateReceived(hardware->robot->status);
  const auto read_start = std::chrono::steady_clock::now();
  EXPECT_EQ(Read(), return_type::OK);
  EXPECT_GE(std::chrono::steady_clock::now() - read_start, std::chrono::milliseconds(1));
  EXPECT_EQ(hardware->get_state("test_robot/state/emergency_stop"), 1.0);
  EXPECT_EQ(hardware->get_state("test_robot/state/guard_stop"), 1.0);
  EXPECT_EQ(Write(), return_type::OK);
  EXPECT_EQ(link->receives, receives);
  EXPECT_EQ(link->sends, sends);

  hardware->robot->status.emergency_stop_ = false;
  hardware->robot->status.guard_stop_ = false;
  hardware->robot->status_handler->OnStatusUpdateReceived(hardware->robot->status);
  link->receive_result = ReturnCode::OK;
  ASSERT_EQ(component->activate().id(), State::PRIMARY_STATE_ACTIVE);
  EXPECT_EQ(Read(), return_type::OK);
  EXPECT_EQ(Write(), return_type::OK);
  EXPECT_GT(link->sends, sends);
}

TEST_F(LinkLifecycle, DefaultTimeoutFollowsCycleTime)
{
  hardware->initialize_command_interfaces(
    kuka_drivers_core::ControlMode::JOINT_POSITION_CONTROL, RsiCycleTime::RSI_12MS);
  ASSERT_EQ(component->activate().id(), State::PRIMARY_STATE_ACTIVE);
  EXPECT_EQ(Read(), return_type::OK);
  EXPECT_EQ(link->last_receive_timeout, std::chrono::milliseconds(36));

  ASSERT_EQ(component->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  hardware->initialize_command_interfaces(
    kuka_drivers_core::ControlMode::JOINT_POSITION_CONTROL, RsiCycleTime::RSI_4MS);
  ASSERT_EQ(component->activate().id(), State::PRIMARY_STATE_ACTIVE);
  EXPECT_EQ(Read(), return_type::OK);
  EXPECT_EQ(link->last_receive_timeout, std::chrono::milliseconds(12));
}

TEST_F(LinkLifecycle, RsiOnlyWaitsOneMinuteForFirstPacketButKeepsShortCyclicTimeout)
{
  hardware_interface::HardwareComponent rsi(std::make_unique<TestRsiOnlyHardware>(link));
  hardware_interface::HardwareComponentParams params{};
  params.clock = std::make_shared<rclcpp::Clock>();
  params.hardware_info = hardware->get_hardware_info();
  ASSERT_EQ(rsi.initialize(params).id(), State::PRIMARY_STATE_UNCONFIGURED);
  rsi.export_state_interfaces();
  rsi.export_command_interfaces();
  ASSERT_EQ(rsi.configure().id(), State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(rsi.activate().id(), State::PRIMARY_STATE_ACTIVE);
  EXPECT_EQ(link->last_receive_timeout, std::chrono::minutes(1));
  EXPECT_EQ(rsi.read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.004)), return_type::OK);
  EXPECT_EQ(link->last_receive_timeout, std::chrono::milliseconds(12));
}

TEST_F(LinkLifecycle, ExplicitTimeoutOverridesCycleDefaultButNotActivationWait)
{
  component.reset();
  InitializeHardware("25");
  ASSERT_EQ(component->activate().id(), State::PRIMARY_STATE_ACTIVE);
  EXPECT_EQ(link->last_receive_timeout, std::chrono::seconds(5));
  EXPECT_EQ(Read(), return_type::OK);
  EXPECT_EQ(link->last_receive_timeout, std::chrono::milliseconds(25));
}

TEST_F(LinkLifecycle, InvalidTimeoutIsRejectedDuringInitialization)
{
  hardware_interface::HardwareComponentInterfaceParams params;
  params.hardware_info = hardware->get_hardware_info();
  for (const auto * value : {"0", "-1", "", "abc", "12ms", "1.5", "2147483648"})
  {
    SCOPED_TRACE(value);
    params.hardware_info.hardware_parameters["read_timeout_ms"] = value;
    TestHardware invalid;
    EXPECT_EQ(invalid.on_init(params), CallbackReturn::ERROR);
  }
}

TEST_F(LinkLifecycle, RsiSendFailureDeactivatesWithoutFurtherSends)
{
  ASSERT_EQ(component->activate().id(), State::PRIMARY_STATE_ACTIVE);
  ASSERT_EQ(Read(), return_type::OK);
  link->send_result = ReturnCode::ERROR;
  EXPECT_EQ(Write(), return_type::DEACTIVATE);
  const auto sends = link->sends;
  EXPECT_EQ(Read(), return_type::OK);
  EXPECT_EQ(Write(), return_type::DEACTIVATE);
  EXPECT_EQ(component->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(link->sends, sends);
  EXPECT_EQ(link->stops, 0);
  EXPECT_EQ(link->destroyed, 0);
}

TEST_F(LinkLifecycle, InitialSendFailureDoesNotActivate)
{
  link->send_result = ReturnCode::ERROR;
  EXPECT_EQ(component->activate().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(link->destroyed, 0);
  EXPECT_GT(link->cancels, 0);
  EXPECT_EQ(link->turn_offs, 0);
}

TEST_F(LinkLifecycle, ActivationDrainsQueuedRsiRequestsBeforeStarting)
{
  os::core::udp::communication::Socket sender;
  ASSERT_GE(sender.Map(), 0);
  const uint8_t stale_packet = 'x';
  ASSERT_EQ(
    sender.SendTo(
      os::core::udp::communication::SocketAddress("127.0.0.1", link->client_port), &stale_packet,
      sizeof(stale_packet)),
    sizeof(stale_packet));
  ASSERT_EQ(
    sender.SendTo(
      os::core::udp::communication::SocketAddress("127.0.0.1", link->client_port), &stale_packet,
      sizeof(stale_packet)),
    sizeof(stale_packet));
  ASSERT_TRUE(hardware->robot->ReceivePendingRequest());
  link->probe_queued_request_after_start = true;

  EXPECT_EQ(component->activate().id(), State::PRIMARY_STATE_ACTIVE);
  EXPECT_FALSE(link->queued_request_received_at_start);
}

TEST_F(LinkLifecycle, ActivationStartFailureCancelsAndTurnsOffDrivesEnabledByActivation)
{
  SetDrivesPowered(false);
  link->start_result = ReturnCode::ERROR;

  EXPECT_EQ(component->activate().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(link->turn_ons, 1);
  EXPECT_GT(link->cancels, 0);
  EXPECT_EQ(link->turn_offs, 1);
  EXPECT_FALSE(hardware->robot->status.drives_powered_);
}

TEST_F(LinkLifecycle, ActivationReceiveTimeoutCancelsAndTurnsOffDrivesEnabledByActivation)
{
  SetDrivesPowered(false);
  link->receive_result = ReturnCode::TIMEOUT;

  EXPECT_EQ(component->activate().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_GT(link->cancels, 0);
  EXPECT_EQ(link->turn_offs, 1);
  EXPECT_FALSE(hardware->robot->status.drives_powered_);
}

TEST_F(LinkLifecycle, DrivePowerOnFailureRequestsDrivesOff)
{
  SetDrivesPowered(false);
  link->turn_on_result = ReturnCode::ERROR;

  EXPECT_EQ(component->activate().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(link->turn_ons, 1);
  EXPECT_EQ(link->cancels, 0);
  EXPECT_EQ(link->turn_offs, 1);
}

TEST_F(LinkLifecycle, DrivePowerOnTimeoutRequestsDrivesOff)
{
  SetDrivesPowered(false);
  link->report_drives_powered_on = false;

  EXPECT_EQ(component->activate().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(link->turn_ons, 1);
  EXPECT_EQ(link->turn_offs, 1);
  EXPECT_FALSE(hardware->robot->status.drives_powered_);
}

TEST_F(LinkLifecycle, MxaDisconnectWhileInactiveRequiresCleanupBeforeReconnect)
{
  hardware->robot->extension->OnDisconnected();
  hardware->robot->extension->OnConnected(kss::InitializationData{});
  EXPECT_EQ(Read(), return_type::OK);
  EXPECT_EQ(Write(), return_type::OK);
  EXPECT_EQ(
    hardware->get_state("test_robot/state/server_state"),
    static_cast<double>(kuka_drivers_core::HardwareEvent::MXA_DISCONNECTED));
  EXPECT_EQ(component->get_lifecycle_id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(link->destroyed, 0);
  EXPECT_EQ(component->activate().id(), State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(component->cleanup().id(), State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(link->destroyed, 1);
  ASSERT_EQ(component->configure().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(Read(), return_type::OK);
  EXPECT_EQ(component->activate().id(), State::PRIMARY_STATE_ACTIVE);
}

TEST_F(LinkLifecycle, MxaDisconnectBeforeWriteRequestsDeactivationWithoutSending)
{
  ASSERT_EQ(component->activate().id(), State::PRIMARY_STATE_ACTIVE);
  ASSERT_EQ(Read(), return_type::OK);
  const auto sends = link->sends;
  hardware->robot->extension->OnDisconnected();
  EXPECT_EQ(Write(), return_type::DEACTIVATE);
  EXPECT_EQ(component->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(link->sends, sends);
  EXPECT_EQ(link->destroyed, 0);
  EXPECT_EQ(Read(), return_type::OK);
  EXPECT_EQ(
    hardware->get_state("test_robot/state/server_state"),
    static_cast<double>(kuka_drivers_core::HardwareEvent::MXA_DISCONNECTED));
  EXPECT_EQ(component->cleanup().id(), State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(link->destroyed, 1);
}

TEST_F(LinkLifecycle, MxaDisconnectAfterRsiTimeoutExportsDisconnectEvent)
{
  ASSERT_EQ(component->activate().id(), State::PRIMARY_STATE_ACTIVE);
  link->receive_result = ReturnCode::TIMEOUT;
  ASSERT_EQ(Read(), return_type::OK);
  const auto error_event = static_cast<double>(kuka_drivers_core::HardwareEvent::ERROR);
  ASSERT_NE(hardware->get_state("test_robot/state/server_state"), error_event);
  const auto receives = link->receives;
  const auto sends = link->sends;

  hardware->robot->extension->OnDisconnected();
  EXPECT_EQ(Read(), return_type::OK);
  EXPECT_EQ(
    hardware->get_state("test_robot/state/server_state"),
    static_cast<double>(kuka_drivers_core::HardwareEvent::MXA_DISCONNECTED));
  EXPECT_EQ(Write(), return_type::DEACTIVATE);
  EXPECT_EQ(component->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(link->receives, receives);
  EXPECT_EQ(link->sends, sends);
  EXPECT_EQ(component->cleanup().id(), State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(link->destroyed, 1);
}

TEST_F(LinkLifecycle, MxaDisconnectDuringRsiTimeoutTakesPriority)
{
  ASSERT_EQ(component->activate().id(), State::PRIMARY_STATE_ACTIVE);
  link->receive_result = ReturnCode::TIMEOUT;
  link->disconnect_during_receive = true;
  EXPECT_EQ(Read(), return_type::OK);
  EXPECT_EQ(Write(), return_type::DEACTIVATE);
  EXPECT_EQ(component->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(Read(), return_type::OK);
  EXPECT_EQ(
    hardware->get_state("test_robot/state/server_state"),
    static_cast<double>(kuka_drivers_core::HardwareEvent::MXA_DISCONNECTED));
  EXPECT_EQ(component->cleanup().id(), State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(link->destroyed, 1);
}
}  // namespace
