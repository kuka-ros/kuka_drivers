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

#include "kuka_krmsgnet_bridge/kuka_krmsgnet_bridge_node.hpp"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <utility>

#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp_components/register_node_macro.hpp"

namespace kuka_krmsgnet_bridge
{

KRMsgNetBridgeNode::KRMsgNetBridgeNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("kuka_krmsgnet_bridge", options)
{
  rcl_interfaces::msg::ParameterDescriptor port_descriptor;
  port_descriptor.read_only = true;
  const auto port = declare_parameter<int64_t>("port", 65000, port_descriptor);
  rcl_interfaces::msg::ParameterDescriptor filter_descriptor;
  filter_descriptor.read_only = true;
  message_number_filter_ = declare_parameter<std::vector<int64_t>>(
    "message_number_filter", {414, 5001}, filter_descriptor);

  if (port < 1 || port > std::numeric_limits<uint16_t>::max())
  {
    throw std::invalid_argument("port must be between 1 and 65535");
  }
  const auto port_u16 = static_cast<uint16_t>(port);
  publisher_ = create_publisher<kuka_driver_interfaces::msg::KRMsgNetEvent>(
    "~/events", rclcpp::QoS(rclcpp::KeepLast(100)).reliable().durability_volatile());
  receiver_.emplace(port_u16);

  receiver_->start(
    [this](const UdpReceiver::Message & payload) { handle_payload(payload); },
    [this](const std::string & error) { handle_receive_error(error); });

  RCLCPP_INFO(get_logger(), "KRMsgNet UDP bridge listening on port %ld", port);
}

KRMsgNetBridgeNode::~KRMsgNetBridgeNode() { receiver_.reset(); }

void KRMsgNetBridgeNode::handle_payload(const UdpReceiver::Message & payload)
{
  auto result = KRMsgNetParser::parse(payload);
  if (std::holds_alternative<ParseError>(result))
  {
    const auto & error = std::get<ParseError>(result);
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 1000, "Dropped invalid KRMsgNet payload: %s", error.c_str());
    return;
  }

  auto & msgPtr = std::get<KRMsgNetEventPtr>(result);

  if (
    std::find(
      message_number_filter_.begin(), message_number_filter_.end(), msgPtr->message_number) !=
    message_number_filter_.end())
  {
    RCLCPP_DEBUG(
      get_logger(), "Filtered KRMsgNet message %d from %s (event type %u)", msgPtr->message_number,
      msgPtr->controller_hostname.c_str(), static_cast<unsigned int>(msgPtr->event_type));
    return;
  }

  publisher_->publish(std::move(msgPtr));
}

void KRMsgNetBridgeNode::handle_receive_error(const std::string & error)
{
  RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "%s", error.c_str());
}

}  // namespace kuka_krmsgnet_bridge

RCLCPP_COMPONENTS_REGISTER_NODE(kuka_krmsgnet_bridge::KRMsgNetBridgeNode)
