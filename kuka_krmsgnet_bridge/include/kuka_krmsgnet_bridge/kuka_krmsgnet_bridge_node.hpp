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

#ifndef KUKA_KRMSGNET_BRIDGE__KUKA_KRMSGNET_BRIDGE_NODE_HPP_
#define KUKA_KRMSGNET_BRIDGE__KUKA_KRMSGNET_BRIDGE_NODE_HPP_

#include <optional>
#include <string>
#include <vector>

#include "kuka_driver_interfaces/msg/kr_msg_net_event.hpp"
#include "rclcpp/rclcpp.hpp"

#include "kuka_krmsgnet_bridge/krmsgnet_parser.hpp"
#include "kuka_krmsgnet_bridge/udp_receiver.hpp"

namespace kuka_krmsgnet_bridge
{

class KRMsgNetBridgeNode : public rclcpp::Node
{
public:
  explicit KRMsgNetBridgeNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~KRMsgNetBridgeNode() override;

private:
  void handle_payload(const UdpReceiver::Message & payload);
  void handle_receive_error(const std::string & error);

  rclcpp::Publisher<kuka_driver_interfaces::msg::KRMsgNetEvent>::SharedPtr publisher_;
  std::vector<int64_t> message_number_filter_;
  std::optional<UdpReceiver> receiver_;
};

}  // namespace kuka_krmsgnet_bridge

#endif  // KUKA_KRMSGNET_BRIDGE__KUKA_KRMSGNET_BRIDGE_NODE_HPP_
