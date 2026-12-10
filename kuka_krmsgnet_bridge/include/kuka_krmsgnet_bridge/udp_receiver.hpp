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

#ifndef KUKA_KRMSGNET_BRIDGE__UDP_RECEIVER_HPP_
#define KUKA_KRMSGNET_BRIDGE__UDP_RECEIVER_HPP_

#include <atomic>
#include <cstdint>
#include <functional>
#include <string>
#include <string_view>
#include <thread>

#include "kuka/external-control-sdk/utils/os-core-udp-communication/subscriber.h"

namespace kuka_krmsgnet_bridge
{

class UdpReceiver
{
public:
  using Message = std::string_view;
  using PayloadHandler = std::function<void(const Message &)>;
  using ErrorHandler = std::function<void(const std::string &)>;

  explicit UdpReceiver(uint16_t port);
  ~UdpReceiver();

  UdpReceiver(const UdpReceiver &) = delete;
  UdpReceiver & operator=(const UdpReceiver &) = delete;

  void start(PayloadHandler payload_handler, ErrorHandler error_handler);
  void stop();

private:
  void receive_loop();

  os::core::udp::communication::Subscriber subscriber_;
  PayloadHandler payload_handler_;
  ErrorHandler error_handler_;
  std::atomic<bool> stop_requested_{false};
  std::thread receiver_thread_;
};

}  // namespace kuka_krmsgnet_bridge

#endif  // KUKA_KRMSGNET_BRIDGE__UDP_RECEIVER_HPP_
