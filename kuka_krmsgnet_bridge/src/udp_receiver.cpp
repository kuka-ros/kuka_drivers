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

#include "kuka_krmsgnet_bridge/udp_receiver.hpp"

#include <chrono>
#include <cstdint>
#include <stdexcept>
#include <utility>

namespace kuka_krmsgnet_bridge
{

UdpReceiver::UdpReceiver(uint16_t port)
: subscriber_(
    os::core::udp::communication::SocketAddress(static_cast<int>(port)),
    os::core::udp::communication::SocketAddress(), false)
{
  const auto result = subscriber_.Setup();
  if (result != os::core::udp::communication::Subscriber::ErrorCode::kSuccess)
  {
    throw std::runtime_error("failed to set up UDP receiver on port " + std::to_string(port));
  }
}

UdpReceiver::~UdpReceiver() { stop(); }

void UdpReceiver::start(PayloadHandler payload_handler, ErrorHandler error_handler)
{
  if (receiver_thread_.joinable())
  {
    throw std::logic_error("UDP receiver is already running");
  }
  payload_handler_ = std::move(payload_handler);
  error_handler_ = std::move(error_handler);
  if (!payload_handler_)
  {
    throw std::invalid_argument("UDP payload handler must not be empty");
  }
  if (!error_handler_)
  {
    throw std::invalid_argument("UDP error handler must not be empty");
  }
  stop_requested_.store(false);
  receiver_thread_ = std::thread(&UdpReceiver::receive_loop, this);
}

void UdpReceiver::stop()
{
  stop_requested_.store(true);
  if (receiver_thread_.joinable())
  {
    receiver_thread_.join();
  }
}

void UdpReceiver::receive_loop()
{
  while (!stop_requested_.load())
  {
    const auto result = subscriber_.WaitForAndReceive(std::chrono::milliseconds(100));

    if (stop_requested_.load())
    {
      break;
    }

    if (result == os::core::udp::communication::Subscriber::ErrorCode::kTimeout)
    {
      continue;
    }
    if (result != os::core::udp::communication::Subscriber::ErrorCode::kSuccess)
    {
      error_handler_("UDP receive failed");
      continue;
    }

    const auto message = subscriber_.GetMessage();
    payload_handler_(
      std::string_view(reinterpret_cast<const char *>(message.first), message.second));
  }
}

}  // namespace kuka_krmsgnet_bridge
