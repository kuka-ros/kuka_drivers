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

#ifndef KUKA_KRMSGNET_BRIDGE__KRMSGNET_PARSER_HPP_
#define KUKA_KRMSGNET_BRIDGE__KRMSGNET_PARSER_HPP_

#include <memory>
#include <string>
#include <string_view>
#include <variant>

#include "kuka_driver_interfaces/msg/kr_msg_net_event.hpp"

namespace kuka_krmsgnet_bridge
{

using KRMsgNetEventPtr = std::unique_ptr<kuka_driver_interfaces::msg::KRMsgNetEvent>;
using ParseError = std::string;
using ParseResult = std::variant<KRMsgNetEventPtr, ParseError>;

class KRMsgNetParser
{
public:
  static ParseResult parse(std::string_view payload);
};

}  // namespace kuka_krmsgnet_bridge

#endif  // KUKA_KRMSGNET_BRIDGE__KRMSGNET_PARSER_HPP_
