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

#include <gtest/gtest.h>

#include <string>
#include <variant>

#include "kuka_krmsgnet_bridge/krmsgnet_parser.hpp"

namespace
{

using kuka_driver_interfaces::msg::KRMsgNetEvent;
using kuka_krmsgnet_bridge::KRMsgNetEventPtr;
using kuka_krmsgnet_bridge::KRMsgNetParser;
using kuka_krmsgnet_bridge::ParseError;

TEST(KRMsgNetParserTest, ParsesCapturedLifesignPacket)
{
  const auto result = KRMsgNetParser::parse(
    "KRMSGNET; \"Controller-1\"; 11/19/2026 09:13:09; KRMSGNET; Lifesign; 6; EVENT; Add");

  ASSERT_TRUE(std::holds_alternative<KRMsgNetEventPtr>(result)) << std::get<ParseError>(result);
  const auto & msgPtr = std::get<KRMsgNetEventPtr>(result);
  ASSERT_NE(msgPtr, nullptr);
  EXPECT_EQ(msgPtr->controller_hostname, "KRMSGNET");
  EXPECT_EQ(msgPtr->robot_name, "Controller-1");
  EXPECT_EQ(msgPtr->module_name, "KRMSGNET");
  EXPECT_EQ(msgPtr->message_text, "Lifesign");
  EXPECT_EQ(msgPtr->message_number, 6);
  EXPECT_EQ(msgPtr->message_type, KRMsgNetEvent::MESSAGE_TYPE_EVENT);
  EXPECT_EQ(msgPtr->event_type, KRMsgNetEvent::EVENT_ADD);
  EXPECT_EQ(msgPtr->source_stamp.sec, 1795079589);
  EXPECT_EQ(msgPtr->source_stamp.nanosec, 0U);
}

TEST(KRMsgNetParserTest, ParsesDelimiterInsideLocalizedMessage)
{
  const auto result = KRMsgNetParser::parse(
    "host; robot; 01/01/2026 00:00:00; module; first; second message; 42; STATE; Remove");

  ASSERT_TRUE(std::holds_alternative<KRMsgNetEventPtr>(result)) << std::get<ParseError>(result);
  const auto & msgPtr = std::get<KRMsgNetEventPtr>(result);
  ASSERT_NE(msgPtr, nullptr);
  EXPECT_EQ(msgPtr->message_text, "first; second message");
  EXPECT_EQ(msgPtr->message_number, 42);
  EXPECT_EQ(msgPtr->event_type, KRMsgNetEvent::EVENT_REMOVE);
}

TEST(KRMsgNetParserTest, TrimsNulTerminatedPacket)
{
  std::string payload = "host; robot; 01/01/2026 00:00:00; module; text; 1; INFO; GetAllMessages";
  payload.push_back('\0');
  payload += "ignored";
  const auto result = KRMsgNetParser::parse(payload);

  ASSERT_TRUE(std::holds_alternative<KRMsgNetEventPtr>(result)) << std::get<ParseError>(result);
  const auto & msgPtr = std::get<KRMsgNetEventPtr>(result);
  ASSERT_NE(msgPtr, nullptr);
  EXPECT_EQ(msgPtr->event_type, KRMsgNetEvent::EVENT_GET_ALL);
}

TEST(KRMsgNetParserTest, RejectsMalformedValues)
{
  EXPECT_TRUE(std::holds_alternative<ParseError>(
    KRMsgNetParser::parse("host; robot; 01/01/2026 00:00:00; module; text; -1; EVENT; Add")));
  EXPECT_TRUE(std::holds_alternative<ParseError>(KRMsgNetParser::parse(
    "host; robot; 01/01/2026 00:00:00; module; text; 2147483648; EVENT; Add")));
  EXPECT_TRUE(std::holds_alternative<ParseError>(
    KRMsgNetParser::parse("host; robot; 01/01/2026 00:00:00; module; text; 1; EVENT; Unknown")));
}

TEST(KRMsgNetParserTest, RejectsMalformedPayloads)
{
  EXPECT_TRUE(std::holds_alternative<ParseError>(KRMsgNetParser::parse("host; robot; time")));
}

TEST(KRMsgNetParserTest, AllowsEmptyTextFields)
{
  const auto result = KRMsgNetParser::parse("; ; 01/01/2026 00:00:00; ; ; 1; EVENT; Add");

  ASSERT_TRUE(std::holds_alternative<KRMsgNetEventPtr>(result));
  const auto & msgPtr = std::get<KRMsgNetEventPtr>(result);
  ASSERT_NE(msgPtr, nullptr);
  EXPECT_TRUE(msgPtr->controller_hostname.empty());
  EXPECT_TRUE(msgPtr->robot_name.empty());
  EXPECT_TRUE(msgPtr->module_name.empty());
  EXPECT_TRUE(msgPtr->message_text.empty());
  EXPECT_EQ(msgPtr->source_stamp.sec, 1767225600);
}

TEST(KRMsgNetParserTest, RemovesWrappingDoubleQuotesFromAllFields)
{
  const auto result = KRMsgNetParser::parse(
    "\"host\"; \"robot\"; \"01/01/2026 00:00:00\"; \"module\"; "
    "\"message's text\"; \"1\"; \"EVENT\"; \"Add\"");

  ASSERT_TRUE(std::holds_alternative<KRMsgNetEventPtr>(result));
  const auto & msgPtr = std::get<KRMsgNetEventPtr>(result);
  ASSERT_NE(msgPtr, nullptr);
  EXPECT_EQ(msgPtr->controller_hostname, "host");
  EXPECT_EQ(msgPtr->robot_name, "robot");
  EXPECT_EQ(msgPtr->module_name, "module");
  EXPECT_EQ(msgPtr->message_text, "message's text");
  EXPECT_EQ(msgPtr->message_number, 1);
  EXPECT_EQ(msgPtr->message_type, KRMsgNetEvent::MESSAGE_TYPE_EVENT);
  EXPECT_EQ(msgPtr->event_type, KRMsgNetEvent::EVENT_ADD);
}

TEST(KRMsgNetParserTest, ParsesUtcTimesAcrossLeapDay)
{
  const auto result =
    KRMsgNetParser::parse("host; robot; 02/29/2024 23:59:59; module; text; 1; EVENT; Add");

  ASSERT_TRUE(std::holds_alternative<KRMsgNetEventPtr>(result)) << std::get<ParseError>(result);
  const auto & msgPtr = std::get<KRMsgNetEventPtr>(result);
  ASSERT_NE(msgPtr, nullptr);
  EXPECT_EQ(msgPtr->source_stamp.sec, 1709251199);
}

TEST(KRMsgNetParserTest, RejectsMalformedSourceTime)
{
  const auto result =
    KRMsgNetParser::parse("host; robot; 02/xx/2023 12:00:00; module; text; 1; EVENT; Add");

  EXPECT_TRUE(std::holds_alternative<ParseError>(result));
}

}  // namespace
