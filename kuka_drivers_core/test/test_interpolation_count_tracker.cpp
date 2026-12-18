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

#include <limits>

#include "kuka_drivers_core/interpolation_count_tracker.hpp"

namespace
{
using kuka_drivers_core::InterpolationCountTracker;

TEST(InterpolationCountTracker, WaitsForPendingUpdateWithOffset)
{
  InterpolationCountTracker tracker;
  ASSERT_TRUE(tracker.wait_for_update(10, []() { return 8U; }).completed);

  uint32_t end = 8;
  const auto update = tracker.wait_for_update(11, [&end]() { return end++; });
  EXPECT_TRUE(update.completed);
  EXPECT_EQ(update.end, 9U);
}

TEST(InterpolationCountTracker, RejectsRepeatedWriteWhenNeitherCounterAdvances)
{
  InterpolationCountTracker tracker;
  const auto read_end = []() { return 0U; };
  ASSERT_TRUE(tracker.wait_for_update(0, read_end).completed);
  EXPECT_FALSE(tracker.wait_for_update(0, read_end).completed);
}

TEST(InterpolationCountTracker, RemembersFinalCountAfterRetry)
{
  InterpolationCountTracker tracker;
  ASSERT_TRUE(tracker.wait_for_update(10, []() { return 8U; }).completed);
  uint32_t end = 8;
  ASSERT_TRUE(tracker.wait_for_update(11, [&end]() { return end++; }).completed);
  EXPECT_FALSE(tracker.wait_for_update(11, []() { return 9U; }).completed);
}

TEST(InterpolationCountTracker, WaitsForPendingUpdateEvenWhenEndHasAdvanced)
{
  InterpolationCountTracker tracker;
  ASSERT_TRUE(tracker.wait_for_update(10, []() { return 8U; }).completed);

  uint32_t end = 9;
  const auto update = tracker.wait_for_update(12, [&end]() { return end++; });
  EXPECT_TRUE(update.completed);
  EXPECT_EQ(update.end, 10U);
}

TEST(InterpolationCountTracker, DistinguishesPendingAndCompletedUpdates)
{
  InterpolationCountTracker tracker;

  ASSERT_TRUE(tracker.wait_for_update(1, []() { return 0U; }).completed);
  ASSERT_TRUE(tracker.wait_for_update(1, []() { return 1U; }).completed);

  const auto pending = tracker.wait_for_update(2, []() { return 1U; });
  EXPECT_FALSE(pending.completed);
  EXPECT_EQ(pending.end, 1U);
  EXPECT_TRUE(tracker.wait_for_update(2, []() { return 2U; }).completed);
}

TEST(InterpolationCountTracker, RecoversFromCounterDiscontinuity)
{
  InterpolationCountTracker tracker;

  ASSERT_TRUE(tracker.wait_for_update(10, []() { return 8U; }).completed);

  EXPECT_TRUE(tracker.wait_for_update(30, []() { return 8U; }).completed);
  EXPECT_TRUE(tracker.wait_for_update(31, []() { return 9U; }).completed);
}

TEST(InterpolationCountTracker, ResetClearsOffsetAndWriteHistory)
{
  InterpolationCountTracker tracker;

  ASSERT_TRUE(tracker.wait_for_update(10, []() { return 8U; }).completed);
  tracker.reset();

  EXPECT_TRUE(tracker.wait_for_update(11, []() { return 8U; }).completed);
}

TEST(InterpolationCountTracker, ExpectsNextCountAfterWrite)
{
  InterpolationCountTracker tracker;

  ASSERT_TRUE(tracker.wait_for_update(10, []() { return 8U; }).completed);
  uint32_t end = 8;
  const auto update = tracker.wait_for_update(10, [&end]() { return end++; });
  EXPECT_TRUE(update.completed);
  EXPECT_EQ(update.end, 9U);
}

TEST(InterpolationCountTracker, PreservesSequenceAcrossCounterWraparound)
{
  InterpolationCountTracker tracker;
  constexpr uint32_t max_count = std::numeric_limits<uint32_t>::max();

  uint32_t end = max_count - 3;
  for (uint32_t start = max_count - 1; start != 2U; ++start, ++end)
  {
    const auto update = tracker.wait_for_update(start, [&end]() { return end; });
    ASSERT_TRUE(update.completed);
  }

  end = max_count;
  const auto update = tracker.wait_for_update(2, [&end]() { return end++; });
  EXPECT_TRUE(update.completed);
  EXPECT_EQ(update.end, 0U);
}

}  // namespace
