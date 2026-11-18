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

#include "kuka_rsi_driver/interpolation_count_tracker.hpp"

namespace
{

TEST(InterpolationCountTracker, EstablishesOffsetBeforeReportingCompletion)
{
  kuka_rsi_driver::InterpolationCountTracker tracker;

  EXPECT_FALSE(tracker.process_counts(10, 8));
  EXPECT_TRUE(tracker.process_counts(10, 8));
  EXPECT_EQ(tracker.expected_end_count(10, 8), 8U);
}

TEST(InterpolationCountTracker, DetectsCompletionBoundary)
{
  kuka_rsi_driver::InterpolationCountTracker tracker;

  EXPECT_FALSE(tracker.process_counts(10, 8));
  EXPECT_FALSE(tracker.process_counts(11, 8));
  EXPECT_TRUE(tracker.process_counts(11, 9));
}

TEST(InterpolationCountTracker, DistinguishesPendingAndCompletedUpdates)
{
  kuka_rsi_driver::InterpolationCountTracker tracker;

  ASSERT_FALSE(tracker.process_counts(1, 0));
  ASSERT_TRUE(tracker.process_counts(1, 1));
  tracker.mark_written(1);

  EXPECT_FALSE(tracker.process_counts(2, 1));
  EXPECT_TRUE(tracker.process_counts(2, 2));
}

TEST(InterpolationCountTracker, RecoversFromCounterDiscontinuity)
{
  kuka_rsi_driver::InterpolationCountTracker tracker;

  ASSERT_FALSE(tracker.process_counts(10, 8));
  ASSERT_TRUE(tracker.process_counts(10, 8));
  tracker.mark_written(8);

  EXPECT_FALSE(tracker.process_counts(30, 25));
  EXPECT_TRUE(tracker.process_counts(30, 25));
  EXPECT_FALSE(tracker.requires_new_update(8));
}

TEST(InterpolationCountTracker, ResetClearsOffsetAndWriteHistory)
{
  kuka_rsi_driver::InterpolationCountTracker tracker;

  ASSERT_FALSE(tracker.process_counts(10, 8));
  ASSERT_TRUE(tracker.process_counts(10, 8));
  tracker.mark_written(8);
  tracker.reset();

  EXPECT_FALSE(tracker.process_counts(11, 8));
  EXPECT_FALSE(tracker.requires_new_update(8));
}

TEST(InterpolationCountTracker, ExpectsNextCountAfterWrite)
{
  kuka_rsi_driver::InterpolationCountTracker tracker;

  tracker.mark_written(8);

  EXPECT_TRUE(tracker.requires_new_update(8));
  EXPECT_EQ(tracker.expected_end_count(10, 8), 9U);
}

TEST(InterpolationCountTracker, PreservesSequenceAcrossCounterWraparound)
{
  kuka_rsi_driver::InterpolationCountTracker tracker;
  constexpr uint32_t max_count = std::numeric_limits<uint32_t>::max();

  ASSERT_FALSE(tracker.process_counts(max_count - 1, max_count - 3));
  ASSERT_TRUE(tracker.process_counts(max_count - 1, max_count - 3));
  tracker.mark_written(max_count - 3);

  EXPECT_TRUE(tracker.process_counts(max_count, max_count - 2));
  tracker.mark_written(max_count - 2);

  EXPECT_TRUE(tracker.process_counts(0, max_count - 1));
  tracker.mark_written(max_count - 1);

  EXPECT_TRUE(tracker.process_counts(1, max_count));
  tracker.mark_written(max_count);

  EXPECT_TRUE(tracker.process_counts(2, 0));
}

}  // namespace
