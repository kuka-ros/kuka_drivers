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

#include "kuka_rsi_driver/interpolation_count_tracker.hpp"

namespace kuka_rsi_driver
{

bool InterpolationCountTracker::process_counts(
  uint32_t start_count, uint32_t end_count)
{
  // Unsigned subtraction preserves the relationship across uint32_t wraparound.
  const uint32_t difference = start_count - end_count;

  if (!has_offset_)
  {
    offset_ = difference;
    has_offset_ = true;
    return false;
  }

  if (difference == offset_)
  {
    return true;
  }

  if (!has_last_written_end_count_)
  {
    const bool completed = difference == offset_ - 1U;
    offset_ = difference;
    return completed;
  }

  if (difference != offset_ + 1U)
  {
    // A discontinuity invalidates
    offset_ = difference;
    has_last_written_end_count_ = false;
  }
  return false;
}

uint32_t InterpolationCountTracker::expected_end_count(
  uint32_t start_count, uint32_t end_count) const
{
  if (requires_new_update(end_count))
  {
    return end_count + 1U;
  }
  if (has_offset_)
  {
    return start_count - offset_;
  }
  return end_count + 1U;
}

bool InterpolationCountTracker::requires_new_update(uint32_t end_count) const
{
  return has_last_written_end_count_ && end_count == last_written_end_count_;
}

void InterpolationCountTracker::mark_written(uint32_t end_count)
{
  last_written_end_count_ = end_count;
  has_last_written_end_count_ = true;
}

void InterpolationCountTracker::reset()
{
  has_offset_ = false;
  has_last_written_end_count_ = false;
}

}  // namespace kuka_rsi_driver
