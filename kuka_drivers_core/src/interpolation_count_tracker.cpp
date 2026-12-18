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

#include "kuka_drivers_core/interpolation_count_tracker.hpp"

namespace kuka_drivers_core
{

void InterpolationCountTracker::update_offset(uint32_t start_count, uint32_t end_count)
{
  // Unsigned subtraction preserves the relationship across uint32_t wraparound.
  const uint32_t difference = start_count - end_count;

  // A one-cycle lead means the update is still pending, not a change in offset.
  if (!offset_ || (difference != *offset_ && difference != *offset_ + 1U))
  {
    offset_ = difference;
    last_end_count_.reset();
  }
}

void InterpolationCountTracker::reset()
{
  offset_.reset();
  last_end_count_.reset();
}

}  // namespace kuka_drivers_core
