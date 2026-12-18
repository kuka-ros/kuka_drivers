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

#ifndef KUKA_DRIVERS_CORE__INTERPOLATION_COUNT_TRACKER_HPP_
#define KUKA_DRIVERS_CORE__INTERPOLATION_COUNT_TRACKER_HPP_

#include <cstdint>
#include <optional>

#include "kuka_drivers_core/hardware_interface_utils.hpp"

namespace kuka_drivers_core
{

class InterpolationCountTracker
{
public:
  struct Update
  {
    uint32_t end;
    bool completed;
  };

  /// Wait for a new async update and remember the final count, even on timeout.
  template <typename GetCountFunc>
  Update wait_for_update(uint32_t start, GetCountFunc get_end)
  {
    uint32_t end = get_end();
    update_offset(start, end);
    const uint32_t expected = last_end_count_ == end ? end + 1U : start - *offset_;
    end = hardware_interface_utils::WaitForInterpolationCount(expected, end, true, get_end);
    last_end_count_ = end;
    return {end, end == expected};
  }

  /// Clear learned offset and count history.
  void reset();

private:
  void update_offset(uint32_t start_count, uint32_t end_count);

  std::optional<uint32_t> offset_;
  std::optional<uint32_t> last_end_count_;
};

}  // namespace kuka_drivers_core

#endif  // KUKA_DRIVERS_CORE__INTERPOLATION_COUNT_TRACKER_HPP_
