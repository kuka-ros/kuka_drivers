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

#ifndef KUKA_RSI_DRIVER__INTERPOLATION_COUNT_TRACKER_HPP_
#define KUKA_RSI_DRIVER__INTERPOLATION_COUNT_TRACKER_HPP_

#include <cstdint>

#include "kuka_rsi_driver/visibility_control.h"

namespace kuka_rsi_driver
{

class KUKA_RSI_DRIVER_PUBLIC InterpolationCountTracker
{
public:
  /// Process a start/end counter sample and report whether the update is complete.
  bool process_counts(uint32_t start_count, uint32_t end_count);

  /// Return the end count expected before the next write.
  uint32_t expected_end_count(uint32_t start_count, uint32_t end_count) const;

  /// Report whether the current end count was already written.
  bool requires_new_update(uint32_t end_count) const;

  /// Record the end count used by the completed hardware write.
  void mark_written(uint32_t end_count);

  /// Clear learned offset and write history.
  void reset();

private:
  uint32_t offset_ = 0;
  uint32_t last_written_end_count_ = 0;
  bool has_offset_ = false;
  bool has_last_written_end_count_ = false;
};

}  // namespace kuka_rsi_driver

#endif  // KUKA_RSI_DRIVER__INTERPOLATION_COUNT_TRACKER_HPP_
