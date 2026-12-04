// Copyright (c) 2026, swh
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

#include "moon_jtac_controller/types/cycle_clock.hpp"

#include <cmath>

namespace moon_jtac_controller
{
CycleClockResult advance_cycle_clock(
  const CycleClockInput & input, double min_period, double max_period,
  CycleClockState & state)
{
  CycleClockResult result;
  result.clock.dt_seconds = input.dt_seconds;
  result.clock.cycle_index = state.cycle_index;
  result.clock.scheduled_now_ns = input.scheduled_now_ns;
  result.clock.scheduled_start_ns = input.scheduled_start_ns;
  result.clock.scheduled_start_present = input.scheduled_start_present;
  result.clock.monotonic_receive_ns = input.monotonic_receive_ns;

  if (!std::isfinite(input.dt_seconds) || input.dt_seconds <= 0.0)
  {
    result.status = CycleClockStatus::InvalidPeriod;
    return result;
  }
  if (min_period > 0.0 && input.dt_seconds < min_period)
  {
    result.status = CycleClockStatus::PeriodBelowMinimum;
    return result;
  }
  if (max_period > 0.0 && input.dt_seconds > max_period)
  {
    result.status = CycleClockStatus::PeriodAboveMaximum;
    return result;
  }
  if (state.initialized)
  {
    if (input.scheduled_now_ns < state.last_scheduled_ns)
    {
      result.status = CycleClockStatus::ClockRolledBack;
      return result;
    }
    if (input.scheduled_now_ns == state.last_scheduled_ns)
    {
      result.status = CycleClockStatus::ClockNotAdvanced;
      return result;
    }
  }

  state.initialized = true;
  state.last_scheduled_ns = input.scheduled_now_ns;
  ++state.cycle_index;
  result.clock.cycle_index = state.cycle_index;
  result.status = CycleClockStatus::Ok;
  return result;
}

FtFreshnessStatus evaluate_ft_freshness(
  const FtFreshnessSample & sample, double max_age_seconds)
{
  if (
    !std::isfinite(sample.valid) || !std::isfinite(sample.age_seconds) ||
    !std::isfinite(sample.sequence))
  {
    return FtFreshnessStatus::NonFinite;
  }
  if (sample.valid < 0.5)
  {
    return FtFreshnessStatus::InvalidFlag;
  }
  if (sample.age_seconds < 0.0)
  {
    return FtFreshnessStatus::UnknownAge;
  }
  if (!std::isfinite(max_age_seconds) || max_age_seconds <= 0.0 ||
    sample.age_seconds > max_age_seconds)
  {
    return FtFreshnessStatus::Stale;
  }
  if (sample.sequence < 0.0)
  {
    return FtFreshnessStatus::InvalidSequence;
  }
  return FtFreshnessStatus::Fresh;
}

bool monotonic_age_seconds(
  std::int64_t now_ns, std::int64_t receive_ns, double & age_seconds)
{
  if (now_ns < 0 || receive_ns < 0)
  {
    return false;
  }
  const std::int64_t difference_ns =
    now_ns >= receive_ns ? now_ns - receive_ns : 0;
  age_seconds = static_cast<double>(difference_ns) / 1e9;
  return true;
}

}  // namespace moon_jtac_controller
