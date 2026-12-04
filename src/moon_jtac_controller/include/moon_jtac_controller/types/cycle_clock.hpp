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

#ifndef MOON_JTAC_CONTROLLER__TYPES__CYCLE_CLOCK_HPP_
#define MOON_JTAC_CONTROLLER__TYPES__CYCLE_CLOCK_HPP_

#include <cstdint>

namespace moon_jtac_controller
{
/// 纯周期时钟：dt 来自控制周期，调度时间与单调接收时间分开。
/// 这个结构只描述本周期观测值，不保存上一周期状态；比较状态在
/// CycleClockState 中，由宿主在非实时/实时边界各自持有。
struct CycleClock
{
  double dt_seconds = 0.0;
  std::uint64_t cycle_index = 0;
  std::int64_t scheduled_now_ns = 0;
  std::int64_t scheduled_start_ns = 0;
  bool scheduled_start_present = false;
  /// 只用于新鲜度；不得用于轨迹推进、积分、停止超时或完成等待。
  std::int64_t monotonic_receive_ns = 0;
};

struct CycleClockInput
{
  double dt_seconds = 0.0;
  std::int64_t scheduled_now_ns = 0;
  std::int64_t scheduled_start_ns = 0;
  bool scheduled_start_present = false;
  std::int64_t monotonic_receive_ns = 0;
};

struct CycleClockState
{
  bool initialized = false;
  std::int64_t last_scheduled_ns = 0;
  std::uint64_t cycle_index = 0;
};

enum class CycleClockStatus : std::uint8_t
{
  Ok = 0,
  InvalidPeriod,
  PeriodBelowMinimum,
  PeriodAboveMaximum,
  ClockRolledBack,
  ClockNotAdvanced,
};

struct CycleClockResult
{
  CycleClock clock;
  CycleClockStatus status = CycleClockStatus::Ok;
};

/// 推进一次周期时钟。只有 Ok 才推进 cycle_index 和 last_scheduled_ns；
/// 时钟回退/重复时 dt 仍保留调用方给的周期，但本周期不应推进轨迹或积分。
/// min_period/max_period 为 0 表示不启用对应边界。
CycleClockResult advance_cycle_clock(
  const CycleClockInput & input, double min_period, double max_period,
  CycleClockState & state);

/// FT 输入新鲜度策略：valid 必须为 1，age 必须已知且不超过上限，sequence 不得为负。
enum class FtFreshnessStatus : std::uint8_t
{
  Fresh = 0,
  NonFinite,
  InvalidFlag,
  UnknownAge,
  Stale,
  InvalidSequence,
};

struct FtFreshnessSample
{
  double valid = 0.0;
  double age_seconds = -1.0;
  double sequence = -1.0;
};

FtFreshnessStatus evaluate_ft_freshness(
  const FtFreshnessSample & sample, double max_age_seconds);

/// 单调时间差：接收时间在未来（异常调用）时按 0 处理；负时间返回 false。
/// 仅用于新鲜度，不用于控制积分。
bool monotonic_age_seconds(
  std::int64_t now_ns, std::int64_t receive_ns, double & age_seconds);

}  // namespace moon_jtac_controller

#endif  // MOON_JTAC_CONTROLLER__TYPES__CYCLE_CLOCK_HPP_
