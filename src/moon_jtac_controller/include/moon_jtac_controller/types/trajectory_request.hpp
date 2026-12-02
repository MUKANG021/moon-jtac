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

#ifndef MOON_JTAC_CONTROLLER__TYPES__TRAJECTORY_REQUEST_HPP_
#define MOON_JTAC_CONTROLLER__TYPES__TRAJECTORY_REQUEST_HPP_

#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace moon_jtac_controller
{
/// 时间字段语义：绝对时刻与时长对负值的合法性不同。
enum class TrajectoryTimeKind : std::uint8_t
{
  Absolute = 0,  // 绝对时刻：nanoseconds 必须 >= 0
  Duration,      // 时长：允许负值
};

/// 纯层时间值。valid=true 时 nanoseconds 是唯一权威值，纯层只读它；
/// sec/nanosec 只保留原始编码，用于诊断、错误定位和无效值往返，不参与控制计算。
/// valid=false 表示编码非法（nanosec 越界、绝对时间为负或 int64 溢出），
/// 此时 nanoseconds 无意义，验证层必须用原始 sec/nanosec 定位并拒绝。
/// 非 ROS 调用方通过下面的构造函数建立一致值，不得分别填写两组字段。
struct TrajectoryTime
{
  std::int32_t sec = 0;
  std::uint32_t nanosec = 0;
  bool valid = true;
  std::int64_t nanoseconds = 0;
};

constexpr std::int64_t kTrajectoryNanosecondsPerSecond = 1000000000;

/// 以纳秒为唯一权威输入构造时间值。成功时 valid=true，并生成规范的
/// sec/nanosec（nanosec 保持在 [0, 1e9)）；绝对时间为负、秒超出 int32 或
/// 无法表示时返回 false，输出 valid=false。
inline bool make_trajectory_time_from_nanoseconds(
  std::int64_t nanoseconds, TrajectoryTimeKind kind, TrajectoryTime & time)
{
  time = TrajectoryTime{};
  time.nanoseconds = nanoseconds;
  if (kind == TrajectoryTimeKind::Absolute && nanoseconds < 0)
  {
    time.valid = false;
    return false;
  }
  std::int64_t seconds = nanoseconds / kTrajectoryNanosecondsPerSecond;
  std::int64_t remainder = nanoseconds % kTrajectoryNanosecondsPerSecond;
  if (remainder < 0)
  {
    remainder += kTrajectoryNanosecondsPerSecond;
    --seconds;
  }
  if (
    seconds < std::numeric_limits<std::int32_t>::min() ||
    seconds > std::numeric_limits<std::int32_t>::max())
  {
    time.valid = false;
    return false;
  }
  time.sec = static_cast<std::int32_t>(seconds);
  time.nanosec = static_cast<std::uint32_t>(remainder);
  time.valid = true;
  return true;
}

/// 以原始编码构造时间值。nanosec 必须小于 1e9；绝对时间 sec 不得为负；
/// 结果必须落在 int64 且 sec 能由 int32 表示。失败时保留原始 sec/nanosec
/// 并置 valid=false，供验证层定位；nanoseconds 不保证有意义。
inline bool make_trajectory_time_from_parts(
  std::int32_t sec, std::uint32_t nanosec, TrajectoryTimeKind kind,
  TrajectoryTime & time)
{
  time = TrajectoryTime{};
  time.sec = sec;
  time.nanosec = nanosec;
  time.valid = false;
  if (nanosec >= static_cast<std::uint32_t>(kTrajectoryNanosecondsPerSecond))
  {
    return false;
  }
  if (kind == TrajectoryTimeKind::Absolute && sec < 0)
  {
    return false;
  }
  time.nanoseconds =
    static_cast<std::int64_t>(sec) * kTrajectoryNanosecondsPerSecond +
    static_cast<std::int64_t>(nanosec);
  time.valid = true;
  return true;
}

/// 原始轨迹点。字段是否提供由非空数组记录；转换时不得把未提供字段
/// 与显式空数组混同，也不得丢弃 effort/加速度等暂不支持的字段。
struct TrajectoryPoint
{
  TrajectoryTime time_from_start;
  std::vector<double> positions;
  std::vector<double> velocities;
  std::vector<double> accelerations;
  std::vector<double> efforts;
  bool positions_provided = false;
  bool velocities_provided = false;
  bool accelerations_provided = false;
  bool effort_provided = false;
};

/// 原始容差条目。数值不做提前归一化：0、-1、正数和非法负数原样保留，
/// 由纯容差解析按既有规则解释；未列出的关节由“没有对应条目”表达。
struct JointToleranceRequest
{
  std::string joint;
  double position = 0.0;
  double velocity = 0.0;
  double acceleration = 0.0;
};

/// ROS Goal 的纯数值表示。它只保存输入，不包含 ROS 类型、Node 或 GoalHandle。
struct TrajectoryRequest
{
  std::vector<std::string> joint_names;
  std::vector<TrajectoryPoint> points;
  std::vector<JointToleranceRequest> path_tolerance;
  std::vector<JointToleranceRequest> goal_tolerance;
  TrajectoryTime goal_time_tolerance;
  TrajectoryTime start_time;
  std::string frame_id;
  std::uint64_t request_sequence = 0;
};

}  // namespace moon_jtac_controller

#endif  // MOON_JTAC_CONTROLLER__TYPES__TRAJECTORY_REQUEST_HPP_
