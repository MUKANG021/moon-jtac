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
#include <string>
#include <vector>

namespace moon_jtac_controller
{
/// 已从 ROS 消息转换出的时间值。sec/nanosec 始终保留原始编码；
/// valid=false 表示编码非法（例如 nanosec 越界或 stamp 为负），
/// 由纯验证层按字段/点定位拒绝。nanoseconds 仅在 valid=true 时有意义。
struct TrajectoryTime
{
  std::int32_t sec = 0;
  std::uint32_t nanosec = 0;
  bool valid = true;
  std::int64_t nanoseconds = 0;
};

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
