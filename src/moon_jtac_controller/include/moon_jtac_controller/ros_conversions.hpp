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

#ifndef MOON_JTAC_CONTROLLER__ROS_CONVERSIONS_HPP_
#define MOON_JTAC_CONTROLLER__ROS_CONVERSIONS_HPP_

#include <cstddef>
#include <cstdint>
#include <string>

#include "admittance_controller/joint_command_types.hpp"
#include "builtin_interfaces/msg/duration.hpp"
#include "builtin_interfaces/msg/time.hpp"
#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "moon_jtac_controller/types/trajectory_request.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

namespace moon_jtac_controller
{
/// ROS 转换层错误。只用于非实时路径；纯层不包含此类型。
enum class ConversionErrorCode : std::uint8_t
{
  None = 0,
  InvalidNanoseconds,
  NegativeTime,
  Overflow,
  InconsistentAvailability,  // available=true 但对应数组为空
};

struct ConversionError
{
  static constexpr std::size_t kNoPoint = static_cast<std::size_t>(-1);

  ConversionErrorCode code = ConversionErrorCode::None;
  std::string field;
  std::size_t point = kNoPoint;
  std::string detail;
};

/// stamp 转换：sec 必须非负，nanosec 必须小于 1e9，结果必须落在 int64 范围。
bool time_to_nanoseconds(
  const builtin_interfaces::msg::Time & time, std::int64_t & nanoseconds,
  ConversionError & error);

/// duration 转换：nanosec 必须小于 1e9，结果必须落在 int64 范围。
/// 允许负 duration；负值是否合法由纯验证层按字段语义判断。
bool duration_to_nanoseconds(
  const builtin_interfaces::msg::Duration & duration, std::int64_t & nanoseconds,
  ConversionError & error);

/// 将 ROS Goal 完整转换为纯请求。时间编码非法时返回 false，但仍填写请求的
/// 原始 sec/nanosec 和 valid=false，供纯验证层定位字段/点；不会静默丢弃字段。
bool trajectory_request_from_ros(
  const control_msgs::action::FollowJointTrajectory::Goal & goal,
  std::uint64_t request_sequence, TrajectoryRequest & request,
  ConversionError & error);

/// 仅转换轨迹部分（关节名、点、原始时间编码），供轨迹层测试和 ROS 兼容入口
/// 使用；容差与启动时间保持默认值。时间编码错误仍按字段/点定位。
bool trajectory_request_from_ros(
  const trajectory_msgs::msg::JointTrajectory & trajectory,
  std::uint64_t request_sequence, TrajectoryRequest & request,
  ConversionError & error);

/// 将纯请求还原为 ROS Goal，用于兼容调用点和转换等价性测试。
/// 时间字段：valid=true 时必须由 nanoseconds 生成；valid=false 时原样写回
/// 原始 sec/nanosec。绝对时间 valid=true 且 nanoseconds<0、或秒超出 int32
/// 时返回 false，不生成负/溢出的 stamp。
bool trajectory_request_to_ros(
  const TrajectoryRequest & request,
  control_msgs::action::FollowJointTrajectory::Goal & goal,
  ConversionError & error);

admittance_controller::JointCommand joint_command_from_ros(
  const trajectory_msgs::msg::JointTrajectoryPoint & point);

/// 将纯命令还原为 ROS 点。
/// 约定：available=false 表示字段未提供，输出字段保持为空，绝不复制缓冲残留；
/// available=true 但数组为空视为输入错误并返回 false。不可用字段被省略后，
/// 再次 ROS→纯转换必须仍为不可用，不能静默恢复为已提供字段。
bool joint_command_to_ros(
  const admittance_controller::JointCommand & command,
  trajectory_msgs::msg::JointTrajectoryPoint & point, ConversionError & error);

JointToleranceRequest joint_tolerance_from_ros(
  const control_msgs::msg::JointTolerance & tolerance);

control_msgs::msg::JointTolerance joint_tolerance_to_ros(
  const JointToleranceRequest & tolerance);

}  // namespace moon_jtac_controller

#endif  // MOON_JTAC_CONTROLLER__ROS_CONVERSIONS_HPP_
