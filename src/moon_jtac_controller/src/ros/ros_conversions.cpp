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

#include "moon_jtac_controller/ros_conversions.hpp"

#include <limits>
#include <utility>

namespace moon_jtac_controller
{
namespace
{
constexpr std::uint32_t kNanosecondsPerSecond = 1000000000u;

bool checked_nanoseconds(
  std::int64_t sec, std::uint32_t nanosec, std::int64_t & nanoseconds)
{
  if (nanosec >= kNanosecondsPerSecond)
  {
    return false;
  }
  constexpr std::int64_t kNanosPerSecond =
    static_cast<std::int64_t>(kNanosecondsPerSecond);
  const std::int64_t nanos = static_cast<std::int64_t>(nanosec);
  if (sec > 0)
  {
    if (sec > (std::numeric_limits<std::int64_t>::max() - nanos) / kNanosPerSecond)
    {
      return false;
    }
  } else if (sec < 0)
  {
    if (sec < std::numeric_limits<std::int64_t>::min() / kNanosPerSecond)
    {
      return false;
    }
  }
  nanoseconds = sec * kNanosPerSecond + nanos;
  return true;
}

void keep_first_error(
  ConversionError & target, const ConversionError & candidate,
  const std::string & field, std::size_t point)
{
  if (target.code != ConversionErrorCode::None)
  {
    return;
  }
  target = candidate;
  target.field = field;
  target.point = point;
}

/// 纯时间值 → ROS 原始编码。valid=true 时以 nanoseconds 为唯一来源；
/// valid=false 时原样写回原始编码，保证错误可定位和消息可往返。
bool trajectory_time_to_ros_parts(
  const TrajectoryTime & time, TrajectoryTimeKind kind, std::int32_t & sec,
  std::uint32_t & nanosec, ConversionError & error, const std::string & field,
  std::size_t point)
{
  if (!time.valid)
  {
    sec = time.sec;
    nanosec = time.nanosec;
    return true;
  }
  if (kind == TrajectoryTimeKind::Absolute && time.nanoseconds < 0)
  {
    error.code = ConversionErrorCode::NegativeTime;
    error.field = field;
    error.point = point;
    error.detail = "有效绝对时间的 nanoseconds 不能为负";
    return false;
  }
  std::int64_t seconds = time.nanoseconds / kTrajectoryNanosecondsPerSecond;
  std::int64_t remainder = time.nanoseconds % kTrajectoryNanosecondsPerSecond;
  if (remainder < 0)
  {
    remainder += kTrajectoryNanosecondsPerSecond;
    --seconds;
  }
  if (
    seconds < std::numeric_limits<std::int32_t>::min() ||
    seconds > std::numeric_limits<std::int32_t>::max())
  {
    error.code = ConversionErrorCode::Overflow;
    error.field = field;
    error.point = point;
    error.detail = "时间秒数超出 int32 范围";
    return false;
  }
  sec = static_cast<std::int32_t>(seconds);
  nanosec = static_cast<std::uint32_t>(remainder);
  return true;
}
}  // namespace

bool time_to_nanoseconds(
  const builtin_interfaces::msg::Time & time, std::int64_t & nanoseconds,
  ConversionError & error)
{
  error = ConversionError{};
  if (time.sec < 0)
  {
    error.code = ConversionErrorCode::NegativeTime;
    error.field = "time.sec";
    error.detail = "stamp sec 不能为负";
    return false;
  }
  if (time.nanosec >= kNanosecondsPerSecond)
  {
    error.code = ConversionErrorCode::InvalidNanoseconds;
    error.field = "time.nanosec";
    error.detail = "nanosec 必须小于 1e9";
    return false;
  }
  if (!checked_nanoseconds(time.sec, time.nanosec, nanoseconds))
  {
    error.code = ConversionErrorCode::Overflow;
    error.field = "time";
    error.detail = "时间超出 int64 纳秒范围";
    return false;
  }
  return true;
}

bool duration_to_nanoseconds(
  const builtin_interfaces::msg::Duration & duration, std::int64_t & nanoseconds,
  ConversionError & error)
{
  error = ConversionError{};
  if (duration.nanosec >= kNanosecondsPerSecond)
  {
    error.code = ConversionErrorCode::InvalidNanoseconds;
    error.field = "duration.nanosec";
    error.detail = "nanosec 必须小于 1e9";
    return false;
  }
  if (!checked_nanoseconds(duration.sec, duration.nanosec, nanoseconds))
  {
    error.code = ConversionErrorCode::Overflow;
    error.field = "duration";
    error.detail = "时间超出 int64 纳秒范围";
    return false;
  }
  return true;
}

bool convert_trajectory_points(
  const trajectory_msgs::msg::JointTrajectory & trajectory,
  TrajectoryRequest & request, ConversionError & error)
{
  bool ok = true;
  request.joint_names = trajectory.joint_names;
  request.frame_id = trajectory.header.frame_id;
  request.points.clear();
  request.points.reserve(trajectory.points.size());
  for (std::size_t index = 0; index < trajectory.points.size(); ++index)
  {
    const auto & point = trajectory.points[index];
    TrajectoryPoint converted;
    converted.positions = point.positions;
    converted.velocities = point.velocities;
    converted.accelerations = point.accelerations;
    converted.efforts = point.effort;
    converted.positions_provided = !point.positions.empty();
    converted.velocities_provided = !point.velocities.empty();
    converted.accelerations_provided = !point.accelerations.empty();
    converted.effort_provided = !point.effort.empty();

    const auto & time = point.time_from_start;
    converted.time_from_start.sec = time.sec;
    converted.time_from_start.nanosec = time.nanosec;
    ConversionError local;
    std::int64_t nanoseconds = 0;
    if (duration_to_nanoseconds(time, nanoseconds, local))
    {
      converted.time_from_start.valid = true;
      converted.time_from_start.nanoseconds = nanoseconds;
    } else
    {
      ok = false;
      converted.time_from_start.valid = false;
      keep_first_error(
        error, local,
        "trajectory.points[" + std::to_string(index) + "].time_from_start",
        index);
    }
    request.points.push_back(std::move(converted));
  }
  return ok;
}

bool trajectory_request_from_ros(
  const trajectory_msgs::msg::JointTrajectory & trajectory,
  std::uint64_t request_sequence, TrajectoryRequest & request,
  ConversionError & error)
{
  error = ConversionError{};
  request = TrajectoryRequest{};
  request.request_sequence = request_sequence;
  return convert_trajectory_points(trajectory, request, error);
}

bool trajectory_request_from_ros(
  const control_msgs::action::FollowJointTrajectory::Goal & goal,
  std::uint64_t request_sequence, TrajectoryRequest & request,
  ConversionError & error)
{
  error = ConversionError{};
  request = TrajectoryRequest{};
  request.request_sequence = request_sequence;
  request.joint_names = goal.trajectory.joint_names;
  request.frame_id = goal.trajectory.header.frame_id;

  bool ok = true;
  {
    const auto & stamp = goal.trajectory.header.stamp;
    request.start_time.sec = stamp.sec;
    request.start_time.nanosec = stamp.nanosec;
    ConversionError local;
    std::int64_t nanoseconds = 0;
    if (time_to_nanoseconds(stamp, nanoseconds, local))
    {
      request.start_time.valid = true;
      request.start_time.nanoseconds = nanoseconds;
    } else
    {
      ok = false;
      request.start_time.valid = false;
      keep_first_error(
        error, local, "trajectory.header.stamp", ConversionError::kNoPoint);
    }
  }
  {
    const auto & duration = goal.goal_time_tolerance;
    request.goal_time_tolerance.sec = duration.sec;
    request.goal_time_tolerance.nanosec = duration.nanosec;
    ConversionError local;
    std::int64_t nanoseconds = 0;
    if (duration_to_nanoseconds(duration, nanoseconds, local))
    {
      request.goal_time_tolerance.valid = true;
      request.goal_time_tolerance.nanoseconds = nanoseconds;
    } else
    {
      ok = false;
      request.goal_time_tolerance.valid = false;
      keep_first_error(
        error, local, "goal_time_tolerance", ConversionError::kNoPoint);
    }
  }

  if (!convert_trajectory_points(goal.trajectory, request, error))
  {
    ok = false;
  }

  request.path_tolerance.reserve(goal.path_tolerance.size());
  for (const auto & tolerance : goal.path_tolerance)
  {
    request.path_tolerance.push_back(joint_tolerance_from_ros(tolerance));
  }
  request.goal_tolerance.reserve(goal.goal_tolerance.size());
  for (const auto & tolerance : goal.goal_tolerance)
  {
    request.goal_tolerance.push_back(joint_tolerance_from_ros(tolerance));
  }
  return ok;
}

bool trajectory_request_to_ros(
  const TrajectoryRequest & request,
  control_msgs::action::FollowJointTrajectory::Goal & goal,
  ConversionError & error)
{
  error = ConversionError{};
  goal = control_msgs::action::FollowJointTrajectory::Goal{};
  if (!trajectory_time_to_ros_parts(
      request.start_time, TrajectoryTimeKind::Absolute,
      goal.trajectory.header.stamp.sec, goal.trajectory.header.stamp.nanosec,
      error, "trajectory.header.stamp", ConversionError::kNoPoint))
  {
    return false;
  }
  goal.trajectory.header.frame_id = request.frame_id;
  goal.trajectory.joint_names = request.joint_names;
  goal.trajectory.points.reserve(request.points.size());
  for (std::size_t index = 0; index < request.points.size(); ++index)
  {
    const auto & point = request.points[index];
    trajectory_msgs::msg::JointTrajectoryPoint converted;
    converted.positions = point.positions;
    converted.velocities = point.velocities;
    converted.accelerations = point.accelerations;
    converted.effort = point.efforts;
    const std::string field =
      "trajectory.points[" + std::to_string(index) + "].time_from_start";
    if (!trajectory_time_to_ros_parts(
        point.time_from_start, TrajectoryTimeKind::Duration,
        converted.time_from_start.sec, converted.time_from_start.nanosec,
        error, field, index))
    {
      return false;
    }
    goal.trajectory.points.push_back(std::move(converted));
  }
  goal.path_tolerance.reserve(request.path_tolerance.size());
  for (const auto & tolerance : request.path_tolerance)
  {
    goal.path_tolerance.push_back(joint_tolerance_to_ros(tolerance));
  }
  goal.goal_tolerance.reserve(request.goal_tolerance.size());
  for (const auto & tolerance : request.goal_tolerance)
  {
    goal.goal_tolerance.push_back(joint_tolerance_to_ros(tolerance));
  }
  return trajectory_time_to_ros_parts(
    request.goal_time_tolerance, TrajectoryTimeKind::Duration,
    goal.goal_time_tolerance.sec, goal.goal_time_tolerance.nanosec,
    error, "goal_time_tolerance", ConversionError::kNoPoint);
}

admittance_controller::JointCommand joint_command_from_ros(
  const trajectory_msgs::msg::JointTrajectoryPoint & point)
{
  admittance_controller::JointCommand command;
  command.position = point.positions;
  command.velocity = point.velocities;
  command.acceleration = point.accelerations;
  command.position_available = !point.positions.empty();
  command.velocity_available = !point.velocities.empty();
  command.acceleration_available = !point.accelerations.empty();
  return command;
}

bool joint_command_to_ros(
  const admittance_controller::JointCommand & command,
  trajectory_msgs::msg::JointTrajectoryPoint & point, ConversionError & error)
{
  error = ConversionError{};
  point = trajectory_msgs::msg::JointTrajectoryPoint{};

  // 先校验可用字段的完整性，再复制；失败时不留下部分输出。
  const auto validate_available_field = [&error](
    bool available, const std::vector<double> & source, const char * field) {
    if (!available)
    {
      return true;
    }
    if (source.empty())
    {
      error.code = ConversionErrorCode::InconsistentAvailability;
      error.field = field;
      error.detail = "字段标记为可用但数组为空";
      return false;
    }
    return true;
  };
  if (!validate_available_field(
      command.position_available, command.position, "position") ||
    !validate_available_field(
      command.velocity_available, command.velocity, "velocity") ||
    !validate_available_field(
      command.acceleration_available, command.acceleration, "acceleration"))
  {
    return false;
  }

  // 可用性标志是字段是否存在的唯一依据。不可用时保留空数组，
  // 即使命令缓冲里仍有有限数值也不导出，避免“不可用”变成“已提供”。
  if (command.position_available)
  {
    point.positions = command.position;
  }
  if (command.velocity_available)
  {
    point.velocities = command.velocity;
  }
  if (command.acceleration_available)
  {
    point.accelerations = command.acceleration;
  }
  return true;
}

JointToleranceRequest joint_tolerance_from_ros(
  const control_msgs::msg::JointTolerance & tolerance)
{
  JointToleranceRequest request;
  request.joint = tolerance.name;
  request.position = tolerance.position;
  request.velocity = tolerance.velocity;
  request.acceleration = tolerance.acceleration;
  return request;
}

control_msgs::msg::JointTolerance joint_tolerance_to_ros(
  const JointToleranceRequest & tolerance)
{
  control_msgs::msg::JointTolerance message;
  message.name = tolerance.joint;
  message.position = tolerance.position;
  message.velocity = tolerance.velocity;
  message.acceleration = tolerance.acceleration;
  return message;
}

}  // namespace moon_jtac_controller
