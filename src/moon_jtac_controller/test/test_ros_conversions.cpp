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

#include <gmock/gmock.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "moon_jtac_controller/ros_conversions.hpp"
#include "moon_jtac_controller/trajectory_validator.hpp"

namespace
{
using Goal = control_msgs::action::FollowJointTrajectory::Goal;
using moon_jtac_controller::ConversionErrorCode;
using moon_jtac_controller::JointLimits;
using moon_jtac_controller::PreparedTrajectory;
using moon_jtac_controller::TrajectoryRequest;
using moon_jtac_controller::TrajectoryStartState;
using moon_jtac_controller::TrajectoryValidationError;
using moon_jtac_controller::TrajectoryValidator;

const std::vector<std::string> kConfiguredJoints = {"joint_a", "joint_b"};

JointLimits make_limits()
{
  JointLimits limits;
  limits.min_position = {-3.0, -3.0};
  limits.max_position = {3.0, 3.0};
  limits.max_velocity = {1.0, 1.0};
  limits.max_acceleration = {2.0, 2.0};
  limits.max_points = 10000;
  limits.max_duration = 60.0;
  limits.endpoint_velocity_tolerance = 1e-3;
  return limits;
}

Goal make_goal()
{
  Goal goal;
  goal.trajectory.joint_names = kConfiguredJoints;
  trajectory_msgs::msg::JointTrajectoryPoint first;
  first.positions = {0.1, 0.2};
  first.velocities = {0.0, 0.0};
  first.time_from_start.sec = 0;
  goal.trajectory.points.push_back(first);
  trajectory_msgs::msg::JointTrajectoryPoint second;
  second.positions = {0.5, 0.6};
  second.velocities = {0.0, 0.0};
  second.time_from_start.sec = 2;
  goal.trajectory.points.push_back(second);
  return goal;
}

struct ValidationOutcome
{
  bool accepted = false;
  std::string field;
  std::size_t point = TrajectoryValidationError::kNoPoint;
  std::string joint;
};

ValidationOutcome validate(
  const Goal & goal, const TrajectoryStartState * start = nullptr)
{
  TrajectoryValidator validator;
  PreparedTrajectory prepared;
  TrajectoryValidationError error;
  TrajectoryRequest request;
  moon_jtac_controller::ConversionError conversion_error;
  static_cast<void>(moon_jtac_controller::trajectory_request_from_ros(
      goal, 1, request, conversion_error));
  const bool accepted = validator.validate(
    request, kConfiguredJoints, make_limits(), prepared, error, start);
  return {accepted, error.field, error.point, error.joint};
}

void expect_same_validation(
  const std::string & name, const Goal & goal,
  const TrajectoryStartState * start = nullptr)
{
  const ValidationOutcome direct = validate(goal, start);
  TrajectoryRequest request;
  moon_jtac_controller::ConversionError conversion_error;
  moon_jtac_controller::trajectory_request_from_ros(
    goal, 1, request, conversion_error);
  Goal round_trip;
  moon_jtac_controller::ConversionError reverse_error;
  ASSERT_TRUE(
    moon_jtac_controller::trajectory_request_to_ros(request, round_trip, reverse_error));
  const ValidationOutcome converted = validate(round_trip, start);

  EXPECT_EQ(direct.accepted, converted.accepted) << name;
  EXPECT_EQ(direct.field, converted.field) << name;
  EXPECT_EQ(direct.point, converted.point) << name;
  EXPECT_EQ(direct.joint, converted.joint) << name;
  EXPECT_EQ(round_trip.trajectory.joint_names, goal.trajectory.joint_names) << name;
  EXPECT_EQ(
    round_trip.trajectory.header.frame_id,
    goal.trajectory.header.frame_id) << name;
  ASSERT_EQ(round_trip.trajectory.points.size(), goal.trajectory.points.size())
    << name;
  for (std::size_t index = 0; index < goal.trajectory.points.size(); ++index)
  {
    const auto & expected = goal.trajectory.points[index];
    const auto & actual = round_trip.trajectory.points[index];
    EXPECT_THAT(
      actual.positions,
      ::testing::Pointwise(::testing::NanSensitiveDoubleEq(), expected.positions))
      << name << " point " << index;
    EXPECT_THAT(
      actual.velocities,
      ::testing::Pointwise(::testing::NanSensitiveDoubleEq(), expected.velocities))
      << name << " point " << index;
    EXPECT_THAT(
      actual.accelerations,
      ::testing::Pointwise(::testing::NanSensitiveDoubleEq(), expected.accelerations))
      << name << " point " << index;
    EXPECT_THAT(
      actual.effort,
      ::testing::Pointwise(::testing::NanSensitiveDoubleEq(), expected.effort))
      << name << " point " << index;
    EXPECT_EQ(actual.time_from_start.sec, expected.time_from_start.sec)
      << name << " point " << index;
    EXPECT_EQ(actual.time_from_start.nanosec, expected.time_from_start.nanosec)
      << name << " point " << index;
  }
  ASSERT_EQ(round_trip.path_tolerance.size(), goal.path_tolerance.size()) << name;
  ASSERT_EQ(round_trip.goal_tolerance.size(), goal.goal_tolerance.size()) << name;
  for (std::size_t index = 0; index < goal.path_tolerance.size(); ++index)
  {
    EXPECT_EQ(round_trip.path_tolerance[index].name, goal.path_tolerance[index].name);
    EXPECT_THAT(
      round_trip.path_tolerance[index].position,
      ::testing::NanSensitiveDoubleEq(goal.path_tolerance[index].position));
    EXPECT_THAT(
      round_trip.path_tolerance[index].velocity,
      ::testing::NanSensitiveDoubleEq(goal.path_tolerance[index].velocity));
    EXPECT_THAT(
      round_trip.path_tolerance[index].acceleration,
      ::testing::NanSensitiveDoubleEq(goal.path_tolerance[index].acceleration));
  }
}
}  // namespace

TEST(RosConversionsTest, time_conversion_table)
{
  using moon_jtac_controller::ConversionError;
  using moon_jtac_controller::duration_to_nanoseconds;
  using moon_jtac_controller::time_to_nanoseconds;

  builtin_interfaces::msg::Time time;
  ConversionError error;
  std::int64_t nanoseconds = 0;

  time.sec = 0;
  time.nanosec = 0;
  EXPECT_TRUE(time_to_nanoseconds(time, nanoseconds, error));
  EXPECT_EQ(nanoseconds, 0);

  time.sec = 1;
  time.nanosec = 999999999;
  EXPECT_TRUE(time_to_nanoseconds(time, nanoseconds, error));
  EXPECT_EQ(nanoseconds, 1999999999);

  time.sec = -1;
  time.nanosec = 0;
  EXPECT_FALSE(time_to_nanoseconds(time, nanoseconds, error));
  EXPECT_EQ(error.code, ConversionErrorCode::NegativeTime);

  time.sec = 0;
  time.nanosec = 1000000000;
  EXPECT_FALSE(time_to_nanoseconds(time, nanoseconds, error));
  EXPECT_EQ(error.code, ConversionErrorCode::InvalidNanoseconds);

  time.sec = std::numeric_limits<std::int32_t>::max();
  time.nanosec = 999999999;
  EXPECT_TRUE(time_to_nanoseconds(time, nanoseconds, error));
  EXPECT_EQ(nanoseconds, 2147483647999999999LL);

  builtin_interfaces::msg::Duration duration;
  duration.sec = -1;
  duration.nanosec = 500000000;
  EXPECT_TRUE(duration_to_nanoseconds(duration, nanoseconds, error));
  EXPECT_EQ(nanoseconds, -500000000);

  duration.sec = 0;
  duration.nanosec = 1000000000;
  EXPECT_FALSE(duration_to_nanoseconds(duration, nanoseconds, error));
  EXPECT_EQ(error.code, ConversionErrorCode::InvalidNanoseconds);
}

TEST(RosConversionsTest, pure_time_nanoseconds_is_the_reverse_conversion_source)
{
  using moon_jtac_controller::make_trajectory_time_from_nanoseconds;
  using moon_jtac_controller::TrajectoryTime;
  using moon_jtac_controller::TrajectoryTimeKind;

  TrajectoryRequest request;
  ASSERT_TRUE(make_trajectory_time_from_nanoseconds(
    1500000000, TrajectoryTimeKind::Absolute, request.start_time));
  EXPECT_TRUE(request.start_time.valid);
  EXPECT_EQ(request.start_time.sec, 1);
  EXPECT_EQ(request.start_time.nanosec, 500000000);

  Goal goal;
  moon_jtac_controller::ConversionError error;
  ASSERT_TRUE(moon_jtac_controller::trajectory_request_to_ros(request, goal, error));
  EXPECT_EQ(goal.trajectory.header.stamp.sec, 1);
  EXPECT_EQ(goal.trajectory.header.stamp.nanosec, 500000000);

  // 非 ROS 调用方只设置权威 nanoseconds、原始编码仍为 0：反向转换仍必须
  // 以 nanoseconds 为准，不能输出 0 秒。
  TrajectoryRequest manual;
  manual.start_time.valid = true;
  manual.start_time.sec = 0;
  manual.start_time.nanosec = 0;
  manual.start_time.nanoseconds = 1500000000;
  Goal manual_goal;
  ASSERT_TRUE(
    moon_jtac_controller::trajectory_request_to_ros(manual, manual_goal, error));
  EXPECT_EQ(manual_goal.trajectory.header.stamp.sec, 1);
  EXPECT_EQ(manual_goal.trajectory.header.stamp.nanosec, 500000000);

  // 时长为负时使用秒向负无穷取整的规范编码。
  TrajectoryTime negative_duration;
  ASSERT_TRUE(make_trajectory_time_from_nanoseconds(
    -500000000, TrajectoryTimeKind::Duration, negative_duration));
  EXPECT_EQ(negative_duration.sec, -1);
  EXPECT_EQ(negative_duration.nanosec, 500000000);
  EXPECT_EQ(negative_duration.nanoseconds, -500000000);
}

TEST(RosConversionsTest, pure_time_constructors_enforce_boundaries)
{
  using moon_jtac_controller::make_trajectory_time_from_nanoseconds;
  using moon_jtac_controller::make_trajectory_time_from_parts;
  using moon_jtac_controller::TrajectoryTime;
  using moon_jtac_controller::TrajectoryTimeKind;

  TrajectoryTime time;
  EXPECT_FALSE(make_trajectory_time_from_nanoseconds(
    -1, TrajectoryTimeKind::Absolute, time));
  EXPECT_FALSE(time.valid);

  // int32 秒上限 + 规范纳秒可以完整往返。
  ASSERT_TRUE(make_trajectory_time_from_parts(
    std::numeric_limits<std::int32_t>::max(), 999999999,
    TrajectoryTimeKind::Absolute, time));
  EXPECT_TRUE(time.valid);
  EXPECT_EQ(time.nanoseconds, 2147483647999999999LL);
  TrajectoryTime restored;
  ASSERT_TRUE(make_trajectory_time_from_nanoseconds(
    time.nanoseconds, TrajectoryTimeKind::Absolute, restored));
  EXPECT_EQ(restored.sec, std::numeric_limits<std::int32_t>::max());
  EXPECT_EQ(restored.nanosec, 999999999u);

  // 非法原始编码保留原值并置 valid=false。
  TrajectoryTime invalid;
  EXPECT_FALSE(make_trajectory_time_from_parts(
    0, 1000000000, TrajectoryTimeKind::Absolute, invalid));
  EXPECT_FALSE(invalid.valid);
  EXPECT_EQ(invalid.sec, 0);
  EXPECT_EQ(invalid.nanosec, 1000000000u);

  EXPECT_FALSE(make_trajectory_time_from_parts(
    -1, 0, TrajectoryTimeKind::Absolute, invalid));
  EXPECT_FALSE(invalid.valid);
  EXPECT_EQ(invalid.sec, -1);

  ASSERT_TRUE(make_trajectory_time_from_parts(
    -1, 500000000, TrajectoryTimeKind::Duration, invalid));
  EXPECT_TRUE(invalid.valid);
  EXPECT_EQ(invalid.nanoseconds, -500000000);

  // valid=false 的时间反向转换原样写回原始编码，供错误定位。
  TrajectoryRequest request;
  request.start_time = {0, 1000000000u, false, 0};
  Goal goal;
  moon_jtac_controller::ConversionError error;
  ASSERT_TRUE(moon_jtac_controller::trajectory_request_to_ros(request, goal, error));
  EXPECT_EQ(goal.trajectory.header.stamp.nanosec, 1000000000u);

  // valid=true 但绝对时间为负属于构造违约，反向转换必须拒绝。
  TrajectoryRequest negative;
  negative.start_time = {0, 0, true, -1};
  EXPECT_FALSE(
    moon_jtac_controller::trajectory_request_to_ros(negative, goal, error));
  EXPECT_EQ(error.code, ConversionErrorCode::NegativeTime);
  EXPECT_EQ(error.field, "trajectory.header.stamp");
}

TEST(RosConversionsTest, preserves_all_raw_fields_and_presence)
{
  Goal goal = make_goal();
  goal.trajectory.header.frame_id = "base_link";
  goal.trajectory.header.stamp.sec = 1;
  goal.trajectory.header.stamp.nanosec = 500000000;
  goal.trajectory.points[0].velocities.clear();
  goal.trajectory.points[1].accelerations = {0.1, 0.2};
  goal.trajectory.points[1].effort = {0.3, 0.4};

  control_msgs::msg::JointTolerance path;
  path.name = "joint_a";
  path.position = 0.0;
  path.velocity = -1.0;
  path.acceleration = 0.0;
  goal.path_tolerance.push_back(path);

  control_msgs::msg::JointTolerance target;
  target.name = "joint_b";
  target.position = 0.05;
  target.velocity = 0.0;
  target.acceleration = -1.0;
  goal.goal_tolerance.push_back(target);

  goal.goal_time_tolerance.sec = 2;
  goal.goal_time_tolerance.nanosec = 250000000;

  TrajectoryRequest request;
  moon_jtac_controller::ConversionError error;
  ASSERT_TRUE(moon_jtac_controller::trajectory_request_from_ros(
    goal, 7, request, error));
  EXPECT_EQ(error.code, ConversionErrorCode::None);
  EXPECT_EQ(request.request_sequence, 7u);
  EXPECT_EQ(request.frame_id, "base_link");
  EXPECT_EQ(request.start_time.nanoseconds, 1500000000);
  ASSERT_EQ(request.points.size(), 2u);
  EXPECT_TRUE(request.points[0].positions_provided);
  EXPECT_FALSE(request.points[0].velocities_provided);
  EXPECT_FALSE(request.points[0].accelerations_provided);
  EXPECT_FALSE(request.points[0].effort_provided);
  EXPECT_TRUE(request.points[1].accelerations_provided);
  EXPECT_TRUE(request.points[1].effort_provided);
  EXPECT_EQ(request.points[1].time_from_start.nanoseconds, 2000000000);
  ASSERT_EQ(request.path_tolerance.size(), 1u);
  EXPECT_EQ(request.path_tolerance[0].joint, "joint_a");
  EXPECT_DOUBLE_EQ(request.path_tolerance[0].position, 0.0);
  EXPECT_DOUBLE_EQ(request.path_tolerance[0].velocity, -1.0);
  ASSERT_EQ(request.goal_tolerance.size(), 1u);
  EXPECT_DOUBLE_EQ(request.goal_tolerance[0].position, 0.05);
  EXPECT_EQ(request.goal_time_tolerance.nanoseconds, 2250000000);

  Goal round_trip;
  moon_jtac_controller::ConversionError reverse_error;
  ASSERT_TRUE(
    moon_jtac_controller::trajectory_request_to_ros(request, round_trip, reverse_error));
  EXPECT_EQ(round_trip.trajectory.header.frame_id, "base_link");
  EXPECT_EQ(round_trip.trajectory.header.stamp.sec, 1);
  EXPECT_EQ(round_trip.trajectory.header.stamp.nanosec, 500000000);
  EXPECT_EQ(round_trip.trajectory.points[1].effort, (std::vector<double>{0.3, 0.4}));
  EXPECT_EQ(round_trip.path_tolerance[0].velocity, -1.0);
  EXPECT_EQ(round_trip.goal_tolerance[0].acceleration, -1.0);
  EXPECT_EQ(round_trip.goal_time_tolerance.sec, 2);
  EXPECT_EQ(round_trip.goal_time_tolerance.nanosec, 250000000);
}

TEST(RosConversionsTest, joint_command_round_trip_preserves_availability)
{
  trajectory_msgs::msg::JointTrajectoryPoint point;
  point.positions = {0.1, 0.2};
  point.time_from_start.sec = 3;

  const auto command = moon_jtac_controller::joint_command_from_ros(point);
  EXPECT_TRUE(command.position_available);
  EXPECT_FALSE(command.velocity_available);
  EXPECT_FALSE(command.acceleration_available);
  EXPECT_EQ(command.position, (std::vector<double>{0.1, 0.2}));
  EXPECT_TRUE(command.velocity.empty());

  point.velocities = {0.3, 0.4};
  point.accelerations = {0.5, 0.6};
  const auto full = moon_jtac_controller::joint_command_from_ros(point);
  EXPECT_TRUE(full.velocity_available);
  EXPECT_TRUE(full.acceleration_available);
  trajectory_msgs::msg::JointTrajectoryPoint restored;
  moon_jtac_controller::ConversionError error;
  ASSERT_TRUE(moon_jtac_controller::joint_command_to_ros(full, restored, error));
  EXPECT_EQ(error.code, ConversionErrorCode::None);
  EXPECT_EQ(restored.positions, point.positions);
  EXPECT_EQ(restored.velocities, point.velocities);
  EXPECT_EQ(restored.accelerations, point.accelerations);
  EXPECT_EQ(restored.time_from_start.sec, 0);
}

TEST(RosConversionsTest, unavailable_fields_are_omitted_and_stay_unavailable)
{
  admittance_controller::JointCommand command;
  command.position = {1.0, 2.0};
  command.velocity = {3.0, 4.0};
  command.acceleration = {5.0, 6.0};
  command.position_available = false;
  command.velocity_available = false;
  command.acceleration_available = false;

  // 缓冲非空但标志为 false：转换层按约定省略字段，不导出残留数值。
  trajectory_msgs::msg::JointTrajectoryPoint point;
  moon_jtac_controller::ConversionError error;
  ASSERT_TRUE(moon_jtac_controller::joint_command_to_ros(command, point, error));
  EXPECT_TRUE(point.positions.empty());
  EXPECT_TRUE(point.velocities.empty());
  EXPECT_TRUE(point.accelerations.empty());

  const auto round_trip = moon_jtac_controller::joint_command_from_ros(point);
  EXPECT_FALSE(round_trip.position_available);
  EXPECT_FALSE(round_trip.velocity_available);
  EXPECT_FALSE(round_trip.acceleration_available);
  EXPECT_TRUE(round_trip.position.empty());
  EXPECT_TRUE(round_trip.velocity.empty());
  EXPECT_TRUE(round_trip.acceleration.empty());

  // 只有位置可用时，只导出位置；速度和加速度仍保持不可用。
  command.position_available = true;
  point = trajectory_msgs::msg::JointTrajectoryPoint{};
  ASSERT_TRUE(moon_jtac_controller::joint_command_to_ros(command, point, error));
  EXPECT_EQ(point.positions, (std::vector<double>{1.0, 2.0}));
  EXPECT_TRUE(point.velocities.empty());
  EXPECT_TRUE(point.accelerations.empty());
  const auto position_only = moon_jtac_controller::joint_command_from_ros(point);
  EXPECT_TRUE(position_only.position_available);
  EXPECT_FALSE(position_only.velocity_available);
  EXPECT_FALSE(position_only.acceleration_available);
}

TEST(RosConversionsTest, available_flag_with_empty_array_is_rejected)
{
  {
    admittance_controller::JointCommand command;
    command.position_available = true;
    trajectory_msgs::msg::JointTrajectoryPoint point;
    moon_jtac_controller::ConversionError error;
    EXPECT_FALSE(moon_jtac_controller::joint_command_to_ros(command, point, error));
    EXPECT_EQ(error.code, ConversionErrorCode::InconsistentAvailability);
    EXPECT_EQ(error.field, "position");
    EXPECT_TRUE(point.positions.empty());
  }
  {
    admittance_controller::JointCommand command;
    command.position = {0.0};
    command.position_available = true;
    command.velocity_available = true;
    trajectory_msgs::msg::JointTrajectoryPoint point;
    moon_jtac_controller::ConversionError error;
    EXPECT_FALSE(moon_jtac_controller::joint_command_to_ros(command, point, error));
    EXPECT_EQ(error.code, ConversionErrorCode::InconsistentAvailability);
    EXPECT_EQ(error.field, "velocity");
    EXPECT_TRUE(point.positions.empty());
    EXPECT_TRUE(point.velocities.empty());
  }
  {
    admittance_controller::JointCommand command;
    command.position = {0.0};
    command.position_available = true;
    command.velocity = {0.0};
    command.velocity_available = true;
    command.acceleration_available = true;
    trajectory_msgs::msg::JointTrajectoryPoint point;
    moon_jtac_controller::ConversionError error;
    EXPECT_FALSE(moon_jtac_controller::joint_command_to_ros(command, point, error));
    EXPECT_EQ(error.code, ConversionErrorCode::InconsistentAvailability);
    EXPECT_EQ(error.field, "acceleration");
    EXPECT_TRUE(point.positions.empty());
    EXPECT_TRUE(point.velocities.empty());
    EXPECT_TRUE(point.accelerations.empty());
  }
}

TEST(RosConversionsTest, tolerance_request_preserves_zero_negative_and_positive)
{
  control_msgs::msg::JointTolerance message;
  message.name = "joint_a";
  message.position = 0.0;
  message.velocity = -1.0;
  message.acceleration = 0.25;

  const auto request = moon_jtac_controller::joint_tolerance_from_ros(message);
  EXPECT_EQ(request.joint, "joint_a");
  EXPECT_DOUBLE_EQ(request.position, 0.0);
  EXPECT_DOUBLE_EQ(request.velocity, -1.0);
  EXPECT_DOUBLE_EQ(request.acceleration, 0.25);

  const auto restored = moon_jtac_controller::joint_tolerance_to_ros(request);
  EXPECT_EQ(restored.name, message.name);
  EXPECT_DOUBLE_EQ(restored.position, message.position);
  EXPECT_DOUBLE_EQ(restored.velocity, message.velocity);
  EXPECT_DOUBLE_EQ(restored.acceleration, message.acceleration);
}

TEST(RosConversionsTest, round_trip_preserves_validator_rejection_and_location)
{
  {
    Goal goal = make_goal();
    expect_same_validation("valid", goal);
  }
  {
    Goal goal = make_goal();
    goal.trajectory.points.clear();
    expect_same_validation("empty points", goal);
  }
  {
    Goal goal = make_goal();
    goal.trajectory.points[0].positions.clear();
    expect_same_validation("missing positions", goal);
  }
  {
    Goal goal = make_goal();
    goal.trajectory.points[0].positions[0] =
      std::numeric_limits<double>::quiet_NaN();
    expect_same_validation("non-finite position", goal);
  }
  {
    Goal goal = make_goal();
    goal.trajectory.points[0].time_from_start.nanosec = 1000000000;
    expect_same_validation("point nanosec out of range", goal);
  }
  {
    Goal goal = make_goal();
    goal.trajectory.points[0].time_from_start.sec = -1;
    expect_same_validation("negative point time", goal);
  }
  {
    Goal goal = make_goal();
    goal.trajectory.header.stamp.sec = -1;
    expect_same_validation("negative stamp", goal);
  }
  {
    Goal goal = make_goal();
    goal.trajectory.header.stamp.nanosec = 1000000000;
    expect_same_validation("stamp nanosec out of range", goal);
  }
  {
    Goal goal = make_goal();
    goal.trajectory.points[1].time_from_start.sec =
      std::numeric_limits<std::int32_t>::max();
    expect_same_validation("huge time", goal);
  }
  {
    Goal goal = make_goal();
    goal.trajectory.joint_names = {"joint_a", "joint_unknown"};
    expect_same_validation("unknown trajectory joint", goal);
  }
  {
    Goal goal = make_goal();
    goal.trajectory.joint_names = {"joint_a", "joint_a"};
    expect_same_validation("duplicate trajectory joint", goal);
  }
  {
    Goal goal = make_goal();
    control_msgs::msg::JointTolerance tolerance;
    tolerance.name = "joint_unknown";
    goal.path_tolerance.push_back(tolerance);
    expect_same_validation("unknown tolerance joint", goal);
  }
  {
    Goal goal = make_goal();
    control_msgs::msg::JointTolerance tolerance;
    tolerance.name = "joint_a";
    goal.path_tolerance.push_back(tolerance);
    goal.path_tolerance.push_back(tolerance);
    expect_same_validation("duplicate tolerance joint", goal);
  }
  {
    Goal goal = make_goal();
    control_msgs::msg::JointTolerance tolerance;
    tolerance.name = "joint_a";
    tolerance.position = 0.0;
    tolerance.velocity = -1.0;
    tolerance.acceleration = 0.0;
    goal.path_tolerance.push_back(tolerance);
    control_msgs::msg::JointTolerance target;
    target.name = "joint_b";
    target.position = 0.5;
    target.velocity = 0.0;
    target.acceleration = -1.0;
    goal.goal_tolerance.push_back(target);
    expect_same_validation("tolerance 0/-1/positive", goal);
  }
  {
    Goal goal = make_goal();
    control_msgs::msg::JointTolerance tolerance;
    tolerance.name = "joint_a";
    tolerance.position = -0.5;
    goal.path_tolerance.push_back(tolerance);
    expect_same_validation("tolerance illegal negative", goal);
  }
  {
    Goal goal = make_goal();
    control_msgs::msg::JointTolerance tolerance;
    tolerance.name = "joint_a";
    tolerance.acceleration = 0.1;
    goal.path_tolerance.push_back(tolerance);
    expect_same_validation("positive acceleration tolerance", goal);
  }
  {
    Goal goal = make_goal();
    control_msgs::msg::JointTolerance tolerance;
    tolerance.name = "";
    goal.path_tolerance.push_back(tolerance);
    expect_same_validation("empty tolerance joint name", goal);
  }
  {
    Goal goal = make_goal();
    control_msgs::msg::JointTolerance tolerance;
    tolerance.name = "joint_a";
    tolerance.position = std::numeric_limits<double>::quiet_NaN();
    goal.path_tolerance.push_back(tolerance);
    expect_same_validation("non-finite tolerance", goal);
  }
  {
    Goal goal = make_goal();
    goal.trajectory.points[0].effort = {0.0, 0.0};
    expect_same_validation("effort provided", goal);
  }
  {
    Goal goal = make_goal();
    goal.trajectory.points[1].velocities.clear();
    expect_same_validation("inconsistent derivative fields", goal);
  }
  {
    Goal goal = make_goal();
    goal.trajectory.points[0].time_from_start.sec = 1;
    goal.trajectory.points[1].time_from_start.sec = 3;
    TrajectoryStartState start;
    start.position = {0.1, 0.2};
    start.velocity = {0.0, 0.0};
    expect_same_validation("delayed first point", goal, &start);
  }
}
