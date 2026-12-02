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

// ROS 侧轨迹对照测试：保留 JTC 参考实现、结果映射和外部变换缓冲测试，
// 并验证 ROS Goal → 纯请求的转换不会改变验证/容差结果。

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "joint_trajectory_controller/trajectory.hpp"
#include "rclcpp/time.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

#include "moon_jtac_controller/external_transform_buffer.hpp"
#include "moon_jtac_controller/prepared_trajectory.hpp"
#include "moon_jtac_controller/result_mapping.hpp"
#include "moon_jtac_controller/ros_conversions.hpp"
#include "moon_jtac_controller/trajectory_sampler.hpp"
#include "moon_jtac_controller/trajectory_tolerances.hpp"
#include "moon_jtac_controller/trajectory_validator.hpp"
#include "moon_jtac_controller/types/trajectory_request.hpp"

namespace
{
using moon_jtac_controller::ConversionError;
using moon_jtac_controller::InterpolationType;
using moon_jtac_controller::JointLimits;
using moon_jtac_controller::JointToleranceRequest;
using moon_jtac_controller::make_trajectory_time_from_nanoseconds;
using moon_jtac_controller::PreparedTrajectory;
using moon_jtac_controller::TrajectoryPoint;
using moon_jtac_controller::TrajectoryRequest;
using moon_jtac_controller::TrajectorySampler;
using moon_jtac_controller::TrajectoryStartState;
using moon_jtac_controller::TrajectoryTimeKind;
using moon_jtac_controller::TrajectoryValidationError;
using moon_jtac_controller::TrajectoryValidator;
using moon_jtac_controller::build_tolerance_snapshot;
using moon_jtac_controller::ToleranceDefaults;
using moon_jtac_controller::TrajectoryToleranceSnapshot;
using Goal = control_msgs::action::FollowJointTrajectory::Goal;

trajectory_msgs::msg::JointTrajectory make_trajectory()
{
  trajectory_msgs::msg::JointTrajectory trajectory;
  trajectory.joint_names = {"joint_b", "joint_a"};
  auto point = [](double time, double a, double b, double va, double vb) {
      trajectory_msgs::msg::JointTrajectoryPoint value;
      value.time_from_start.sec = static_cast<int32_t>(time);
      value.time_from_start.nanosec =
        static_cast<uint32_t>((time - std::floor(time)) * 1e9);
      value.positions = {b, a};  // 输入顺序为 joint_b, joint_a
      value.velocities = {vb, va};
      return value;
    };
  trajectory.points.push_back(point(0.0, 0.1, 0.2, 0.0, 0.0));
  trajectory.points.push_back(point(1.0, 0.5, 0.6, 0.4, 0.4));
  trajectory.points.push_back(point(2.0, 0.9, 1.0, 0.0, 0.0));
  return trajectory;
}

JointLimits make_limits()
{
  JointLimits limits;
  limits.min_position = {-1.0, -1.0};
  limits.max_position = {2.0, 2.0};
  limits.max_velocity = {1.0, 1.0};
  limits.max_acceleration = {5.0, 5.0};
  return limits;
}

TrajectoryRequest pure_request_from_message(
  const trajectory_msgs::msg::JointTrajectory & trajectory)
{
  TrajectoryRequest request;
  ConversionError error;
  EXPECT_TRUE(moon_jtac_controller::trajectory_request_from_ros(
    trajectory, 0, request, error));
  return request;
}

void expect_same_prepared(
  const PreparedTrajectory & expected, const PreparedTrajectory & actual)
{
  ASSERT_EQ(expected.size(), actual.size());
  ASSERT_EQ(expected.joint_count(), actual.joint_count());
  ASSERT_EQ(expected.segments().size(), actual.segments().size());
  ASSERT_EQ(expected.interpolation(), actual.interpolation());
  for (size_t point = 0; point < expected.size(); ++point)
  {
    const auto & a = expected.waypoints()[point];
    const auto & b = actual.waypoints()[point];
    EXPECT_DOUBLE_EQ(a.time, b.time);
    EXPECT_EQ(a.position, b.position);
    EXPECT_EQ(a.velocity, b.velocity);
    EXPECT_EQ(a.acceleration, b.acceleration);
  }
  for (size_t segment = 0; segment < expected.segments().size(); ++segment)
  {
    const auto & a = expected.segments()[segment];
    const auto & b = actual.segments()[segment];
    EXPECT_DOUBLE_EQ(a.start_time, b.start_time);
    EXPECT_DOUBLE_EQ(a.duration, b.duration);
    EXPECT_EQ(a.type, b.type);
    ASSERT_EQ(a.coefficients.size(), b.coefficients.size());
    for (size_t joint = 0; joint < a.coefficients.size(); ++joint)
    {
      EXPECT_EQ(a.coefficients[joint], b.coefficients[joint]);
    }
  }
}

void expect_same_tolerance_snapshot(
  const TrajectoryToleranceSnapshot & expected,
  const TrajectoryToleranceSnapshot & actual)
{
  EXPECT_DOUBLE_EQ(expected.action_goal_time_tolerance, actual.action_goal_time_tolerance);
  EXPECT_DOUBLE_EQ(expected.completion_timeout, actual.completion_timeout);
  const auto same = [](const auto & a, const auto & b) {
      EXPECT_EQ(a.position.enabled, b.position.enabled);
      EXPECT_DOUBLE_EQ(a.position.value, b.position.value);
      EXPECT_EQ(a.position.source, b.position.source);
      EXPECT_EQ(a.velocity.enabled, b.velocity.enabled);
      EXPECT_DOUBLE_EQ(a.velocity.value, b.velocity.value);
      EXPECT_EQ(a.velocity.source, b.velocity.source);
      EXPECT_EQ(a.acceleration.enabled, b.acceleration.enabled);
      EXPECT_DOUBLE_EQ(a.acceleration.value, b.acceleration.value);
      EXPECT_EQ(a.acceleration.source, b.acceleration.source);
      EXPECT_EQ(a.continuous, b.continuous);
    };
  ASSERT_EQ(expected.path.size(), actual.path.size());
  ASSERT_EQ(expected.goal.size(), actual.goal.size());
  ASSERT_EQ(expected.following.size(), actual.following.size());
  ASSERT_EQ(expected.completion.size(), actual.completion.size());
  for (size_t joint = 0; joint < expected.path.size(); ++joint)
  {
    same(expected.path[joint], actual.path[joint]);
    same(expected.goal[joint], actual.goal[joint]);
    same(expected.following[joint], actual.following[joint]);
    same(expected.completion[joint], actual.completion[joint]);
  }
}
}  // namespace
TEST(JtcReferenceTest, cubic_and_quintic_match_installed_jtc_2_54_1)
{
  for (const bool quintic : {false, true})
  {
    trajectory_msgs::msg::JointTrajectory trajectory;
    trajectory.joint_names = {"joint_a"};
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions = {0.1};
    point.velocities = {0.2};
    point.time_from_start.sec = 0;
    if (quintic)
    {
      point.accelerations = {0.1};
    }
    trajectory.points.push_back(point);
    point.positions = {0.5};
    point.velocities = {0.3};
    point.time_from_start.sec = 1;
    if (quintic)
    {
      point.accelerations = {-0.1};
    }
    trajectory.points.push_back(point);

    TrajectoryValidator validator;
    PreparedTrajectory prepared;
    TrajectoryValidationError error;
    TrajectoryRequest request;
    ConversionError conversion_error;
    ASSERT_TRUE(moon_jtac_controller::trajectory_request_from_ros(
      trajectory, 0, request, conversion_error));
    // 本用例只比较插值公式，刻意使用 JTC 参考中的非零末速度；
    // 因此显式放宽末端速度接收阈值（真实目标默认会被拒绝）。
    JointLimits comparison_limits;
    comparison_limits.endpoint_velocity_tolerance = 0.5;
    ASSERT_TRUE(validator.validate(
      request, {"joint_a"}, comparison_limits, prepared, error)) << error.format();
    EXPECT_EQ(
      prepared.interpolation(),
      quintic ? InterpolationType::Quintic : InterpolationType::Cubic);

    joint_trajectory_controller::Trajectory jtc;
    trajectory_msgs::msg::JointTrajectoryPoint start;
    start.positions = {0.1};
    start.velocities = {0.2};
    trajectory_msgs::msg::JointTrajectoryPoint end;
    end.positions = {0.5};
    end.velocities = {0.3};
    if (quintic)
    {
      start.accelerations = {0.1};
      end.accelerations = {-0.1};
    }
    const rclcpp::Time time_a(0);
    const rclcpp::Time time_b(1000000000LL);

    TrajectorySampler sampler;
    for (const double sample_time : {0.0, 0.25, 0.5, 0.75, 1.0})
    {
      trajectory_msgs::msg::JointTrajectoryPoint expected;
      jtc.interpolate_between_points(
        time_a, start, time_b, end,
        rclcpp::Time(static_cast<int64_t>(sample_time * 1e9)), expected);
      const auto actual = sampler.sample(prepared, sample_time);

      ASSERT_EQ(expected.positions.size(), 1u);
      ASSERT_EQ(expected.velocities.size(), 1u);
      EXPECT_NEAR(actual.position[0], expected.positions[0], 1e-12);
      EXPECT_NEAR(actual.velocity[0], expected.velocities[0], 1e-12);
      if (expected.accelerations.size() == 1u)
      {
        EXPECT_NEAR(actual.acceleration[0], expected.accelerations[0], 1e-12);
      }
    }
  }
}
TEST(ResultMappingTest, separates_terminal_state_from_error_code)
{
  using admittance_controller::StopReason;
  using moon_jtac_controller::GoalOutcome;
  using moon_jtac_controller::map_action_result;
  using moon_jtac_controller::result_code::kProjectCompletionCondition;
  using moon_jtac_controller::result_code::kProjectCompletionTimeout;
  using moon_jtac_controller::result_code::kProjectDeactivated;
  using moon_jtac_controller::result_code::kProjectForceLimit;
  using moon_jtac_controller::result_code::kProjectNumericalFailure;
  using moon_jtac_controller::result_code::kProjectParameterChanged;
  using moon_jtac_controller::result_code::kProjectStopNotConfirmed;
  constexpr int32_t kSuccessful = control_msgs::action::FollowJointTrajectory::Result::SUCCESSFUL;
  constexpr int32_t kInvalidGoal = control_msgs::action::FollowJointTrajectory::Result::INVALID_GOAL;
  constexpr int32_t kPath = control_msgs::action::FollowJointTrajectory::Result::PATH_TOLERANCE_VIOLATED;
  constexpr int32_t kGoal = control_msgs::action::FollowJointTrajectory::Result::GOAL_TOLERANCE_VIOLATED;

  auto result = map_action_result(GoalOutcome::Succeeded, StopReason::None, StopReason::None);
  EXPECT_EQ(result.error_code, kSuccessful);
  EXPECT_FALSE(result.stop_unconfirmed);

  // 取消是 CANCELED 终态，error_code 仍为 0，不能借用 INVALID_GOAL。
  result = map_action_result(GoalOutcome::Cancelled, StopReason::Cancel, StopReason::None);
  EXPECT_EQ(result.error_code, kSuccessful);
  EXPECT_FALSE(result.stop_unconfirmed);

  result = map_action_result(
    GoalOutcome::Aborted, StopReason::PathToleranceViolation, StopReason::None);
  EXPECT_EQ(result.error_code, kPath);
  result = map_action_result(
    GoalOutcome::Aborted, StopReason::GoalToleranceViolation, StopReason::None);
  EXPECT_EQ(result.error_code, kGoal);
  result = map_action_result(
    GoalOutcome::Aborted, StopReason::GoalTimeToleranceViolation, StopReason::None);
  EXPECT_EQ(result.error_code, kGoal);
  result = map_action_result(
    GoalOutcome::Aborted, StopReason::StartRejected, StopReason::None);
  EXPECT_EQ(result.error_code, kInvalidGoal);
  result = map_action_result(
    GoalOutcome::Aborted, StopReason::OldHeaderTimestamp, StopReason::None);
  EXPECT_EQ(
    result.error_code,
    control_msgs::action::FollowJointTrajectory::Result::OLD_HEADER_TIMESTAMP);

  // 官方码未覆盖的内部/硬件原因使用项目扩展码，不能冒充官方常量。
  result = map_action_result(
    GoalOutcome::Aborted, StopReason::ForceLimit, StopReason::None);
  EXPECT_EQ(result.error_code, kProjectForceLimit);
  EXPECT_TRUE(moon_jtac_controller::is_project_error_code(result.error_code));
  result = map_action_result(
    GoalOutcome::Aborted, StopReason::NumericalFailure, StopReason::None);
  EXPECT_EQ(result.error_code, kProjectNumericalFailure);
  result = map_action_result(
    GoalOutcome::Aborted, StopReason::GoalCompletionTimeout, StopReason::None);
  EXPECT_EQ(result.error_code, kProjectCompletionTimeout);
  result = map_action_result(
    GoalOutcome::Aborted, StopReason::CompletionConditionNotSatisfied, StopReason::None);
  EXPECT_EQ(result.error_code, kProjectCompletionCondition);
  result = map_action_result(
    GoalOutcome::Aborted, StopReason::ParameterChanged, StopReason::None);
  EXPECT_EQ(result.error_code, kProjectParameterChanged);
  EXPECT_STREQ(result.code_name, "PROJECT_PARAMETER_CHANGED");
  EXPECT_TRUE(moon_jtac_controller::is_project_error_code(result.error_code));
  result = map_action_result(
    GoalOutcome::Aborted, StopReason::FtInputInvalid, StopReason::None);
  EXPECT_EQ(
    result.error_code,
    moon_jtac_controller::result_code::kProjectFtInputInvalid);
  EXPECT_STREQ(result.code_name, "PROJECT_FT_INPUT_INVALID");
  EXPECT_NE(result.error_code, kProjectForceLimit);

  // 原始失败与停止失败分别保留；停止未确认优先决定扩展码和提示。
  result = map_action_result(
    GoalOutcome::Aborted, StopReason::PathToleranceViolation, StopReason::WriteFailure);
  EXPECT_EQ(result.error_code, kProjectStopNotConfirmed);
  EXPECT_TRUE(result.stop_unconfirmed);
  result = map_action_result(
    GoalOutcome::Aborted, StopReason::Cancel, StopReason::StopConfirmationTimeout);
  EXPECT_EQ(result.error_code, kProjectStopNotConfirmed);
  EXPECT_TRUE(result.stop_unconfirmed);
  result = map_action_result(
    GoalOutcome::Aborted, StopReason::None, StopReason::Deactivated);
  EXPECT_EQ(result.error_code, kProjectDeactivated);
  EXPECT_TRUE(result.stop_unconfirmed);
}
TEST(ResultMappingTest, project_codes_are_moveit_client_compatible)
{
  using namespace moon_jtac_controller::result_code;
  // 模拟 MoveIt 按 FollowJointTrajectory error_code 分类的客户端行为：
  // 只有 0 成功，官方 -4/-5 有专门语义，其余非零一律失败并记录未知码。
  const auto classify = [](int32_t code) {
      if (code ==
        control_msgs::action::FollowJointTrajectory::Result::SUCCESSFUL)
      {
        return 0;
      }
      if (
        code ==
        control_msgs::action::FollowJointTrajectory::Result::PATH_TOLERANCE_VIOLATED)
      {
        return 1;
      }
      if (
        code ==
        control_msgs::action::FollowJointTrajectory::Result::GOAL_TOLERANCE_VIOLATED)
      {
        return 2;
      }
      return 3;  // 其它失败；客户端不应把它当作成功或官方容差码
    };

  const int32_t project_codes[] = {
    kProjectForceLimit,
    kProjectAdmittanceLimit,
    kProjectKinematicsFailure,
    kProjectNumericalFailure,
    kProjectFollowingError,
    kProjectCommandConstraint,
    kProjectCommandWriteFailure,
    kProjectFeedbackUnavailable,
    kProjectExecutionNotReady,
    kProjectStopNotConfirmed,
    kProjectCompletionCondition,
    kProjectCompletionTimeout,
    kProjectPeriodAnomaly,
    kProjectDeactivated,
    kProjectInternalError,
    kProjectParameterChanged,
    kProjectFtInputInvalid,
  };
  for (const int32_t code : project_codes)
  {
    EXPECT_LT(code, -1000);
    EXPECT_TRUE(moon_jtac_controller::is_project_error_code(code));
    EXPECT_EQ(classify(code), 3);
    EXPECT_NE(
      code, control_msgs::action::FollowJointTrajectory::Result::SUCCESSFUL);
    EXPECT_NE(
      code, control_msgs::action::FollowJointTrajectory::Result::INVALID_GOAL);
    EXPECT_NE(
      code,
      control_msgs::action::FollowJointTrajectory::Result::INVALID_JOINTS);
    EXPECT_NE(
      code,
      control_msgs::action::FollowJointTrajectory::Result::OLD_HEADER_TIMESTAMP);
    EXPECT_NE(
      code,
      control_msgs::action::FollowJointTrajectory::Result::PATH_TOLERANCE_VIOLATED);
    EXPECT_NE(
      code,
      control_msgs::action::FollowJointTrajectory::Result::GOAL_TOLERANCE_VIOLATED);
  }
}
TEST(ExternalTransformBufferTest, rejects_missing_invalid_and_stale_input)
{
  moon_jtac_controller::ExternalTransformBuffer buffer;
  Eigen::Isometry3d output;
  const auto start = moon_jtac_controller::ExternalTransformBuffer::TimePoint{};
  EXPECT_FALSE(buffer.read(start, 0.5, output));

  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  transform.translation().x() = 1.25;
  buffer.update(transform, start);
  EXPECT_TRUE(buffer.read(
    start + std::chrono::milliseconds(100), 0.5, output));
  EXPECT_DOUBLE_EQ(output.translation().x(), 1.25);
  // 断流超过有效期后不能继续使用旧变换。
  EXPECT_FALSE(buffer.read(
    start + std::chrono::milliseconds(1000), 0.5, output));
  EXPECT_FALSE(buffer.read(start, 0.0, output));

  // 非有限输入被忽略；上一份有效样本仍按其时间戳参与过期判断。
  const auto received = start + std::chrono::milliseconds(2000);
  transform.translation().x() = 2.5;
  buffer.update(transform, received);
  Eigen::Isometry3d invalid = Eigen::Isometry3d::Identity();
  invalid.translation().x() = std::numeric_limits<double>::quiet_NaN();
  buffer.update(invalid, received + std::chrono::milliseconds(10));
  EXPECT_TRUE(buffer.read(
    received + std::chrono::milliseconds(20), 0.5, output));
  EXPECT_DOUBLE_EQ(output.translation().x(), 2.5);
}
TEST(ExternalTransformBufferTest, concurrent_update_and_read_are_consistent)
{
  moon_jtac_controller::ExternalTransformBuffer buffer;
  std::atomic<bool> writer_done{false};
  std::atomic<bool> consistent{true};
  std::atomic<int> reads{0};
  constexpr int kUpdates = 5000;

  std::thread writer([&buffer, &writer_done]() {
      for (int value = 1; value <= kUpdates; ++value)
      {
        Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
        transform.translation().x() = static_cast<double>(value);
        buffer.update(transform, std::chrono::steady_clock::now());
      }
      writer_done.store(true, std::memory_order_release);
    });
  std::thread reader([&buffer, &writer_done, &consistent, &reads]() {
      while (!writer_done.load(std::memory_order_acquire) || reads.load() < 10)
      {
        Eigen::Isometry3d transform;
        if (buffer.read(
              std::chrono::steady_clock::now(), 60.0, transform))
        {
          const double x = transform.translation().x();
          if (
            !std::isfinite(x) || x < 0.0 || x > static_cast<double>(kUpdates) ||
            std::abs(x - std::round(x)) > 1e-9)
          {
            consistent.store(false, std::memory_order_release);
          }
          reads.fetch_add(1, std::memory_order_relaxed);
        }
      }
    });
  writer.join();
  reader.join();
  EXPECT_TRUE(consistent.load(std::memory_order_acquire));
  EXPECT_GT(reads.load(), 0);
}

TEST(RosConversionComparisonTest, validator_results_match_for_goal_and_pure_request)
{
  // 独立构造纯请求（不调用转换层），再与 ROS Goal 转换后的验证结果对照。
  const auto build_pure = [](const trajectory_msgs::msg::JointTrajectory & trajectory) {
      TrajectoryRequest request;
      request.joint_names = trajectory.joint_names;
      for (const auto & source : trajectory.points)
      {
        TrajectoryPoint point;
        point.positions = source.positions;
        point.velocities = source.velocities;
        point.accelerations = source.accelerations;
        point.efforts = source.effort;
        point.positions_provided = !source.positions.empty();
        point.velocities_provided = !source.velocities.empty();
        point.accelerations_provided = !source.accelerations.empty();
        point.effort_provided = !source.effort.empty();
        if (
          source.time_from_start.nanosec < 1000000000u &&
          static_cast<int64_t>(source.time_from_start.sec) * 1000000000LL +
            source.time_from_start.nanosec >=
          std::numeric_limits<int64_t>::min())
        {
          static_cast<void>(make_trajectory_time_from_nanoseconds(
            static_cast<int64_t>(source.time_from_start.sec) * 1000000000LL +
              source.time_from_start.nanosec,
            TrajectoryTimeKind::Duration, point.time_from_start));
        } else
        {
          point.time_from_start.sec = source.time_from_start.sec;
          point.time_from_start.nanosec = source.time_from_start.nanosec;
          point.time_from_start.valid = false;
        }
        request.points.push_back(std::move(point));
      }
      return request;
    };

  const auto compare = [&](const trajectory_msgs::msg::JointTrajectory & trajectory,
                           const TrajectoryStartState * start) {
      Goal goal;
      goal.trajectory = trajectory;
      TrajectoryRequest converted;
      ConversionError conversion_error;
      static_cast<void>(moon_jtac_controller::trajectory_request_from_ros(
          goal, 0, converted, conversion_error));
      const TrajectoryRequest pure = build_pure(trajectory);

      TrajectoryValidator validator;
      PreparedTrajectory prepared_from_goal;
      PreparedTrajectory prepared_from_pure;
      TrajectoryValidationError goal_error;
      TrajectoryValidationError pure_error;
      const bool goal_ok = validator.validate(
        converted, {"joint_a", "joint_b"}, make_limits(), prepared_from_goal,
        goal_error, start);
      const bool pure_ok = validator.validate(
        pure, {"joint_a", "joint_b"}, make_limits(), prepared_from_pure,
        pure_error, start);
      EXPECT_EQ(goal_ok, pure_ok);
      EXPECT_EQ(goal_error.field, pure_error.field);
      EXPECT_EQ(goal_error.point, pure_error.point);
      EXPECT_EQ(goal_error.joint, pure_error.joint);
      if (goal_ok && pure_ok)
      {
        expect_same_prepared(prepared_from_goal, prepared_from_pure);
      }
    };

  compare(make_trajectory(), nullptr);

  auto missing_velocity = make_trajectory();
  missing_velocity.points[1].velocities.clear();
  compare(missing_velocity, nullptr);

  auto non_finite = make_trajectory();
  non_finite.points[1].positions[0] = std::numeric_limits<double>::quiet_NaN();
  compare(non_finite, nullptr);

  auto negative_time = make_trajectory();
  negative_time.points[0].time_from_start.sec = -1;
  negative_time.points[0].time_from_start.nanosec = 0;
  compare(negative_time, nullptr);

  auto bad_nanosec = make_trajectory();
  bad_nanosec.points[1].time_from_start.nanosec = 1000000000;
  compare(bad_nanosec, nullptr);

  auto delayed = make_trajectory();
  delayed.points[0].time_from_start.sec = 1;
  delayed.points[1].time_from_start.sec = 2;
  delayed.points[2].time_from_start.sec = 3;
  TrajectoryStartState start;
  start.position = {0.05, 0.1};
  start.position_tolerance = 0.01;
  start.velocity_tolerance = 0.01;
  compare(delayed, &start);
}

TEST(RosConversionComparisonTest, tolerance_snapshot_matches_for_goal_and_pure_request)
{
  Goal goal;
  control_msgs::msg::JointTolerance path;
  path.name = "joint_a";
  path.position = 0.5;
  path.velocity = 0.2;
  path.acceleration = -1.0;
  goal.path_tolerance.push_back(path);
  control_msgs::msg::JointTolerance target;
  target.name = "joint_b";
  target.position = 0.06;
  target.velocity = -1.0;
  target.acceleration = 0.0;
  goal.goal_tolerance.push_back(target);
  goal.goal_time_tolerance.sec = 0;
  goal.goal_time_tolerance.nanosec = 500000000;

  TrajectoryRequest converted;
  ConversionError conversion_error;
  ASSERT_TRUE(moon_jtac_controller::trajectory_request_from_ros(
    goal, 0, converted, conversion_error));

  TrajectoryRequest pure = converted;
  // 独立改写容差值，确认快照只依赖纯字段。
  pure.path_tolerance[0].position = 0.5;
  pure.path_tolerance[0].velocity = 0.2;
  pure.path_tolerance[0].acceleration = -1.0;

  ToleranceDefaults defaults;
  defaults.path_position = 0.1;
  defaults.path_position_per_joint = {0.0, 0.2};
  defaults.goal_position = 0.01;
  defaults.goal_position_per_joint = {0.03, 0.0};
  defaults.goal_velocity = 0.01;
  defaults.following_position = 0.1;
  defaults.following_position_per_joint = {0.0, 0.2};
  defaults.completion_position = 0.02;
  defaults.completion_velocity = 0.01;
  defaults.completion_timeout = 1.0;

  TrajectoryToleranceSnapshot from_conversion;
  TrajectoryToleranceSnapshot from_pure;
  TrajectoryValidationError error;
  ASSERT_TRUE(build_tolerance_snapshot(
    converted, {"joint_a", "joint_b"}, defaults, {false, true}, from_conversion,
    error)) << error.format();
  ASSERT_TRUE(build_tolerance_snapshot(
    pure, {"joint_a", "joint_b"}, defaults, {false, true}, from_pure, error))
    << error.format();
  expect_same_tolerance_snapshot(from_conversion, from_pure);
}

TEST(RosConversionComparisonTest, time_errors_survive_conversion_and_validation)
{
  TrajectoryValidator validator;
  PreparedTrajectory prepared;
  TrajectoryValidationError error;

  {
    // 轨迹点纳秒越界：转换层定位到点，纯验证层拒绝同一字段/点。
    Goal goal;
    goal.trajectory = make_trajectory();
    goal.trajectory.points[1].time_from_start.nanosec = 1000000000;
    TrajectoryRequest request;
    ConversionError conversion_error;
    EXPECT_FALSE(moon_jtac_controller::trajectory_request_from_ros(
      goal, 0, request, conversion_error));
    EXPECT_EQ(conversion_error.point, 1u);
    EXPECT_NE(conversion_error.field.find("time_from_start"), std::string::npos);
    EXPECT_FALSE(request.points[1].time_from_start.valid);
    EXPECT_FALSE(validator.validate(
      request, {"joint_a", "joint_b"}, make_limits(), prepared, error));
    EXPECT_EQ(error.point, 1u);
    EXPECT_NE(error.field.find("time_from_start"), std::string::npos);
  }

  {
    // 负轨迹点时间：编码合法（时长允许负值），由纯层拒绝。
    Goal goal;
    goal.trajectory = make_trajectory();
    goal.trajectory.points[0].time_from_start.sec = -1;
    goal.trajectory.points[0].time_from_start.nanosec = 0;
    TrajectoryRequest request;
    ConversionError conversion_error;
    EXPECT_TRUE(moon_jtac_controller::trajectory_request_from_ros(
      goal, 0, request, conversion_error));
    EXPECT_TRUE(request.points[0].time_from_start.valid);
    EXPECT_EQ(request.points[0].time_from_start.nanoseconds, -1000000000);
    EXPECT_FALSE(validator.validate(
      request, {"joint_a", "joint_b"}, make_limits(), prepared, error));
    EXPECT_EQ(error.point, 0u);
    EXPECT_NE(error.field.find("time_from_start"), std::string::npos);
  }

  {
    // 启动 stamp 为负：转换层置 start_time.valid=false，控制器按 OLD_HEADER_TIMESTAMP 处理。
    Goal goal;
    goal.trajectory = make_trajectory();
    goal.trajectory.header.stamp.sec = -1;
    TrajectoryRequest request;
    ConversionError conversion_error;
    EXPECT_FALSE(moon_jtac_controller::trajectory_request_from_ros(
      goal, 0, request, conversion_error));
    EXPECT_FALSE(request.start_time.valid);
    EXPECT_EQ(conversion_error.field, "trajectory.header.stamp");
  }

  {
    // goal_time_tolerance 为负：编码合法，由纯层拒绝。
    Goal goal;
    goal.trajectory = make_trajectory();
    goal.goal_time_tolerance.sec = -1;
    TrajectoryRequest request;
    ConversionError conversion_error;
    EXPECT_TRUE(moon_jtac_controller::trajectory_request_from_ros(
      goal, 0, request, conversion_error));
    EXPECT_FALSE(validator.validate(
      request, {"joint_a", "joint_b"}, make_limits(), prepared, error));
    EXPECT_EQ(error.field, "goal.goal_time_tolerance");
  }
}
