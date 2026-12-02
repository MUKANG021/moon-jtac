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

// 轨迹层纯数值测试：不初始化 rclcpp、不创建节点、不使用等待。

#include "moon_jtac_controller/configuration_record.hpp"
#include "moon_jtac_controller/external_transform_buffer.hpp"
#include "moon_jtac_controller/goal_context.hpp"
#include "moon_jtac_controller/feedback_snapshot.hpp"
#include "moon_jtac_controller/goal_ledger.hpp"
#include "moon_jtac_controller/parameter_snapshot.hpp"
#include "moon_jtac_controller/result_mapping.hpp"
#include "moon_jtac_controller/trajectory_sampler.hpp"
#include "moon_jtac_controller/trajectory_tolerances.hpp"
#include "moon_jtac_controller/trajectory_validator.hpp"
#include "moon_jtac_controller/triple_buffer.hpp"

#include "admittance_controller/brake_feasibility.hpp"
#include "admittance_controller/execution_state_machine.hpp"
#include "joint_trajectory_controller/trajectory.hpp"
#include "rclcpp/time.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <thread>

#include "gtest/gtest.h"

namespace
{
using moon_jtac_controller::GoalContext;
using moon_jtac_controller::GoalLedger;
using moon_jtac_controller::GoalOutcome;
using moon_jtac_controller::GoalPhase;
using moon_jtac_controller::evaluate_polynomial;
using moon_jtac_controller::InterpolationType;
using moon_jtac_controller::JointLimits;
using moon_jtac_controller::PreparedTrajectory;
using moon_jtac_controller::TrajectorySampler;
using moon_jtac_controller::TrajectoryStartState;
using moon_jtac_controller::TrajectoryValidationError;
using moon_jtac_controller::TrajectoryValidator;
using moon_jtac_controller::build_tolerance_snapshot;
using moon_jtac_controller::check_tolerances;
using moon_jtac_controller::JointTolerances;
using moon_jtac_controller::joint_error;
using moon_jtac_controller::ScalarTolerance;
using moon_jtac_controller::ToleranceDefaults;
using moon_jtac_controller::ToleranceSource;
using moon_jtac_controller::TrajectoryToleranceSnapshot;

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
}  // namespace

TEST(PerformanceTest, large_goal_validation_time_is_measured)
{
  // 5000 点、50 s、两关节，用于测量非实时准备成本；不创建 ROS 节点。
  trajectory_msgs::msg::JointTrajectory trajectory;
  trajectory.joint_names = {"joint_a", "joint_b"};
  constexpr int kPointCount = 5000;
  constexpr double kDuration = 50.0;
  for (int index = 0; index < kPointCount; ++index)
  {
    trajectory_msgs::msg::JointTrajectoryPoint point;
    const double fraction = static_cast<double>(index) / (kPointCount - 1);
    point.positions = {0.1 + 0.8 * fraction, 0.2 + 0.6 * fraction};
    const bool endpoint = index == 0 || index == kPointCount - 1;
    point.velocities = {endpoint ? 0.0 : 0.8 / kDuration,
                        endpoint ? 0.0 : 0.6 / kDuration};
    const double seconds = fraction * kDuration;
    point.time_from_start.sec = static_cast<int32_t>(seconds);
    point.time_from_start.nanosec = static_cast<uint32_t>(
      (seconds - static_cast<double>(point.time_from_start.sec)) * 1e9);
    trajectory.points.push_back(point);
  }

  TrajectoryValidator validator;
  PreparedTrajectory prepared;
  TrajectoryValidationError error;
  // 只测准备耗时；放宽加速度上限，避免 5000 点线性速度剖面的端点插值
  // 在该测试中触发数值超限。
  JointLimits limits = make_limits();
  limits.max_acceleration = {100.0, 100.0};
  limits.max_velocity = {10.0, 10.0};
  const auto start = std::chrono::steady_clock::now();
  ASSERT_TRUE(validator.validate(
    trajectory, {"joint_a", "joint_b"}, limits, prepared, error))
    << error.format();
  const double elapsed_s = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - start).count();
  std::cerr << "[perf] validate_" << kPointCount << "_points_s="
            << elapsed_s << std::endl;
  // 宽松上限只用于捕获数量级退化；实际值记录在测试报告。
  EXPECT_LT(elapsed_s, 5.0);
  EXPECT_EQ(prepared.size(), static_cast<size_t>(kPointCount));
}

TEST(PerformanceTest, sampling_cost_per_cycle_is_measured)
{
  trajectory_msgs::msg::JointTrajectory trajectory = make_trajectory();
  TrajectoryValidator validator;
  PreparedTrajectory prepared;
  TrajectoryValidationError error;
  ASSERT_TRUE(validator.validate(
    trajectory, {"joint_a", "joint_b"}, make_limits(), prepared, error))
    << error.format();

  TrajectorySampler sampler;
  std::vector<double> position(2, 0.0);
  std::vector<double> velocity(2, 0.0);
  std::vector<double> acceleration(2, 0.0);
  size_t segment = 0;
  bool at_end = false;
  moon_jtac_controller::ReferenceAccelerationSource source =
    moon_jtac_controller::ReferenceAccelerationSource::None;

  constexpr int kSamples = 200000;
  double total_s = 0.0;
  double max_s = 0.0;
  for (int index = 0; index < kSamples; ++index)
  {
    const double time =
      prepared.duration() * static_cast<double>(index) / (kSamples - 1);
    const auto start = std::chrono::steady_clock::now();
    ASSERT_TRUE(sampler.sample_into(
      prepared, time, position, velocity, acceleration, segment, at_end,
      &source));
    const double elapsed_s = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - start).count();
    total_s += elapsed_s;
    max_s = std::max(max_s, elapsed_s);
  }
  const double average_us = total_s / kSamples * 1e6;
  std::cerr << "[perf] sample_avg_us=" << average_us
            << " sample_max_us=" << max_s * 1e6 << std::endl;
  EXPECT_LT(average_us, 100.0);
  EXPECT_LT(max_s, 0.01);
}

TEST(TrajectoryValidatorTest, reorders_joints_and_prepares_immutable_trajectory)
{
  TrajectoryValidator validator;
  PreparedTrajectory prepared;
  TrajectoryValidationError error;
  ASSERT_TRUE(validator.validate(
    make_trajectory(), {"joint_a", "joint_b"}, make_limits(), prepared, error)) << error.format();
  ASSERT_EQ(prepared.joint_names(), (std::vector<std::string>{"joint_a", "joint_b"}));
  ASSERT_EQ(prepared.size(), 3u);
  EXPECT_DOUBLE_EQ(prepared.waypoints()[0].position[0], 0.1);
  EXPECT_DOUBLE_EQ(prepared.waypoints()[0].position[1], 0.2);
  EXPECT_DOUBLE_EQ(prepared.duration(), 2.0);
}

TEST(TrajectoryValidatorTest, rejects_missing_duplicate_and_unknown_joints)
{
  TrajectoryValidator validator;
  PreparedTrajectory prepared;
  TrajectoryValidationError error;

  auto missing = make_trajectory();
  missing.joint_names = {"joint_a"};
  missing.points[0].positions = {0.1};
  EXPECT_FALSE(validator.validate(
    missing, {"joint_a", "joint_b"}, make_limits(), prepared, error));

  auto duplicate = make_trajectory();
  duplicate.joint_names = {"joint_a", "joint_a"};
  EXPECT_FALSE(validator.validate(
    duplicate, {"joint_a", "joint_b"}, make_limits(), prepared, error));

  auto unknown = make_trajectory();
  unknown.joint_names = {"joint_a", "joint_c"};
  EXPECT_FALSE(validator.validate(
    unknown, {"joint_a", "joint_b"}, make_limits(), prepared, error));
}

TEST(TrajectoryValidatorTest, rejects_time_order_and_limit_violations)
{
  TrajectoryValidator validator;
  PreparedTrajectory prepared;
  TrajectoryValidationError error;

  auto bad_time = make_trajectory();
  bad_time.points[1].time_from_start.sec = 0;
  bad_time.points[1].time_from_start.nanosec = 0;
  EXPECT_FALSE(validator.validate(
    bad_time, {"joint_a", "joint_b"}, make_limits(), prepared, error));
  EXPECT_EQ(error.point, 1u);
  EXPECT_NE(error.field.find("time_from_start"), std::string::npos);

  auto bad_position = make_trajectory();
  bad_position.points[1].positions = {0.5, 3.0};
  EXPECT_FALSE(validator.validate(
    bad_position, {"joint_a", "joint_b"}, make_limits(), prepared, error));
  EXPECT_EQ(error.point, 1u);
  EXPECT_EQ(error.joint, "joint_a");
  EXPECT_NE(error.field.find("positions"), std::string::npos);

  auto bad_velocity = make_trajectory();
  for (auto & point : bad_velocity.points)
  {
    point.velocities = {0.0, 0.0};
  }
  bad_velocity.points[1].velocities = {5.0, 0.0};
  EXPECT_FALSE(validator.validate(
    bad_velocity, {"joint_a", "joint_b"}, make_limits(), prepared, error));
  EXPECT_EQ(error.point, 1u);
  EXPECT_EQ(error.joint, "joint_b");

  auto bad_lengths = make_trajectory();
  bad_lengths.points[1].positions = {0.5};
  EXPECT_FALSE(validator.validate(
    bad_lengths, {"joint_a", "joint_b"}, make_limits(), prepared, error));
  EXPECT_EQ(error.point, 1u);
  EXPECT_NE(error.field.find("positions"), std::string::npos);
}

TEST(TrajectoryValidatorTest, rejects_unbounded_point_count_and_duration)
{
  TrajectoryValidator validator;
  PreparedTrajectory prepared;
  TrajectoryValidationError error;
  auto limits = make_limits();

  limits.max_points = 2;
  EXPECT_FALSE(validator.validate(
    make_trajectory(), {"joint_a", "joint_b"}, limits, prepared, error));
  EXPECT_EQ(error.field, "trajectory.points");
  EXPECT_NE(error.reason.find("超过上限"), std::string::npos);

  limits = make_limits();
  limits.max_duration = 1.0;
  EXPECT_FALSE(validator.validate(
    make_trajectory(), {"joint_a", "joint_b"}, limits, prepared, error));
  EXPECT_EQ(error.field, "trajectory.duration");
}

TEST(TrajectoryValidatorTest, rejects_effort_and_inconsistent_derivative_fields)
{
  TrajectoryValidator validator;
  PreparedTrajectory prepared;
  TrajectoryValidationError error;

  auto effort = make_trajectory();
  effort.points[1].effort = {0.1, 0.2};
  EXPECT_FALSE(validator.validate(
    effort, {"joint_a", "joint_b"}, make_limits(), prepared, error));
  EXPECT_EQ(error.point, 1u);
  EXPECT_NE(error.field.find("effort"), std::string::npos);

  auto position_only = make_trajectory();
  for (auto & point : position_only.points)
  {
    point.velocities.clear();
  }
  EXPECT_FALSE(validator.validate(
    position_only, {"joint_a", "joint_b"}, make_limits(), prepared, error));
  EXPECT_EQ(error.point, 0u);
  EXPECT_EQ(error.field, "trajectory.points[0].velocities");

  auto acceleration_without_velocity = make_trajectory();
  for (auto & point : acceleration_without_velocity.points)
  {
    point.velocities.clear();
    point.accelerations = {0.0, 0.0};
  }
  EXPECT_FALSE(validator.validate(
    acceleration_without_velocity, {"joint_a", "joint_b"}, make_limits(), prepared,
    error));
  EXPECT_EQ(error.point, 0u);
  EXPECT_EQ(error.field, "trajectory.points[0].velocities");

  auto acceleration_format = make_trajectory();
  acceleration_format.points[0].accelerations = {0.1, 0.1};
  acceleration_format.points[1].accelerations = {0.1, 0.1};
  EXPECT_FALSE(validator.validate(
    acceleration_format, {"joint_a", "joint_b"}, make_limits(), prepared, error));
  EXPECT_EQ(error.point, 2u);
  EXPECT_NE(error.field.find("accelerations"), std::string::npos);
}

TEST(TrajectoryValidatorTest, locates_non_finite_values_and_bad_timestamps)
{
  TrajectoryValidator validator;
  PreparedTrajectory prepared;
  TrajectoryValidationError error;

  auto non_finite = make_trajectory();
  for (auto & point : non_finite.points)
  {
    point.velocities = {0.0, 0.0};
  }
  non_finite.points[1].velocities = {0.1, std::numeric_limits<double>::quiet_NaN()};
  EXPECT_FALSE(validator.validate(
    non_finite, {"joint_a", "joint_b"}, make_limits(), prepared, error));
  EXPECT_EQ(error.point, 1u);
  EXPECT_EQ(error.joint, "joint_a");
  EXPECT_EQ(error.field, "trajectory.points[1].velocities");

  auto negative_time = make_trajectory();
  negative_time.points[0].time_from_start.sec = -1;
  negative_time.points[0].time_from_start.nanosec = 0;
  EXPECT_FALSE(validator.validate(
    negative_time, {"joint_a", "joint_b"}, make_limits(), prepared, error));
  EXPECT_EQ(error.point, 0u);
  EXPECT_NE(error.field.find("time_from_start"), std::string::npos);

  auto bad_nanosec = make_trajectory();
  bad_nanosec.points[1].time_from_start.nanosec = 1000000000;
  EXPECT_FALSE(validator.validate(
    bad_nanosec, {"joint_a", "joint_b"}, make_limits(), prepared, error));
  EXPECT_EQ(error.point, 1u);
}


TEST(TrajectoryValidatorTest, rejects_cubic_interior_position_excursion)
{
  TrajectoryValidator validator;
  PreparedTrajectory prepared;
  TrajectoryValidationError error;
  trajectory_msgs::msg::JointTrajectory trajectory;
  trajectory.joint_names = {"joint_a"};
  trajectory_msgs::msg::JointTrajectoryPoint point;
  point.positions = {0.0};
  point.velocities = {0.5};
  point.time_from_start.sec = 0;
  trajectory.points.push_back(point);
  point.positions = {0.1};
  point.velocities = {0.5};
  point.time_from_start.sec = 1;
  trajectory.points.push_back(point);

  JointLimits limits;
  limits.min_position = {0.0};
  limits.max_position = {0.1};
  // 本用例只检查段内位置极值；两个端点速度为 0.5，显式放宽末端速度检查。
  limits.endpoint_velocity_tolerance = 0.5;

  // 端点都在 [0, 0.1] 内，但三次段内部会下探到负值。
  EXPECT_FALSE(validator.validate(
    trajectory, {"joint_a"}, limits, prepared, error));
  EXPECT_EQ(error.point, 1u);
  EXPECT_EQ(error.joint, "joint_a");
  EXPECT_NE(error.field.find("trajectory.segments[0].positions"), std::string::npos);
}

TEST(TrajectoryValidatorTest, checks_cubic_interior_velocity_extreme)
{
  TrajectoryValidator validator;
  PreparedTrajectory prepared;
  TrajectoryValidationError error;
  auto limits = make_limits();
  limits.max_velocity = {0.3, 1.0};  // 端点速度为 0，三次段内部速度约 0.6 rad/s
  auto trajectory = make_trajectory();
  for (auto & point : trajectory.points)
  {
    point.velocities = {0.0, 0.0};
  }

  EXPECT_FALSE(validator.validate(
    trajectory, {"joint_a", "joint_b"}, limits, prepared, error));
  EXPECT_EQ(error.point, 1u);
  EXPECT_EQ(error.joint, "joint_a");
  EXPECT_NE(error.field.find("trajectory.segments[0].velocities"), std::string::npos);
}

TEST(TrajectoryValidatorTest, validates_tolerances_and_goal_time)
{
  TrajectoryValidator validator;
  PreparedTrajectory prepared;
  TrajectoryValidationError error;
  TrajectoryValidator::Goal goal;
  goal.trajectory = make_trajectory();

  control_msgs::msg::JointTolerance tolerance;
  tolerance.name = "joint_a";
  tolerance.position = -1.0;  // 取消该项容差，合法
  tolerance.velocity = 0.0;   // 使用默认值，合法
  tolerance.acceleration = -1.0;  // 第一版没有加速度反馈，只能关闭
  goal.path_tolerance.push_back(tolerance);
  ASSERT_TRUE(validator.validate(
    goal, {"joint_a", "joint_b"}, make_limits(), prepared, error)) << error.format();

  goal.path_tolerance[0].name = "joint_c";
  EXPECT_FALSE(validator.validate(
    goal, {"joint_a", "joint_b"}, make_limits(), prepared, error));
  EXPECT_EQ(error.field, "goal.path_tolerance[0].name");
  EXPECT_EQ(error.joint, "joint_c");

  goal.path_tolerance[0].name = "joint_a";
  goal.path_tolerance.push_back(tolerance);
  EXPECT_FALSE(validator.validate(
    goal, {"joint_a", "joint_b"}, make_limits(), prepared, error));
  EXPECT_EQ(error.field, "goal.path_tolerance[1].name");

  goal.path_tolerance.pop_back();
  // 正加速度容差在第一版不可支持，接收阶段明确拒绝。
  goal.path_tolerance[0].acceleration = 0.25;
  EXPECT_FALSE(validator.validate(
    goal, {"joint_a", "joint_b"}, make_limits(), prepared, error));
  EXPECT_EQ(error.field, "goal.path_tolerance[0].acceleration");
  goal.path_tolerance[0].acceleration = -1.0;

  goal.path_tolerance[0].position = -2.0;
  EXPECT_FALSE(validator.validate(
    goal, {"joint_a", "joint_b"}, make_limits(), prepared, error));
  EXPECT_EQ(error.field, "goal.path_tolerance[0].position");

  goal.path_tolerance.clear();
  goal.goal_time_tolerance.sec = -1;
  EXPECT_FALSE(validator.validate(
    goal, {"joint_a", "joint_b"}, make_limits(), prepared, error));
  EXPECT_EQ(error.field, "goal.goal_time_tolerance");
}

TEST(TrajectorySamplerTest, samples_start_middle_and_end)
{
  TrajectoryValidator validator;
  PreparedTrajectory prepared;
  TrajectoryValidationError error;
  ASSERT_TRUE(validator.validate(
    make_trajectory(), {"joint_a", "joint_b"}, make_limits(), prepared, error)) << error.format();

  TrajectorySampler sampler;
  const auto start = sampler.sample(prepared, 0.0);
  EXPECT_DOUBLE_EQ(start.position[0], 0.1);
  EXPECT_DOUBLE_EQ(start.position[1], 0.2);
  EXPECT_FALSE(start.at_trajectory_end);

  const auto middle = sampler.sample(prepared, 1.0);
  EXPECT_DOUBLE_EQ(middle.position[0], 0.5);
  EXPECT_DOUBLE_EQ(middle.position[1], 0.6);

  const auto end = sampler.sample(prepared, 2.0);
  EXPECT_DOUBLE_EQ(end.position[0], 0.9);
  EXPECT_DOUBLE_EQ(end.position[1], 1.0);
  EXPECT_TRUE(end.at_trajectory_end);

  const auto beyond = sampler.sample(prepared, 5.0);
  EXPECT_TRUE(beyond.at_trajectory_end);
  EXPECT_DOUBLE_EQ(beyond.position[0], 0.9);
}

TEST(TrajectorySamplerTest, sample_into_matches_precomputed_segment_and_reuses_buffers)
{
  TrajectoryValidator validator;
  PreparedTrajectory prepared;
  TrajectoryValidationError error;
  ASSERT_TRUE(validator.validate(
    make_trajectory(), {"joint_a", "joint_b"}, JointLimits{}, prepared, error));

  const size_t joint_count = prepared.joint_count();
  std::vector<double> position(joint_count, 0.0);
  std::vector<double> velocity(joint_count, 0.0);
  std::vector<double> acceleration(joint_count, 0.0);
  size_t segment_index = 0;
  bool finished = false;
  TrajectorySampler sampler;

  ASSERT_TRUE(sampler.sample_into(
    prepared, 0.5, position, velocity, acceleration, segment_index, finished));
  EXPECT_FALSE(finished);
  EXPECT_EQ(segment_index, 0u);
  EXPECT_NEAR(position[0], 0.25, 1e-12);
  EXPECT_NEAR(position[1], 0.35, 1e-12);
  EXPECT_NEAR(velocity[0], 0.5, 1e-12);
  EXPECT_NEAR(acceleration[0], 0.4, 1e-12);

  ASSERT_TRUE(sampler.sample_into(
    prepared, 1.5, position, velocity, acceleration, segment_index, finished));
  EXPECT_FALSE(finished);
  EXPECT_EQ(segment_index, 1u);
  EXPECT_NEAR(position[0], 0.75, 1e-12);
  EXPECT_NEAR(position[1], 0.85, 1e-12);
  EXPECT_NEAR(velocity[0], 0.5, 1e-12);

  EXPECT_EQ(prepared.interpolation(), InterpolationType::Cubic);
  EXPECT_EQ(prepared.segments().size(), 2u);
  ASSERT_EQ(prepared.segments()[0].coefficients.size(), 2u);
  EXPECT_DOUBLE_EQ(prepared.segments()[0].coefficients[0][0], 0.1);
  EXPECT_DOUBLE_EQ(prepared.segments()[0].coefficients[0][1], 0.0);
}


TEST(TrajectoryValidatorTest, builds_quintic_segments_and_reconstructs_endpoints)
{
  TrajectoryValidator validator;
  PreparedTrajectory prepared;
  TrajectoryValidationError error;
  auto trajectory = make_trajectory();
  trajectory.points[0].accelerations = {0.0, 0.0};
  trajectory.points[1].accelerations = {0.2, 0.2};
  trajectory.points[2].accelerations = {0.0, 0.0};

  ASSERT_TRUE(validator.validate(
    trajectory, {"joint_a", "joint_b"}, make_limits(), prepared, error)) << error.format();
  EXPECT_EQ(prepared.interpolation(), InterpolationType::Quintic);
  ASSERT_EQ(prepared.segments().size(), 2u);

  for (size_t segment = 0; segment < prepared.segments().size(); ++segment)
  {
    const auto & data = prepared.segments()[segment];
    const auto & from = prepared.waypoints()[segment];
    const auto & to = prepared.waypoints()[segment + 1];
    EXPECT_EQ(data.type, InterpolationType::Quintic);
    for (size_t joint = 0; joint < prepared.joint_count(); ++joint)
    {
      double q0 = 0.0;
      double v0 = 0.0;
      double a0 = 0.0;
      evaluate_polynomial(data.coefficients[joint], 0.0, q0, v0, a0);
      EXPECT_NEAR(q0, from.position[joint], 1e-12);
      EXPECT_NEAR(v0, from.velocity[joint], 1e-12);
      EXPECT_NEAR(a0, from.acceleration[joint], 1e-12);

      double q1 = 0.0;
      double v1 = 0.0;
      double a1 = 0.0;
      evaluate_polynomial(
        data.coefficients[joint], data.duration, q1, v1, a1);
      EXPECT_NEAR(q1, to.position[joint], 1e-12);
      EXPECT_NEAR(v1, to.velocity[joint], 1e-12);
      EXPECT_NEAR(a1, to.acceleration[joint], 1e-12);
    }
  }
}

TEST(TrajectorySamplerTest, cubic_endpoint_acceleration_comes_from_polynomial)
{
  TrajectoryValidator validator;
  PreparedTrajectory prepared;
  TrajectoryValidationError error;
  ASSERT_TRUE(validator.validate(
    make_trajectory(), {"joint_a", "joint_b"}, make_limits(), prepared, error));

  TrajectorySampler sampler;
  const auto at_start = sampler.sample(prepared, 0.0);
  EXPECT_NEAR(at_start.acceleration[0], 1.6, 1e-12);

  // 内部路点属于右侧段：u=0，三次段连接处加速度允许不连续。
  const auto at_waypoint = sampler.sample(prepared, 1.0);
  EXPECT_EQ(at_waypoint.segment_index, 1u);
  EXPECT_NEAR(at_waypoint.acceleration[0], 0.8, 1e-12);

  // 终点使用末段多项式，不读取补零的加速度数组。
  const auto at_end = sampler.sample(prepared, 2.0);
  EXPECT_TRUE(at_end.at_trajectory_end);
  EXPECT_NEAR(at_end.acceleration[0], -1.6, 1e-12);

  const auto again = sampler.sample(prepared, 1.0);
  EXPECT_EQ(again.position, at_waypoint.position);
  EXPECT_EQ(again.velocity, at_waypoint.velocity);
  EXPECT_EQ(again.acceleration, at_waypoint.acceleration);
}

TEST(TrajectoryValidatorTest, rejects_nonzero_terminal_velocity)
{
  TrajectoryValidator validator;
  PreparedTrajectory prepared;
  TrajectoryValidationError error;

  auto trajectory = make_trajectory();
  // make_trajectory 的输入顺序是 joint_b, joint_a；把 joint_a 的末速度设为 0.1。
  trajectory.points.back().velocities = {0.0, 0.1};
  EXPECT_FALSE(validator.validate(
    trajectory, {"joint_a", "joint_b"}, make_limits(), prepared, error));
  EXPECT_EQ(error.point, 2u);
  EXPECT_EQ(error.joint, "joint_a");
  EXPECT_EQ(error.field, "trajectory.points[2].velocities");
  EXPECT_NE(error.reason.find("末端速度接近零"), std::string::npos);

  // 阈值可配置；恰好在阈值内的末速度仍可执行。
  auto tolerant_limits = make_limits();
  tolerant_limits.endpoint_velocity_tolerance = 0.1;
  EXPECT_TRUE(validator.validate(
    trajectory, {"joint_a", "joint_b"}, tolerant_limits, prepared, error))
    << error.format();

  // 单点保持使用同一阈值，而不是悄悄把非零速度截断为零。
  trajectory_msgs::msg::JointTrajectory single;
  single.joint_names = {"joint_a", "joint_b"};
  trajectory_msgs::msg::JointTrajectoryPoint point;
  point.positions = {0.1, 0.2};
  point.velocities = {5e-4, 0.0};
  point.time_from_start.sec = 0;
  single.points.push_back(point);
  EXPECT_TRUE(validator.validate(
    single, {"joint_a", "joint_b"}, make_limits(), prepared, error))
    << error.format();
  single.points[0].velocities = {1e-2, 0.0};
  EXPECT_FALSE(validator.validate(
    single, {"joint_a", "joint_b"}, make_limits(), prepared, error));
}

TEST(TrajectoryValidatorTest, single_point_is_hold_and_rejects_nonzero_derivatives)
{
  TrajectoryValidator validator;
  PreparedTrajectory prepared;
  TrajectoryValidationError error;
  trajectory_msgs::msg::JointTrajectory trajectory;
  trajectory.joint_names = {"joint_a", "joint_b"};
  trajectory_msgs::msg::JointTrajectoryPoint point;
  point.positions = {0.1, 0.2};
  point.velocities = {0.0, 0.0};
  point.time_from_start.sec = 0;
  trajectory.points.push_back(point);

  ASSERT_TRUE(validator.validate(
    trajectory, {"joint_a", "joint_b"}, make_limits(), prepared, error)) << error.format();
  EXPECT_TRUE(prepared.segments().empty());

  TrajectorySampler sampler;
  const auto sample = sampler.sample(prepared, 5.0);
  EXPECT_TRUE(sample.at_trajectory_end);
  EXPECT_DOUBLE_EQ(sample.position[0], 0.1);
  EXPECT_DOUBLE_EQ(sample.position[1], 0.2);
  EXPECT_DOUBLE_EQ(sample.velocity[0], 0.0);
  EXPECT_DOUBLE_EQ(sample.acceleration[0], 0.0);

  trajectory.points[0].velocities = {0.1, 0.0};
  EXPECT_FALSE(validator.validate(
    trajectory, {"joint_a", "joint_b"}, make_limits(), prepared, error));
  EXPECT_EQ(error.point, 0u);
}

TEST(TrajectoryValidatorTest, delayed_first_point_requires_start_snapshot)
{
  TrajectoryValidator validator;
  PreparedTrajectory prepared;
  TrajectoryValidationError error;
  auto trajectory = make_trajectory();
  trajectory.points[0].time_from_start.sec = 1;
  trajectory.points[1].time_from_start.sec = 2;
  trajectory.points[2].time_from_start.sec = 3;

  EXPECT_FALSE(validator.validate(
    trajectory, {"joint_a", "joint_b"}, make_limits(), prepared, error));
  EXPECT_EQ(error.field, "start.position");
}

TEST(TrajectoryValidatorTest, builds_explicit_transition_to_delayed_first_point)
{
  TrajectoryValidator validator;
  PreparedTrajectory prepared;
  TrajectoryValidationError error;
  auto trajectory = make_trajectory();
  trajectory.points[0].time_from_start.sec = 1;
  trajectory.points[1].time_from_start.sec = 2;
  trajectory.points[2].time_from_start.sec = 3;

  TrajectoryStartState start;
  start.position = {0.05, 0.1};
  start.position_tolerance = 0.01;
  start.velocity_tolerance = 0.01;

  ASSERT_TRUE(validator.validate(
    trajectory, {"joint_a", "joint_b"}, make_limits(), prepared, error, &start))
    << error.format();
  ASSERT_EQ(prepared.waypoints().size(), 4u);
  EXPECT_DOUBLE_EQ(prepared.waypoints()[0].time, 0.0);
  EXPECT_DOUBLE_EQ(prepared.waypoints()[0].position[0], 0.05);
  EXPECT_DOUBLE_EQ(prepared.waypoints()[0].position[1], 0.1);
  EXPECT_EQ(prepared.segments().size(), 3u);

  TrajectorySampler sampler;
  const auto beginning = sampler.sample(prepared, 0.0);
  EXPECT_NEAR(beginning.position[0], 0.05, 1e-12);
  EXPECT_NEAR(beginning.position[1], 0.1, 1e-12);
  const auto at_first = sampler.sample(prepared, 1.0);
  EXPECT_NEAR(at_first.position[0], 0.1, 1e-12);
  EXPECT_NEAR(at_first.position[1], 0.2, 1e-12);
}

TEST(TrajectoryValidatorTest, rejects_first_point_discontinuous_with_start)
{
  TrajectoryValidator validator;
  PreparedTrajectory prepared;
  TrajectoryValidationError error;
  TrajectoryStartState start;
  start.position = {0.1, 0.2};
  start.position_tolerance = 0.05;
  start.velocity_tolerance = 0.05;

  ASSERT_TRUE(validator.validate(
    make_trajectory(), {"joint_a", "joint_b"}, make_limits(), prepared, error, &start))
    << error.format();

  start.position[0] = 0.5;
  EXPECT_FALSE(validator.validate(
    make_trajectory(), {"joint_a", "joint_b"}, make_limits(), prepared, error, &start));
  EXPECT_EQ(error.point, 0u);
  EXPECT_EQ(error.joint, "joint_a");
  EXPECT_NE(error.field.find("positions"), std::string::npos);
}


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
    // 本用例只比较插值公式，刻意使用 JTC 参考中的非零末速度；
    // 因此显式放宽末端速度接收阈值（真实目标默认会被拒绝）。
    JointLimits comparison_limits;
    comparison_limits.endpoint_velocity_tolerance = 0.5;
    ASSERT_TRUE(validator.validate(
      trajectory, {"joint_a"}, comparison_limits, prepared, error)) << error.format();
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


TEST(TrajectoryValidatorTest, preserves_unwrapped_continuous_motion)
{
  TrajectoryValidator validator;
  PreparedTrajectory prepared;
  TrajectoryValidationError error;
  trajectory_msgs::msg::JointTrajectory trajectory;
  trajectory.joint_names = {"joint_a"};
  trajectory_msgs::msg::JointTrajectoryPoint point;
  point.positions = {0.0};
  point.velocities = {0.0};
  point.time_from_start.sec = 0;
  trajectory.points.push_back(point);
  point.positions = {7.0};  // 超过一圈，输入按展开角表达
  point.velocities = {0.0};
  point.time_from_start.sec = 2;
  trajectory.points.push_back(point);

  ASSERT_TRUE(validator.validate(
    trajectory, {"joint_a"}, JointLimits{}, prepared, error)) << error.format();
  EXPECT_DOUBLE_EQ(prepared.waypoints()[1].position[0], 7.0);
  TrajectorySampler sampler;
  EXPECT_NEAR(sampler.sample(prepared, 2.0).position[0], 7.0, 1e-12);
}

TEST(TrajectoryTolerancesTest, resolves_action_joint_and_global_defaults_per_component)
{
  TrajectoryValidator::Goal goal;
  control_msgs::msg::JointTolerance path_tolerance;
  path_tolerance.name = "joint_a";
  path_tolerance.position = 0.5;
  path_tolerance.velocity = 0.2;
  path_tolerance.acceleration = -1.0;
  goal.path_tolerance.push_back(path_tolerance);

  control_msgs::msg::JointTolerance goal_tolerance;
  goal_tolerance.name = "joint_b";
  goal_tolerance.position = 0.06;
  goal_tolerance.velocity = -1.0;
  goal_tolerance.acceleration = 0.0;
  goal.goal_tolerance.push_back(goal_tolerance);
  goal.goal_time_tolerance.nanosec = 500000000;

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

  TrajectoryToleranceSnapshot snapshot;
  TrajectoryValidationError error;
  ASSERT_TRUE(build_tolerance_snapshot(
    goal, {"joint_a", "joint_b"}, defaults, {false, true}, snapshot, error))
    << error.format();

  // Action 正数覆盖只影响对应关节和分量。
  EXPECT_TRUE(snapshot.path[0].position.enabled);
  EXPECT_DOUBLE_EQ(snapshot.path[0].position.value, 0.5);
  EXPECT_EQ(snapshot.path[0].position.source, ToleranceSource::Action);
  EXPECT_TRUE(snapshot.path[0].velocity.enabled);
  EXPECT_EQ(snapshot.path[0].velocity.source, ToleranceSource::Action);

  // 逐关节默认值优先于统一默认值；Action 0/缺省回退到默认值。
  EXPECT_DOUBLE_EQ(snapshot.path[1].position.value, 0.2);
  EXPECT_EQ(snapshot.path[1].position.source, ToleranceSource::JointDefault);
  EXPECT_FALSE(snapshot.path[1].velocity.enabled);
  EXPECT_EQ(
    snapshot.path[1].velocity.source, ToleranceSource::DefaultDisabled);
  EXPECT_DOUBLE_EQ(snapshot.goal[0].position.value, 0.03);
  EXPECT_EQ(snapshot.goal[0].position.source, ToleranceSource::JointDefault);
  EXPECT_DOUBLE_EQ(snapshot.goal[0].velocity.value, 0.01);
  EXPECT_EQ(snapshot.goal[0].velocity.source, ToleranceSource::GlobalDefault);

  // Action -1 只关闭该项 Action 检查。
  EXPECT_TRUE(snapshot.goal[1].position.enabled);
  EXPECT_EQ(snapshot.goal[1].position.source, ToleranceSource::Action);
  EXPECT_FALSE(snapshot.goal[1].velocity.enabled);
  EXPECT_EQ(
    snapshot.goal[1].velocity.source, ToleranceSource::DisabledByAction);

  // 跟随保护与收尾条件独立于 Action 容差，继续按项目默认值启用。
  EXPECT_DOUBLE_EQ(snapshot.following[0].position.value, 0.1);
  EXPECT_EQ(
    snapshot.following[1].position.source, ToleranceSource::JointDefault);
  EXPECT_TRUE(snapshot.completion[1].position.enabled);
  EXPECT_DOUBLE_EQ(snapshot.completion[1].position.value, 0.02);
  EXPECT_TRUE(snapshot.completion[1].velocity.enabled);
  EXPECT_TRUE(snapshot.path[1].continuous);
  EXPECT_FALSE(snapshot.path[0].continuous);
  EXPECT_DOUBLE_EQ(snapshot.action_goal_time_tolerance, 0.5);
  EXPECT_DOUBLE_EQ(snapshot.completion_timeout, 1.0);

  // 快照生成后修改默认值，不影响已生成的快照。
  defaults.path_position = 99.0;
  EXPECT_DOUBLE_EQ(snapshot.path[1].position.value, 0.2);
}

TEST(TrajectoryTolerancesTest, rejects_illegal_or_unsupported_action_tolerances)
{
  ToleranceDefaults defaults;
  defaults.path_position = 0.1;
  defaults.goal_position = 0.01;
  TrajectoryValidationError error;

  const auto expect_reject = [&](TrajectoryValidator::Goal goal, auto mutate,
                                 const std::string & field) {
      mutate(goal);
      TrajectoryToleranceSnapshot snapshot;
      EXPECT_FALSE(build_tolerance_snapshot(
        goal, {"joint_a", "joint_b"}, defaults, {false, false}, snapshot, error));
      EXPECT_EQ(error.field, field) << error.format();
    };

  TrajectoryValidator::Goal base;
  control_msgs::msg::JointTolerance tolerance;
  tolerance.name = "joint_a";
  base.path_tolerance.push_back(tolerance);

  // 未知/重复关节、非法负值、NaN 和非支持的正加速度容差都明确拒绝。
  expect_reject(base, [](auto & goal) {
      goal.path_tolerance[0].name = "joint_c";
    }, "goal.path_tolerance[0].name");
  expect_reject(base, [](auto & goal) {
      goal.path_tolerance.push_back(goal.path_tolerance[0]);
    }, "goal.path_tolerance[1].name");
  expect_reject(base, [](auto & goal) {
      goal.path_tolerance[0].position = -2.0;
    }, "goal.path_tolerance[0]");
  expect_reject(base, [](auto & goal) {
      goal.path_tolerance[0].velocity = std::numeric_limits<double>::quiet_NaN();
    }, "goal.path_tolerance[0]");
  expect_reject(base, [](auto & goal) {
      goal.path_tolerance[0].velocity = std::numeric_limits<double>::infinity();
    }, "goal.path_tolerance[0]");
  expect_reject(base, [](auto & goal) {
      goal.path_tolerance[0].acceleration = 0.25;
    }, "goal.path_tolerance.acceleration");
  expect_reject(base, [](auto & goal) {
      goal.goal_tolerance.push_back(goal.path_tolerance[0]);
      goal.goal_tolerance[0].acceleration = 0.25;
    }, "goal.goal_tolerance.acceleration");
}

TEST(TrajectoryTolerancesTest, check_boundaries_statuses_and_worst_violation)
{
  std::vector<JointTolerances> tolerances(2);
  tolerances[0].position = ScalarTolerance{true, 0.1, ToleranceSource::Action};
  tolerances[0].velocity = ScalarTolerance{true, 0.2, ToleranceSource::Action};
  std::vector<double> position = {0.1, 0.0};
  std::vector<double> velocity = {0.0, 0.0};
  auto result = check_tolerances(
    tolerances, position, &velocity,
    admittance_controller::ConstraintType::PathPosition,
    admittance_controller::ConstraintType::PathVelocity);
  EXPECT_EQ(result.status, admittance_controller::CheckStatus::Pass);
  EXPECT_EQ(result.joint, -1);

  // 边界使用绝对误差“严格大于”阈值。
  position = {0.1000001, 0.0};
  result = check_tolerances(
    tolerances, position, &velocity,
    admittance_controller::ConstraintType::PathPosition,
    admittance_controller::ConstraintType::PathVelocity);
  EXPECT_EQ(result.status, admittance_controller::CheckStatus::ConstraintViolation);
  EXPECT_EQ(result.joint, 0);
  EXPECT_EQ(result.component, admittance_controller::ConstraintType::PathPosition);
  EXPECT_GT(result.error, 0.0);
  EXPECT_DOUBLE_EQ(result.limit, 0.1);

  // 符号保留：速度负向超限返回负误差。
  position = {0.0, 0.0};
  velocity = {-0.2000001, 0.0};
  result = check_tolerances(
    tolerances, position, &velocity,
    admittance_controller::ConstraintType::PathPosition,
    admittance_controller::ConstraintType::PathVelocity);
  EXPECT_EQ(result.component, admittance_controller::ConstraintType::PathVelocity);
  EXPECT_LT(result.error, 0.0);

  // 非有限误差、尺寸错误和缺少速度反馈都不能判定满足。
  position = {std::numeric_limits<double>::quiet_NaN(), 0.0};
  result = check_tolerances(
    tolerances, position, &velocity,
    admittance_controller::ConstraintType::PathPosition,
    admittance_controller::ConstraintType::PathVelocity);
  EXPECT_EQ(result.status, admittance_controller::CheckStatus::InputError);

  position = {0.0};
  result = check_tolerances(
    tolerances, position, &velocity,
    admittance_controller::ConstraintType::PathPosition,
    admittance_controller::ConstraintType::PathVelocity);
  EXPECT_EQ(result.status, admittance_controller::CheckStatus::InputError);

  position = {0.0, 0.0};
  result = check_tolerances(
    tolerances, position, nullptr,
    admittance_controller::ConstraintType::PathPosition,
    admittance_controller::ConstraintType::PathVelocity);
  EXPECT_EQ(result.status, admittance_controller::CheckStatus::NotReady);

  // 所有检查关闭时明确为“未检查通过”，不产生超限。
  std::vector<JointTolerances> disabled(2);
  result = check_tolerances(
    disabled, {1e9, -1e9}, nullptr,
    admittance_controller::ConstraintType::PathPosition,
    admittance_controller::ConstraintType::PathVelocity);
  EXPECT_EQ(result.status, admittance_controller::CheckStatus::Pass);
  EXPECT_FALSE(moon_jtac_controller::any_tolerance_enabled(disabled));
}

TEST(TrajectoryTolerancesTest, wraps_only_continuous_joint_errors)
{
  constexpr double kTwoPi = 6.28318530717958647692;
  EXPECT_NEAR(joint_error(3.3, true), 3.3 - kTwoPi, 1e-12);
  EXPECT_NEAR(joint_error(-3.3, true), -3.3 + kTwoPi, 1e-12);
  EXPECT_NEAR(joint_error(kTwoPi + 0.1, true), 0.1, 1e-12);
  // 有位置边界的关节保留原始差值，不做任意归一化。
  EXPECT_DOUBLE_EQ(joint_error(3.3, false), 3.3);
  EXPECT_DOUBLE_EQ(joint_error(kTwoPi + 0.1, false), kTwoPi + 0.1);
}

TEST(FeedbackSnapshotTest, phase_names_mark_stopping_and_fault)
{
  using moon_jtac_controller::feedback_phase_name;
  using moon_jtac_controller::feedback_stop_phase_name;

  const uint8_t executing = static_cast<uint8_t>(GoalPhase::Executing);
  const uint8_t endpoint_wait = static_cast<uint8_t>(GoalPhase::EndpointWait);
  const uint8_t running =
    static_cast<uint8_t>(admittance_controller::ExecutionState::Running);
  const uint8_t stopping =
    static_cast<uint8_t>(admittance_controller::ExecutionState::Stopping);
  const uint8_t fault =
    static_cast<uint8_t>(admittance_controller::ExecutionState::Fault);

  EXPECT_STREQ(feedback_phase_name(executing, running, 0), "executing");
  EXPECT_STREQ(feedback_phase_name(endpoint_wait, running, 0), "endpoint_wait");
  EXPECT_STREQ(feedback_phase_name(executing, running, 1), "stopping");
  EXPECT_STREQ(feedback_phase_name(executing, stopping, 1), "stopping");
  EXPECT_STREQ(feedback_phase_name(executing, fault, 2), "fault");
  EXPECT_STREQ(feedback_stop_phase_name(0), "none");
  EXPECT_STREQ(feedback_stop_phase_name(1), "stopping");
  EXPECT_STREQ(feedback_stop_phase_name(2), "fault");
}

TEST(FeedbackSnapshotTest, status_json_separates_reference_actual_and_command)
{
  moon_jtac_controller::GoalFeedbackSnapshot snapshot;
  snapshot.sequence = 9;
  snapshot.slot = 0;
  snapshot.goal_id = 42;
  snapshot.execution_generation = 7;
  snapshot.trajectory_time = 1.25;
  snapshot.segment_index = 2;
  snapshot.joint_count = 2;
  snapshot.goal_phase = static_cast<uint8_t>(GoalPhase::Executing);
  snapshot.execution_state =
    static_cast<uint8_t>(admittance_controller::ExecutionState::Running);
  snapshot.stop_phase = 0;
  snapshot.velocity_valid = true;
  snapshot.admittance_offset_valid = true;
  snapshot.desired_position = {0.1, 0.2};
  snapshot.desired_velocity = {0.3, 0.4};
  snapshot.actual_position = {0.11, 0.19};
  snapshot.actual_velocity = {0.31, 0.39};
  snapshot.error = {0.01, -0.01};
  snapshot.error_velocity = {0.01, -0.01};
  snapshot.command_position = {0.12, 0.21};
  snapshot.command_velocity = {0.32, 0.41};
  snapshot.command_acceleration = {0.5, 0.6};
  snapshot.offset_position = {0.02, 0.01};
  snapshot.offset_velocity = {0.01, 0.01};

  const std::string json = moon_jtac_controller::feedback_status_json(snapshot);
  EXPECT_NE(json.find("\"goal_id\":42"), std::string::npos);
  EXPECT_NE(json.find("\"generation\":7"), std::string::npos);
  EXPECT_NE(json.find("\"state\":\"Running\""), std::string::npos);
  EXPECT_NE(json.find("\"phase\":\"executing\""), std::string::npos);
  EXPECT_NE(json.find("\"stop_phase\":\"none\""), std::string::npos);
  EXPECT_NE(json.find("\"actual_acceleration_available\":false"), std::string::npos);
  EXPECT_NE(json.find("\"reference\":{\"positions\":[0.1,0.2]"), std::string::npos);
  EXPECT_NE(json.find("\"actual\":{\"positions\":[0.11,0.19]"), std::string::npos);
  EXPECT_NE(json.find("\"command\":{\"positions\":[0.12,0.21]"), std::string::npos);
  EXPECT_NE(json.find("\"accelerations\":[0.5,0.6]"), std::string::npos);
  EXPECT_NE(json.find("\"admittance_offset\":{\"available\":true"), std::string::npos);
  EXPECT_NE(json.find("\"positions\":[0.02,0.01]"), std::string::npos);
  // command 与 candidate 各有加速度字段；actual 永远没有加速度数组。
  size_t acceleration_fields = 0;
  for (size_t position = json.find("\"accelerations\"");
       position != std::string::npos;
       position = json.find("\"accelerations\"", position + 1))
  {
    ++acceleration_fields;
  }
  EXPECT_EQ(acceleration_fields, 2u);
  EXPECT_NE(
    json.find(
      "\"actual\":{\"positions\":[0.11,0.19],\"velocities\":[0.31,0.39],"
      "\"source\":\"hardware_feedback\"}"),
    std::string::npos);
}

TEST(FeedbackSnapshotTest, unavailable_velocity_and_offset_are_null_not_zero)
{
  moon_jtac_controller::GoalFeedbackSnapshot snapshot;
  snapshot.sequence = 1;
  snapshot.joint_count = 2;
  snapshot.velocity_valid = false;
  snapshot.admittance_offset_valid = false;
  snapshot.actual_position = {0.1, 0.2};
  snapshot.desired_position = {0.1, 0.2};

  const std::string json = moon_jtac_controller::feedback_status_json(snapshot);
  EXPECT_NE(json.find("\"velocity_available\":false"), std::string::npos);
  EXPECT_NE(
    json.find(
      "\"actual\":{\"positions\":[0.1,0.2],\"velocities\":null,"
      "\"source\":\"hardware_feedback\"}"),
    std::string::npos);
  EXPECT_NE(json.find("\"admittance_offset\":{\"available\":false"), std::string::npos);
  // 未配置的实际加速度不出现零数组。
  EXPECT_EQ(json.find("\"actual_acceleration_available\":true"), std::string::npos);
}

TEST(FeedbackSnapshotTest, contract_separates_candidate_command_commit_and_identity)
{
  using moon_jtac_controller::CandidateCommitResult;
  using moon_jtac_controller::DiagnosticEventKind;
  moon_jtac_controller::GoalFeedbackSnapshot snapshot;
  snapshot.sequence = 11;
  snapshot.cycle_sequence = 1234;
  snapshot.control_time_ns = 555000000;
  snapshot.joint_count = 2;
  snapshot.goal_id = 7;
  snapshot.execution_generation = 3;
  snapshot.goal_uuid[0] = 0xab;
  snapshot.goal_uuid[1] = 0xcd;
  static constexpr char kSession[] = "left-123";
  std::copy(
    kSession, kSession + sizeof(kSession),
    snapshot.configuration_session.begin());
  snapshot.admittance_enabled = true;
  snapshot.admittance_candidate_valid = true;
  snapshot.admittance_offset_valid = true;
  snapshot.admittance_candidate_committed = false;
  snapshot.candidate_commit_result =
    static_cast<uint8_t>(CandidateCommitResult::Rejected);
  snapshot.candidate_rejected = true;
  snapshot.candidate_rejection.reason =
    static_cast<int32_t>(admittance_controller::StopReason::VelocityLimit);
  snapshot.candidate_rejection.status =
    static_cast<int32_t>(admittance_controller::CheckStatus::ConstraintViolation);
  snapshot.candidate_rejection.constraint =
    static_cast<int32_t>(admittance_controller::ConstraintType::CommandVelocity);
  snapshot.candidate_rejection.joint = 0;
  snapshot.candidate_rejection.value = 0.5;
  snapshot.candidate_rejection.limit = 0.1;
  snapshot.trigger = snapshot.candidate_rejection;
  snapshot.desired_position = {0.1, 0.2};
  snapshot.candidate_position = {0.15, 0.2};
  snapshot.command_position = {0.1, 0.2};
  snapshot.written_command_sequence = 42;
  snapshot.actual_position = {0.11, 0.19};
  snapshot.offset_position = {0.05, 0.0};
  snapshot.path_check = 1;
  snapshot.following_check = 1;
  snapshot.worst_joint = 0;
  snapshot.stop_requested = true;
  snapshot.stop_phase = 1;
  snapshot.original_reason =
    static_cast<int32_t>(admittance_controller::StopReason::VelocityLimit);
  snapshot.goal_motion_parameter_version = 3;
  snapshot.goal_admittance_parameter_version = 4;
  snapshot.goal_stop_parameter_version = 5;
  snapshot.active_motion_parameter_version = 3;
  snapshot.active_admittance_parameter_version = 4;
  snapshot.active_stop_parameter_version = 5;
  snapshot.reference_acceleration_valid = true;
  snapshot.reference_acceleration_source = 1;
  snapshot.admittance_inputs_evaluated = true;
  snapshot.event = true;
  snapshot.event_kind = static_cast<uint8_t>(
    DiagnosticEventKind::CandidateRejected);

  const std::string json =
    moon_jtac_controller::feedback_status_json(snapshot, 999);
  EXPECT_NE(json.find("\"diagnostic_version\":1"), std::string::npos);
  EXPECT_NE(json.find("\"kind\":\"event\""), std::string::npos);
  EXPECT_NE(json.find("\"event_kind\":\"candidate_rejected\""), std::string::npos);
  EXPECT_NE(json.find("\"cycle_sequence\":1234"), std::string::npos);
  EXPECT_NE(json.find("\"control_time_ns\":555000000"), std::string::npos);
  EXPECT_NE(json.find("\"published_ns\":999"), std::string::npos);
  EXPECT_NE(
    json.find("\"goal_uuid\":\"abcd0000000000000000000000000000\""),
    std::string::npos);
  EXPECT_NE(json.find("\"controller_instance\":\"left-123\""), std::string::npos);
  // 候选算出的值与最终已写命令严格分开。
  EXPECT_NE(
    json.find("\"candidate\":{\"available\":true,\"positions\":[0.15,0.2]"),
    std::string::npos);
  EXPECT_NE(
    json.find(
      "\"command\":{\"positions\":[0.1,0.2],\"velocities\":[0,0],"
      "\"accelerations\":[0,0],\"source\":\"last_written_command\","
      "\"valid\":true,\"sequence\":42"),
    std::string::npos);
  EXPECT_NE(json.find("\"committed\":false"), std::string::npos);
  EXPECT_NE(json.find("\"commit_result\":\"rejected\""), std::string::npos);
  EXPECT_NE(
    json.find(
      "\"candidate_rejection\":{\"rejected\":true,\"detail\":"
      "{\"reason\":\"VelocityLimit\""),
    std::string::npos);
  EXPECT_NE(
    json.find("\"stop\":{\"requested\":true,\"state\":\"stopping\""),
    std::string::npos);
  EXPECT_NE(json.find("\"reasons\":{\"original\":\"VelocityLimit\""), std::string::npos);
  EXPECT_NE(json.find("\"versions\":{\"goal\":{\"motion\":3,\"admittance\":4,"), std::string::npos);
  EXPECT_NE(json.find("\"match\":true"), std::string::npos);
  EXPECT_NE(
    json.find("\"actual_acceleration\":{\"available\":false"),
    std::string::npos);
  EXPECT_NE(
    json.find("\"admittance_inputs_evaluated\":true"), std::string::npos);
}

TEST(FeedbackSnapshotTest, event_buffer_preserves_events_in_order)
{
  moon_jtac_controller::FeedbackEventBuffer buffer;
  const size_t capacity = moon_jtac_controller::FeedbackEventBuffer::kCapacity;
  for (size_t index = 0; index < capacity + 2; ++index)
  {
    moon_jtac_controller::GoalFeedbackSnapshot snapshot;
    snapshot.sequence = index + 1;
    buffer.push(snapshot);
  }
  moon_jtac_controller::GoalFeedbackSnapshot popped;
  for (size_t index = 0; index < capacity; ++index)
  {
    ASSERT_TRUE(buffer.pop(popped));
    EXPECT_EQ(popped.sequence, index + 1);
  }
  EXPECT_FALSE(buffer.pop(popped));
  // 队列满时丢弃并计数，绝不用新事件覆盖尚未交付的终态事件。
  EXPECT_EQ(buffer.dropped(), 2u);
}

TEST(ParameterSnapshotTest, classifies_parameters_by_effect)
{
  using moon_jtac_controller::ParameterClass;
  using moon_jtac_controller::classify_parameter;

  // 结构参数：只能重新配置。
  EXPECT_EQ(classify_parameter("joints"), ParameterClass::Immutable);
  EXPECT_EQ(classify_parameter("action_name"), ParameterClass::Immutable);
  EXPECT_EQ(classify_parameter("enable_admittance"), ParameterClass::Immutable);
  EXPECT_EQ(
    classify_parameter("admittance_controller.joints"), ParameterClass::Immutable);
  EXPECT_EQ(
    classify_parameter("admittance_controller.command_interfaces"),
    ParameterClass::Immutable);
  EXPECT_EQ(
    classify_parameter("/left_arm_controller/admittance_controller.robot_description"),
    ParameterClass::Immutable);

  // 控制器运动限值/容差/时间参数。
  EXPECT_EQ(classify_parameter("max_velocity"), ParameterClass::Motion);
  EXPECT_EQ(classify_parameter("position_min"), ParameterClass::Motion);
  EXPECT_EQ(
    classify_parameter("default_path_position_tolerance"), ParameterClass::Motion);
  EXPECT_EQ(classify_parameter("following_position_tolerance"), ParameterClass::Motion);
  EXPECT_EQ(classify_parameter("completion_velocity_tolerance"), ParameterClass::Motion);
  EXPECT_EQ(classify_parameter("control_period.min"), ParameterClass::Motion);
  EXPECT_EQ(classify_parameter("goal_completion_timeout"), ParameterClass::Motion);
  EXPECT_EQ(
    classify_parameter("admittance_controller.admittance.mass"),
    ParameterClass::Motion);
  EXPECT_EQ(
    classify_parameter("admittance_controller.kinematics.base"),
    ParameterClass::Motion);
  EXPECT_EQ(
    classify_parameter("admittance_controller.ft_sensor.filter_coefficient"),
    ParameterClass::Motion);

  // 停止边界单独分类：顶层 stop.* 是 JTAC 自己的受控停止参数。
  EXPECT_EQ(
    classify_parameter("stop.stop_deceleration"), ParameterClass::Stop);
  EXPECT_EQ(
    classify_parameter("stop.stop_settle_duration"), ParameterClass::Stop);
  EXPECT_EQ(
    classify_parameter("/left_arm_controller/stop.stop_timeout"),
    ParameterClass::Stop);
  EXPECT_EQ(
    classify_parameter("admittance_controller.stop.stop_deceleration"),
    ParameterClass::Stop);
  EXPECT_EQ(
    classify_parameter("admittance_controller.stop.stop_settle_duration"),
    ParameterClass::Stop);
  EXPECT_EQ(
    classify_parameter("admittance_controller.recover_position_tolerance"),
    ParameterClass::Stop);

  // 诊断/策略参数：可以独立更新。
  EXPECT_EQ(
    classify_parameter("trace_logging_enabled"), ParameterClass::Diagnostic);
  EXPECT_EQ(
    classify_parameter("admittance_controller.enable_parameter_update_without_reactivation"),
    ParameterClass::Diagnostic);
  EXPECT_EQ(classify_parameter("use_sim_time"), ParameterClass::Diagnostic);
  EXPECT_EQ(classify_parameter("unrelated_node_parameter"), ParameterClass::Diagnostic);

  // 节点命名空间形式的结构参数仍按最后一个名字段识别。
  EXPECT_EQ(
    classify_parameter("/left_arm_controller/joints"), ParameterClass::Immutable);
  EXPECT_EQ(
    classify_parameter("force_exit.max_force"), ParameterClass::Immutable);
  EXPECT_EQ(
    classify_parameter("ft_freshness_max_age"), ParameterClass::Immutable);
  EXPECT_EQ(
    classify_parameter("fixed_configuration"), ParameterClass::Immutable);
  EXPECT_EQ(
    classify_parameter("configuration_name"), ParameterClass::Immutable);
  EXPECT_EQ(
    classify_parameter("configuration_source"), ParameterClass::Immutable);
  EXPECT_EQ(
    classify_parameter("configuration_source_digest"),
    ParameterClass::Immutable);
  EXPECT_EQ(
    classify_parameter("configuration_record_dir"), ParameterClass::Immutable);
}

TEST(ParameterSnapshotTest, update_policy_separates_applied_deferred_rejected)
{
  using moon_jtac_controller::decide_parameter_update;
  using moon_jtac_controller::ParameterClass;
  using moon_jtac_controller::ParameterDecision;

  // 参数设置回调内不能同步应用运动/停止参数，因此一律先标记为延后；
  // 结构参数拒绝，诊断参数立即应用。
  EXPECT_EQ(
    decide_parameter_update(ParameterClass::Immutable),
    ParameterDecision::Rejected);
  EXPECT_EQ(
    decide_parameter_update(ParameterClass::Motion),
    ParameterDecision::Deferred);
  EXPECT_EQ(
    decide_parameter_update(ParameterClass::Stop),
    ParameterDecision::Deferred);
  EXPECT_EQ(
    decide_parameter_update(ParameterClass::Diagnostic),
    ParameterDecision::Applied);

  // 固定配置模式：运动/停止直接拒绝，诊断项仍允许。
  EXPECT_EQ(
    decide_parameter_update(ParameterClass::Motion, true),
    ParameterDecision::Rejected);
  EXPECT_EQ(
    decide_parameter_update(ParameterClass::Stop, true),
    ParameterDecision::Rejected);
  EXPECT_EQ(
    decide_parameter_update(ParameterClass::Diagnostic, true),
    ParameterDecision::Applied);
}

TEST(ParameterSnapshotTest, all_three_versions_must_match)
{
  using moon_jtac_controller::parameter_versions_match;
  using moon_jtac_controller::ParameterVersions;

  const ParameterVersions goal{3, 4, 5};
  EXPECT_TRUE(parameter_versions_match(goal, ParameterVersions{3, 4, 5}));
  EXPECT_FALSE(parameter_versions_match(goal, ParameterVersions{4, 4, 5}));
  EXPECT_FALSE(parameter_versions_match(goal, ParameterVersions{3, 5, 5}));
  EXPECT_FALSE(parameter_versions_match(goal, ParameterVersions{3, 4, 6}));
}

TEST(ParameterSnapshotTest, status_json_is_latched_and_well_formed)
{
  using moon_jtac_controller::ParameterClass;
  using moon_jtac_controller::ParameterDecision;
  using moon_jtac_controller::ParameterUpdateStatus;
  using moon_jtac_controller::parameter_status_json;

  ParameterUpdateStatus status;
  status.sequence = 7;
  status.parameter_class = ParameterClass::Motion;
  status.decision = ParameterDecision::Deferred;
  status.names = {"admittance_controller.admittance.mass", "a\"b"};
  status.versions = {11, 12, 13};
  status.detail = "applies at the next goal acceptance";

  const std::string json = parameter_status_json(status);
  EXPECT_NE(json.find("\"seq\":7"), std::string::npos);
  EXPECT_NE(json.find("\"state\":\"deferred\""), std::string::npos);
  EXPECT_NE(json.find("\"class\":\"motion\""), std::string::npos);
  EXPECT_NE(
    json.find("\"admittance_controller.admittance.mass\""), std::string::npos);
  EXPECT_NE(json.find("\"a\\\"b\""), std::string::npos);
  EXPECT_NE(json.find("\"motion_version\":11"), std::string::npos);
  EXPECT_NE(json.find("\"admittance_version\":12"), std::string::npos);
  EXPECT_NE(json.find("\"stop_version\":13"), std::string::npos);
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

TEST(GoalContextTest, phases_follow_explicit_transitions)
{
  GoalContext context;
  EXPECT_EQ(context.phase, GoalPhase::Idle);
  EXPECT_FALSE(context.active());

  context.phase = GoalPhase::Pending;
  EXPECT_TRUE(context.active());
  context.start();
  EXPECT_EQ(context.phase, GoalPhase::Executing);
  EXPECT_DOUBLE_EQ(context.trajectory_time, 0.0);
  EXPECT_EQ(context.segment_index, 0u);

  context.trajectory_time = 0.5;
  context.segment_index = 2;
  context.mark_endpoint_wait();
  EXPECT_EQ(context.phase, GoalPhase::EndpointWait);
  context.mark_waiting_stop_result();
  EXPECT_EQ(context.phase, GoalPhase::WaitingStopResult);
  EXPECT_TRUE(context.active());

  context.finish(
    GoalOutcome::Succeeded, admittance_controller::StopReason::None);
  EXPECT_EQ(context.phase, GoalPhase::ResultPending);
  EXPECT_TRUE(context.result_decided());
  EXPECT_FALSE(context.active());
  EXPECT_EQ(context.outcome, GoalOutcome::Succeeded);
  context.mark_result_delivered();
  EXPECT_EQ(context.phase, GoalPhase::Succeeded);
}

TEST(GoalLedgerTest, finished_result_does_not_block_next_goal)
{
  GoalLedger ledger;
  GoalContext first;
  first.goal_id = 1;
  first.execution_generation = 10;
  const size_t first_slot = ledger.admit(first);
  ASSERT_NE(first_slot, GoalLedger::kInvalidSlot);
  ASSERT_TRUE(ledger.start(first_slot));
  ASSERT_TRUE(ledger.finish(
    first_slot, GoalOutcome::Aborted, admittance_controller::StopReason::NumericalFailure));

  // finish 已释放运动输出权；结果尚未发送，但新目标可以入账。
  EXPECT_FALSE(ledger.has_active_goal());
  GoalContext second;
  second.goal_id = 2;
  second.execution_generation = 11;
  const size_t second_slot = ledger.admit(second);
  ASSERT_NE(second_slot, GoalLedger::kInvalidSlot);
  EXPECT_NE(second_slot, first_slot);
  EXPECT_TRUE(ledger.has_active_goal());
  EXPECT_TRUE(ledger.matches_active(second.goal_id, second.execution_generation));

  // 旧结果仍独立保留，可在新目标执行期间被领取和释放。
  size_t ready_slot = GoalLedger::kInvalidSlot;
  ASSERT_TRUE(ledger.take_ready(ready_slot));
  EXPECT_EQ(ready_slot, first_slot);
  EXPECT_EQ(ledger.context(ready_slot)->outcome, GoalOutcome::Aborted);
  EXPECT_EQ(
    ledger.context(ready_slot)->original_reason,
    admittance_controller::StopReason::NumericalFailure);
  ledger.release(ready_slot);
  EXPECT_TRUE(ledger.is_active(second_slot));
  EXPECT_TRUE(ledger.has_active_goal());

  // 旧目标的延迟取消不能匹配新目标。
  EXPECT_FALSE(ledger.matches_active(first.goal_id, first.execution_generation));
}

TEST(GoalLedgerTest, stop_failure_preserves_task_reason_and_finishes_once)
{
  GoalLedger ledger;
  GoalContext context;
  context.goal_id = 9;
  context.execution_generation = 90;
  const size_t slot = ledger.admit(context);
  ASSERT_NE(slot, GoalLedger::kInvalidSlot);
  ASSERT_TRUE(ledger.start(slot));
  ASSERT_TRUE(ledger.finish_with_stop_failure(
    slot, admittance_controller::StopReason::PathToleranceViolation,
    admittance_controller::StopReason::WriteFailure));

  ASSERT_TRUE(ledger.is_ready(slot));
  const auto * finished = ledger.context(slot);
  ASSERT_NE(finished, nullptr);
  EXPECT_EQ(finished->outcome, GoalOutcome::Aborted);
  EXPECT_EQ(
    finished->original_reason,
    admittance_controller::StopReason::PathToleranceViolation);
  EXPECT_EQ(
    finished->stop_failure_reason,
    admittance_controller::StopReason::WriteFailure);
  EXPECT_TRUE(finished->stop_unconfirmed);

  // 同一目标不能再次决定终态。
  EXPECT_FALSE(ledger.finish(slot, GoalOutcome::Succeeded, admittance_controller::StopReason::None));
  EXPECT_FALSE(ledger.finish_with_stop_failure(
    slot, admittance_controller::StopReason::Cancel,
    admittance_controller::StopReason::WriteFailure));
  EXPECT_EQ(finished->original_reason, admittance_controller::StopReason::PathToleranceViolation);

  size_t ready_slot = GoalLedger::kInvalidSlot;
  ASSERT_TRUE(ledger.take_ready(ready_slot));
  EXPECT_EQ(ready_slot, slot);
  // 结果已领取但未释放前，不能被第二个消费者重复领取。
  EXPECT_FALSE(ledger.take_ready(ready_slot));
  ledger.release(slot);
}

TEST(GoalLedgerTest, finished_result_does_not_block_new_goal_or_overwrite)
{
  GoalLedger ledger;
  GoalContext first;
  first.goal_id = 1;
  first.execution_generation = 10;
  const size_t first_slot = ledger.admit(first);
  ASSERT_NE(first_slot, GoalLedger::kInvalidSlot);
  ASSERT_TRUE(ledger.start(first_slot));
  ASSERT_TRUE(ledger.finish(
    first_slot, GoalOutcome::Aborted,
    admittance_controller::StopReason::PathToleranceViolation));

  // 结果尚未发送，但运动输出权已经在 finish 时释放。
  EXPECT_FALSE(ledger.has_active_goal());
  EXPECT_TRUE(ledger.is_ready(first_slot));

  GoalContext second;
  second.goal_id = 2;
  second.execution_generation = 11;
  const size_t second_slot = ledger.admit(second);
  ASSERT_NE(second_slot, GoalLedger::kInvalidSlot);
  EXPECT_NE(second_slot, first_slot);
  EXPECT_TRUE(ledger.has_active_goal());

  // 新目标不能覆盖旧结果；旧槽位仍保存原目标身份。
  ASSERT_TRUE(ledger.is_ready(first_slot));
  EXPECT_EQ(ledger.context(first_slot)->goal_id, 1u);
  EXPECT_EQ(
    ledger.context(first_slot)->original_reason,
    admittance_controller::StopReason::PathToleranceViolation);

  // 释放旧结果不能清掉新目标的运动输出权。
  size_t ready_slot = GoalLedger::kInvalidSlot;
  ASSERT_TRUE(ledger.take_ready(ready_slot));
  EXPECT_EQ(ready_slot, first_slot);
  ledger.release(ready_slot);
  EXPECT_TRUE(ledger.has_active_goal());
  EXPECT_TRUE(ledger.is_active(second_slot));
}

TEST(GoalLedgerTest, exactly_one_consumer_can_take_ready_result)
{
  GoalLedger ledger;
  GoalContext context;
  context.goal_id = 11;
  context.execution_generation = 110;
  const size_t slot = ledger.admit(context);
  ASSERT_NE(slot, GoalLedger::kInvalidSlot);
  ASSERT_TRUE(ledger.start(slot));
  ASSERT_TRUE(ledger.finish(
    slot, GoalOutcome::Aborted, admittance_controller::StopReason::NumericalFailure));

  std::atomic<bool> start{false};
  std::atomic<int> winners{0};
  const auto consumer = [&ledger, &start, &winners]() {
      while (!start.load(std::memory_order_acquire))
      {
        std::this_thread::yield();
      }
      size_t taken = GoalLedger::kInvalidSlot;
      if (ledger.take_ready(taken))
      {
        winners.fetch_add(1, std::memory_order_relaxed);
      }
    };
  std::thread first(consumer);
  std::thread second(consumer);
  start.store(true, std::memory_order_release);
  first.join();
  second.join();
  EXPECT_EQ(winners.load(std::memory_order_relaxed), 1);

  size_t remaining = GoalLedger::kInvalidSlot;
  EXPECT_FALSE(ledger.take_ready(remaining));
  ledger.release(slot);
}

TEST(GoalLedgerTest, stale_uuid_does_not_match_active_goal)
{
  GoalLedger ledger;
  GoalContext active;
  active.goal_id = 7;
  active.execution_generation = 70;
  active.uuid.fill(1);
  const size_t slot = ledger.admit(active);
  ASSERT_NE(slot, GoalLedger::kInvalidSlot);

  std::array<uint8_t, 16> stale{};
  stale.fill(2);
  EXPECT_TRUE(GoalLedger::same_uuid(ledger.context(slot)->uuid, active.uuid));
  EXPECT_FALSE(GoalLedger::same_uuid(ledger.context(slot)->uuid, stale));
}

TEST(GoalLedgerTest, release_waits_for_realtime_access_to_finish)
{
  GoalLedger ledger;
  GoalContext context;
  context.goal_id = 11;
  context.execution_generation = 110;
  const size_t slot = ledger.admit(context);
  ASSERT_NE(slot, GoalLedger::kInvalidSlot);

  // 模拟实时线程仍持有槽位上下文指针。
  ledger.rt_enter(slot);
  std::atomic<bool> released{false};
  std::thread releaser([&ledger, slot, &released]() {
      ledger.release(slot);
      released.store(true, std::memory_order_release);
    });
  for (int attempt = 0; attempt < 50 && !released.load(std::memory_order_acquire);
    ++attempt)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  EXPECT_FALSE(released.load(std::memory_order_acquire));
  EXPECT_EQ(ledger.rt_access_count(slot), 1u);

  // 实时线程退出后，回收才能完成。
  ledger.rt_exit(slot);
  releaser.join();
  EXPECT_TRUE(released.load(std::memory_order_acquire));
  EXPECT_EQ(ledger.rt_access_count(slot), 0u);
  EXPECT_FALSE(ledger.is_active(slot));
}

namespace
{
struct TripleSample
{
  uint64_t sequence = 0;
  double first = 0.0;
  double second = 0.0;
};
}  // namespace

TEST(TripleBufferTest, repeated_read_returns_latest_without_new_data)
{
  moon_jtac_controller::TripleBuffer<TripleSample> buffer;
  EXPECT_EQ(buffer.read().sequence, 0u);
  buffer.write(TripleSample{1, 1.0, 1.0});
  EXPECT_EQ(buffer.read().sequence, 1u);
  // 没有新写入时重复读取仍返回同一份最新快照，不会交换到空/旧槽位。
  const auto repeated = buffer.read();
  EXPECT_EQ(repeated.sequence, 1u);
  EXPECT_DOUBLE_EQ(repeated.first, 1.0);

  buffer.write(TripleSample{2, 2.0, 2.0});
  const auto latest = buffer.read();
  EXPECT_EQ(latest.sequence, 2u);
  EXPECT_DOUBLE_EQ(latest.second, 2.0);
}

TEST(TripleBufferTest, slow_consumer_never_observes_torn_snapshot)
{
  moon_jtac_controller::TripleBuffer<TripleSample> buffer;
  std::atomic<bool> writer_done{false};
  std::atomic<bool> consistent{true};
  std::atomic<int> reads{0};

  std::thread writer([&buffer, &writer_done]() {
      for (uint64_t sequence = 1; sequence <= 20000; ++sequence)
      {
        buffer.write(TripleSample{
          sequence, static_cast<double>(sequence), static_cast<double>(sequence)});
        if (sequence % 128 == 0)
        {
          std::this_thread::yield();
        }
      }
      writer_done.store(true, std::memory_order_release);
    });
  std::thread reader([&buffer, &writer_done, &consistent, &reads]() {
      while (!writer_done.load(std::memory_order_acquire) || reads.load() < 10)
      {
        const auto sample = buffer.read();
        if (sample.sequence != 0)
        {
          if (
            sample.first != static_cast<double>(sample.sequence) ||
            sample.second != static_cast<double>(sample.sequence))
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

TEST(TripleBufferTest, concurrent_reads_never_regress_and_final_frame_is_delivered)
{
  // 发布代数与槽位交换必须是同一次交接：消费者若先观察到新代数、
  // 再交换到尚未更新的旧 middle，就会返回更旧的快照（序号回退）。
  // 字段撕裂为 0 不能证明交接正确，必须同时验证序号单调。
  moon_jtac_controller::TripleBuffer<TripleSample> buffer;
  constexpr uint64_t kFrames = 400000;
  std::atomic<bool> writer_done{false};
  std::atomic<uint64_t> regressions{0};
  std::atomic<uint64_t> torn{0};
  std::atomic<uint64_t> reads{0};

  std::thread writer([&buffer, &writer_done]() {
      for (uint64_t sequence = 1; sequence <= kFrames; ++sequence)
      {
        buffer.write(TripleSample{
          sequence, static_cast<double>(sequence), static_cast<double>(sequence)});
        if (sequence % 16 == 0)
        {
          std::this_thread::yield();
        }
      }
      writer_done.store(true, std::memory_order_release);
    });
  std::thread reader(
    [&buffer, &writer_done, &regressions, &torn, &reads]() {
      uint64_t previous = 0;
      while (!writer_done.load(std::memory_order_acquire))
      {
        const auto sample = buffer.read();
        if (sample.sequence < previous)
        {
          regressions.fetch_add(1, std::memory_order_relaxed);
        }
        if (
          sample.sequence != 0 &&
          (sample.first != static_cast<double>(sample.sequence) ||
          sample.second != static_cast<double>(sample.sequence)))
        {
          torn.fetch_add(1, std::memory_order_relaxed);
        }
        previous = sample.sequence;
        reads.fetch_add(1, std::memory_order_relaxed);
      }
    });
  writer.join();
  reader.join();

  EXPECT_EQ(regressions.load(), 0u);
  EXPECT_EQ(torn.load(), 0u);
  EXPECT_GT(reads.load(), 0u);
  // 停止发布后，消费者必须能读到最后一帧，而不是停在较早的缓存。
  const auto final_sample = buffer.read();
  EXPECT_EQ(final_sample.sequence, kFrames);
  EXPECT_DOUBLE_EQ(final_sample.first, static_cast<double>(kFrames));
  EXPECT_DOUBLE_EQ(final_sample.second, static_cast<double>(kFrames));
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

TEST(BrakeFeasibilityTest, position_inside_bounds_but_cannot_stop)
{
  const std::vector<double> position{0.57};
  const std::vector<double> velocity{0.2};
  const std::vector<double> lower{0.0};
  const std::vector<double> upper{0.6};
  const std::vector<double> deceleration{1.0};
  const std::vector<double> margin{0.0};
  const std::vector<double> following_error{0.02};
  admittance_controller::BrakeFeasibilityInput input;
  input.num_joints = 1;
  input.position = &position;
  input.velocity = &velocity;
  input.lower = &lower;
  input.upper = &upper;
  input.deceleration = &deceleration;
  input.position_margin = &margin;
  input.following_error = &following_error;
  input.settle_duration = 0.1;
  input.timeout = 1.0;
  input.dt = 0.01;
  admittance_controller::FaultDetail detail;
  EXPECT_FALSE(admittance_controller::check_brake_feasibility(input, detail));
  EXPECT_EQ(
    detail.reason, admittance_controller::StopReason::BrakeInfeasible);

  // 同一位置边界下，离边界更远时可行。
  const std::vector<double> safe_position{0.5};
  input.position = &safe_position;
  EXPECT_TRUE(admittance_controller::check_brake_feasibility(input, detail));
}

TEST(ConfigurationRecordTest, digest_is_order_independent_and_value_sensitive)
{
  const std::vector<std::pair<std::string, std::string>> first = {
    {"stop.stop_timeout", "3"},
    {"admittance_controller.admittance.mass", "doubles:[5,5,5]"}};
  const std::vector<std::pair<std::string, std::string>> reordered = {
    {"admittance_controller.admittance.mass", "doubles:[5,5,5]"},
    {"stop.stop_timeout", "3"}};
  const auto digest = moon_jtac_controller::configuration_digest(first);
  EXPECT_EQ(digest.rfind("fnv1a64:", 0), 0u);
  EXPECT_EQ(digest, moon_jtac_controller::configuration_digest(reordered));

  auto changed = first;
  changed[0].second = "4";
  EXPECT_NE(digest, moon_jtac_controller::configuration_digest(changed));
}

TEST(ConfigurationRecordTest, session_ids_are_unique_and_identity_json_is_stable)
{
  const auto first =
    moon_jtac_controller::new_configuration_session_id("left_arm_controller");
  const auto second =
    moon_jtac_controller::new_configuration_session_id("left_arm_controller");
  EXPECT_FALSE(first.empty());
  EXPECT_NE(first, second);
  EXPECT_EQ(first.rfind("left_arm_controller-", 0), 0u);
  EXPECT_FALSE(moon_jtac_controller::configuration_code_version().empty());

  moon_jtac_controller::ConfigurationRecord record;
  record.name = "单臂低速验证配置";
  record.source = "config/jtac_mode.yaml#arms.left";
  record.session_id = first;
  record.controller = "left_arm_controller";
  record.code_version = "c6c1ce3";
  record.parameter_digest = "fnv1a64:0000000000000001";
  record.admittance_enabled = true;
  record.force_exit_enabled = true;
  record.ft_sensor = "left_ft_sensor";
  record.action_name = "~/follow_joint_trajectory";
  record.joint_count = 7;
  const auto json = moon_jtac_controller::configuration_identity_json(record);
  EXPECT_NE(json.find("\"name\":\"单臂低速验证配置\""), std::string::npos);
  EXPECT_NE(json.find("\"session_id\":\"" + first + "\""), std::string::npos);
  EXPECT_NE(json.find("\"parameter_digest\":\"fnv1a64:"), std::string::npos);
  EXPECT_NE(json.find("\"admittance_enabled\":true"), std::string::npos);
  EXPECT_NE(json.find("\"force_exit_enabled\":true"), std::string::npos);
  EXPECT_NE(json.find("\"joint_count\":7"), std::string::npos);
  EXPECT_NE(
    moon_jtac_controller::configuration_record_filename(record).find(
      "jtac_config_left_arm_controller-"),
    std::string::npos);
}
