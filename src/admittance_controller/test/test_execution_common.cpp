// Copyright (c) 2026, MoonDynamics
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

// 公共执行库的纯数值测试：不初始化 rclcpp、不创建节点、不使用等待。

#include "admittance_controller/execution_common.hpp"

#include <cmath>
#include <vector>

#include "gtest/gtest.h"

namespace
{
using admittance_controller::BrakeFeasibilityInput;
using admittance_controller::CheckStatus;
using admittance_controller::CommandHistory;
using admittance_controller::ConstraintType;
using admittance_controller::FaultDetail;
using admittance_controller::FinalCommandCheckContext;
using admittance_controller::JointCommandLimit;
using admittance_controller::StopReason;
using trajectory_msgs::msg::JointTrajectoryPoint;

JointTrajectoryPoint make_point(std::vector<double> positions)
{
  JointTrajectoryPoint point;
  point.positions = std::move(positions);
  point.velocities.assign(point.positions.size(), 0.0);
  point.accelerations.assign(point.positions.size(), 0.0);
  return point;
}

CommandHistory make_history(const std::vector<double> & positions, double velocity, double dt)
{
  CommandHistory history;
  history.position = positions;
  history.velocity.assign(positions.size(), velocity);
  history.acceleration.assign(positions.size(), 0.0);
  history.valid = true;
  history.velocity_valid = true;
  history.acceleration_valid = true;
  history.period = dt;
  return history;
}

JointCommandLimit make_limit()
{
  JointCommandLimit limit;
  limit.position_check_enabled = true;
  limit.position_limited = true;
  limit.runtime_lower = -3.0;
  limit.runtime_upper = 3.0;
  limit.velocity_check_enabled = true;
  limit.velocity_limited = true;
  limit.max_velocity = 1.0;
  return limit;
}

TEST(CommandHistoryTest, candidate_uses_explicit_formal_history)
{
  const auto limits = std::vector<JointCommandLimit>(1, make_limit());
  const auto formal = make_history({0.1}, 0.2, 0.01);
  auto command = make_point({0.11});
  CommandHistory candidate;
  admittance_controller::compute_candidate_command_history(
    command, formal, limits, 1, 0.01, candidate);

  ASSERT_TRUE(candidate.valid);
  ASSERT_TRUE(candidate.velocity_valid);
  ASSERT_TRUE(candidate.acceleration_valid);
  EXPECT_DOUBLE_EQ(candidate.position[0], 0.11);
  EXPECT_NEAR(candidate.velocity[0], 1.0, 1e-12);
  EXPECT_NEAR(candidate.acceleration[0], 80.0, 1e-9);
}

TEST(CommandHistoryTest, continuous_joint_position_is_unwrapped_before_write)
{
  JointCommandLimit continuous_limit;
  continuous_limit.continuous = true;
  const auto limits = std::vector<JointCommandLimit>(1, continuous_limit);
  const auto formal = make_history({6.0}, 0.0, 0.01);
  auto command = make_point({0.1});
  CommandHistory candidate;
  admittance_controller::compute_candidate_command_history(
    command, formal, limits, 1, 0.01, candidate);

  ASSERT_TRUE(candidate.valid);
  // 0.1 rad 与 6.0 rad 归一到同一圈，展开后保持连续而不是跳到 0.1。
  EXPECT_NEAR(candidate.position[0], 6.0 + std::remainder(0.1 - 6.0, 2.0 * M_PI), 1e-12);
  EXPECT_DOUBLE_EQ(command.positions[0], candidate.position[0]);
}

TEST(CommandHistoryTest, invalid_formal_history_keeps_candidate_invalid)
{
  const auto limits = std::vector<JointCommandLimit>(1, make_limit());
  auto formal = make_history({0.1}, 0.0, 0.01);
  formal.valid = false;
  auto command = make_point({0.2});
  CommandHistory candidate;
  admittance_controller::compute_candidate_command_history(
    command, formal, limits, 1, 0.01, candidate);
  EXPECT_FALSE(candidate.valid);
}

TEST(FinalCommandCheckTest, rejects_position_above_runtime_bound)
{
  const auto limits = std::vector<JointCommandLimit>(1, make_limit());
  auto command = make_point({3.5});
  const auto formal = make_history({0.0}, 0.0, 0.01);
  const auto candidate = make_history({3.5}, 0.0, 0.01);

  FinalCommandCheckContext context;
  context.num_joints = 1;
  context.dt = 0.01;
  context.limits = &limits;
  context.last_commanded = &command;
  context.history = &formal;
  context.candidate_history = &candidate;
  context.command_baseline_valid = true;
  context.normal_tracking_allowed = true;
  context.require_normal_tracking = true;

  const auto detail = admittance_controller::check_final_command(command, context);
  EXPECT_EQ(detail.reason, StopReason::JointLimit);
  EXPECT_EQ(detail.status, CheckStatus::ConstraintViolation);
  EXPECT_EQ(detail.constraint, ConstraintType::CommandPosition);
}

TEST(FinalCommandCheckTest, rejects_velocity_derived_from_history)
{
  const auto limits = std::vector<JointCommandLimit>(1, make_limit());
  auto command = make_point({0.2});
  const auto formal = make_history({0.0}, 0.0, 0.01);
  auto candidate = make_history({0.2}, 0.0, 0.01);
  candidate.velocity[0] = 5.0;  // 位置差 0.2 / 0.01 s 超过 1 rad/s

  FinalCommandCheckContext context;
  context.num_joints = 1;
  context.dt = 0.01;
  context.limits = &limits;
  context.last_commanded = &command;
  context.history = &formal;
  context.candidate_history = &candidate;
  context.command_baseline_valid = true;
  context.normal_tracking_allowed = true;
  context.require_normal_tracking = true;

  const auto detail = admittance_controller::check_final_command(command, context);
  EXPECT_EQ(detail.reason, StopReason::VelocityLimit);
  EXPECT_EQ(detail.constraint, ConstraintType::CommandVelocityFromHistory);
}

TEST(FinalCommandCheckTest, requires_valid_baseline)
{
  const auto limits = std::vector<JointCommandLimit>(1, make_limit());
  auto command = make_point({0.0});
  const auto formal = make_history({0.0}, 0.0, 0.01);
  const auto candidate = make_history({0.0}, 0.0, 0.01);

  FinalCommandCheckContext context;
  context.num_joints = 1;
  context.dt = 0.01;
  context.limits = &limits;
  context.last_commanded = &command;
  context.history = &formal;
  context.candidate_history = &candidate;
  context.command_baseline_valid = false;

  const auto detail = admittance_controller::check_final_command(command, context);
  EXPECT_EQ(detail.reason, StopReason::ExecutionNotReady);
  EXPECT_EQ(detail.status, CheckStatus::NotReady);
}

TEST(BrakeFeasibilityTest, accepts_stop_inside_position_range)
{
  const std::vector<double> position{0.0};
  const std::vector<double> velocity{0.5};
  const std::vector<double> lower{-1.0};
  const std::vector<double> upper{1.0};
  const std::vector<double> deceleration{1.0};
  const std::vector<double> margin{0.0};
  const std::vector<double> following_error{0.0};

  BrakeFeasibilityInput input;
  input.num_joints = 1;
  input.position = &position;
  input.velocity = &velocity;
  input.lower = &lower;
  input.upper = &upper;
  input.deceleration = &deceleration;
  input.position_margin = &margin;
  input.following_error = &following_error;
  input.settle_duration = 0.1;
  input.timeout = 2.0;
  input.dt = 0.01;

  FaultDetail detail;
  EXPECT_TRUE(admittance_controller::check_brake_feasibility(input, detail));
  EXPECT_EQ(detail.reason, StopReason::None);
}

TEST(BrakeFeasibilityTest, rejects_stop_that_crosses_position_bound)
{
  const std::vector<double> position{0.95};
  const std::vector<double> velocity{1.0};
  const std::vector<double> lower{-1.0};
  const std::vector<double> upper{1.0};
  const std::vector<double> deceleration{1.0};
  const std::vector<double> margin{0.0};
  const std::vector<double> following_error{0.0};

  BrakeFeasibilityInput input;
  input.num_joints = 1;
  input.position = &position;
  input.velocity = &velocity;
  input.lower = &lower;
  input.upper = &upper;
  input.deceleration = &deceleration;
  input.position_margin = &margin;
  input.following_error = &following_error;
  input.settle_duration = 0.1;
  input.timeout = 2.0;
  input.dt = 0.01;

  FaultDetail detail;
  EXPECT_FALSE(admittance_controller::check_brake_feasibility(input, detail));
  EXPECT_EQ(detail.reason, StopReason::BrakeInfeasible);
  EXPECT_EQ(detail.constraint, ConstraintType::CommandPosition);
}

TEST(BrakeFeasibilityTest, rejects_non_positive_period)
{
  const std::vector<double> values{0.0};
  BrakeFeasibilityInput input;
  input.num_joints = 1;
  input.position = &values;
  input.velocity = &values;
  input.lower = &values;
  input.upper = &values;
  input.deceleration = &values;
  input.position_margin = &values;
  input.following_error = &values;
  input.settle_duration = 0.1;
  input.timeout = 1.0;
  input.dt = 0.0;

  FaultDetail detail;
  EXPECT_FALSE(admittance_controller::check_brake_feasibility(input, detail));
  EXPECT_EQ(detail.reason, StopReason::PeriodAnomaly);
  EXPECT_EQ(detail.status, CheckStatus::InputError);
}

}  // namespace

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
