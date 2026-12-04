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

// 公共执行库的纯数值测试：不初始化 rclcpp、不创建节点、不使用等待，
// 也不使用任何 ROS 消息类型。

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
using admittance_controller::JointCommand;
using admittance_controller::JointCommandLimit;
using admittance_controller::StopReason;
using admittance_controller::mutable_view;
using admittance_controller::view;

JointCommand make_command(std::vector<double> positions)
{
  JointCommand command;
  command.position = std::move(positions);
  command.velocity.assign(command.position.size(), 0.0);
  command.acceleration.assign(command.position.size(), 0.0);
  command.position_available = true;
  command.velocity_available = true;
  command.acceleration_available = true;
  return command;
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
  auto command = make_command({0.11});
  CommandHistory candidate;
  admittance_controller::compute_candidate_command_history(
    mutable_view(command), formal, limits, 1, 0.01, candidate);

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
  auto command = make_command({0.1});
  CommandHistory candidate;
  admittance_controller::compute_candidate_command_history(
    mutable_view(command), formal, limits, 1, 0.01, candidate);

  ASSERT_TRUE(candidate.valid);
  // 0.1 rad 与 6.0 rad 归一到同一圈，展开后保持连续而不是跳到 0.1。
  EXPECT_NEAR(candidate.position[0], 6.0 + std::remainder(0.1 - 6.0, 2.0 * M_PI), 1e-12);
  EXPECT_DOUBLE_EQ(command.position[0], candidate.position[0]);
}

TEST(CommandHistoryTest, invalid_formal_history_keeps_candidate_invalid)
{
  const auto limits = std::vector<JointCommandLimit>(1, make_limit());
  auto formal = make_history({0.1}, 0.0, 0.01);
  formal.valid = false;
  auto command = make_command({0.2});
  CommandHistory candidate;
  admittance_controller::compute_candidate_command_history(
    mutable_view(command), formal, limits, 1, 0.01, candidate);
  EXPECT_FALSE(candidate.valid);
}

TEST(CommandHistoryTest, empty_and_mismatched_views_leave_candidate_invalid)
{
  const auto limits = std::vector<JointCommandLimit>(2, make_limit());
  const auto formal = make_history({0.0, 0.0}, 0.0, 0.01);

  // 空视图：没有可展开的位置，候选保持无效且不得写入。
  JointCommand empty_command;
  CommandHistory empty_candidate;
  admittance_controller::compute_candidate_command_history(
    mutable_view(empty_command), formal, limits, 2, 0.01, empty_candidate);
  EXPECT_FALSE(empty_candidate.valid);

  // 长度不足：一个关节的视图不能按两个关节计算。
  auto short_command = make_command({0.1});
  CommandHistory short_candidate;
  admittance_controller::compute_candidate_command_history(
    mutable_view(short_command), formal, limits, 2, 0.01, short_candidate);
  EXPECT_FALSE(short_candidate.valid);
  EXPECT_EQ(short_command.position.size(), 1u);
  EXPECT_DOUBLE_EQ(short_command.position[0], 0.1);
}

TEST(FinalCommandCheckTest, rejects_position_above_runtime_bound)
{
  const auto limits = std::vector<JointCommandLimit>(1, make_limit());
  auto command = make_command({3.5});
  const auto formal = make_history({0.0}, 0.0, 0.01);
  const auto candidate = make_history({3.5}, 0.0, 0.01);

  FinalCommandCheckContext context;
  context.num_joints = 1;
  context.dt = 0.01;
  context.limits = &limits;
  context.last_commanded = view(command);
  context.history = &formal;
  context.candidate_history = &candidate;
  context.command_baseline_valid = true;
  context.normal_tracking_allowed = true;
  context.require_normal_tracking = true;

  const auto detail = admittance_controller::check_final_command(view(command), context);
  EXPECT_EQ(detail.reason, StopReason::JointLimit);
  EXPECT_EQ(detail.status, CheckStatus::ConstraintViolation);
  EXPECT_EQ(detail.constraint, ConstraintType::CommandPosition);
}

TEST(FinalCommandCheckTest, rejects_velocity_derived_from_history)
{
  const auto limits = std::vector<JointCommandLimit>(1, make_limit());
  auto command = make_command({0.2});
  const auto formal = make_history({0.0}, 0.0, 0.01);
  auto candidate = make_history({0.2}, 0.0, 0.01);
  candidate.velocity[0] = 5.0;  // 位置差 0.2 / 0.01 s 超过 1 rad/s

  FinalCommandCheckContext context;
  context.num_joints = 1;
  context.dt = 0.01;
  context.limits = &limits;
  context.last_commanded = view(command);
  context.history = &formal;
  context.candidate_history = &candidate;
  context.command_baseline_valid = true;
  context.normal_tracking_allowed = true;
  context.require_normal_tracking = true;

  const auto detail = admittance_controller::check_final_command(view(command), context);
  EXPECT_EQ(detail.reason, StopReason::VelocityLimit);
  EXPECT_EQ(detail.constraint, ConstraintType::CommandVelocityFromHistory);
}

TEST(FinalCommandCheckTest, requires_valid_baseline)
{
  const auto limits = std::vector<JointCommandLimit>(1, make_limit());
  auto command = make_command({0.0});
  const auto formal = make_history({0.0}, 0.0, 0.01);
  const auto candidate = make_history({0.0}, 0.0, 0.01);

  FinalCommandCheckContext context;
  context.num_joints = 1;
  context.dt = 0.01;
  context.limits = &limits;
  context.last_commanded = view(command);
  context.history = &formal;
  context.candidate_history = &candidate;
  context.command_baseline_valid = false;

  const auto detail = admittance_controller::check_final_command(view(command), context);
  EXPECT_EQ(detail.reason, StopReason::ExecutionNotReady);
  EXPECT_EQ(detail.status, CheckStatus::NotReady);
}

TEST(FinalCommandCheckTest, empty_and_mismatched_views_are_rejected)
{
  const auto limits = std::vector<JointCommandLimit>(2, make_limit());
  auto command = make_command({0.0, 0.0});
  const auto formal = make_history({0.0, 0.0}, 0.0, 0.01);
  const auto candidate = make_history({0.0, 0.0}, 0.0, 0.01);

  FinalCommandCheckContext context;
  context.num_joints = 2;
  context.dt = 0.01;
  context.limits = &limits;
  context.last_commanded = view(command);
  context.history = &formal;
  context.candidate_history = &candidate;
  context.command_baseline_valid = true;
  context.normal_tracking_allowed = true;

  // 未提供最近命令（默认空视图）按执行未就绪处理，与旧 nullptr 行为一致。
  FinalCommandCheckContext no_baseline = context;
  no_baseline.last_commanded = admittance_controller::JointCommandView{};
  auto detail = admittance_controller::check_final_command(view(command), no_baseline);
  EXPECT_EQ(detail.reason, StopReason::ExecutionNotReady);
  EXPECT_EQ(detail.status, CheckStatus::NotReady);

  // 命令视图长度不足属于输入错误，不参与约束检查。
  auto short_command = make_command({0.0});
  detail = admittance_controller::check_final_command(view(short_command), context);
  EXPECT_EQ(detail.reason, StopReason::InvalidInput);
  EXPECT_EQ(detail.status, CheckStatus::InputError);
}

TEST(FinalCommandCheckTest, rejected_candidate_does_not_modify_formal_history)
{
  const auto limits = std::vector<JointCommandLimit>(1, make_limit());
  auto command = make_command({3.5});
  auto formal = make_history({0.1}, 0.2, 0.01);
  const auto formal_before = formal;
  auto candidate = make_history({3.5}, 1.0, 0.01);
  const auto candidate_before = candidate;

  FinalCommandCheckContext context;
  context.num_joints = 1;
  context.dt = 0.01;
  context.limits = &limits;
  context.last_commanded = view(command);
  context.history = &formal;
  context.candidate_history = &candidate;
  context.command_baseline_valid = true;
  context.normal_tracking_allowed = true;
  context.require_normal_tracking = true;

  const auto detail = admittance_controller::check_final_command(view(command), context);
  ASSERT_EQ(detail.reason, StopReason::JointLimit);

  // 检查函数只读：拒绝候选不得写回正式历史，也不得修改候选缓冲区。
  EXPECT_EQ(formal.position, formal_before.position);
  EXPECT_EQ(formal.velocity, formal_before.velocity);
  EXPECT_EQ(formal.acceleration, formal_before.acceleration);
  EXPECT_EQ(formal.valid, formal_before.valid);
  EXPECT_EQ(formal.velocity_valid, formal_before.velocity_valid);
  EXPECT_EQ(formal.acceleration_valid, formal_before.acceleration_valid);
  EXPECT_EQ(formal.sequence, formal_before.sequence);
  EXPECT_EQ(candidate.position, candidate_before.position);
  EXPECT_EQ(candidate.velocity, candidate_before.velocity);
  EXPECT_EQ(candidate.acceleration, candidate_before.acceleration);
}

TEST(CommandHistoryTest, unavailable_position_does_not_generate_candidate_or_unwrap)
{
  // 缓冲保留有限数值，但 position_available=false：不得读取或原地展开。
  JointCommandLimit continuous_limit;
  continuous_limit.continuous = true;
  const auto limits = std::vector<JointCommandLimit>(2, continuous_limit);
  auto formal = make_history({6.0, 6.0}, 0.0, 0.01);
  const auto formal_before = formal;
  auto command = make_command({0.1, 0.2});
  command.position_available = false;

  CommandHistory candidate;
  admittance_controller::compute_candidate_command_history(
    mutable_view(command), formal, limits, 2, 0.01, candidate);

  EXPECT_FALSE(candidate.valid);
  EXPECT_FALSE(candidate.velocity_valid);
  EXPECT_FALSE(candidate.acceleration_valid);
  EXPECT_DOUBLE_EQ(command.position[0], 0.1);
  EXPECT_DOUBLE_EQ(command.position[1], 0.2);
  EXPECT_EQ(formal.position, formal_before.position);
  EXPECT_EQ(formal.velocity, formal_before.velocity);
  EXPECT_EQ(formal.acceleration, formal_before.acceleration);
  EXPECT_EQ(formal.valid, formal_before.valid);
  EXPECT_EQ(formal.sequence, formal_before.sequence);
}

TEST(FinalCommandCheckTest, unavailable_fields_are_rejected_without_reading_buffers)
{
  const auto limits = std::vector<JointCommandLimit>(1, make_limit());
  auto formal = make_history({0.0}, 0.0, 0.01);
  const auto formal_before = formal;
  const auto candidate = make_history({0.0}, 0.0, 0.01);

  // 每种字段单独标记为不可用，缓冲仍保留有限数值；都必须按输入错误拒绝。
  // last_commanded 使用独立的、完整有效的上一周期命令，避免与候选混同。
  const auto last_commanded_command = make_command({0.0});
  const auto check_with_unavailable = [&](bool position, bool velocity, bool acceleration) {
      auto command = make_command({0.2});
      command.position_available = position;
      command.velocity_available = velocity;
      command.acceleration_available = acceleration;

      FinalCommandCheckContext context;
      context.num_joints = 1;
      context.dt = 0.01;
      context.limits = &limits;
      context.last_commanded = view(last_commanded_command);
      context.history = &formal;
      context.candidate_history = &candidate;
      context.command_baseline_valid = true;
      context.normal_tracking_allowed = true;
      context.require_normal_tracking = true;
      return admittance_controller::check_final_command(view(command), context);
    };

  auto detail = check_with_unavailable(false, true, true);
  EXPECT_EQ(detail.reason, StopReason::InvalidInput);
  EXPECT_EQ(detail.status, CheckStatus::InputError);

  detail = check_with_unavailable(true, false, true);
  EXPECT_EQ(detail.reason, StopReason::InvalidInput);
  EXPECT_EQ(detail.status, CheckStatus::InputError);

  detail = check_with_unavailable(true, true, false);
  EXPECT_EQ(detail.reason, StopReason::InvalidInput);
  EXPECT_EQ(detail.status, CheckStatus::InputError);

  // 拒绝路径不得提交正式历史。
  EXPECT_EQ(formal.position, formal_before.position);
  EXPECT_EQ(formal.velocity, formal_before.velocity);
  EXPECT_EQ(formal.acceleration, formal_before.acceleration);
  EXPECT_EQ(formal.valid, formal_before.valid);
  EXPECT_EQ(formal.velocity_valid, formal_before.velocity_valid);
  EXPECT_EQ(formal.acceleration_valid, formal_before.acceleration_valid);
  EXPECT_EQ(formal.sequence, formal_before.sequence);
}

TEST(FinalCommandCheckTest, unavailable_last_commanded_is_not_read)
{
  const auto limits = std::vector<JointCommandLimit>(1, make_limit());
  const auto formal = make_history({0.0}, 0.0, 0.01);
  const auto candidate = make_history({0.0}, 0.0, 0.01);
  auto command = make_command({0.2});

  FinalCommandCheckContext context;
  context.num_joints = 1;
  context.dt = 0.01;
  context.limits = &limits;
  context.last_commanded = view(command);
  context.history = &formal;
  context.candidate_history = &candidate;
  context.command_baseline_valid = true;
  context.normal_tracking_allowed = true;
  context.require_normal_tracking = true;

  // 最近命令位置不可用：即使缓冲非空也没有有效基准。
  auto no_position = make_command({0.0});
  no_position.position_available = false;
  context.last_commanded = view(no_position);
  auto detail = admittance_controller::check_final_command(view(command), context);
  EXPECT_EQ(detail.reason, StopReason::ExecutionNotReady);
  EXPECT_EQ(detail.status, CheckStatus::NotReady);

  // 位置可用但速度不可用：基准字段不完整，按输入错误拒绝。
  auto no_velocity = make_command({0.0});
  no_velocity.velocity_available = false;
  context.last_commanded = view(no_velocity);
  detail = admittance_controller::check_final_command(view(command), context);
  EXPECT_EQ(detail.reason, StopReason::InvalidInput);
  EXPECT_EQ(detail.status, CheckStatus::InputError);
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
