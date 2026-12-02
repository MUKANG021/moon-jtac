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

// 纯目标管理测试：接收仲裁、准备、取消匹配、待执行发布、结果领取和送达确认。
// 不初始化 ROS，不创建 Node/Action/GoalHandle。

#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <cstdint>
#include <limits>
#include <thread>
#include <vector>

#include "admittance_controller/execution_state_machine.hpp"
#include "moon_jtac_controller/goal_ledger.hpp"
#include "moon_jtac_controller/goal_management.hpp"

namespace moon_jtac_controller
{
namespace
{
using admittance_controller::ExecutionState;
using admittance_controller::StopReason;

TrajectoryRequest make_request()
{
  TrajectoryRequest request;
  request.joint_names = {"joint_a", "joint_b"};
  request.start_time.nanoseconds = 0;
  request.start_time.valid = true;
  request.goal_time_tolerance.nanoseconds = 0;
  request.goal_time_tolerance.valid = true;

  TrajectoryPoint first;
  first.time_from_start.nanoseconds = 0;
  first.time_from_start.valid = true;
  first.positions = {0.1, 0.2};
  first.velocities = {0.0, 0.0};
  first.positions_provided = true;
  first.velocities_provided = true;
  request.points.push_back(first);

  TrajectoryPoint second;
  second.time_from_start.nanoseconds = 1000000000;
  second.time_from_start.valid = true;
  second.positions = {0.3, 0.4};
  second.velocities = {0.0, 0.0};
  second.positions_provided = true;
  second.velocities_provided = true;
  request.points.push_back(second);
  return request;
}

GoalPreparationInput make_preparation_input()
{
  GoalPreparationInput input;
  input.request = make_request();
  input.start_snapshot_available = true;
  input.start.position = {0.1, 0.2};
  input.start.velocity = {0.0, 0.0};
  input.start.position_tolerance = 0.1;
  input.start.velocity_tolerance = 0.1;
  input.joint_names = {"joint_a", "joint_b"};
  input.limits.max_points = 100;
  input.limits.max_duration = 60.0;
  input.limits.endpoint_velocity_tolerance = 1e-3;
  input.tolerance_defaults.path_position = 0.1;
  input.tolerance_defaults.goal_position = 0.01;
  input.tolerance_defaults.goal_velocity = 0.01;
  input.tolerance_defaults.completion_position = 0.02;
  input.tolerance_defaults.completion_velocity = 0.01;
  input.tolerance_defaults.completion_timeout = 1.0;
  input.continuous_joints = {false, false};
  input.now_ns = 0;
  input.start_lateness_tolerance = 0.1;
  return input;
}

GoalContext make_context(uint64_t id, uint64_t generation, uint8_t uuid_value = 1)
{
  GoalContext context;
  context.uuid.fill(uuid_value);
  context.goal_id = id;
  context.execution_generation = generation;
  context.phase = GoalPhase::Pending;
  return context;
}

TEST(GoalAdmissionTest, rejects_before_touching_the_ledger)
{
  GoalAdmissionInput input;
  input.controller_active = false;
  EXPECT_EQ(
    evaluate_goal_admission(input).reason,
    GoalRejectionReason::ControllerInactive);

  input = GoalAdmissionInput{};
  input.exit_requested = true;
  EXPECT_EQ(
    evaluate_goal_admission(input).reason, GoalRejectionReason::ExitRequested);

  input = GoalAdmissionInput{};
  input.execution_state = ExecutionState::Running;
  EXPECT_EQ(
    evaluate_goal_admission(input).reason,
    GoalRejectionReason::ExecutionStateNotHold);

  input = GoalAdmissionInput{};
  input.has_reserved_goal = true;
  EXPECT_EQ(
    evaluate_goal_admission(input).reason,
    GoalRejectionReason::ReservedGoalExists);

  input = GoalAdmissionInput{};
  input.ledger_has_active_goal = true;
  EXPECT_EQ(
    evaluate_goal_admission(input).reason,
    GoalRejectionReason::ActiveGoalExists);

  input = GoalAdmissionInput{};
  input.ledger_has_free_slot = false;
  EXPECT_EQ(
    evaluate_goal_admission(input).reason, GoalRejectionReason::NoFreeSlot);

  input = GoalAdmissionInput{};
  const auto accepted = evaluate_goal_admission(input);
  EXPECT_TRUE(accepted.accepted);
  EXPECT_EQ(accepted.reason, GoalRejectionReason::None);
}

TEST(GoalPreparationTest, builds_immutable_trajectory_and_tolerances)
{
  GoalPreparationInput input = make_preparation_input();
  GoalPreparationResult result;
  ASSERT_TRUE(prepare_goal(input, result)) << result.error.format();
  ASSERT_TRUE(result.valid);
  EXPECT_EQ(result.rejection, GoalRejectionReason::None);
  EXPECT_EQ(result.prepared.joint_count(), 2u);
  EXPECT_EQ(result.prepared.size(), 2u);
  EXPECT_EQ(result.tolerances.path.size(), 2u);
  EXPECT_EQ(result.start_time_ns, 0);
}

TEST(GoalPreparationTest, rejects_timestamp_and_start_snapshot_errors)
{
  GoalPreparationResult result;
  GoalPreparationInput input = make_preparation_input();
  input.request.start_time.valid = false;
  EXPECT_FALSE(prepare_goal(input, result));
  EXPECT_EQ(result.rejection, GoalRejectionReason::InvalidStartTimestamp);

  input = make_preparation_input();
  input.request.start_time.nanoseconds = -1;
  EXPECT_FALSE(prepare_goal(input, result));
  EXPECT_EQ(result.rejection, GoalRejectionReason::InvalidStartTimestamp);

  input = make_preparation_input();
  input.request.start_time.nanoseconds = 1000000000;
  input.now_ns = 2000000000;
  input.start_lateness_tolerance = 0.1;
  EXPECT_FALSE(prepare_goal(input, result));
  EXPECT_EQ(result.rejection, GoalRejectionReason::ExpiredStartTimestamp);

  input = make_preparation_input();
  input.start_snapshot_available = false;
  EXPECT_FALSE(prepare_goal(input, result));
  EXPECT_EQ(result.rejection, GoalRejectionReason::StartSnapshotUnavailable);
}

TEST(GoalPreparationTest, classifies_joint_and_tolerance_errors)
{
  GoalPreparationResult result;
  GoalPreparationInput input = make_preparation_input();
  input.request.points[0].positions[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(prepare_goal(input, result));
  EXPECT_EQ(result.rejection, GoalRejectionReason::InvalidGoal);

  input = make_preparation_input();
  input.request.path_tolerance.push_back({"joint_a", -2.0, 0.0, 0.0});
  EXPECT_FALSE(prepare_goal(input, result));
  EXPECT_EQ(result.rejection, GoalRejectionReason::InvalidGoal);

  input = make_preparation_input();
  input.request.joint_names = {"joint_a", "unknown_joint"};
  EXPECT_FALSE(prepare_goal(input, result));
  EXPECT_EQ(result.rejection, GoalRejectionReason::InvalidJoints);
}

TEST(GoalLedgerManagementTest, publish_pending_happens_once)
{
  GoalLedger ledger;
  const size_t slot = ledger.admit(make_context(1, 10));
  ASSERT_NE(slot, GoalLedger::kInvalidSlot);
  EXPECT_TRUE(ledger.publish_pending(slot, 42));
  EXPECT_EQ(ledger.context(slot)->pending_request_sequence, 42u);
  EXPECT_TRUE(ledger.pending_request_matches(slot, 1, 10, 42));
  EXPECT_FALSE(ledger.pending_request_matches(slot, 1, 10, 43));
  EXPECT_FALSE(ledger.pending_request_matches(slot, 2, 10, 42));
  EXPECT_FALSE(ledger.publish_pending(slot, 43));
  EXPECT_EQ(ledger.context(slot)->pending_request_sequence, 42u);
}

TEST(GoalLedgerManagementTest, cancel_matches_only_current_identity)
{
  GoalLedger ledger;
  GoalContext context = make_context(7, 70, 3);
  const size_t slot = ledger.admit(context);
  ASSERT_NE(slot, GoalLedger::kInvalidSlot);

  EXPECT_EQ(
    ledger.match_cancel(context.uuid, 7, 70).status,
    GoalLedger::CancelMatchStatus::Matched);
  EXPECT_EQ(
    ledger.match_cancel(context.uuid, 8, 70).status,
    GoalLedger::CancelMatchStatus::StaleIdentity);
  EXPECT_EQ(
    ledger.match_cancel(context.uuid, 7, 71).status,
    GoalLedger::CancelMatchStatus::StaleIdentity);

  std::array<uint8_t, 16> stale_uuid{};
  stale_uuid.fill(4);
  EXPECT_EQ(
    ledger.match_cancel(stale_uuid, 7, 70).status,
    GoalLedger::CancelMatchStatus::StaleIdentity);

  ASSERT_TRUE(ledger.start(slot));
  ASSERT_TRUE(ledger.finish(slot, GoalOutcome::Cancelled, StopReason::Cancel));
  EXPECT_EQ(
    ledger.match_cancel(context.uuid, 7, 70).status,
    GoalLedger::CancelMatchStatus::NoActiveGoal);
}

TEST(GoalLedgerManagementTest, acknowledge_requires_taken_result_and_is_idempotent)
{
  GoalLedger ledger;
  const size_t slot = ledger.admit(make_context(1, 10));
  ASSERT_NE(slot, GoalLedger::kInvalidSlot);
  EXPECT_FALSE(ledger.acknowledge_result(slot));
  ASSERT_TRUE(ledger.start(slot));
  ASSERT_TRUE(ledger.finish(slot, GoalOutcome::Aborted, StopReason::NumericalFailure));
  size_t taken = GoalLedger::kInvalidSlot;
  ASSERT_TRUE(ledger.take_ready(taken));
  EXPECT_EQ(taken, slot);
  EXPECT_TRUE(ledger.acknowledge_result(slot));
  EXPECT_FALSE(ledger.acknowledge_result(slot));
}

TEST(GoalLedgerManagementTest, result_delivery_does_not_hold_motion_output)
{
  GoalLedger ledger;
  const size_t first = ledger.admit(make_context(1, 10));
  ASSERT_NE(first, GoalLedger::kInvalidSlot);
  ASSERT_TRUE(ledger.start(first));
  ASSERT_TRUE(ledger.finish_with_stop_failure(
    first, StopReason::PathToleranceViolation, StopReason::WriteFailure));

  // 结果未发送但已释放运动输出权，新目标可以入账。
  EXPECT_FALSE(ledger.has_active_goal());
  const size_t second = ledger.admit(make_context(2, 20, 2));
  ASSERT_NE(second, GoalLedger::kInvalidSlot);
  EXPECT_NE(second, first);
  EXPECT_TRUE(ledger.has_active_goal());
  EXPECT_TRUE(ledger.matches_active(2, 20));

  size_t taken = GoalLedger::kInvalidSlot;
  ASSERT_TRUE(ledger.take_ready(taken));
  EXPECT_EQ(taken, first);
  EXPECT_TRUE(ledger.acknowledge_result(taken));
  EXPECT_TRUE(ledger.is_active(second));
  EXPECT_EQ(ledger.context(second)->goal_id, 2u);
}

TEST(GoalLedgerManagementTest, full_result_slots_reject_next_admission)
{
  GoalLedger ledger;
  for (size_t index = 0; index < GoalLedger::kSlotCount; ++index)
  {
    const size_t slot = ledger.admit(
      make_context(static_cast<uint64_t>(index + 1), 10 + index));
    ASSERT_NE(slot, GoalLedger::kInvalidSlot);
    ASSERT_TRUE(ledger.start(slot));
    ASSERT_TRUE(ledger.finish(slot, GoalOutcome::Aborted, StopReason::InvalidInput));
  }
  EXPECT_FALSE(ledger.has_free_slot());
  EXPECT_FALSE(ledger.has_active_goal());
  GoalAdmissionInput admission;
  admission.ledger_has_free_slot = ledger.has_free_slot();
  EXPECT_EQ(
    evaluate_goal_admission(admission).reason,
    GoalRejectionReason::NoFreeSlot);
  EXPECT_EQ(
    ledger.admit(make_context(99, 990)), GoalLedger::kInvalidSlot);

  // 释放一个结果后，相同槽位可以再次接收目标。
  size_t taken = GoalLedger::kInvalidSlot;
  ASSERT_TRUE(ledger.take_ready(taken));
  ASSERT_TRUE(ledger.acknowledge_result(taken));
  EXPECT_TRUE(ledger.has_free_slot());
  EXPECT_NE(ledger.admit(make_context(100, 1000)), GoalLedger::kInvalidSlot);
}

TEST(GoalLedgerManagementTest, realtime_access_blocks_release_but_not_result_take)
{
  GoalLedger ledger;
  size_t slot = ledger.admit(make_context(1, 10));
  ASSERT_NE(slot, GoalLedger::kInvalidSlot);
  ASSERT_TRUE(ledger.start(slot));
  ASSERT_TRUE(ledger.finish(slot, GoalOutcome::Succeeded, StopReason::None));
  ASSERT_TRUE(ledger.take_ready(slot));

  ledger.rt_enter(slot);
  std::atomic<bool> released{false};
  std::thread releaser([&ledger, slot, &released]() {
      released.store(
        ledger.acknowledge_result(slot), std::memory_order_release);
    });
  for (int attempt = 0; attempt < 50 && !released.load(std::memory_order_acquire);
    ++attempt)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  EXPECT_FALSE(released.load(std::memory_order_acquire));
  EXPECT_EQ(ledger.rt_access_count(slot), 1u);
  ledger.rt_exit(slot);
  releaser.join();
  EXPECT_TRUE(released.load(std::memory_order_acquire));
  EXPECT_FALSE(ledger.is_ready(slot));
}

}  // namespace
}  // namespace moon_jtac_controller

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
