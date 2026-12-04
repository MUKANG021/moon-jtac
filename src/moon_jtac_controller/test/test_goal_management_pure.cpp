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
#include <mutex>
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

TEST(GoalLedgerManagementTest, free_slot_storage_is_not_occupancy)
{
  GoalLedger ledger;
  // context(slot) 对合法槽位总是返回存储地址，空槽也一样；占用判断必须
  // 使用状态谓词。
  ASSERT_NE(ledger.context(0), nullptr);
  EXPECT_FALSE(ledger.is_active(0));
  EXPECT_FALSE(ledger.is_ready(0));
  EXPECT_FALSE(ledger.has_active_goal());
  EXPECT_FALSE(ledger.has_pending_results());
  EXPECT_EQ(ledger.pending_result_count(), 0u);
  EXPECT_EQ(ledger.active_slot(), GoalLedger::kInvalidSlot);

  const size_t slot = ledger.admit(make_context(1, 10));
  ASSERT_NE(slot, GoalLedger::kInvalidSlot);
  ASSERT_TRUE(ledger.start(slot));
  ASSERT_TRUE(ledger.finish(
    slot, GoalOutcome::Aborted, StopReason::InvalidInput));
  EXPECT_FALSE(ledger.has_active_goal());
  EXPECT_TRUE(ledger.has_pending_results());

  GoalLedger::ResultReceipt receipt;
  ASSERT_TRUE(ledger.take_ready(receipt));
  EXPECT_FALSE(ledger.has_active_goal());
  EXPECT_TRUE(ledger.has_pending_results());
  ASSERT_TRUE(ledger.acknowledge_result(receipt));
  EXPECT_FALSE(ledger.has_active_goal());
  EXPECT_FALSE(ledger.has_pending_results());
  ASSERT_NE(ledger.context(slot), nullptr);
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
  // 没有领取就没有有效凭据；空凭据不能回收任何槽位。
  EXPECT_FALSE(ledger.acknowledge_result(GoalLedger::ResultReceipt{}));
  ASSERT_TRUE(ledger.start(slot));
  ASSERT_TRUE(ledger.finish(slot, GoalOutcome::Aborted, StopReason::NumericalFailure));
  GoalLedger::ResultReceipt receipt;
  ASSERT_TRUE(ledger.take_ready(receipt));
  EXPECT_EQ(receipt.slot, slot);
  EXPECT_EQ(receipt.goal_id, 1u);
  EXPECT_EQ(receipt.execution_generation, 10u);
  EXPECT_NE(receipt.delivery_sequence, 0u);
  EXPECT_TRUE(ledger.acknowledge_result(receipt));
  EXPECT_FALSE(ledger.acknowledge_result(receipt));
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

  GoalLedger::ResultReceipt receipt;
  ASSERT_TRUE(ledger.take_ready(receipt));
  EXPECT_EQ(receipt.slot, first);
  EXPECT_TRUE(ledger.acknowledge_result(receipt));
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
  GoalLedger::ResultReceipt receipt;
  ASSERT_TRUE(ledger.take_ready(receipt));
  ASSERT_TRUE(ledger.acknowledge_result(receipt));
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
  GoalLedger::ResultReceipt receipt;
  ASSERT_TRUE(ledger.take_ready(receipt));

  ledger.rt_enter(slot);
  std::atomic<bool> released{false};
  std::thread releaser([&ledger, receipt, &released]() {
      released.store(
        ledger.acknowledge_result(receipt), std::memory_order_release);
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

TEST(GoalLedgerManagementTest, stale_acknowledge_does_not_release_reused_slot)
{
  GoalLedger ledger;
  const size_t slot = ledger.admit(make_context(1, 10, 1));
  ASSERT_NE(slot, GoalLedger::kInvalidSlot);
  ASSERT_TRUE(ledger.start(slot));
  ASSERT_TRUE(ledger.finish(slot, GoalOutcome::Aborted, StopReason::NumericalFailure));
  GoalLedger::ResultReceipt stale_receipt;
  ASSERT_TRUE(ledger.take_ready(stale_receipt));
  ASSERT_TRUE(ledger.acknowledge_result(stale_receipt));

  // 槽位被第二个目标复用，并进入 Delivering。
  const size_t reused = ledger.admit(make_context(2, 20, 2));
  ASSERT_EQ(reused, slot);
  ASSERT_TRUE(ledger.start(reused));
  ASSERT_TRUE(ledger.finish(reused, GoalOutcome::Cancelled, StopReason::Cancel));
  GoalLedger::ResultReceipt current_receipt;
  ASSERT_TRUE(ledger.take_ready(current_receipt));
  ASSERT_EQ(current_receipt.slot, slot);

  // 旧目标的确认/重排不得作用于新目标。
  EXPECT_FALSE(ledger.acknowledge_result(stale_receipt));
  EXPECT_FALSE(ledger.requeue(stale_receipt));
  EXPECT_EQ(ledger.context(slot)->goal_id, 2u);
  EXPECT_TRUE(ledger.acknowledge_result(current_receipt));
  EXPECT_FALSE(ledger.has_active_goal());
}

TEST(GoalLedgerManagementTest, retake_invalidates_previous_delivery_receipt)
{
  GoalLedger ledger;
  const size_t slot = ledger.admit(make_context(5, 50));
  ASSERT_NE(slot, GoalLedger::kInvalidSlot);
  ASSERT_TRUE(ledger.start(slot));
  ASSERT_TRUE(ledger.finish(slot, GoalOutcome::Succeeded, StopReason::None));

  GoalLedger::ResultReceipt first_attempt;
  ASSERT_TRUE(ledger.take_ready(first_attempt));
  ASSERT_TRUE(ledger.requeue(first_attempt));
  GoalLedger::ResultReceipt second_attempt;
  ASSERT_TRUE(ledger.take_ready(second_attempt));
  ASSERT_EQ(second_attempt.slot, first_attempt.slot);
  EXPECT_NE(second_attempt.delivery_sequence, first_attempt.delivery_sequence);

  // 同一目标重新领取后，第一次领取的凭据不能确认或回退新领取。
  EXPECT_FALSE(ledger.acknowledge_result(first_attempt));
  EXPECT_FALSE(ledger.requeue(first_attempt));
  EXPECT_TRUE(ledger.acknowledge_result(second_attempt));
}

TEST(GoalLedgerManagementTest, reset_does_not_regenerate_confusable_receipts)
{
  GoalLedger ledger;
  const size_t slot = ledger.admit(make_context(7, 70, 7));
  ASSERT_NE(slot, GoalLedger::kInvalidSlot);
  ASSERT_TRUE(ledger.start(slot));
  ASSERT_TRUE(ledger.finish(slot, GoalOutcome::Aborted, StopReason::InvalidInput));
  GoalLedger::ResultReceipt old_receipt;
  ASSERT_TRUE(ledger.take_ready(old_receipt));

  ledger.reset();
  EXPECT_FALSE(ledger.acknowledge_result(old_receipt));
  EXPECT_FALSE(ledger.requeue(old_receipt));

  // 复位后同一槽位接收新目标；领取序号只增不减，旧凭据仍不匹配。
  const GoalContext next = make_context(8, 80, 8);
  const size_t reused = ledger.admit(next);
  ASSERT_EQ(reused, slot);
  ASSERT_TRUE(ledger.start(reused));
  ASSERT_TRUE(ledger.finish(reused, GoalOutcome::Succeeded, StopReason::None));
  GoalLedger::ResultReceipt new_receipt;
  ASSERT_TRUE(ledger.take_ready(new_receipt));
  EXPECT_GT(new_receipt.delivery_sequence, old_receipt.delivery_sequence);
  EXPECT_NE(new_receipt.goal_id, old_receipt.goal_id);
  EXPECT_FALSE(ledger.acknowledge_result(old_receipt));
  EXPECT_FALSE(ledger.requeue(old_receipt));
  EXPECT_TRUE(ledger.acknowledge_result(new_receipt));
}

TEST(GoalLedgerManagementTest, only_one_consumer_takes_result_with_receipt)
{
  GoalLedger ledger;
  const size_t slot = ledger.admit(make_context(11, 110));
  ASSERT_NE(slot, GoalLedger::kInvalidSlot);
  ASSERT_TRUE(ledger.start(slot));
  ASSERT_TRUE(ledger.finish(slot, GoalOutcome::Aborted, StopReason::NumericalFailure));

  std::atomic<bool> start{false};
  std::atomic<int> winners{0};
  std::mutex winner_mutex;
  GoalLedger::ResultReceipt winner;
  const auto consumer = [&ledger, &start, &winners, &winner_mutex, &winner]() {
      while (!start.load(std::memory_order_acquire))
      {
        std::this_thread::yield();
      }
      GoalLedger::ResultReceipt receipt;
      if (ledger.take_ready(receipt))
      {
        std::lock_guard<std::mutex> lock(winner_mutex);
        winner = receipt;
        winners.fetch_add(1, std::memory_order_relaxed);
      }
    };
  std::thread first(consumer);
  std::thread second(consumer);
  start.store(true, std::memory_order_release);
  first.join();
  second.join();
  EXPECT_EQ(winners.load(std::memory_order_relaxed), 1);
  EXPECT_EQ(winner.goal_id, 11u);
  EXPECT_TRUE(ledger.acknowledge_result(winner));
}

TEST(GoalLedgerManagementTest, cancel_reservation_requires_matching_identity)
{
  GoalLedger ledger;
  const size_t slot = ledger.admit(make_context(3, 30, 3));
  ASSERT_NE(slot, GoalLedger::kInvalidSlot);
  EXPECT_FALSE(ledger.cancel_reservation(slot, 4, 30));
  EXPECT_FALSE(ledger.cancel_reservation(slot, 3, 31));
  EXPECT_TRUE(ledger.has_active_goal());
  EXPECT_TRUE(ledger.cancel_reservation(slot, 3, 30));
  EXPECT_FALSE(ledger.has_active_goal());

  // 结果已决定的槽位不能经预留撤销回收，只能经送达确认。
  const size_t finished = ledger.admit(make_context(6, 60, 6));
  ASSERT_NE(finished, GoalLedger::kInvalidSlot);
  ASSERT_TRUE(ledger.start(finished));
  ASSERT_TRUE(ledger.finish(finished, GoalOutcome::Cancelled, StopReason::Cancel));
  EXPECT_FALSE(ledger.cancel_reservation(finished, 6, 60));
  EXPECT_TRUE(ledger.is_ready(finished));
}

}  // namespace
}  // namespace moon_jtac_controller

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
