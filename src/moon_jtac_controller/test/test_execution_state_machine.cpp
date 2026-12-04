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

// 执行状态机纯逻辑测试：不初始化 rclcpp、不创建节点、不使用等待或定时器。
// 所有阶段由人工事件推进。

#include "admittance_controller/execution_state_machine.hpp"

#include "gtest/gtest.h"

namespace
{
using admittance_controller::ExecutionEvent;
using admittance_controller::ExecutionReason;
using admittance_controller::ExecutionState;
using admittance_controller::ExecutionStateMachine;
using admittance_controller::StopPhase;
using admittance_controller::TransitionConditions;

TransitionConditions ready_conditions()
{
  TransitionConditions conditions;
  conditions.baseline_ready = true;
  conditions.reference_synced = true;
  conditions.blocking_fault = false;
  conditions.stop_capable = true;
  conditions.recovery_ready = true;
  return conditions;
}

void enter_hold(ExecutionStateMachine & machine)
{
  machine.handle(ExecutionEvent::BaselineEstablished, ready_conditions());
  ASSERT_EQ(machine.state(), ExecutionState::Hold);
}

void enter_running(ExecutionStateMachine & machine)
{
  enter_hold(machine);
  machine.handle(ExecutionEvent::StartRequested, ready_conditions());
  ASSERT_EQ(machine.state(), ExecutionState::Running);
}

void enter_stopping(ExecutionStateMachine & machine)
{
  enter_running(machine);
  machine.handle(ExecutionEvent::StopRequested, ready_conditions());
  ASSERT_EQ(machine.state(), ExecutionState::Stopping);
  ASSERT_EQ(machine.phase(), StopPhase::Requested);
}
}  // namespace

TEST(ExecutionStateMachineTest, baseline_moves_to_hold_only_when_ready)
{
  ExecutionStateMachine machine;
  auto conditions = ready_conditions();
  conditions.baseline_ready = false;
  machine.handle(ExecutionEvent::BaselineEstablished, conditions);
  EXPECT_EQ(machine.state(), ExecutionState::Uninitialized);

  conditions.baseline_ready = true;
  machine.handle(ExecutionEvent::BaselineEstablished, conditions);
  EXPECT_EQ(machine.state(), ExecutionState::Hold);
  EXPECT_EQ(machine.phase(), StopPhase::None);
  EXPECT_EQ(machine.last_transition().reason, ExecutionReason::BaselineEstablished);
}

TEST(ExecutionStateMachineTest, start_from_hold_requires_sync_and_no_blocking_fault)
{
  ExecutionStateMachine machine;
  enter_hold(machine);

  auto conditions = ready_conditions();
  conditions.reference_synced = false;
  machine.handle(ExecutionEvent::StartRequested, conditions);
  EXPECT_EQ(machine.state(), ExecutionState::Hold);
  EXPECT_EQ(machine.last_transition().reason, ExecutionReason::StartRejected);

  conditions.reference_synced = true;
  conditions.blocking_fault = true;
  machine.handle(ExecutionEvent::StartRequested, conditions);
  EXPECT_EQ(machine.state(), ExecutionState::Hold);

  conditions.blocking_fault = false;
  machine.handle(ExecutionEvent::StartRequested, conditions);
  EXPECT_EQ(machine.state(), ExecutionState::Running);
}

TEST(ExecutionStateMachineTest, duplicate_stop_does_not_reset_profile_or_phase)
{
  ExecutionStateMachine machine;
  enter_stopping(machine);
  machine.handle(ExecutionEvent::StopCommandReady, ready_conditions());
  ASSERT_EQ(machine.phase(), StopPhase::Generated);

  const auto phase_before = machine.phase();
  const auto sequence_before = machine.sequence();
  machine.handle(ExecutionEvent::StopRequested, ready_conditions());
  EXPECT_EQ(machine.state(), ExecutionState::Stopping);
  EXPECT_EQ(machine.phase(), phase_before);
  EXPECT_EQ(machine.last_transition().reason, ExecutionReason::DuplicateStopIgnored);
  EXPECT_FALSE(machine.last_transition().accepted);
  EXPECT_FALSE(machine.last_transition().reset_stop_profile);
  EXPECT_GT(machine.sequence(), sequence_before);
}

TEST(ExecutionStateMachineTest, start_and_recover_while_stopping_are_rejected)
{
  ExecutionStateMachine machine;
  enter_stopping(machine);

  machine.handle(ExecutionEvent::StartRequested, ready_conditions());
  EXPECT_EQ(machine.state(), ExecutionState::Stopping);
  EXPECT_EQ(machine.last_transition().reason, ExecutionReason::StartRejectedWhileStopping);

  machine.handle(ExecutionEvent::RecoverRequested, ready_conditions());
  EXPECT_EQ(machine.state(), ExecutionState::Stopping);
  EXPECT_EQ(machine.last_transition().reason, ExecutionReason::RecoveryRejected);
}

TEST(ExecutionStateMachineTest, stop_failure_escalates_from_running_and_stopping)
{
  ExecutionStateMachine from_running;
  enter_running(from_running);
  from_running.handle(ExecutionEvent::StopFailed, ready_conditions());
  EXPECT_EQ(from_running.state(), ExecutionState::Fault);
  EXPECT_EQ(from_running.last_transition().reason, ExecutionReason::StopFailed);

  ExecutionStateMachine from_stopping;
  enter_stopping(from_stopping);
  from_stopping.handle(ExecutionEvent::StopFailed, ready_conditions());
  EXPECT_EQ(from_stopping.state(), ExecutionState::Fault);
  EXPECT_EQ(from_stopping.last_transition().reason, ExecutionReason::StopEscalated);
}

TEST(ExecutionStateMachineTest, confirmed_stop_enters_hold_and_does_not_auto_start)
{
  ExecutionStateMachine machine;
  enter_stopping(machine);
  machine.handle(ExecutionEvent::StopCommandReady, ready_conditions());
  ASSERT_EQ(machine.phase(), StopPhase::Generated);

  auto conditions = ready_conditions();
  conditions.stop_confirmed = false;
  machine.handle(ExecutionEvent::StopProfileComplete, conditions);
  ASSERT_EQ(machine.phase(), StopPhase::Confirming);

  machine.handle(ExecutionEvent::StopConfirmed, conditions);
  EXPECT_EQ(machine.state(), ExecutionState::Stopping);
  EXPECT_EQ(machine.phase(), StopPhase::Confirming);

  conditions.stop_confirmed = true;
  machine.handle(ExecutionEvent::StopConfirmed, conditions);
  EXPECT_EQ(machine.state(), ExecutionState::Hold);
  EXPECT_EQ(machine.phase(), StopPhase::Confirmed);

  // 进入 Hold 后没有自动续跑；只有显式 StartRequested 才能回到 Running。
  machine.handle(ExecutionEvent::StopCommandReady, ready_conditions());
  EXPECT_EQ(machine.state(), ExecutionState::Hold);
  machine.handle(ExecutionEvent::StartRequested, ready_conditions());
  EXPECT_EQ(machine.state(), ExecutionState::Running);
}

TEST(ExecutionStateMachineTest, recovery_from_fault_requires_explicit_ready_conditions)
{
  ExecutionStateMachine machine;
  enter_running(machine);
  machine.handle(ExecutionEvent::StopFailed, ready_conditions());
  ASSERT_EQ(machine.state(), ExecutionState::Fault);

  auto conditions = ready_conditions();
  conditions.recovery_ready = false;
  machine.handle(ExecutionEvent::RecoverRequested, conditions);
  EXPECT_EQ(machine.state(), ExecutionState::Fault);
  EXPECT_EQ(machine.last_transition().reason, ExecutionReason::RecoveryRejected);

  conditions.recovery_ready = true;
  machine.handle(ExecutionEvent::RecoverRequested, conditions);
  EXPECT_EQ(machine.state(), ExecutionState::Hold);
  EXPECT_EQ(machine.last_transition().reason, ExecutionReason::RecoveryAccepted);
}

TEST(ExecutionStateMachineTest, stop_without_capability_goes_to_fault)
{
  ExecutionStateMachine machine;
  enter_running(machine);
  auto conditions = ready_conditions();
  conditions.stop_capable = false;
  machine.handle(ExecutionEvent::StopRequested, conditions);
  EXPECT_EQ(machine.state(), ExecutionState::Fault);
  EXPECT_EQ(machine.last_transition().reason, ExecutionReason::StopUnavailable);
}

TEST(ExecutionStateMachineTest, lifecycle_reset_returns_to_uninitialized)
{
  ExecutionStateMachine machine;
  enter_hold(machine);
  machine.handle(ExecutionEvent::LifecycleReset, ready_conditions());
  EXPECT_EQ(machine.state(), ExecutionState::Uninitialized);
  EXPECT_EQ(machine.phase(), StopPhase::None);
  EXPECT_EQ(machine.last_transition().reason, ExecutionReason::LifecycleReset);
}
