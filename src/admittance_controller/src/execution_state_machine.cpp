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

#include "admittance_controller/execution_state_machine.hpp"

namespace admittance_controller
{
namespace
{
bool is_stop_like_event(ExecutionEvent event)
{
  return
    event == ExecutionEvent::StopRequested || event == ExecutionEvent::CancelRequested ||
    event == ExecutionEvent::ConstraintExit || event == ExecutionEvent::ComputationFailure;
}

ExecutionReason stop_event_reason(ExecutionEvent event)
{
  switch (event)
  {
    case ExecutionEvent::ConstraintExit:
      return ExecutionReason::ConstraintExit;
    case ExecutionEvent::ComputationFailure:
      return ExecutionReason::ComputationFailure;
    case ExecutionEvent::CancelRequested:
      return ExecutionReason::CancelRequested;
    default:
      return ExecutionReason::StopRequested;
  }
}
}  // namespace

void ExecutionStateMachine::reset()
{
  state_ = ExecutionState::Uninitialized;
  phase_ = StopPhase::None;
  sequence_ = 0;
  last_transition_ = ExecutionTransition{};
}

ExecutionTransition ExecutionStateMachine::record(
  ExecutionEvent event, ExecutionReason reason, ExecutionState next_state,
  StopPhase next_phase, bool accepted, bool reset_stop_profile)
{
  ExecutionTransition transition;
  transition.sequence = ++sequence_;
  transition.previous_state = state_;
  transition.next_state = next_state;
  transition.previous_phase = phase_;
  transition.next_phase = next_phase;
  transition.event = event;
  transition.reason = reason;
  transition.accepted = accepted;
  transition.reset_stop_profile = reset_stop_profile;
  state_ = next_state;
  phase_ = next_phase;
  last_transition_ = transition;
  return transition;
}

ExecutionTransition ExecutionStateMachine::handle(
  ExecutionEvent event, const TransitionConditions & conditions)
{
  const auto stay = [&](ExecutionReason reason, bool accepted = false) {
      return record(event, reason, state_, phase_, accepted, false);
    };
  const auto move = [&](
    ExecutionState next_state, StopPhase next_phase, ExecutionReason reason,
    bool reset_stop_profile = false) {
      return record(event, reason, next_state, next_phase, true, reset_stop_profile);
    };

  if (event == ExecutionEvent::LifecycleReset)
  {
    return move(
      ExecutionState::Uninitialized, StopPhase::None, ExecutionReason::LifecycleReset);
  }

  switch (state_)
  {
    case ExecutionState::Uninitialized:
      if (event == ExecutionEvent::BaselineEstablished && conditions.baseline_ready)
      {
        return move(
          ExecutionState::Hold, StopPhase::None, ExecutionReason::BaselineEstablished);
      }
      if (event == ExecutionEvent::StartRequested)
      {
        return stay(ExecutionReason::StartRejected);
      }
      if (is_stop_like_event(event) || event == ExecutionEvent::StopFailed)
      {
        return move(ExecutionState::Fault, StopPhase::Failed, ExecutionReason::StopUnavailable);
      }
      if (event == ExecutionEvent::RecoverRequested)
      {
        return stay(ExecutionReason::RecoveryRejected);
      }
      return stay(ExecutionReason::None);

    case ExecutionState::Hold:
      if (event == ExecutionEvent::StopFailed)
      {
        return move(ExecutionState::Fault, StopPhase::Failed, ExecutionReason::StopFailed);
      }
      if (event == ExecutionEvent::StartRequested)
      {
        if (conditions.reference_synced && !conditions.blocking_fault)
        {
          return move(ExecutionState::Running, StopPhase::None, ExecutionReason::StartAccepted);
        }
        return stay(ExecutionReason::StartRejected);
      }
      if (is_stop_like_event(event))
      {
        // 已处于非运动状态；重复停止不重置任何停止轨迹。
        return stay(ExecutionReason::DuplicateStopIgnored);
      }
      if (event == ExecutionEvent::RecoverRequested)
      {
        if (conditions.recovery_ready)
        {
          return move(ExecutionState::Hold, StopPhase::None, ExecutionReason::RecoveryAccepted);
        }
        return stay(ExecutionReason::RecoveryRejected);
      }
      return stay(ExecutionReason::None);

    case ExecutionState::Running:
      if (event == ExecutionEvent::StopFailed)
      {
        return move(ExecutionState::Fault, StopPhase::Failed, ExecutionReason::StopFailed);
      }
      if (event == ExecutionEvent::StartRequested)
      {
        return stay(ExecutionReason::DuplicateStartIgnored);
      }
      if (event == ExecutionEvent::RecoverRequested)
      {
        return stay(ExecutionReason::RecoveryRejected);
      }
      if (is_stop_like_event(event))
      {
        if (conditions.stop_capable)
        {
          return move(
            ExecutionState::Stopping, StopPhase::Requested, stop_event_reason(event), true);
        }
        return move(ExecutionState::Fault, StopPhase::Failed, ExecutionReason::StopUnavailable);
      }
      return stay(ExecutionReason::None);

    case ExecutionState::Stopping:
      if (event == ExecutionEvent::StopRequested || event == ExecutionEvent::CancelRequested)
      {
        // 重复停止：状态、阶段和停止轨迹都保持不变。
        return stay(ExecutionReason::DuplicateStopIgnored);
      }
      if (event == ExecutionEvent::StartRequested)
      {
        return stay(ExecutionReason::StartRejectedWhileStopping);
      }
      if (event == ExecutionEvent::RecoverRequested)
      {
        return stay(ExecutionReason::RecoveryRejected);
      }
      if (event == ExecutionEvent::StopCommandReady)
      {
        if (phase_ == StopPhase::Requested)
        {
          return move(ExecutionState::Stopping, StopPhase::Generated, ExecutionReason::StopCommandReady);
        }
        return stay(ExecutionReason::None);
      }
      if (event == ExecutionEvent::StopProfileComplete)
      {
        if (phase_ == StopPhase::Generated || phase_ == StopPhase::Requested)
        {
          return move(
            ExecutionState::Stopping, StopPhase::Confirming,
            ExecutionReason::StopProfileComplete);
        }
        return stay(ExecutionReason::None);
      }
      if (event == ExecutionEvent::StopConfirmed)
      {
        if (conditions.stop_confirmed)
        {
          return move(ExecutionState::Hold, StopPhase::Confirmed, ExecutionReason::StopConfirmed);
        }
        return stay(ExecutionReason::None);
      }
      if (event == ExecutionEvent::StopFailed)
      {
        // 停止过程中再次出现更严重故障：记录二次故障并升级，不回到 Running。
        return move(ExecutionState::Fault, StopPhase::Failed, ExecutionReason::StopEscalated);
      }
      return stay(ExecutionReason::None);

    case ExecutionState::Fault:
      if (event == ExecutionEvent::RecoverRequested)
      {
        if (conditions.recovery_ready)
        {
          return move(ExecutionState::Hold, StopPhase::None, ExecutionReason::RecoveryAccepted);
        }
        return stay(ExecutionReason::RecoveryRejected);
      }
      if (event == ExecutionEvent::StartRequested)
      {
        return stay(ExecutionReason::StartRejected);
      }
      if (is_stop_like_event(event))
      {
        return stay(ExecutionReason::StopRejectedInFault);
      }
      return stay(ExecutionReason::None);
  }
  return stay(ExecutionReason::None);
}

}  // namespace admittance_controller
