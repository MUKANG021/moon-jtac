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

#ifndef ADMITTANCE_CONTROLLER__EXECUTION_STATE_MACHINE_HPP_
#define ADMITTANCE_CONTROLLER__EXECUTION_STATE_MACHINE_HPP_

#include <cstdint>

namespace admittance_controller
{
// 执行状态：描述控制器内部的运行阶段，与 ROS 生命周期状态（inactive/active 等）相互独立，
// 不随 activate/deactivate 自动切换。
enum class ExecutionState
{
  Uninitialized,  // 尚未取得有效命令基准
  Hold,           // 保持当前命令，不跟踪新参考
  Running,        // 正常执行
  Stopping,       // 正在停止
  Fault,          // 故障
};

// 进入集中状态机的事件。条件由控制器在调用前计算，状态机只做确定性决策。
enum class ExecutionEvent
{
  BaselineEstablished = 0,
  StartRequested,
  StopRequested,
  CancelRequested,
  ConstraintExit,
  ComputationFailure,
  StopCommandReady,
  StopProfileComplete,
  StopConfirmed,
  StopFailed,
  RecoverRequested,
  LifecycleReset,
};

enum class ExecutionAction
{
  None = 0,
  Hold,
  Normal,
  Stop,
  Fault,
  Reject,
};

// Stopping 的内部阶段；不是第六种执行状态。
enum class StopPhase
{
  None = 0,
  Requested,
  Generated,
  Confirming,
  Confirmed,
  Failed,
};

enum class ExecutionReason
{
  None = 0,
  BaselineEstablished,
  StartAccepted,
  StartRejected,
  StopRequested,
  DuplicateStopIgnored,
  ConstraintExit,
  ComputationFailure,
  StopUnavailable,
  StopCommandReady,
  StopProfileComplete,
  StopConfirmed,
  StopFailed,
  RecoveryAccepted,
  RecoveryRejected,
  StartRejectedWhileStopping,
  StopRejectedInFault,
  DuplicateStartIgnored,
  DuplicateRecoveryIgnored,
  LifecycleReset,
  CancelRequested,
  StopEscalated,
};

struct TransitionConditions
{
  bool baseline_ready = false;
  bool reference_synced = false;
  bool blocking_fault = true;
  bool stop_capable = false;
  bool stop_confirmed = false;
  bool recovery_ready = false;
};

struct ExecutionTransition
{
  uint64_t sequence = 0;
  ExecutionState previous_state = ExecutionState::Uninitialized;
  ExecutionState next_state = ExecutionState::Uninitialized;
  StopPhase previous_phase = StopPhase::None;
  StopPhase next_phase = StopPhase::None;
  ExecutionEvent event = ExecutionEvent::LifecycleReset;
  ExecutionReason reason = ExecutionReason::None;
  bool accepted = false;
  bool reset_stop_profile = false;
};

/**
 * @brief 五种执行状态的唯一转换入口。
 *
 * 不依赖 ROS、不生成命令、不检查限值。调用方在每次事件/阶段变化时调用 handle()，
 * 并且只通过 state()/phase() 读取当前状态。每次调用都记录转换前后状态、原因和序号，
 * 包括被拒绝或重复的请求。
 */
class ExecutionStateMachine
{
public:
  void reset();
  ExecutionTransition handle(ExecutionEvent event, const TransitionConditions & conditions);
  ExecutionState state() const { return state_; }
  StopPhase phase() const { return phase_; }
  uint64_t sequence() const { return sequence_; }
  const ExecutionTransition & last_transition() const { return last_transition_; }

private:
  ExecutionTransition record(
    ExecutionEvent event, ExecutionReason reason, ExecutionState next_state,
    StopPhase next_phase, bool accepted, bool reset_stop_profile);

  ExecutionState state_ = ExecutionState::Uninitialized;
  StopPhase phase_ = StopPhase::None;
  uint64_t sequence_ = 0;
  ExecutionTransition last_transition_;
};

}  // namespace admittance_controller

#endif  // ADMITTANCE_CONTROLLER__EXECUTION_STATE_MACHINE_HPP_
