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

#ifndef MOON_JTAC_CONTROLLER__EXECUTION_TRACE_HPP_
#define MOON_JTAC_CONTROLLER__EXECUTION_TRACE_HPP_

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace moon_jtac_controller
{
/// 周期轨迹记录的类别，只用于非实时侧选择日志级别和措辞。
enum class TraceKind : uint8_t
{
  Cycle = 0,        // 普通周期，逐周期写 DEBUG
  Start,            // 目标在周期边界启动
  FirstCommit,      // 首次 tau=0 采样写入成功并提交
  End,              // 到达轨迹末端并提交
  Cancel,           // 取消
  Abort,            // 因检查失败/数值失败/参数变化中止
  Timeout,          // 停止或完成等待超时
  PeriodAnomaly,    // 控制周期非法或超出允许范围
  Anomaly,          // 其它本周期无法继续的异常
  Complete,         // 末端等待满足条件、停止确认并产生成功结果
};

/// 本周期容差检查所用实际速度的来源。
enum class VelocitySource : uint8_t
{
  Unavailable = 0,  // 没有硬件速度接口，且差分历史不可用
  Hardware,         // 硬件速度状态接口
  Difference,       // 相邻周期位置反馈差分
};

inline const char * velocity_source_name(uint8_t source)
{
  switch (source)
  {
    case 1:
      return "Hardware";
    case 2:
      return "Difference";
    default:
      return "Unavailable";
  }
}

/// 本周期唯一选中的运动输出来源。None 表示本周期没有写入命令。
enum class OutputSource : uint8_t
{
  None = 0,
  Trajectory,
  Stopping,
  Hold,
  Fault,
};

inline const char * output_source_name(uint8_t source)
{
  switch (source)
  {
    case 1:
      return "Trajectory";
    case 2:
      return "Stopping";
    case 3:
      return "Hold";
    case 4:
      return "Fault";
    default:
      return "None";
  }
}

/// 单个控制周期的只读轨迹记录。每个字段都是普通数值，按值在实时侧填写后
/// 通过无锁队列交给非实时侧；不持有指针、不分配内存。
struct ExecutionTrace
{
  uint64_t cycle = 0;
  uint64_t goal_id = 0;
  uint64_t execution_generation = 0;
  uint64_t trajectory_slot = 0;
  uint64_t command_sequence = 0;  // 最近一次成功写入的命令序号
  uint64_t command_hash = 0;      // 该命令位置/速度/加速度的 FNV-1a 摘要
  uint64_t reference_hash = 0;    // 本周期名义参考 q/v/a 的同一摘要
  double dt = 0.0;                // 本周期实际控制周期，仅用于差分/积分/超时
  double sampled_time = 0.0;      // 本周期的轨迹采样参考 tau
  double committed_before = 0.0;  // 写入前的已提交 tau
  double committed_after = 0.0;   // 写入后的已提交 tau
  double wait_elapsed = 0.0;      // 停止/完成等待时钟，独立于 tau 推进
  // 四类检查分别记录状态：0 未检查，1 通过，2 超限，3 输入无效/反馈不可用。
  // path/goal 使用名义参考；following 使用已写命令；completion 使用项目收尾条件。
  int32_t path_check = 0;
  int32_t goal_check = 0;
  int32_t following_check = 0;
  int32_t completion_check = 0;
  int32_t goal_worst_joint = -1;
  int32_t check_joint = -1;          // 本次失败/检查的最差关节
  int32_t check_component = 0;       // admittance_controller::ConstraintType
  double check_value = 0.0;          // 触发误差（保留符号）
  double check_limit = 0.0;          // 触发阈值
  double path_error0 = 0.0;          // 首关节 e_path = actual - nominal(tau)
  double goal_position_error = 0.0;  // 最大 |actual - nominal_end|
  double goal_velocity_error = 0.0;  // 最大 |actual_velocity - endpoint_ref_velocity|
  double following_error0 = 0.0;     // 首关节 e_follow = actual - aligned command
  double actual_velocity0 = 0.0;     // 首关节本周期实际速度
  uint8_t velocity_source = 0;       // VelocitySource
  // 停止阶段失败与原始任务失败分开记录；reason 是任务/主原因。
  int32_t stop_failure_reason = 0;
  int32_t stop_failure_joint = -1;
  double stop_failure_value = 0.0;
  double stop_failure_limit = 0.0;
  // 第一个关节的参考/修正/最终命令，用于逐周期核对 q_final = q_ref + Δq。
  double reference_position0 = 0.0;
  double reference_velocity0 = 0.0;
  double reference_acceleration0 = 0.0;
  double correction_position0 = 0.0;
  double correction_velocity0 = 0.0;
  double correction_acceleration0 = 0.0;
  double command_position0 = 0.0;
  double command_velocity0 = 0.0;
  double command_acceleration0 = 0.0;
  size_t segment_index = 0;
  int32_t execution_state = 0;  // admittance_controller::ExecutionState
  int32_t goal_phase = 0;       // GoalPhase
  int32_t reason = 0;           // admittance_controller::StopReason
  uint8_t reference_acceleration_source = 0;  // ReferenceAccelerationSource
  uint8_t output_source = 0;                  // OutputSource
  // 本周期名义参考来源：0 无，1 轨迹采样，2 固定的末端名义终点。
  // 只用于诊断/回放，区分“末端等待不复用上一采样值”。
  uint8_t nominal_source = 0;
  TraceKind kind = TraceKind::Cycle;
  bool have_goal = false;
  bool sampled = false;
  bool first_sample = false;
  bool write_attempted = false;       // 本周期的最终命令写入
  bool write_ok = false;
  bool candidate_write_attempted = false;  // 正常候选的写入尝试
  bool candidate_write_ok = false;
  bool committed = false;
  bool frozen = false;
  bool admittance_enabled = false;
  bool admittance_candidate_prepared = false;
  bool reference_acceleration_valid = false;
};

/// 实时线程单生产者、非实时定时器单消费者的定长环形队列。
/// 队列满时丢弃新记录并计数，绝不阻塞、绝不分配。
class ExecutionTraceBuffer
{
public:
  static constexpr size_t kCapacity = 512;

  /// 只能在实时生产者停止时调用（configure/deactivate 清理）。
  void reset()
  {
    write_sequence_.store(0, std::memory_order_release);
    read_sequence_.store(0, std::memory_order_release);
    dropped_.store(0, std::memory_order_release);
  }

  void push(const ExecutionTrace & trace)
  {
    const uint64_t write = write_sequence_.load(std::memory_order_relaxed);
    const uint64_t read = read_sequence_.load(std::memory_order_acquire);
    if (write - read >= kCapacity)
    {
      dropped_.fetch_add(1, std::memory_order_relaxed);
      return;
    }
    entries_[static_cast<size_t>(write % kCapacity)] = trace;
    write_sequence_.store(write + 1, std::memory_order_release);
  }

  bool pop(ExecutionTrace & trace)
  {
    const uint64_t read = read_sequence_.load(std::memory_order_relaxed);
    if (read == write_sequence_.load(std::memory_order_acquire))
    {
      return false;
    }
    trace = entries_[static_cast<size_t>(read % kCapacity)];
    read_sequence_.store(read + 1, std::memory_order_release);
    return true;
  }

  uint64_t dropped() const { return dropped_.load(std::memory_order_acquire); }

private:
  std::array<ExecutionTrace, kCapacity> entries_{};
  std::atomic<uint64_t> write_sequence_{0};
  std::atomic<uint64_t> read_sequence_{0};
  std::atomic<uint64_t> dropped_{0};
};

inline const char * execution_state_name(int32_t state)
{
  switch (state)
  {
    case 0:
      return "Uninitialized";
    case 1:
      return "Hold";
    case 2:
      return "Running";
    case 3:
      return "Stopping";
    case 4:
      return "Fault";
    default:
      return "UnknownState";
  }
}

inline const char * goal_phase_name(int32_t phase)
{
  switch (phase)
  {
    case 0:
      return "Idle";
    case 1:
      return "Pending";
    case 2:
      return "Executing";
    case 3:
      return "EndpointWait";
    case 4:
      return "WaitingStopResult";
    case 5:
      return "ResultPending";
    case 6:
      return "Succeeded";
    case 7:
      return "Cancelled";
    case 8:
      return "Aborted";
    default:
      return "UnknownPhase";
  }
}

inline const char * acceleration_source_name(uint8_t source)
{
  switch (source)
  {
    case 1:
      return "Polynomial";
    case 2:
      return "HoldConstant";
    default:
      return "None";
  }
}

inline const char * trace_kind_name(TraceKind kind)
{
  switch (kind)
  {
    case TraceKind::Cycle:
      return "cycle";
    case TraceKind::Start:
      return "start";
    case TraceKind::FirstCommit:
      return "first-commit";
    case TraceKind::End:
      return "end";
    case TraceKind::Cancel:
      return "cancel";
    case TraceKind::Abort:
      return "abort";
    case TraceKind::Timeout:
      return "timeout";
    case TraceKind::PeriodAnomaly:
      return "period-anomaly";
    case TraceKind::Anomaly:
      return "anomaly";
    case TraceKind::Complete:
      return "complete";
    default:
      return "unknown";
  }
}

inline const char * stop_reason_name(int32_t reason)
{
  switch (reason)
  {
    case 0:
      return "None";
    case 1:
      return "Cancel";
    case 2:
      return "ForceLimit";
    case 3:
      return "FollowingError";
    case 4:
      return "AdmittanceLimit";
    case 5:
      return "InvalidInput";
    case 6:
      return "KinematicsFailure";
    case 7:
      return "KinematicsInvalidOutput";
    case 8:
      return "NumericalFailure";
    case 9:
      return "PeriodAnomaly";
    case 10:
      return "JointLimit";
    case 11:
      return "StepLimit";
    case 12:
      return "ExecutionNotReady";
    case 13:
      return "Unknown";
    case 14:
      return "VelocityLimit";
    case 15:
      return "AccelerationLimit";
    case 16:
      return "VelocityStepLimit";
    case 17:
      return "CommandHistoryInvalid";
    case 18:
      return "WriteFailure";
    case 19:
      return "StopNotAvailable";
    case 20:
      return "StopCommandRejected";
    case 21:
      return "StopConfirmationTimeout";
    case 22:
      return "HoldCommandRejected";
    case 23:
      return "RecoveryRejected";
    case 24:
      return "StartRejected";
    case 25:
      return "StopFollowingError";
    case 26:
      return "BrakeInfeasible";
    case 27:
      return "FeedbackStale";
    case 28:
      return "GoalToleranceViolation";
    case 29:
      return "GoalTimeToleranceViolation";
    case 30:
      return "GoalCompletionTimeout";
    case 31:
      return "PathToleranceViolation";
    case 32:
      return "ToleranceUnavailable";
    case 33:
      return "CompletionConditionNotSatisfied";
    case 34:
      return "Deactivated";
    case 35:
      return "OldHeaderTimestamp";
    case 36:
      return "ParameterChanged";
    case 37:
      return "FtInputInvalid";
    default:
      return "Other";
  }
}

inline bool trace_is_warning(TraceKind kind)
{
  return kind == TraceKind::Cancel || kind == TraceKind::Abort ||
         kind == TraceKind::Timeout || kind == TraceKind::PeriodAnomaly ||
         kind == TraceKind::Anomaly;
}

}  // namespace moon_jtac_controller

#endif  // MOON_JTAC_CONTROLLER__EXECUTION_TRACE_HPP_
