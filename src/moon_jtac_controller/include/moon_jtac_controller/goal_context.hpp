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

#ifndef MOON_JTAC_CONTROLLER__GOAL_CONTEXT_HPP_
#define MOON_JTAC_CONTROLLER__GOAL_CONTEXT_HPP_

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "admittance_controller/fault_types.hpp"
#include "moon_jtac_controller/prepared_trajectory.hpp"
#include "moon_jtac_controller/trajectory_tolerances.hpp"
#include "moon_jtac_controller/types/trajectory_request.hpp"

namespace moon_jtac_controller
{
// 目标阶段只描述“当前目标执行到哪里、结果如何回复”，不决定本周期谁生成命令。
// 命令来源始终由 ExecutionState 决定；停止过程仍由 ExecutionStateMachine 的 StopPhase 管理。
enum class GoalPhase
{
  Idle = 0,
  Pending,            // 已接收，等待控制周期启动
  Executing,          // 正在采样和执行轨迹
  EndpointWait,       // tau 已到末端，固定名义终点继续受约束控制，等待到位
  WaitingStopResult,  // 已请求停止，等待软件停止确认
  ResultPending,      // 结果已决定，等待非实时线程发送
  Succeeded,          // 结果已发送
  Cancelled,          // 结果已发送
  Aborted,            // 结果已发送
};

enum class GoalOutcome
{
  None = 0,
  Succeeded,
  Cancelled,
  Aborted,
};

/// 单个目标从接收到结果发送的完整上下文。
/// 每个目标独立持有以下数据；另一个目标的延迟取消或延迟结果不得改写这里的内容。
struct GoalContext
{
  // 外部目标身份与内部代次。
  std::array<uint8_t, 16> uuid{};
  uint64_t goal_id = 0;              // 内部目标序号，接收时唯一分配
  uint64_t execution_generation = 0; // 本目标所属执行代次
  uint64_t trajectory_slot = 0;      // 当前使用的不可变轨迹标识
  uint64_t pending_request_sequence = 0;  // 已发布待执行请求的序列号；0=未发布
  PreparedTrajectory trajectory;      // 本目标的不可变轨迹

  // 轨迹时间 tau：与关节点数无关的独立时间轴，只由控制周期 dt 推进。
  // trajectory_time 始终是“最近一次成功写入并提交的参考时间”，不是候选时间。
  double trajectory_time = 0.0;
  size_t segment_index = 0;      // 与 trajectory_time 同时提交的轨迹段
  bool trajectory_started = false;  // false 时下一次采样固定为 tau=0
  bool trajectory_frozen = false;   // 进入 Stopping/Hold/Fault 后冻结，不再推进

  // 停止与完成等待时钟：只由控制周期 dt 推进，与轨迹进度是否提交无关。
  double wait_elapsed = 0.0;

  // 目标启动时刻与准备时的起点快照。
  int64_t received_time_ns = 0;       // 非实时接收目标的时间
  int64_t start_time_ns = 0;          // 0 表示下一个允许接管的控制周期
  std::vector<double> start_position;  // 准备时的保持位置快照
  // 准备时的实际关节速度快照。接管时必须与当前实际速度一致；
  // 空表示旧上下文/测试注入按零速度处理。
  std::vector<double> start_velocity;
  int32_t prepared_execution_state = 0;  // 准备时的 ExecutionState

  // 目标阶段与本目标执行条件。
  GoalPhase phase = GoalPhase::Idle;
  // 原始 Action 容差只保留用于非实时诊断；实时侧只使用下面的有效快照。
  std::vector<JointToleranceRequest> path_tolerance;
  std::vector<JointToleranceRequest> goal_tolerance;
  // 非实时侧按控制器关节顺序生成；执行期间只读、不查找名称、不读参数。
  TrajectoryToleranceSnapshot tolerances;
  // 接收目标时固化的三个独立版本。启动前必须全部与当前版本一致，
  // 不允许“按旧限值验证、按新参数执行”。执行期间只比较数值。
  uint64_t parameter_version = 0;           // 运动限值/容差/时间参数
  uint64_t admittance_parameter_version = 0;  // 导纳规则参数
  uint64_t stop_parameter_version = 0;        // 停止边界参数

  // 待返回结果与原始原因。结果消息由非实时发送线程按枚举生成，
  // 实时线程不构造或复制字符串。
  GoalOutcome outcome = GoalOutcome::None;
  // original_reason 与 stop_failure_reason 分开保存：前者是任务/执行失败，
  // 后者是停止阶段未能完成的附加原因。二者不能互相覆盖。
  admittance_controller::StopReason original_reason = admittance_controller::StopReason::None;
  admittance_controller::StopReason stop_failure_reason =
    admittance_controller::StopReason::None;
  // 决定结果时的具体超限信息（关节、分量、误差、阈值），供非实时结果字符串使用。
  admittance_controller::FaultDetail result_detail;
  admittance_controller::FaultDetail stop_failure_detail;
  // 停止命令未能写入/确认时必须给出故障结果，不能伪装成正常取消完成。
  bool stop_unconfirmed = false;

  bool active() const
  {
    return phase == GoalPhase::Pending || phase == GoalPhase::Executing ||
           phase == GoalPhase::EndpointWait || phase == GoalPhase::WaitingStopResult;
  }

  bool result_decided() const
  {
    return phase == GoalPhase::ResultPending || phase == GoalPhase::Succeeded ||
           phase == GoalPhase::Cancelled || phase == GoalPhase::Aborted;
  }

  void start()
  {
    phase = GoalPhase::Executing;
    trajectory_time = 0.0;
    segment_index = 0;
    trajectory_started = false;
    trajectory_frozen = false;
    wait_elapsed = 0.0;
    outcome = GoalOutcome::None;
    original_reason = admittance_controller::StopReason::None;
    stop_failure_reason = admittance_controller::StopReason::None;
    result_detail = admittance_controller::FaultDetail{};
    stop_failure_detail = admittance_controller::FaultDetail{};
    stop_unconfirmed = false;
  }

  /// 第一版固定时间比例 1：候选 tau 只由已提交 tau 和实际控制周期 dt 决定。
  /// 首次采样必须是 0，不能因为 dt 已经推进而跳过起点。
  static constexpr double kTrajectoryTimeRatio = 1.0;

  double trajectory_duration() const { return trajectory.duration(); }

  double candidate_trajectory_time(double dt) const
  {
    if (!trajectory_started)
    {
      return 0.0;
    }
    return std::min(
      trajectory_time + kTrajectoryTimeRatio * dt, trajectory_duration());
  }

  /// 只有最终命令写入成功后才能调用；候选拒绝时不得调用。
  void commit_trajectory_time(double time, size_t segment)
  {
    trajectory_time = time;
    segment_index = segment;
    trajectory_started = true;
  }

  /// 进入停止、保持或故障后冻结旧目标；冻结只记录状态，不改写已提交 tau。
  void freeze_trajectory() { trajectory_frozen = true; }

  /// tau 到达末端后只进入等待，不表示成功；等待时钟从 0 重新开始。
  void mark_endpoint_wait()
  {
    phase = GoalPhase::EndpointWait;
    wait_elapsed = 0.0;
  }

  void mark_waiting_stop_result()
  {
    phase = GoalPhase::WaitingStopResult;
    wait_elapsed = 0.0;
  }

  /// 等待时钟每周期推进一次；不依赖本周期是否提交轨迹进度。
  void advance_wait(double dt) { wait_elapsed += dt; }

  /// 结果决定后统一进入 ResultPending；非实时线程发送后才进入终态。
  /// 只写枚举与数值，不复制字符串，可在实时线程调用。
  void finish(
    GoalOutcome goal_outcome, admittance_controller::StopReason reason)
  {
    outcome = goal_outcome;
    original_reason = reason;
    stop_failure_reason = admittance_controller::StopReason::None;
    stop_failure_detail = admittance_controller::FaultDetail{};
    stop_unconfirmed = false;
    phase = GoalPhase::ResultPending;
  }

  /// 停止阶段失败：保留原始任务原因，停止失败单独保存，终态固定为 Aborted。
  void finish_with_stop_failure(
    admittance_controller::StopReason task_reason,
    admittance_controller::StopReason stop_reason)
  {
    outcome = GoalOutcome::Aborted;
    original_reason = task_reason;
    stop_failure_reason = stop_reason;
    stop_unconfirmed = true;
    phase = GoalPhase::ResultPending;
  }

  void mark_result_delivered()
  {
    switch (outcome)
    {
      case GoalOutcome::Succeeded:
        phase = GoalPhase::Succeeded;
        break;
      case GoalOutcome::Cancelled:
        phase = GoalPhase::Cancelled;
        break;
      case GoalOutcome::Aborted:
        phase = GoalPhase::Aborted;
        break;
      default:
        break;
    }
  }
};

}  // namespace moon_jtac_controller

#endif  // MOON_JTAC_CONTROLLER__GOAL_CONTEXT_HPP_
