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

#ifndef MOON_JTAC_CONTROLLER__JTAC_CORE_HPP_
#define MOON_JTAC_CONTROLLER__JTAC_CORE_HPP_

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "admittance_controller/command_history.hpp"
#include "admittance_controller/execution_state_machine.hpp"
#include "admittance_controller/fault_types.hpp"
#include "admittance_controller/stop_generator.hpp"
#include "moon_jtac_controller/admittance_input.hpp"
#include "moon_jtac_controller/command_sink.hpp"
#include "moon_jtac_controller/execution_trace.hpp"
#include "moon_jtac_controller/feedback_snapshot.hpp"
#include "moon_jtac_controller/goal_context.hpp"
#include "moon_jtac_controller/goal_ledger.hpp"
#include "moon_jtac_controller/parameter_snapshot.hpp"
#include "moon_jtac_controller/trajectory_sampler.hpp"
#include "moon_jtac_controller/trajectory_tolerances.hpp"
#include "moon_jtac_controller/trajectory_validator.hpp"
#include "moon_jtac_controller/triple_buffer.hpp"
#include "moon_jtac_controller/types/cycle_clock.hpp"
#include "moon_jtac_controller/types/cycle_interface.hpp"
#include "moon_jtac_controller/types/jtac_configuration.hpp"

namespace moon_jtac_controller
{
/// 输入新鲜度证据来源。当前关节状态接口没有硬件序列/接收时间，
/// 封装必须标记 Unknown，不能构造“看起来可信”的序列号。
enum class FreshnessEvidence : uint8_t
{
  Unknown = 0,
  Hardware = 1,
};

/// 宿主读取的一帧关节反馈。封装只负责取值与来源标记；
/// 尺寸、可用性和有限性是否足以执行由核心判定。
struct JointFeedbackSample
{
  std::vector<double> positions;
  std::vector<double> velocities;
  bool positions_available = false;
  bool velocities_available = false;
  bool positions_finite = false;
  bool velocities_finite = false;
  // 当前 ROS 状态接口不提供序列/接收时间；字段保留完整契约。
  bool has_sequence = false;
  uint64_t sequence = 0;
  bool has_receive_time = false;
  int64_t receive_time_ns = 0;
  FreshnessEvidence freshness = FreshnessEvidence::Unknown;
};

/// 宿主读取的一帧 FT 有效性元数据。valid/age/sequence 三个接口是
/// 硬件提供的显式证据；任一接口缺失都必须由核心拒绝，不能按数值猜测。
struct FtFreshnessEvidence
{
  bool valid_present = false;
  bool age_present = false;
  bool sequence_present = false;
  double valid = 0.0;
  double age = -1.0;
  double sequence = -1.0;
  bool values_finite = false;
  bool has_sequence = false;
  uint64_t sequence_number = 0;
  bool has_receive_time = false;
  int64_t receive_time_ns = 0;
  FreshnessEvidence freshness = FreshnessEvidence::Unknown;
};

/// 反馈快照的纯输入。指针只在本次采集调用期间有效；核心不保存它们。
/// 周期序号/耗时与写入身份由宿主传入，采集本身仍只读核心缓冲。
struct FeedbackSnapshotInput
{
  size_t slot = GoalLedger::kInvalidSlot;
  const GoalContext * context = nullptr;
  bool final = false;
  bool admittance_candidate_valid = false;
  bool admittance_candidate_committed = false;
  const ExecutionTrace * trace = nullptr;
  DiagnosticEventKind event_kind = DiagnosticEventKind::None;
  const admittance_controller::FaultDetail * candidate_rejection = nullptr;
  uint64_t cycle_sequence = 0;
  uint64_t cycle_compute_ns = 0;
  uint64_t cycle_compute_max_ns = 0;
  uint64_t cycle_overrun_count = 0;
  uint64_t measured_cycle_count = 0;
  uint64_t written_command_sequence = 0;
  uint64_t written_command_hash = 0;
};

enum class CoreLifecycleState : uint8_t
{
  Unconfigured = 0,
  Configured = 1,
  Active = 2,
};

enum class CoreOperationStatus : uint8_t
{
  Ok = 0,
  WrongState,
  ResultsPending,
  InvalidConfiguration,
  CannotAllocate,
  AdmittanceUnavailable,
  AdmittanceConfigureFailed,
  StopConfigureFailed,
  InvalidInput,
  ExecutionNotReady,
};

/// 生命周期操作结果。detail 只在非实时路径使用，允许分配。
struct CoreOperationResult
{
  CoreOperationStatus status = CoreOperationStatus::Ok;
  std::string detail;

  bool ok() const { return status == CoreOperationStatus::Ok; }
};

/// 建立目标启动快照时的拒绝位置；ROS 层只负责把原因写成日志。
enum class StartStateRejection : uint8_t
{
  None = 0,
  NoSnapshot,
  IncompleteSnapshot,
  NonFinite,
  VelocityExceeded,
  PositionOffset,
};

struct StartStateCheck
{
  StartStateRejection rejection = StartStateRejection::None;
  size_t joint = 0;
  double value = 0.0;
  double limit = 0.0;

  bool ok() const { return rejection == StartStateRejection::None; }
};

/// 停止参数原始输入：宿主读取参数后交给核心做唯一校验。
struct StopParameterInput
{
  std::vector<double> deceleration;
  std::vector<double> stopped_velocity_tolerance;
  std::vector<double> position_tolerance;
  std::vector<double> following_error;
  std::vector<double> position_margin;
  double settle_duration = 0.1;
  double timeout = 1.0;
  std::vector<double> position_min;
  std::vector<double> position_max;
};

/// 停止闭环的每实例运行状态。与 ROS 无关，只由控制周期推进。
struct StopRuntime
{
  bool active = false;
  uint64_t stop_id = 0;
  double elapsed = 0.0;
  bool command_complete = false;
  bool endpoint_valid = false;
  bool feedback_settled = false;
  bool confirmed = false;
  uint64_t confirm_count = 0;
  double settle_elapsed = 0.0;
  uint64_t settle_reset_count = 0;
  // 触发停止的任务结果。停止本身成功时按该结果结案；停止失败时保留为任务原因。
  GoalOutcome outcome = GoalOutcome::None;
  admittance_controller::StopReason task_reason =
    admittance_controller::StopReason::None;
  admittance_controller::FaultDetail task_detail;
  bool task_detail_valid = false;
  // 触发本次停止的退出类别（取消/超限/超时/完成）。停止可跨多个周期，
  // 该类别必须随运行状态保存，不能依赖只在请求周期存在的局部变量。
  TraceKind trace_kind = TraceKind::Abort;
};

/// 末端等待允许时限：Action 目标时间容差与控制器完成超时取较早者。
struct EndpointWaitLimit
{
  double seconds = 0.0;  // 0 表示没有启用的等待上限
  admittance_controller::StopReason reason =
    admittance_controller::StopReason::None;
};

/**
 * @brief 宿主采样钩子。
 *
 * 默认为空，核心使用内部唯一一份 `TrajectorySampler`。宿主（控制器）可提供
 * 一个非捕获函数指针，以便测试注入采样失败；函数必须同步、noexcept 语义并
 * 只写核心参考缓冲，不得分配或保留视图。
 */
struct CycleSamplingHook
{
  bool (*sample_reference)(
    void * user, const PreparedTrajectory & trajectory, double time,
    size_t & segment_index, bool & at_trajectory_end) = nullptr;
  void * user = nullptr;
};

/// 宿主命令出口：每次尝试调用一次，语义与 `write_checked_command` 相同。
/// 核心保证调用顺序与同周期回退；钩子不得分配或保留视图。
struct CycleWriteHook
{
  bool (*write_checked_command)(
    void * user, const std::vector<double> & positions,
    const std::vector<double> & velocities,
    const std::vector<double> & accelerations, double dt,
    bool require_normal_tracking,
    admittance_controller::FaultDetail & detail) = nullptr;
  void * user = nullptr;
};

/// 宿主反馈快照附加/消费回调。核心已生成数值快照并负责入队与最终锁存；
/// 回调只允许补齐宿主附加信息（字符串/耗时统计）或观察，不得再次发布、
/// 入队或保留引用，也不得分配。
struct CycleFeedbackHook
{
  void (*enrich_feedback)(
    void * user, GoalFeedbackSnapshot & snapshot) = nullptr;
  void * user = nullptr;
};

/// “正常候选已算出但未被接受”的即时事件使用同一附加回调；调用时点仍在
/// 停止候选推进之前。
using CycleEventHook = CycleFeedbackHook;
/// 周期/结案反馈使用同一附加回调；核心决定结果后或写入提交后同步调用。
using CycleResultHook = CycleFeedbackHook;

/// 写后提交完成后需要宿主同步的退出状态。
enum class CycleExitState : uint8_t
{
  None = 0,
  Stopped,
  Fault,
};

struct CycleCompletion
{
  CycleStatus status = CycleStatus::Ok;
  CycleExitState exit_state = CycleExitState::None;
};

/**
 * @brief 一个控制周期的宿主输入。
 *
 * 所有指针只在本次 `update()` 调用期间有效，核心不保存视图。关节反馈由宿主
 * 在周期入口读取；FT/力/变换仍通过 `CycleInputSource` 在原检查点按需读取，
 * 不得预先组装成输入包。`pending_goal`/`pending_cancel` 是已发布的纯请求
 * 快照，交接设施（RealtimeBuffer）仍由宿主持有。
 */
struct CycleInput
{
  const JointFeedbackSample * joint_feedback = nullptr;
  const PendingGoal * pending_goal = nullptr;
  const PendingCancel * pending_cancel = nullptr;
  bool exit_requested = false;
  /// 按需输入适配器；启用导纳时必须提供。
  CycleInputSource * input_source = nullptr;
  /// 本周期诊断输出；宿主在调用后推入自己的队列。
  ExecutionTrace * trace = nullptr;
  /// 宿主采样入口；为空时使用核心内部采样器。
  CycleSamplingHook sampling_hook{};
  /// 宿主命令出口钩子；为空时核心直接使用 `update()` 的 `CommandSink`。
  CycleWriteHook write_hook{};
  CycleEventHook event_hook{};
  CycleResultHook result_hook{};
};

/**
 * @brief 一个控制周期的局部决策结果。
 *
 * 只是原 `update()` 局部变量的集中表示，每周期由核心覆盖写入；不是第二套
 * 状态机。正式执行状态、目标账本和停止运行状态仍只由核心状态机/账本持有。
 */
struct CycleScratch
{
  OutputSource source = OutputSource::None;
  bool stop_requested = false;
  bool finish_after_write = false;
  // 本周期轨迹候选是否已到达 tau=T；到达只进入末端等待，不产生成功。
  bool endpoint_reach = false;
  // 正常轨迹来源是否提交 tau 进度；末端等待周期只提交导纳候选。
  bool commit_trajectory_progress = false;
  bool require_normal_tracking = false;
  GoalOutcome pending_outcome = GoalOutcome::None;
  admittance_controller::StopReason pending_reason =
    admittance_controller::StopReason::None;
  admittance_controller::FaultDetail pending_detail;
  bool pending_detail_valid = false;
  bool pending_stop_failure = false;
  admittance_controller::StopReason pending_stop_failure_reason =
    admittance_controller::StopReason::None;
  admittance_controller::FaultDetail pending_stop_failure_detail;
  TraceKind stop_trace_kind = TraceKind::Abort;
  double progress_time = 0.0;
  size_t progress_segment = 0;
  bool first_sample = false;
  admittance_controller::FaultDetail detail;
  bool write_ok = false;
};

/**
 * @brief 与 ROS 无关的 JTAC 核心：配置、生命周期、输入管理与运行状态。
 *
 * 第 8 步把纯配置、轨迹组件、状态机、目标账本、导纳运行对象、停止上下文
 * 和预分配数值缓冲集中到这里。ROS 插件只负责接口认领、Action/消息转换、
 * 参数监听器与发布。第 9 步把周期入口与待执行请求、采样、容差/保护判断、
 * 命令出口、停止闭环、目标结案和 Hold/Fault 转换迁入核心；第 9.14 步组装
 * `JtacCore::update()` 作为唯一周期入口。ROS `update()` 只做时钟/输入适配、
 * 调用核心与状态映射，不再保留第二份积分/滤波/目标/停止状态。
 *
 * 状态字段在第 9 步前保持公开，供迁移中的 ROS 周期代码和现有测试直接读写；
 * 生命周期与输入管理入口本身仍由核心做状态和数值校验。
 */
class JtacCore
{
public:
  JtacCore() = default;
  JtacCore(const JtacCore &) = delete;
  JtacCore & operator=(const JtacCore &) = delete;

  // ===== 生命周期 =====
  /// 只允许在未配置或已配置（重新配置）时调用；失败不留下已配置状态。
  /// 仍有未送达结果时返回 ResultsPending，拒绝覆盖旧结果所需的数据。
  CoreOperationResult configure(const JtacConfiguration & configuration);
  /// 只允许在已配置且未激活时调用；初始反馈无效或状态机无法进入 Hold
  /// 时不改变“已配置但未激活”的状态。未送达结果未排空时返回 ResultsPending。
  CoreOperationResult activate(const JointFeedbackSample & initial_feedback);
  /// 允许重复停用；清理运动输出与运动运行状态，保留配置和未送达结果。
  /// 调用方应在实时周期退出后调用；结果由非实时发送通道继续处理。
  CoreOperationResult deactivate();
  /// 清理到未配置状态。仍有未送达结果时先停止运动并返回 ResultsPending，
  /// 保留账本、最终反馈与配置；结果确认后再调用一次即可完成清理。
  CoreOperationResult cleanup();
  /// 与 cleanup 相同的清理语义；错误处理不保留半有效实例，
  /// 但同样不会丢弃未送达结果。
  CoreOperationResult error();

  /// 未送达结果（ResultReady/Delivering）数量与存在性。
  bool has_pending_results() const;
  size_t pending_result_count() const;

  // ===== 输入管理 =====
  /// 校验一帧关节反馈并推进差分速度估计、实际速度来源与接管快照。
  /// 返回 false 时反馈不可用，本周期不应继续执行控制。
  bool ingest_joint_feedback(const JointFeedbackSample & sample, double dt);
  /// 校验硬件 FT 有效性元数据；缺失、非有限、valid 非 1、age 越界或
  /// 未知 sequence 都返回 false 并给出 FaultDetail。
  bool ingest_ft_freshness(
    const FtFreshnessEvidence & sample,
    admittance_controller::FaultDetail & detail);
  /// 只比较补偿后、滤波后的 base 系控制输入；未启用时直接通过。
  bool check_force_exit(
    const AdmittanceWrenchSample & sample,
    admittance_controller::FaultDetail & detail) const;
  /// 控制周期合法性：有限、大于 0，并在配置的可选上下界内。
  bool control_period_valid(double dt) const;

  // ===== 周期入口与待执行请求 =====
  /// 唯一周期入口：按固定顺序连接入口、决策、写入尝试与写后提交。
  /// 宿主只提供时钟、输入/适配器、交接请求快照与命令出口；核心不访问 ROS。
  /// 返回状态即宿主映射结果，任何异常返回都不会被核心改写为成功。
  CycleStatus update(
    const CycleClock & clock, const CycleInput & input, CommandSink & output);
  /// 无宿主写钩子时：最终检查 → 同步命令出口 → 成功后提交正式历史。
  bool write_via_sink(
    double dt, bool require_normal_tracking, CommandSink & output,
    admittance_controller::FaultDetail & detail);
  /// 最近一次 update() 的退出状态，供宿主同步退出请求的对外状态。
  CycleExitState cycle_exit_state() const { return cycle_exit_state_; }
  /// 周期入口第 1 段：记录采样时间、清诊断新鲜度、填写周期身份并校验周期。
  /// 返回 InvalidPeriod 时 trace 已带 PeriodAnomaly，调用方不得再读输入。
  /// 本方法只读当前目标上下文；调用方必须已登记当前槽位的实时访问。
  CycleStatus begin_cycle(
    int64_t time_ns, double dt, ExecutionTrace & trace);
  /// 周期入口第 2 段：接收宿主已读取的关节反馈并推进速度来源。
  /// 失败时按“停止未确认”结案当前目标且不生成停止命令；trace 带
  /// FeedbackStale，调用方直接返回。
  CycleStatus ingest_cycle_feedback(
    const JointFeedbackSample & feedback, double dt, ExecutionTrace & trace);
  /// 周期入口第 3 段：发布接管快照、建立初始保持基准，并处理已发布的
  /// pending 目标/取消快照。`now_seconds` 只用于启动时刻判断，不参与积分。
  /// 调用方必须在读取 pending 槽位前登记实时访问；本方法不退出该登记。
  void process_pending_requests(
    const PendingGoal * pending, const PendingCancel * cancel,
    bool exit_requested, double now_seconds, ExecutionTrace & trace);
  /// 周期决策：取消处理 → 参数版本检查 → 轨迹/终点等待判断 → 路径与跟随
  /// 保护 → 候选准备 → 输出来源确定。严格保留 `update()` 的原顺序与第一
  /// 原因优先级；结果写入 CycleScratch，正式状态仍由核心自身持有。
  /// 返回 `InternalStateMismatch` / `InvalidBuffers` 时调用方直接返回。
  CycleStatus select_cycle_output(
    double dt, bool cancel_available, const PendingCancel * cancel,
    CycleInputSource & input_source, ExecutionTrace & trace,
    CycleScratch & scratch, CycleSamplingHook sampling_hook = {});
  /// 写入尝试与同周期回退：正常候选 → 失败丢弃未提交候选 → 停止尝试 →
  /// 停止失败/提交失败 → 故障保持尝试。四个 if 分支保持原样，不得改成
  /// 互斥 else if；只有写入成功才提交停止候选状态。
  /// 返回 InvalidBuffers 表示保持基准缓冲失效，调用方直接返回。
  CycleStatus execute_write_attempts(
    double dt, ExecutionTrace & trace, CycleScratch & scratch,
    CycleWriteHook write_hook, CycleEventHook event_hook = {});
  /// 写入成功后的提交与结案：轨迹时间/导纳积分提交、末端等待切换、
  /// 停止阶段与确认推进、结果事件与最终快照、各失败返回路径。
  /// 命令已经接受时，后续内部提交失败不抹掉实际写入；软件故障另行记录。
  CycleCompletion complete_cycle(
    double dt, ExecutionTrace & trace, CycleScratch & scratch,
    CycleResultHook result_hook);
  /// 生成数值反馈快照、调用宿主附加回调，然后由核心入队并锁存最终快照。
  /// 无回调时仍发布完整的数值快照，纯核心入口不依赖宿主才能产生反馈。
  void publish_cycle_feedback(
    size_t slot, const GoalContext & context, bool final,
    bool admittance_candidate_valid, bool admittance_candidate_committed,
    const ExecutionTrace & trace, DiagnosticEventKind event_kind,
    const admittance_controller::FaultDetail * candidate_rejection,
    CycleFeedbackHook hook);
  /// 末端等待允许时限；只读目标容差快照，不参与积分。
  EndpointWaitLimit endpoint_wait_limit(const GoalContext & context) const;
  /// 从同一 tau 采样 q/v/a 到核心参考缓冲，并设置加速度来源与有效性。
  /// 采样算法仍是唯一一份 TrajectorySampler；不分配、不发布。
  bool sample_reference(
    const PreparedTrajectory & trajectory, double time,
    size_t & segment_index, bool & at_trajectory_end);
  /// 正常轨迹候选：尺寸检查、按需 FT 校验、可选导纳候选、故障/力诊断。
  /// 导纳关闭时命令缓冲就是名义参考，不调用导纳运行层。
  bool prepare_normal_candidate(
    double dt, CycleInputSource & input_source, ExecutionTrace & trace,
    admittance_controller::FaultDetail & detail);
  /// 末端候选：tau 固定在 T，名义终点不外推；导纳仍可参与候选。
  /// 到达末点不在这里产生成功结果。
  bool prepare_endpoint_candidate(
    double dt, CycleInputSource & input_source, ExecutionTrace & trace,
    admittance_controller::FaultDetail & detail);
  /// 与 ROS 消息无关的 FNV-1a 命令摘要，用于逐周期对照。
  static uint64_t command_hash(
    const admittance_controller::JointCommandView & command);

  // ===== 保护与完成判断 =====
  /// 路径容差比较名义参考与实际反馈；速度不可用时不做速度检查。
  bool check_path_tolerance(
    const GoalContext & context, const std::vector<double> & reference_position,
    const std::vector<double> & reference_velocity, ExecutionTrace & trace,
    admittance_controller::FaultDetail & detail);
  /// 跟随保护比较实际反馈与最后一次已写命令，不比较本周期候选。
  bool check_following_protection(
    const GoalContext & context, ExecutionTrace & trace,
    admittance_controller::FaultDetail & detail);
  /// 目标容差比较实际反馈与名义终点。
  bool standard_goal_satisfied(
    const GoalContext & context, ExecutionTrace & trace,
    admittance_controller::FaultDetail & detail);
  /// 项目收尾条件：最后已写命令接近终点且实际速度足够低。
  bool completion_conditions_satisfied(
    const GoalContext & context, ExecutionTrace & trace,
    admittance_controller::FaultDetail & detail);
  /// 启动前的接管复核：状态、三个参数版本、速度来源与起点容差。
  admittance_controller::StopReason start_snapshot_matches(
    const GoalContext & context) const;
  /// 用最近一份完整接管快照建立目标启动快照；拒绝时给出结构化位置。
  bool make_start_state(TrajectoryStartState & start, StartStateCheck & check);
  /// 保持基准取最后实际写入的命令，并同步导纳保持参考。
  bool establish_hold_baseline();

  // ===== 最终命令检查与提交 =====
  /// 用核心候选缓冲计算候选历史、正常跟踪制动可行性和最终命令检查。
  /// 只做检查，不写命令；返回 false 时 detail 给出原因。
  bool prepare_checked_command(
    double dt, bool require_normal_tracking,
    admittance_controller::FaultDetail & detail);
  /// 命令出口接受后唯一一次提交正式历史、最后命令和最后写入位置。
  /// 失败时不部分提交，调用方必须按“已写出但提交失败”记录故障。
  bool commit_written_command();
  /// 核心候选命令的只读视图；只在本次周期/同步写入调用期间有效。
  admittance_controller::JointCommandView command_view() const noexcept;
  /// 发布本周期接管快照；只写核心三缓冲，不分配。
  void publish_takeover_state();

  // ===== 纯数值反馈快照 =====
  /// 采集逐关节数值、目标身份、提交标记与检查/停止原因。返回 false 时
  /// 没有生成快照，调用方不得发布。配置字符串由 ROS 层在返回后补齐。
  bool fill_feedback_snapshot(
    GoalFeedbackSnapshot & snapshot, const FeedbackSnapshotInput & input);
  /// 把完整快照交给核心采样三缓冲和事件队列；final 同时按槽位锁存。
  void publish_feedback_snapshot(const GoalFeedbackSnapshot & snapshot);
  /// final 反馈按槽位独立保存；槽位复用时由发送完成方显式清空。
  void latch_final_feedback(
    size_t slot, const GoalFeedbackSnapshot & snapshot);

  bool takeover_state_stationary() const;
  bool read_takeover_state(TakeoverStateSnapshot & snapshot);

  // ===== 停止能力与启动 =====
  /// 停止可行性：减速度、最后写入的命令历史与生成器缓冲必须同时可用。
  /// 失败时只填 detail，不改变状态机或停止运行状态。
  bool stop_capability_available(
    admittance_controller::FaultDetail & detail) const;
  /// 进入 Stopping 并记录本次停止的任务结果。
  /// 只有 Running 才能启动一次新停止；失败时状态机进入 Fault，后续取消不能
  /// 覆盖首次停止原因。
  bool start_controlled_stop(
    GoalOutcome outcome, admittance_controller::StopReason task_reason,
    const admittance_controller::FaultDetail * task_detail,
    admittance_controller::FaultDetail & failure_detail);
  /// 从最后一次成功写入的命令历史建立本次停止计划。
  /// 只建立计划并写初始状态，不推进正式停止状态、不写命令。
  bool start_stop_profile(admittance_controller::FaultDetail & detail);
  /// 生成本周期停止候选到核心 `stop_*` 缓冲。
  /// 只读正式停止状态并写候选状态/缓冲；不写命令、不提交正式状态。
  bool prepare_stop_candidate(
    double dt, admittance_controller::FaultDetail & detail);
  /// 停止命令成功写入后提交候选状态；曲线结束时锁存终点并开始反馈确认。
  /// 失败时不部分提交：调用方必须在写入成功之后才调用。
  bool commit_stop_candidate();
  /// 用实际反馈确认停止：速度、终点位置与停止跟随误差连续满足
  /// `stop_settle_duration` 后才确认。缺速度/非有限反馈按输入错误处理。
  bool confirm_stop_feedback(
    double dt, admittance_controller::FaultDetail & detail);

  // ===== 目标结案与 Hold/Fault 转换 =====
  /// 决定目标终态：槽位 Active→ResultReady，立即释放运动输出权；结果继续
  /// 占用原槽位直到非实时侧按领取凭据确认。没有活动槽位时不做任何事。
  void finish_goal(
    GoalOutcome outcome, admittance_controller::StopReason reason,
    const admittance_controller::FaultDetail * detail = nullptr);
  /// 停止阶段失败结案：原始任务原因与停止失败原因分别保存，终态 Aborted、
  /// 停止未确认。返回 false 表示没有活动槽位，未做任何修改。
  bool finish_goal_with_stop_failure(
    admittance_controller::StopReason task_reason,
    admittance_controller::StopReason stop_reason,
    const admittance_controller::FaultDetail & stop_detail);
  /// 按“停止已确认”的既定事件序列把状态机推进到 Hold；
  /// 不使用 final/Hold 标签代替多周期停止确认。
  void return_to_hold();

  // ===== 停止参数与运行期状态 =====
  void reset_stop_runtime();
  /// 解析并应用停止参数快照；失败时保持调用前的停止配置。
  bool apply_stop_parameters(const StopParameterInput & input);
  /// 停用/清理时把活动目标结案为“停止未确认”，不释放结果槽位。
  void abort_active_goal();

  // ===== 参数版本 =====
  void capture_parameter_versions(GoalContext & context) const;
  ParameterVersions current_parameter_versions() const;
  /// 配置期把注入对象已加载的版本固化进核心。
  void set_admittance_input(std::unique_ptr<AdmittanceInput> input);
  const AdmittanceInput * admittance_input() const { return admittance_input_.get(); }

  bool configured() const;
  bool active() const;
  CoreLifecycleState lifecycle_state() const;

  /// 运动期反馈/接管通道复位；不清除按槽位锁存的 final 反馈。
  void reset_motion_feedback_channels();
  /// 交付期反馈通道复位：清空各槽位 final 快照与已发送标记。
  /// 只允许在没有未送达结果时调用。
  void reset_delivery_feedback_channels();

  // ===== 预分配运行状态（第 9 步迁移窗口） =====
  JtacConfiguration configuration_;
  std::vector<std::string> joint_names_;
  JointLimits limits_;
  double start_position_tolerance_ = 0.1;
  double start_velocity_tolerance_ = 0.1;
  double goal_start_lateness_tolerance_ = 0.1;
  double control_period_min_ = 0.0;
  double control_period_max_ = 0.0;
  double goal_completion_timeout_ = 1.0;
  ToleranceDefaults tolerance_defaults_;
  std::vector<bool> continuous_joints_;
  bool fixed_configuration_ = true;
  bool admittance_enabled_ = false;

  TrajectoryValidator validator_;
  TrajectorySampler sampler_;
  admittance_controller::ExecutionStateMachine state_machine_;
  GoalLedger goal_ledger_;
  std::unique_ptr<AdmittanceInput> admittance_input_;

  std::vector<double> initial_positions_;
  std::vector<double> initial_velocities_;
  std::vector<double> feedback_;
  std::vector<double> hold_positions_;
  std::vector<double> command_positions_;
  std::vector<double> command_velocities_;
  std::vector<double> command_accelerations_;
  // 最近一次成功写入的完整命令。与 command_history_ 分开保存：
  // history 的 velocity/acceleration 是位置差分，last_commanded 是原始命令值。
  admittance_controller::JointCommand last_commanded_;
  std::vector<double> zero_velocity_;
  std::vector<double> zero_acceleration_;
  std::vector<double> last_written_positions_;
  std::vector<double> endpoint_positions_;
  std::vector<double> endpoint_velocities_;
  std::vector<double> previous_feedback_;
  std::vector<double> feedback_velocity_estimate_;
  bool feedback_velocity_valid_ = false;
  bool difference_velocity_current_valid_ = false;
  std::vector<double> actual_velocities_;
  VelocitySource velocity_source_ = VelocitySource::Unavailable;
  std::vector<double> position_error_buffer_;
  std::vector<double> velocity_error_buffer_;
  std::vector<admittance_controller::JointCommandLimit> command_limits_;

  std::vector<double> reference_positions_;
  std::vector<double> reference_velocities_;
  std::vector<double> reference_accelerations_;
  ReferenceAccelerationSource reference_acceleration_source_ =
    ReferenceAccelerationSource::None;
  bool reference_acceleration_valid_ = false;
  bool admittance_candidate_prepared_ = false;
  AdmittanceWrenchSample wrench_sample_;
  AdmittanceTransformSample transform_sample_;
  AdmittanceCycleInput admittance_cycle_input_;
  AdmittanceCandidateCommand admittance_candidate_command_;
  bool wrench_sample_fresh_ = false;
  std::string raw_wrench_frame_;
  std::string compensated_wrench_frame_;

  double ft_freshness_max_age_ = 0.5;
  double ft_valid_value_ = 0.0;
  double ft_age_value_ = -1.0;
  double ft_sequence_value_ = -1.0;
  bool ft_freshness_valid_ = false;
  bool ft_freshness_fresh_ = false;
  bool force_exit_enabled_ = false;
  std::array<double, 3> force_exit_max_force_{};
  std::array<double, 3> force_exit_max_torque_{};

  admittance_controller::CommandHistory command_history_;
  admittance_controller::CommandHistory candidate_history_;
  bool command_baseline_ready_ = false;
  // 本周期导纳候选的纯数值副本；用于反馈快照，不用于命令提交。
  admittance_controller::JointCommand admittance_candidate_;

  bool stop_configured_ = false;
  std::vector<double> stop_deceleration_;
  std::vector<double> stop_velocity_tolerance_;
  std::vector<double> stop_position_tolerance_;
  std::vector<double> stop_following_error_;
  std::vector<double> stop_position_margin_;
  std::vector<double> stop_lower_;
  std::vector<double> stop_upper_;
  std::vector<double> stop_target_position_;
  std::vector<double> stop_endpoint_position_;
  std::vector<double> stop_positions_;
  std::vector<double> stop_velocities_;
  std::vector<double> stop_accelerations_;
  double stop_settle_duration_ = 0.1;
  double stop_timeout_ = 1.0;
  admittance_controller::StopGenerator stop_generator_;
  admittance_controller::StopState stop_state_;
  StopRuntime stop_runtime_;
  bool stop_candidate_ready_ = false;
  bool stop_candidate_complete_ = false;
  admittance_controller::StopState stop_candidate_state_;

  size_t current_goal_slot_ = GoalLedger::kInvalidSlot;
  size_t reserved_goal_slot_ = GoalLedger::kInvalidSlot;
  uint64_t current_trajectory_slot_ = 0;
  uint64_t next_goal_id_ = 1;
  uint64_t next_execution_generation_ = 1;
  uint64_t next_trajectory_slot_ = 1;
  uint64_t next_request_sequence_ = 1;
  uint64_t last_consumed_request_ = 0;
  uint64_t next_cancel_sequence_ = 1;
  uint64_t last_consumed_cancel_ = 0;
  uint64_t next_stop_id_ = 1;
  std::atomic<bool> goal_active_{false};

  std::atomic<uint64_t> parameter_version_{0};
  std::atomic<uint64_t> admittance_parameter_version_{0};
  std::atomic<uint64_t> stop_parameter_version_{0};

  TripleBuffer<TakeoverStateSnapshot> takeover_buffer_;
  uint64_t next_takeover_sequence_ = 1;
  std::atomic<bool> takeover_stationary_verified_{false};

  TripleBuffer<GoalFeedbackSnapshot> feedback_buffer_;
  FeedbackEventBuffer diagnostic_events_;
  std::array<GoalFeedbackSnapshot, GoalLedger::kSlotCount> final_feedback_slots_{};
  std::array<std::atomic<uint64_t>, GoalLedger::kSlotCount> final_feedback_sequences_{};
  std::array<uint64_t, GoalLedger::kSlotCount> last_published_final_sequence_{};
  uint64_t next_feedback_sequence_ = 1;
  std::atomic<uint64_t> last_feedback_sequence_{0};
  GoalFeedbackSnapshot latest_feedback_snapshot_{};

  int64_t current_cycle_time_ns_ = 0;
  /// 宿主周期序号的原样副本；纯核心入口没有宿主计数器时也由这里提供。
  uint64_t current_cycle_index_ = 0;

  // 实际写入命令的诊断身份与退出状态；只在成功提交后更新。
  uint64_t next_command_sequence_ = 1;
  uint64_t written_command_sequence_ = 0;
  uint64_t written_command_hash_ = 0;
  double written_command_position0_ = 0.0;
  CycleExitState cycle_exit_state_ = CycleExitState::None;

  // 输入契约证据：只记录宿主实际提供的来源，不用于伪造新鲜度。
  FreshnessEvidence feedback_evidence_ = FreshnessEvidence::Unknown;
  bool feedback_has_sequence_ = false;
  uint64_t feedback_sequence_ = 0;
  bool feedback_has_receive_time_ = false;
  int64_t feedback_receive_time_ns_ = 0;
  FreshnessEvidence ft_evidence_ = FreshnessEvidence::Unknown;
  bool ft_has_sequence_ = false;
  uint64_t ft_sequence_number_ = 0;
  bool ft_has_receive_time_ = false;
  int64_t ft_receive_time_ns_ = 0;

private:
  void reset_configuration_after_failure();
  void reset_motion_runtime();
  void reset_delivery_runtime();
  void reset_configured_runtime();
  void reset_allocated_buffers();
  void allocate_buffers(size_t joint_count);
  bool apply_stop_configuration(const JtacConfiguration & configuration);
  bool all_finite(const std::vector<double> & values) const;
  bool array_matches_joint_count(const std::vector<double> & values) const;

  std::atomic<uint8_t> lifecycle_state_{
    static_cast<uint8_t>(CoreLifecycleState::Unconfigured)};
};

}  // namespace moon_jtac_controller

#endif  // MOON_JTAC_CONTROLLER__JTAC_CORE_HPP_
