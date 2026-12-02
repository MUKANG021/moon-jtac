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

#ifndef MOON_JTAC_CONTROLLER__MOON_JTAC_CONTROLLER_HPP_
#define MOON_JTAC_CONTROLLER__MOON_JTAC_CONTROLLER_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "admittance_controller/command_history.hpp"
#include "admittance_controller/execution_state_machine.hpp"
#include "admittance_controller/stop_generator.hpp"
#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "controller_interface/controller_interface.hpp"
#include "geometry_msgs/msg/wrench.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "moon_jtac_controller/admittance_input.hpp"
#include "moon_jtac_controller/configuration_record.hpp"
#include "moon_jtac_controller/execution_trace.hpp"
#include "moon_jtac_controller/feedback_snapshot.hpp"
#include "moon_jtac_controller/goal_context.hpp"
#include "moon_jtac_controller/goal_ledger.hpp"
#include "moon_jtac_controller/moon_jtac_controller_parameters.hpp"
#include "moon_jtac_controller/parameter_snapshot.hpp"
#include "moon_jtac_controller/prepared_trajectory.hpp"
#include "moon_jtac_controller/trajectory_sampler.hpp"
#include "moon_jtac_controller/trajectory_tolerances.hpp"
#include "moon_jtac_controller/trajectory_validator.hpp"
#include "moon_jtac_controller/triple_buffer.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "rclcpp/node_interfaces/node_parameters_interface.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "semantic_components/force_torque_sensor.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

namespace moon_jtac_controller
{
/**
 * @brief 独立 JTAC 控制器：生命周期、硬件接口、Action 接口与周期调度。
 *
 * 第一版不导出串联 reference 接口；未接收目标时保持激活时刻的位置，
 * 不自行运动。旧 admittance_controller 保留用于串联模式对照。
 */
class MoonJtacController : public controller_interface::ControllerInterface
{
public:
  using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
  using GoalHandle = rclcpp_action::ServerGoalHandle<FollowJointTrajectory>;

  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_error(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

protected:
  struct PendingGoal
  {
    size_t slot = GoalLedger::kInvalidSlot;
    uint64_t goal_id = 0;
    uint64_t execution_generation = 0;
    uint64_t request_sequence = 0;
  };

  /// 取消请求必须携带目标身份；实时侧只在身份与当前/待接管目标一致时处理。
  struct PendingCancel
  {
    size_t slot = GoalLedger::kInvalidSlot;
    uint64_t goal_id = 0;
    uint64_t execution_generation = 0;
    uint64_t request_sequence = 0;
  };

  /// 实时周期访问目标槽位上下文期间的登记守卫。
  /// 本周期可能同时访问“已接管目标”和“待接管目标”两个槽位：两者都必须
  /// 在读取上下文之前登记，非实时 release() 才会等待本周期结束再回收。
  /// 只在实时线程使用；进入次数与槽位数固定，不分配内存。
  class RtSlotGuard
  {
  public:
    explicit RtSlotGuard(GoalLedger & ledger)
    : ledger_(ledger) {}

    RtSlotGuard(const RtSlotGuard &) = delete;
    RtSlotGuard & operator=(const RtSlotGuard &) = delete;

    ~RtSlotGuard()
    {
      for (const size_t slot : slots_)
      {
        if (slot != GoalLedger::kInvalidSlot)
        {
          ledger_.rt_exit(slot);
        }
      }
    }

    /// 登记一个槽位；重复登记会被忽略。
    void enter(size_t slot)
    {
      if (slot == GoalLedger::kInvalidSlot)
      {
        return;
      }
      for (const size_t entered : slots_)
      {
        if (entered == slot)
        {
          return;
        }
      }
      for (size_t & free_slot : slots_)
      {
        if (free_slot == GoalLedger::kInvalidSlot)
        {
          free_slot = slot;
          ledger_.rt_enter(slot);
          return;
        }
      }
    }

  private:
    // 每周期最多两个槽位：已接管目标 + 待接管目标。
    std::array<size_t, 2> slots_{{GoalLedger::kInvalidSlot, GoalLedger::kInvalidSlot}};
    GoalLedger & ledger_;
  };

  /// 测量一次 update() 的实际执行耗时，在函数退出时记录。
  /// 只读单调时钟、写定长计数；不分配、不取锁、不做 I/O。
  class UpdateTimingGuard
  {
  public:
    UpdateTimingGuard(MoonJtacController & controller, double dt);
    UpdateTimingGuard(const UpdateTimingGuard &) = delete;
    UpdateTimingGuard & operator=(const UpdateTimingGuard &) = delete;
    ~UpdateTimingGuard();

  private:
    MoonJtacController & controller_;
    std::chrono::steady_clock::time_point start_;
    double dt_ = 0.0;
  };

  /// 记录上一完整周期的耗时与超周期计数；只在实时周期退出时调用。
  void record_cycle_timing(uint64_t elapsed_ns, double dt);
  void reset_cycle_timing();

  // 实时侧只写定长快照；非实时定时器读取后发布 Action feedback 与独立诊断。
  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const FollowJointTrajectory::Goal> goal);
  rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandle> goal_handle);
  void handle_accepted(const std::shared_ptr<GoalHandle> goal_handle);
  // 所有非实时共享状态（账本、handle、反馈快照、结果发送）由同一把锁串行化。
  // 实时线程不取该锁：它只通过原子账本状态和定长缓冲交接。
  void deliver_goal_results();
  void abort_active_goal();
  /// final=true 的快照表示停止/故障/结束的最后一帧，不受发布限频影响。
  /// admittance_candidate_valid 表示本周期确实生成了导纳候选，用于发布偏移；
  /// candidate_committed 单独记录积分是否已提交。event_kind != None 时同时
  /// 写入独立事件队列，终态/拒绝事件不会被周期采样覆盖或限频吞掉。
  /// candidate_rejection 只用于“候选已算出但最终检查/写入拒绝”的事件。
  void capture_feedback_snapshot(
    size_t slot, const GoalContext & context, bool final = false,
    bool admittance_candidate_valid = false,
    bool admittance_candidate_committed = false,
    const ExecutionTrace * trace = nullptr,
    DiagnosticEventKind event_kind = DiagnosticEventKind::None,
    const admittance_controller::FaultDetail * candidate_rejection = nullptr);
  void publish_feedback();
  void publish_traces();
  void on_deactivate_cleanup();
  /// 构造并发布一份完整快照；bypass_rate=true 用于 final 反馈。
  bool publish_feedback_snapshot_locked(
    const GoalFeedbackSnapshot & snapshot, bool bypass_rate);

  /// 实时线程每周期发布一份完整接管状态；非实时接收/接管检查只读取快照。
  void publish_takeover_state();
  /// 实际接管条件：位置/速度反馈有效、速度在 start_velocity_tolerance 内，
  /// 且位置仍在保持点附近。任一不满足都不能按静止起点启动目标。
  bool takeover_state_stationary() const;
  /// 非实时读取最近一份完整接管快照；无数据或无法完整复制时返回 false。
  bool read_takeover_state(TakeoverStateSnapshot & snapshot);
  /// 每个槽位的 final 反馈独立锁存；发布线程慢于更新线程也不会丢失。
  void latch_final_feedback(size_t slot, const GoalFeedbackSnapshot & snapshot);
  bool publish_final_feedback_locked(size_t slot);
  void reset_feedback_channels();

  // 已持有 non_realtime_mutex_ 时调用的实现；生命周期清理也使用这些版本。
  void deliver_goal_results_locked();
  void publish_feedback_locked();
  /// 独立诊断中的导纳偏移、最终命令、执行状态、停止阶段与目标编号。
  void publish_diagnostic_status_locked();
  void publish_traces_locked();

  /// 控制周期合法性：必须有限且大于 0；可选上下界由参数给出。
  /// 不合法时本周期不推进任何时间，避免时钟跳变造成负积分或静默跳段。
  bool control_period_valid(double dt) const;
  static uint64_t command_hash(const trajectory_msgs::msg::JointTrajectoryPoint & command);

  bool read_joint_positions(std::vector<double> & positions) const;
  /// 读取已认领的速度状态接口；不可用或非有限时返回 false，不补零。
  bool read_joint_velocities(std::vector<double> & velocities) const;
  /// 写入前先检查全部位置有限，避免部分关节已写入后才失败。
  virtual bool write_joint_positions(const std::vector<double> & positions);

  /// 实时采样入口。测试可覆盖以注入采样失败；生产实现只调用 TrajectorySampler，
  /// 不分配内存、不解析 ROS 轨迹。
  virtual bool sample_reference(
    const PreparedTrajectory & trajectory, double time,
    std::vector<double> & position, std::vector<double> & velocity,
    std::vector<double> & acceleration, size_t & segment_index,
    bool & at_trajectory_end, ReferenceAccelerationSource * acceleration_source);
  void finish_goal(
    GoalOutcome outcome, admittance_controller::StopReason reason,
    const admittance_controller::FaultDetail * detail = nullptr);
  /// 停止阶段失败：任务原因与停止失败分别保存，终态 Aborted 且停止未确认。
  void finish_goal_with_stop_failure(
    admittance_controller::StopReason task_reason,
    admittance_controller::StopReason stop_reason,
    const admittance_controller::FaultDetail & stop_detail);
  void return_to_hold();

  // ===== 停止闭环 =====
  // 一次停止从请求到结果包含三个阶段，全部按控制周期推进：
  // 1) 由 StopGenerator 从最后一条已写命令的多周期减速曲线生成停止命令；
  // 2) 曲线完成后锁存停止终点，持续输出该点保持命令；
  // 3) 实际反馈的速度与位置连续满足阈值 stop_settle_duration 后才确认停止。
  // 反馈未确认前绝不产生正常取消/完成结果；任一阶段失败进入 Fault。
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

  /// 解析 stop.* 参数到本实例的定长快照；空减速度表示不具备软件停止能力。
  /// 只在配置/参数应用等非实时路径调用，实时周期只读解析结果。
  bool resolve_stop_parameters();
  /// 停止可行性：减速度、命令历史与生成器缓冲必须同时可用。
  bool stop_capability_available(
    admittance_controller::FaultDetail & detail) const;
  /// 进入 Stopping 并记录本次停止的任务结果；失败时状态机进入 Fault。
  bool start_controlled_stop(
    GoalOutcome outcome, admittance_controller::StopReason task_reason,
    const admittance_controller::FaultDetail * task_detail,
    admittance_controller::FaultDetail & failure_detail);
  /// 从最后一条已写命令建立本次停止计划。
  bool start_stop_profile(admittance_controller::FaultDetail & detail);
  /// 生成本周期停止候选到 stop_* 缓冲；不写命令、不提交状态。
  bool prepare_stop_candidate(
    double dt, admittance_controller::FaultDetail & detail);
  /// 停止命令写入成功后提交停止状态与终点；失败不改变正式状态。
  bool commit_stop_candidate();
  /// 用实际反馈确认停止：速度、终点位置与停止跟随误差连续满足。
  bool confirm_stop_feedback(double dt, admittance_controller::FaultDetail & detail);
  void reset_stop_runtime();
  void update_command_limits();
  /// 配置期解析容差默认值和连续关节标志；接收目标时复制进目标快照。
  void update_tolerance_defaults();
  bool make_start_state(TrajectoryStartState & start);
  /// 启动前复核：返回 None 表示可以启动；否则给出具体拒绝原因。
  /// 三个参数版本必须与目标接收时完全一致，不能按旧限值验证后按新参数执行。
  admittance_controller::StopReason start_snapshot_matches(
    const GoalContext & context) const;

  /// 参数设置回调：先于 generated ParamListener 注册，负责运行时边界。
  /// 结构参数拒绝；运动/停止参数在持有运动输出权时延后；诊断参数立即应用。
  rcl_interfaces::msg::SetParametersResult on_parameter_set(
    const std::vector<rclcpp::Parameter> & parameters);
  /// 应用已接受但延迟的导纳/停止参数。调用方必须已持有 non_realtime_mutex_；
  /// 只允许在目标接收或非实时定时周期调用，绝不在实时周期调用。
  bool apply_admittance_parameters_locked();
  /// 空闲时应用延迟参数并发布 applied 状态；有活动目标或未配置时保持延迟。
  /// 调用方必须已持有 non_realtime_mutex_，且只能从非实时定时器进入。
  void apply_parameters_if_idle_locked();
  /// 把当前三个版本固化进目标上下文。
  void capture_parameter_versions(GoalContext & context) const;
  ParameterVersions current_parameter_versions() const;
  /// 发布锁存的参数更新状态（applied/deferred/rejected）；非实时。
  void publish_parameter_status(
    ParameterClass parameter_class, ParameterDecision decision,
    const std::vector<std::string> & names, const std::string & detail);

  /// 真实导纳规则的创建入口。测试可覆盖此工厂注入假实现，以验证
  /// “采样参考 → 导纳候选 → 最终命令”的接线，而不改变生产路径。
  virtual std::unique_ptr<AdmittanceInput> create_admittance_input();

  /// 配置期生成实际运行记录：会话标识、代码版本、参数摘要和默认容差。
  /// 记录来自已解析参数，不重新读取磁盘 YAML；只有下一次 configure 才更新。
  void build_configuration_record();
  /// 已加载的运动/导纳/停止/力退出参数（规范化字符串，按名称排序）。
  /// 不包含配置名称、记录路径和只影响诊断输出的开关。
  std::vector<std::pair<std::string, std::string>> effective_configuration_entries() const;
  /// 默认容差单独记录；Action 单次覆盖只进入目标快照，不写回默认值。
  std::vector<std::pair<std::string, std::string>> default_tolerance_entries() const;
  /// 把运行记录写成 JSON；目录为空/写入失败时返回空字符串，不阻塞激活。
  std::string write_configuration_record(const ConfigurationRecord & record) const;
  /// 生成当前配置身份（不重新读取参数），用于配置状态话题。
  ConfigurationRecord current_configuration_record() const;
  /// 发布锁存的配置身份；客户端据此识别 JTAC 类型、配置名称/会话和导纳/力退出状态。
  void publish_configuration_status(const ConfigurationRecord & record);

  /// 正式的停止并退出请求。只影响本控制器实例的活动目标；不会取消另一臂。
  /// 返回 true 表示请求已入队，客户端应等待 ~/exit_status 的 stopped/confirmed。
  void handle_stop_and_exit_request(
    const std_srvs::srv::Trigger::Request::SharedPtr request,
    std_srvs::srv::Trigger::Response::SharedPtr response);
  /// 非实时定时器推进退出状态：活动目标结束后要求 Hold 反馈静止，
  /// 超时则保留 Fault，不能把 final/Hold 字样当成停止确认。
  void update_exit_state_locked();
  void publish_exit_status_locked();

  enum class ExitPhase : uint8_t
  {
    Idle = 0,
    Stopping = 1,
    Stopped = 2,
    Fault = 3,
    NotActive = 4,
  };

  /// 解析并校验 FT 有效性/力阈值参数。只在配置期调用。
  bool resolve_ft_input_parameters(std::string & error);
  /// 认领 FT 六维接口与 valid/age/sequence 元数据接口；失败时给出缺失名称。
  bool assign_ft_interfaces(std::string & error);
  /// 读取硬件提供的 FT valid/age/sequence state 接口；未知或过期一律返回 false。
  /// 不根据力数值是否变化判断新鲜度。
  bool read_ft_freshness(admittance_controller::FaultDetail & detail);
  /// 比较补偿后、滤波后的 base 系控制输入；超限返回 false 并给出 ForceLimit。
  bool check_force_exit(
    const AdmittanceWrenchSample & sample, admittance_controller::FaultDetail & detail) const;

  /// 用本周期的采样参考生成正常候选：
  /// - 导纳关闭：候选 = 名义参考；
  /// - 导纳开启：调用 AdmittanceInput::prepare()，候选 = 参考 + 修正。
  /// 不写命令、不提交积分；失败时给出明确原因。成功时若为导纳候选，
  /// admittance_candidate_prepared_ 置位，等待最终写入后提交或丢弃。
  bool prepare_normal_candidate(
    const rclcpp::Duration & period, ExecutionTrace & trace,
    admittance_controller::FaultDetail & detail);

  /// 末端等待：名义终点固定为 tau=T 的采样位置，不再调用 TrajectorySampler。
  /// 参考速度/加速度显式为零，来源记为 HoldConstant；导纳修正仍参与本周期
  /// 正常候选与最终检查。
  bool prepare_endpoint_candidate(
    const rclcpp::Duration & period, ExecutionTrace & trace,
    admittance_controller::FaultDetail & detail);

  /// 由相邻两周期反馈差分估计实际关节速度；只在实时线程写预分配缓冲。
  /// 第一个周期没有历史，估计值不可用，不以补零冒充已测速度。
  void update_feedback_velocity_estimate(double dt);

  /// 选择本周期实际速度来源：硬件速度接口优先，其次有效差分估计，否则不可用。
  /// 只在实时线程写预分配缓冲。
  void update_actual_velocity();

  /// 四类检查分别对应独立输入、阈值和失败原因：
  /// - path：实际反馈 vs 本周期名义参考；
  /// - goal：实际反馈 vs 固定名义终点（Action goal_tolerance 快照）；
  /// - following：实际反馈 vs 已写且与反馈对应的命令；
  /// - completion：已写命令/实际运动等项目附加收尾条件。
  /// 路径与跟随检查使用目标接收时的有效容差快照，按索引访问，不查找名称。
  bool check_path_tolerance(
    const GoalContext & context, const std::vector<double> & reference_position,
    const std::vector<double> & reference_velocity, ExecutionTrace & trace,
    admittance_controller::FaultDetail & detail);
  bool check_following_protection(
    const GoalContext & context, ExecutionTrace & trace,
    admittance_controller::FaultDetail & detail);
  bool standard_goal_satisfied(
    const GoalContext & context, ExecutionTrace & trace,
    admittance_controller::FaultDetail & detail);
  bool completion_conditions_satisfied(
    const GoalContext & context, ExecutionTrace & trace,
    admittance_controller::FaultDetail & detail);

  /// 目标结束后允许继续等待的时限。Action 时间容差与控制器级完成超时
  /// 分别命名、分别记录；触发时取较小的正值，并返回对应原因。
  struct EndpointWaitLimit
  {
    double seconds = 0.0;
    admittance_controller::StopReason reason =
      admittance_controller::StopReason::None;
  };
  EndpointWaitLimit endpoint_wait_limit(const GoalContext & context) const;

  /// 正常完成或退出停止流程后建立保持基准；导纳基准也按该保持点重置。
  bool establish_hold_baseline();

  /// 通过公共执行库检查并写入本周期命令：命令历史差分、最终命令约束检查，
  /// 写入成功后才提交候选历史与最后命令快照。
  bool write_checked_command(
    const std::vector<double> & positions, const std::vector<double> & velocities,
    const std::vector<double> & accelerations, double dt, bool require_normal_tracking,
    admittance_controller::FaultDetail & detail);

  std::shared_ptr<ParamListener> parameter_handler_;
  Params params_;
  std::vector<std::string> joint_names_;
  std::vector<std::string> command_interface_types_;
  std::vector<std::string> state_interface_types_;
  JointLimits limits_;
  double start_position_tolerance_ = 0.1;
  double start_velocity_tolerance_ = 0.1;
  double goal_start_lateness_tolerance_ = 0.1;
  // 允许的控制周期范围（秒）；0 表示不启用对应边界。
  double control_period_min_ = 0.0;
  double control_period_max_ = 0.0;
  // 停止/完成等待超时（秒）；0 表示不启用超时。
  double goal_completion_timeout_ = 1.0;
  // 目标/路径/跟随/收尾默认容差在配置期解析，接收目标时生成逐目标快照。
  // 运行中修改默认值只影响后续目标；活动目标只使用自己的快照。
  ToleranceDefaults tolerance_defaults_;
  std::vector<bool> continuous_joints_;
  bool configured_ = false;
  // 配置期确定、运行期只读：第一版运动/导纳/停止参数固定。
  bool fixed_configuration_ = true;
  // 本次 configure 的运行标识与记录。会话标识每次 configure 重新生成，
  // 参数摘要只由实际加载参数计算；磁盘 YAML 修改不会在运行中改变它们。
  std::string configuration_name_;
  std::string configuration_source_;
  std::string configuration_source_digest_;
  std::string configuration_record_dir_;
  std::string configuration_session_id_;
  std::string configuration_parameter_digest_;
  std::string configuration_code_version_;
  std::string configuration_record_path_;
  std::vector<std::pair<std::string, std::string>> configuration_default_tolerances_;

  TrajectoryValidator validator_;
  TrajectorySampler sampler_;
  admittance_controller::ExecutionStateMachine state_machine_;

  std::vector<double> initial_positions_;
  std::vector<double> initial_velocities_;
  std::vector<double> feedback_;
  std::vector<double> hold_positions_;
  std::vector<double> command_positions_;
  std::vector<double> command_velocities_;
  std::vector<double> command_accelerations_;
  std::vector<double> zero_velocity_;
  std::vector<double> zero_acceleration_;
  std::vector<double> last_written_positions_;
  // 末端等待的固定名义终点；只在 tau=T 的命令写入成功后提交。
  std::vector<double> endpoint_positions_;
  std::vector<double> endpoint_velocities_;
  // 实际反馈差分速度估计：上一周期反馈与本周期的估计值。
  std::vector<double> previous_feedback_;
  std::vector<double> feedback_velocity_estimate_;
  bool feedback_velocity_valid_ = false;  // 已有上一周期反馈，可计算差分
  bool difference_velocity_current_valid_ = false;  // 本周期的差分值有效
  // 本周期实际速度（硬件优先，其次差分估计）及其来源。
  std::vector<double> actual_velocities_;
  VelocitySource velocity_source_ = VelocitySource::Unavailable;
  // 容差误差缓冲在激活时分配；实时周期只写元素。
  std::vector<double> position_error_buffer_;
  std::vector<double> velocity_error_buffer_;
  // 公共执行库的每实例状态：命令历史、候选历史与显式限值快照。
  // 这些缓冲只属于本控制器实例，不与其它控制器共享。
  std::vector<admittance_controller::JointCommandLimit> command_limits_;
  trajectory_msgs::msg::JointTrajectoryPoint output_command_;
  trajectory_msgs::msg::JointTrajectoryPoint last_commanded_;

  // 内部轨迹采样作为导纳输入：参考与候选都必须来自同一采样时刻。
  std::vector<double> reference_positions_;
  std::vector<double> reference_velocities_;
  std::vector<double> reference_accelerations_;
  trajectory_msgs::msg::JointTrajectoryPoint reference_point_;
  trajectory_msgs::msg::JointTrajectoryPoint candidate_point_;
  trajectory_msgs::msg::JointTrajectoryPoint current_state_point_;
  geometry_msgs::msg::Wrench measured_wrench_;
  ReferenceAccelerationSource reference_acceleration_source_ =
    ReferenceAccelerationSource::None;
  bool reference_acceleration_valid_ = false;
  bool admittance_candidate_prepared_ = false;
  bool admittance_enabled_ = false;
  // 本周期导纳输入诊断：每个 update() 开始时标记为不新鲜，只有真正调用
  // AdmittanceInput::prepare() 的周期才写入。停止/保持周期不会发布旧力值。
  AdmittanceWrenchSample wrench_sample_;
  AdmittanceTransformSample transform_sample_;
  // 纯导纳周期输入与候选，配置期分配，实时周期只写元素。
  AdmittanceCycleInput admittance_cycle_input_;
  AdmittanceCandidateCommand admittance_candidate_command_;
  bool wrench_sample_fresh_ = false;
  // 配置期固定的坐标系名称；实时周期只复制，不查找、不分配。
  std::string raw_wrench_frame_;
  std::string compensated_wrench_frame_;
  // FT 有效性：硬件必须提供 <sensor>/valid、/age、/sequence；缺失时配置失败。
  // 三个接口都只读，实时周期不查找名称。
  std::string ft_sensor_name_;
  std::optional<std::reference_wrapper<hardware_interface::LoanedStateInterface>>
    ft_valid_state_;
  std::optional<std::reference_wrapper<hardware_interface::LoanedStateInterface>>
    ft_age_state_;
  std::optional<std::reference_wrapper<hardware_interface::LoanedStateInterface>>
    ft_sequence_state_;
  double ft_freshness_max_age_ = 0.5;
  double ft_valid_value_ = 0.0;
  double ft_age_value_ = -1.0;
  double ft_sequence_value_ = -1.0;
  bool ft_freshness_valid_ = false;
  bool ft_freshness_fresh_ = false;
  bool force_exit_enabled_ = false;
  std::array<double, 3> force_exit_max_force_{};
  std::array<double, 3> force_exit_max_torque_{};
  std::unique_ptr<AdmittanceInput> admittance_input_;
  std::unique_ptr<semantic_components::ForceTorqueSensor> force_torque_sensor_;
  admittance_controller::CommandHistory command_history_;
  admittance_controller::CommandHistory candidate_history_;
  bool command_baseline_ready_ = false;

  // 停止闭环的每实例状态。缓冲在激活时按关节数一次性分配；实时周期只写元素。
  // stop_generator_ 只在非实时参数应用/配置时配置，实时周期只调用 start/step。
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

  // 目标状态：每个目标独立账本槽位与 Action handle。结果发送只依据槽位内记录，
  // 不从“当前 active goal”临时推断；旧目标的延迟取消按 UUID/槽位拒绝。
  GoalLedger goal_ledger_;
  // 槽位到 Action handle 的映射。rclcpp_action 的服务器只保存弱引用，
  // 因此这里必须持有 shared_ptr，直到结果发送完成并释放槽位；否则
  // handle_accepted 返回后 goal handle 会被销毁，客户端收到空的终态结果。
  // 只在非实时锁保护下访问；实时线程从不访问该数组。
  std::array<std::shared_ptr<GoalHandle>, GoalLedger::kSlotCount> goal_handles_{};
  size_t current_goal_slot_ = GoalLedger::kInvalidSlot;
  // 非实时接收阶段预留的账本槽位；handle_accepted 成功后清空。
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
  // 三个独立参数版本。实时侧只读原子值；任何一项在启动时不一致都拒绝目标。
  std::atomic<uint64_t> parameter_version_{0};           // 运动限值/容差/时间
  std::atomic<uint64_t> admittance_parameter_version_{0};  // 导纳规则
  std::atomic<uint64_t> stop_parameter_version_{0};        // 停止边界
  // 已接受但尚未应用的导纳参数。只在非实时侧写；实时周期不读取。
  std::atomic<bool> pending_motion_parameter_update_{false};
  std::atomic<bool> pending_stop_parameter_update_{false};
  // 非实时应用失败时保留旧停止快照，并把状态明确报告为 rejected，
  // 不能把“事务成功但值未生效”说成 applied。只在 non_realtime_mutex_ 下访问。
  bool stop_parameter_apply_rejected_ = false;
  // 延迟参数名称与诊断开关。均在 non_realtime_mutex_ 保护下访问。
  std::vector<std::string> deferred_parameter_names_;
  std::atomic<bool> trace_logging_enabled_{true};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr parameter_status_publisher_;
  // 锁存的配置身份；在配置/激活时发布，早于任何目标，供手动客户端读取。
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr configuration_status_publisher_;
  // 停止并退出：服务只请求本控制器停止；外部入口在 confirmed 后 deactivate/unload。
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_and_exit_service_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr exit_status_publisher_;
  std::atomic<bool> exit_requested_{false};
  std::atomic<uint8_t> exit_phase_{static_cast<uint8_t>(ExitPhase::Idle)};
  std::atomic<bool> exit_stop_confirmed_{false};
  std::atomic<uint64_t> exit_goal_id_{0};
  std::chrono::steady_clock::time_point exit_requested_at_{};
  // 以下字段只在 non_realtime_mutex_ 下写；实时周期只写上面的原子量。
  std::string exit_detail_;
  uint8_t last_exit_phase_published_ = 255;
  bool last_exit_confirmed_published_ = false;
  std::string last_exit_detail_published_;
  std::atomic<uint64_t> parameter_status_sequence_{0};

  // 周期诊断轨迹：实时侧只写定长记录，非实时定时器取出并打印。
  // 因此“采样的 tau / 写入的命令 / 提交的 tau”可在日志中逐周期对应。
  ExecutionTraceBuffer trace_buffer_;
  uint64_t cycle_sequence_ = 0;
  uint64_t last_reported_trace_drops_ = 0;
  // 单实例周期耗时统计；双臂各自独立，由各自 update() 写入并随诊断快照发布。
  // cycle_compute_ns_ 是上一完整周期的耗时，捕获本周期快照时还未包含本周期。
  uint64_t cycle_compute_ns_ = 0;
  uint64_t cycle_compute_max_ns_ = 0;
  uint64_t cycle_overrun_count_ = 0;
  uint64_t measured_cycle_count_ = 0;
  uint64_t next_command_sequence_ = 1;
  uint64_t written_command_sequence_ = 0;
  uint64_t written_command_hash_ = 0;
  double written_command_position0_ = 0.0;

  std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>>
    position_state_;
  std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>>
    velocity_state_;
  std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface>>
    position_command_;

  rclcpp_action::Server<FollowJointTrajectory>::SharedPtr action_server_;
  // 有界请求通道：单个待接管目标，按值传递，实时读取不会复制/释放 shared_ptr。
  realtime_tools::RealtimeBuffer<PendingGoal> pending_goal_;
  // 取消请求携带目标身份；非实时写入，实时读取后按身份匹配。
  realtime_tools::RealtimeBuffer<PendingCancel> pending_cancel_;
  // 周期反馈使用三缓冲：消费者复制期间，生产者绝不会写入消费者占有的槽位。
  // 双缓冲 + 原子索引无法阻止生产者回绕覆盖正在读取的槽位。
  TripleBuffer<GoalFeedbackSnapshot> feedback_buffer_;
  // 终态/拒绝事件独立排队：周期采样只保留最新帧，事件必须逐条交付。
  FeedbackEventBuffer diagnostic_events_;
  uint64_t last_reported_diagnostic_event_drops_ = 0;
  // update() 收到的 ROS 时间，随快照交给非实时侧作为 control_time_ns；
  // 不参与控制积分或超时计算。
  int64_t current_cycle_time_ns_ = 0;
  // final 反馈按目标槽位独立锁存：发布线程慢于更新线程或下一目标已开始时，
  // 上一目标的最后一帧仍然可以被发布，不会被新的周期快照覆盖。
  std::array<GoalFeedbackSnapshot, GoalLedger::kSlotCount> final_feedback_slots_{};
  std::array<std::atomic<uint64_t>, GoalLedger::kSlotCount> final_feedback_sequences_{};
  std::array<uint64_t, GoalLedger::kSlotCount> last_published_final_sequence_{};
  uint64_t next_feedback_sequence_ = 1;
  std::atomic<uint64_t> last_feedback_sequence_{0};
  // 非实时定时器最近一次取出的周期快照；诊断复用同一份，避免二次消费三缓冲。
  GoalFeedbackSnapshot latest_feedback_snapshot_{};
  // 接管状态：实时写、非实时读；不在回调中直接读取 RT 数组。
  TripleBuffer<TakeoverStateSnapshot> takeover_buffer_;
  uint64_t next_takeover_sequence_ = 1;
  // 只在实时线程/激活路径更新；非实时目标接收用它做快速拒绝。
  std::atomic<bool> takeover_stationary_verified_{false};
  // 反馈与诊断的发布限频。0 表示关闭周期性发布；final 快照不受限频影响。
  // 限频只作用于非实时发布，终态结果发送始终独立执行。
  double feedback_rate_hz_ = 50.0;
  double diagnostic_rate_hz_ = 50.0;
  std::chrono::steady_clock::time_point last_feedback_publish_{};
  std::chrono::steady_clock::time_point last_diagnostic_publish_{};
  uint64_t last_diagnostic_sequence_ = 0;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr diagnostic_status_publisher_;
  std::atomic<bool> active_{false};
  std::atomic<bool> goal_active_{false};
  std::mutex non_realtime_mutex_;
  rclcpp::TimerBase::SharedPtr completion_timer_;
};

}  // namespace moon_jtac_controller

#endif  // MOON_JTAC_CONTROLLER__MOON_JTAC_CONTROLLER_HPP_
