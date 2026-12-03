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

// 纯 JtacCore 测试：生命周期、输入管理、保持基准、接管快照与实例隔离。
// 不初始化 ROS，不创建 Node/Action/接口句柄。

#include <gtest/gtest.h>

#include <array>
#include <cstdlib>
#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "admittance_runtime_test_support.hpp"
#include "pure_core_goal_harness.hpp"
#include "moon_jtac_controller/admittance_runtime_adapter.hpp"
#include "moon_jtac_controller/jtac_core.hpp"
#include "moon_jtac_controller/types/cycle_interface.hpp"
#include "moon_jtac_controller/types/jtac_configuration.hpp"

namespace
{
std::atomic<size_t> g_core_allocations{0};
thread_local bool g_count_core_allocations = false;
}  // namespace

void * operator new(std::size_t size)
{
  if (g_count_core_allocations)
  {
    g_core_allocations.fetch_add(1, std::memory_order_relaxed);
  }
  if (void * pointer = std::malloc(size == 0 ? 1 : size))
  {
    return pointer;
  }
  throw std::bad_alloc();
}

void operator delete(void * pointer) noexcept
{
  std::free(pointer);
}

void operator delete(void * pointer, std::size_t) noexcept
{
  std::free(pointer);
}

void * operator new[](std::size_t size)
{
  if (g_count_core_allocations)
  {
    g_core_allocations.fetch_add(1, std::memory_order_relaxed);
  }
  if (void * pointer = std::malloc(size == 0 ? 1 : size))
  {
    return pointer;
  }
  throw std::bad_alloc();
}

void operator delete[](void * pointer) noexcept
{
  std::free(pointer);
}

void operator delete[](void * pointer, std::size_t) noexcept
{
  std::free(pointer);
}

void * operator new(std::size_t size, const std::nothrow_t &) noexcept
{
  if (g_count_core_allocations)
  {
    g_core_allocations.fetch_add(1, std::memory_order_relaxed);
  }
  return std::malloc(size == 0 ? 1 : size);
}

void operator delete(void * pointer, const std::nothrow_t &) noexcept
{
  std::free(pointer);
}

namespace moon_jtac_controller
{
namespace
{
using admittance_controller::StopReason;

class FakeAdmittanceInput : public AdmittanceInput
{
public:
  bool configure(size_t num_joints) override
  {
    ++configure_calls;
    configured_joints = num_joints;
    return configure_result;
  }

  void update_parameters() override
  {
    ++update_parameters_calls;
    ++version;
  }

  uint64_t parameter_version() const override { return version; }

  const std::string & ft_sensor_name() const override { return sensor_name_; }

  bool reset_for_hold(const std::vector<double> & hold_reference) override
  {
    ++reset_calls;
    last_hold = hold_reference;
    return reset_result;
  }

  StopReason prepare(
    const AdmittanceCycleInput & /*input*/, double /*dt*/,
    AdmittanceCandidateCommand & /*candidate*/) override
  {
    return StopReason::None;
  }

  bool commit_candidate() override { ++commit_calls; return true; }
  void discard_candidate() override {}

  const admittance_controller::FaultDetail & last_fault_detail() const override
  {
    return detail;
  }

  void last_wrench_sample(AdmittanceWrenchSample & sample) const override
  {
    sample = AdmittanceWrenchSample{};
  }

  void last_transform(AdmittanceTransformSample & sample) const override
  {
    sample = AdmittanceTransformSample{};
  }

  const std::string & raw_wrench_frame() const override
  {
    static const std::string frame = "ft_link";
    return frame;
  }

  const std::string & compensated_wrench_frame() const override
  {
    static const std::string frame = "base_link";
    return frame;
  }

  int configure_calls = 0;
  int update_parameters_calls = 0;
  int reset_calls = 0;
  int commit_calls = 0;
  size_t configured_joints = 0;
  uint64_t version = 7;
  bool configure_result = true;
  bool reset_result = true;
  std::vector<double> last_hold;
  std::string sensor_name_;
  admittance_controller::FaultDetail detail;
};

class TestCycleInputSource : public CycleInputSource
{
public:
  bool read_joint_feedback(JointFeedbackView & /*view*/) override { return false; }

  bool read_ft_metadata(FtMetadataView & view) override
  {
    view = FtMetadataView{};
    view.valid_present = true;
    view.age_present = true;
    view.sequence_present = true;
    view.valid = 1.0;
    view.age_seconds = 0.0;
    view.sequence = 7.0;
    view.values_finite = true;
    return true;
  }

  bool read_wrench(WrenchView & view) override
  {
    view = WrenchView{};
    view.raw = {10.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    view.raw_valid = true;
    return true;
  }

  bool read_transform(TransformView & /*view*/) override { return false; }
};

/// FT 元数据无效：用于验证候选准备失败时不写入不存在的正常候选。
class BadFtCycleInputSource final : public TestCycleInputSource
{
public:
  bool read_ft_metadata(FtMetadataView & view) override
  {
    view = FtMetadataView{};
    view.valid_present = true;
    view.age_present = true;
    view.sequence_present = true;
    view.valid = 0.0;  // 明确无效
    view.age_seconds = 0.0;
    view.sequence = 1.0;
    view.values_finite = true;
    return true;
  }
};

/// FT 序列号与宿主有限性标志可注入：验证转换前的范围检查。
class FtSequenceCycleInputSource final : public TestCycleInputSource
{
public:
  bool read_ft_metadata(FtMetadataView & view) override
  {
    TestCycleInputSource::read_ft_metadata(view);
    view.sequence = sequence;
    view.values_finite = values_finite;
    return true;
  }

  double sequence = 7.0;
  bool values_finite = true;
};

/// 原始六维力视图可注入：验证 raw_valid 与逐分量有限性检查。
class InjectWrenchCycleInputSource final : public TestCycleInputSource
{
public:
  bool read_wrench(WrenchView & view) override
  {
    TestCycleInputSource::read_wrench(view);
    view.raw = raw;
    view.raw_valid = raw_valid;
    return true;
  }

  std::array<double, 6> raw{10.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  bool raw_valid = true;
};

JtacConfiguration make_configuration(
  bool enable_admittance = false, bool configured_stop = false,
  size_t joint_count = 2, bool inject_admittance = true)
{
  JtacConfigurationInput input;
  for (size_t joint = 0; joint < joint_count; ++joint)
  {
    input.joints.push_back("joint_" + std::to_string(joint + 1));
  }
  input.command_interfaces = {"position"};
  input.state_interfaces = {"position"};
  input.action_name = "follow_joint_trajectory";
  input.enable_admittance = enable_admittance;
  input.admittance_parameters_external = inject_admittance;
  input.max_trajectory_points = 100;
  input.max_trajectory_duration = 60.0;
  input.start_position_tolerance = 0.1;
  input.start_velocity_tolerance = 0.1;
  input.goal_start_lateness_tolerance = 0.1;
  input.control_period_min = 0.0;
  input.control_period_max = 0.0;
  input.goal_completion_timeout = 1.0;
  input.stop_settle_duration = 0.1;
  input.stop_timeout = 1.0;
  if (enable_admittance && !inject_admittance)
  {
    // 纯内联导纳模式：配置本身携带完整数值/运动学字段。
    input.admittance_selected_axes = {true, true, true, true, true, true};
    input.admittance_mass = {1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
    input.admittance_damping_ratio = {0.7, 0.7, 0.7, 0.7, 0.7, 0.7};
    input.admittance_stiffness = {10.0, 10.0, 10.0, 10.0, 10.0, 10.0};
    input.kinematics_plugin_package = "kinematics_interface_kdl";
    input.kinematics_plugin_name = "kinematics_interface_kdl/KinematicsInterfaceKDL";
    input.kinematics_base_frame = "base_link";
    input.kinematics_tip_frame = "tool0";
    input.ft_frame = "ft_frame";
    input.control_frame = "base_link";
    input.world_frame = "world";
    input.cog_frame = "ft_frame";
    input.cog_position = {0.0, 0.0, 0.05};
    input.cog_force = 9.81;
  }
  if (configured_stop)
  {
    input.stop_deceleration.assign(joint_count, 1.0);
  }
  JtacConfiguration configuration;
  ConfigurationError error;
  EXPECT_TRUE(build_jtac_configuration(input, configuration, error))
    << error.field << ": " << error.reason;
  return configuration;
}

JointFeedbackSample make_sample(
  std::vector<double> positions, std::vector<double> velocities = {})
{
  JointFeedbackSample sample;
  sample.positions = std::move(positions);
  sample.positions_available = true;
  sample.positions_finite = true;
  sample.has_receive_time = true;
  sample.receive_time_ns = 10;
  sample.freshness = FreshnessEvidence::Unknown;
  if (!velocities.empty())
  {
    sample.velocities = std::move(velocities);
    sample.velocities_available = true;
    sample.velocities_finite = true;
    sample.freshness = FreshnessEvidence::Hardware;
  }
  return sample;
}

/// 真实导纳运行层 + 计数包装：候选准备前的输入校验测试共用。
struct RealAdmittanceCore
{
  RealAdmittanceCore()
  : adapter(
      jtac_test::make_admittance_parameters(), kinematics, "ft", "ft", "base")
  {
    auto counting =
      std::make_unique<jtac_test::CountingAdmittanceInput>(adapter);
    counter = counting.get();
    core.set_admittance_input(std::move(counting));
  }

  jtac_test::SimpleKinematics kinematics;
  AdmittanceRuntimeAdapter adapter;
  jtac_test::CountingAdmittanceInput * counter = nullptr;
  JtacCore core;
};

bool configure_running_admittance_core(RealAdmittanceCore & rig)
{
  if (!rig.core.configure(make_configuration(true, false, 6, true)).ok())
  {
    return false;
  }
  if (!rig.core.activate(make_sample(
        {0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
        {0.0, 0.0, 0.0, 0.0, 0.0, 0.0})).ok())
  {
    return false;
  }
  rig.core.reference_positions_.assign(6, 0.0);
  rig.core.reference_velocities_.assign(6, 0.0);
  rig.core.reference_accelerations_.assign(6, 0.0);
  rig.core.reference_acceleration_source_ =
    ReferenceAccelerationSource::Polynomial;
  rig.core.reference_acceleration_valid_ = true;
  return true;
}

GoalContext make_context(
  const JtacCore & core, std::vector<double> start_position,
  std::vector<double> start_velocity = {})
{
  GoalContext context;
  context.prepared_execution_state =
    static_cast<int32_t>(admittance_controller::ExecutionState::Hold);
  context.start_position = std::move(start_position);
  context.start_velocity = std::move(start_velocity);
  core.capture_parameter_versions(context);
  return context;
}


/// 同步命令出口：记录调用与最近一次命令位置。
class CountingCommandSink final : public CommandSink
{
public:
  WriteResult write(
    const admittance_controller::JointCommandView & command) noexcept override
  {
    ++calls;
    positions.assign(command.position.data, command.position.data + command.position.size);
    return result;
  }

  int calls = 0;
  WriteResult result;
  std::vector<double> positions;
};

/// 建立“已配置停止参数、命令历史就绪、状态机处于 Running”的核心，
/// 模拟一次正常执行中的周期。
void prepare_running_core(
  JtacCore & core, std::vector<double> history_position,
  std::vector<double> history_velocity = {})
{
  EXPECT_TRUE(core.configure(make_configuration(false, true)).ok());
  EXPECT_TRUE(core.activate(make_sample({0.0, 0.0})).ok());
  admittance_controller::establish_command_history_baseline(
    core.command_history_, history_position, core.joint_names_.size(), true);
  if (!history_velocity.empty())
  {
    core.command_history_.velocity = std::move(history_velocity);
    core.command_history_.velocity_valid = true;
  }
  core.command_baseline_ready_ = true;
  admittance_controller::TransitionConditions conditions;
  conditions.reference_synced = true;
  conditions.blocking_fault = false;
  core.state_machine_.handle(
    admittance_controller::ExecutionEvent::StartRequested, conditions);
  EXPECT_EQ(
    core.state_machine_.state(), admittance_controller::ExecutionState::Running);
}

/// 在核心账本中登记并启动一个活动目标，模拟实时侧的当前目标槽位。
size_t activate_ledger_goal(JtacCore & core, uint64_t goal_id = 1)
{
  GoalContext context;
  context.goal_id = goal_id;
  context.execution_generation = goal_id;
  context.trajectory_slot = goal_id;
  const size_t slot = core.goal_ledger_.admit(context);
  EXPECT_NE(slot, GoalLedger::kInvalidSlot);
  EXPECT_TRUE(core.goal_ledger_.start(slot));
  core.current_goal_slot_ = slot;
  core.goal_active_.store(true);
  return slot;
}

struct PendingGoalSetup
{
  size_t slot = GoalLedger::kInvalidSlot;
  PendingGoal request;
};

/// 登记一个待执行目标并发布纯请求快照；上下文保持 Pending。
PendingGoalSetup admit_pending_goal(
  JtacCore & core, uint64_t goal_id, uint64_t request_sequence,
  int64_t start_time_ns, std::vector<double> start_position,
  std::vector<double> start_velocity = {})
{
  GoalContext context;
  context.goal_id = goal_id;
  context.execution_generation = goal_id;
  context.trajectory_slot = goal_id;
  context.phase = GoalPhase::Pending;
  context.start_time_ns = start_time_ns;
  context.start_position = std::move(start_position);
  context.start_velocity = std::move(start_velocity);
  context.prepared_execution_state =
    static_cast<int32_t>(admittance_controller::ExecutionState::Hold);
  core.capture_parameter_versions(context);

  PendingGoalSetup setup;
  setup.slot = core.goal_ledger_.admit(context);
  EXPECT_NE(setup.slot, GoalLedger::kInvalidSlot);
  EXPECT_TRUE(core.goal_ledger_.publish_pending(setup.slot, request_sequence));
  setup.request = PendingGoal{setup.slot, goal_id, goal_id, request_sequence};
  return setup;
}

/// 在当前处于 Running 的核心上登记一个活动目标；调用方需自行准备相内容差。
struct RunningGoalSetup
{
  size_t slot = GoalLedger::kInvalidSlot;
  GoalContext * context = nullptr;
  PendingCancel cancel;
};

RunningGoalSetup start_running_goal(
  JtacCore & core, GoalPhase phase = GoalPhase::Executing)
{
  GoalContext context;
  context.goal_id = 21;
  context.execution_generation = 21;
  context.trajectory_slot = 5;
  context.phase = GoalPhase::Pending;
  context.prepared_execution_state =
    static_cast<int32_t>(admittance_controller::ExecutionState::Hold);
  core.capture_parameter_versions(context);

  RunningGoalSetup setup;
  setup.slot = core.goal_ledger_.admit(context);
  EXPECT_NE(setup.slot, GoalLedger::kInvalidSlot);
  EXPECT_TRUE(core.goal_ledger_.start(setup.slot));
  setup.context = core.goal_ledger_.context(setup.slot);
  EXPECT_NE(setup.context, nullptr);
  setup.context->phase = phase;
  core.current_goal_slot_ = setup.slot;
  core.current_trajectory_slot_ = context.trajectory_slot;
  core.goal_active_.store(true);
  setup.cancel = PendingCancel{setup.slot, 21, 21, 1};
  return setup;
}

/// 测试采样钩子：把参考缓冲写成给定值，绕过真实轨迹准备。
struct ConstantReferenceHookUser
{
  JtacCore * core = nullptr;
  double position = 0.0;
};

CycleSamplingHook constant_reference_hook(ConstantReferenceHookUser & user)
{
  return CycleSamplingHook{
    [](void * raw, const PreparedTrajectory &, double, size_t & segment,
      bool & at_trajectory_end) {
      auto * state = static_cast<ConstantReferenceHookUser *>(raw);
      std::fill(
        state->core->reference_positions_.begin(),
        state->core->reference_positions_.end(), state->position);
      std::fill(
        state->core->reference_velocities_.begin(),
        state->core->reference_velocities_.end(), 0.0);
      std::fill(
        state->core->reference_accelerations_.begin(),
        state->core->reference_accelerations_.end(), 0.0);
      state->core->reference_acceleration_valid_ = true;
      state->core->reference_acceleration_source_ =
        ReferenceAccelerationSource::Polynomial;
      segment = 0;
      at_trajectory_end = false;
      return true;
    },
    &user};
}

/// 脚本化命令出口：记录每次尝试的内容，按序返回接受/拒绝。
struct ScriptedWriteAttempts
{
  ScriptedWriteAttempts() = default;
  ScriptedWriteAttempts(
    JtacCore * target, std::vector<bool> scripted_outcomes,
    std::vector<admittance_controller::StopReason> reasons = {},
    int commit_failure_call = -1)
  : core(target), outcomes(std::move(scripted_outcomes)),
    rejection_reasons(std::move(reasons)),
    fail_commit_after_call(commit_failure_call)
  {
  }

  JtacCore * core = nullptr;
  std::vector<bool> outcomes;
  std::vector<admittance_controller::StopReason> rejection_reasons;
  // 在指定尝试成功后模拟内部提交失败（例如停止候选提交失败）。
  int fail_commit_after_call = -1;
  size_t calls = 0;
  std::vector<std::vector<double>> attempt_positions;
  std::vector<bool> accepted;

  static bool thunk(
    void * user, const std::vector<double> & positions,
    const std::vector<double> & velocities,
    const std::vector<double> & /*accelerations*/, double /*dt*/,
    bool /*require_normal_tracking*/, admittance_controller::FaultDetail & detail)
  {
    auto * self = static_cast<ScriptedWriteAttempts *>(user);
    const size_t call = self->calls++;
    self->attempt_positions.push_back(positions);
    const bool ok = call < self->outcomes.size() ? self->outcomes[call] : false;
    self->accepted.push_back(ok);
    if (!ok)
    {
      detail = admittance_controller::FaultDetail{};
      if (call < self->rejection_reasons.size())
      {
        detail.reason = self->rejection_reasons[call];
      }
      detail.status = admittance_controller::CheckStatus::ConstraintViolation;
      return false;
    }
    // 模拟成功写入的真实效果：正式历史与最后写入位置更新为本次命令。
    if (self->core != nullptr)
    {
      self->core->last_written_positions_ = positions;
      self->core->command_history_.position = positions;
      self->core->command_history_.velocity = velocities;
      self->core->command_history_.valid = true;
      self->core->command_history_.velocity_valid = true;
      self->core->last_commanded_.position = positions;
      self->core->last_commanded_.velocity = velocities;
    }
    if (static_cast<int>(call) == self->fail_commit_after_call && self->core != nullptr)
    {
      // 写入已被接受，但后续内部提交失败。
      self->core->stop_candidate_ready_ = false;
    }
    return true;
  }

  CycleWriteHook hook()
  {
    return CycleWriteHook{&ScriptedWriteAttempts::thunk, this};
  }
};

/// 记录结果快照回调的次数与参数。
struct SnapshotCaptureCounter
{
  int calls = 0;
  bool final = false;
  bool candidate_valid = false;
  bool candidate_committed = false;
  DiagnosticEventKind kind = DiagnosticEventKind::None;

  static void thunk(void * user, GoalFeedbackSnapshot & snapshot)
  {
    auto * self = static_cast<SnapshotCaptureCounter *>(user);
    ++self->calls;
    self->final = snapshot.final;
    self->candidate_valid = snapshot.admittance_candidate_valid;
    self->candidate_committed = snapshot.admittance_candidate_committed;
    self->kind = static_cast<DiagnosticEventKind>(snapshot.event_kind);
  }

  CycleResultHook hook()
  {
    return CycleResultHook{&SnapshotCaptureCounter::thunk, this};
  }
};

void enable_position_tolerances(
  JtacCore & core, GoalContext & context, double position, double following)
{  context.tolerances.path.resize(core.joint_names_.size());
  context.tolerances.following.resize(core.joint_names_.size());
  for (size_t joint = 0; joint < core.joint_names_.size(); ++joint)
  {
    context.tolerances.path[joint].position.enabled = true;
    context.tolerances.path[joint].position.value = position;
    context.tolerances.path[joint].position.source = ToleranceSource::Action;
    context.tolerances.following[joint].position.enabled = true;
    context.tolerances.following[joint].position.value = following;
    context.tolerances.following[joint].position.source = ToleranceSource::Action;
  }
}

TEST(JtacCoreLifecycleTest, configure_activate_hold_deactivate_cleanup)
{
  JtacCore core;
  const auto configured = core.configure(make_configuration());
  ASSERT_TRUE(configured.ok()) << configured.detail;
  EXPECT_TRUE(core.configured());
  EXPECT_FALSE(core.active());
  EXPECT_EQ(core.joint_names_.size(), 2u);
  EXPECT_EQ(core.feedback_.size(), 2u);
  EXPECT_EQ(core.command_history_.position.size(), 2u);

  const auto activated = core.activate(make_sample({0.1, 0.2}));
  ASSERT_TRUE(activated.ok()) << activated.detail;
  EXPECT_TRUE(core.active());
  EXPECT_EQ(
    core.state_machine_.state(),
    admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(core.hold_positions_, (std::vector<double>{0.1, 0.2}));

  TakeoverStateSnapshot takeover;
  ASSERT_TRUE(core.read_takeover_state(takeover));
  EXPECT_EQ(takeover.joint_count, 2u);
  EXPECT_TRUE(takeover.position_valid);
  // 没有硬件速度来源：不能把未知速度发布为有效零值。
  EXPECT_FALSE(takeover.velocity_valid);
  EXPECT_EQ(core.velocity_source_, VelocitySource::Unavailable);

  EXPECT_TRUE(core.deactivate().ok());
  EXPECT_TRUE(core.configured());
  EXPECT_FALSE(core.active());
  EXPECT_TRUE(core.deactivate().ok());  // 重复停用仍成功
  EXPECT_FALSE(core.goal_ledger_.has_active_goal());

  EXPECT_TRUE(core.cleanup().ok());
  EXPECT_FALSE(core.configured());
  EXPECT_TRUE(core.joint_names_.empty());
  EXPECT_TRUE(core.cleanup().ok());
}

TEST(JtacCoreLifecycleTest, failures_do_not_leave_half_valid_state)
{
  JtacCore core;
  JtacConfiguration configuration = make_configuration();
  configuration.stop.deceleration = {1.0};  // 关节数不匹配
  const auto failed = core.configure(configuration);
  EXPECT_FALSE(failed.ok());
  EXPECT_FALSE(core.configured());
  EXPECT_FALSE(core.activate(make_sample({0.0, 0.0})).ok());

  ASSERT_TRUE(core.configure(make_configuration()).ok());
  EXPECT_FALSE(core.activate(make_sample({0.0})).ok());
  EXPECT_TRUE(core.configured());
  EXPECT_FALSE(core.active());

  ASSERT_TRUE(core.activate(make_sample({0.0, 0.0})).ok());
  EXPECT_FALSE(core.activate(make_sample({0.0, 0.0})).ok());
  EXPECT_TRUE(core.active());
  EXPECT_FALSE(core.configure(make_configuration()).ok());
}

TEST(JtacCoreInputTest, hardware_velocity_prefers_over_difference)
{
  JtacCore core;
  ASSERT_TRUE(core.configure(make_configuration()).ok());
  ASSERT_TRUE(
    core.activate(make_sample({0.0, 0.0}, {0.01, -0.01})).ok());
  EXPECT_EQ(core.velocity_source_, VelocitySource::Hardware);
  EXPECT_TRUE(core.ingest_joint_feedback(
    make_sample({0.0, 0.0}, {0.01, -0.01}), 0.1));
  EXPECT_EQ(core.velocity_source_, VelocitySource::Hardware);
  EXPECT_EQ(core.actual_velocities_, (std::vector<double>{0.01, -0.01}));
}

TEST(JtacCoreInputTest, difference_requires_previous_sample)
{
  JtacCore core;
  ASSERT_TRUE(core.configure(make_configuration()).ok());
  ASSERT_TRUE(core.activate(make_sample({0.0, 0.0})).ok());
  EXPECT_EQ(core.velocity_source_, VelocitySource::Unavailable);

  ASSERT_TRUE(core.ingest_joint_feedback(make_sample({0.0, 0.0}), 0.1));
  EXPECT_EQ(core.velocity_source_, VelocitySource::Unavailable);
  ASSERT_TRUE(core.ingest_joint_feedback(make_sample({0.02, -0.01}), 0.1));
  EXPECT_EQ(core.velocity_source_, VelocitySource::Difference);
  ASSERT_EQ(core.actual_velocities_.size(), 2u);
  EXPECT_DOUBLE_EQ(core.actual_velocities_[0], 0.2);
  EXPECT_DOUBLE_EQ(core.actual_velocities_[1], -0.1);

  // 非有限位置不能推进速度历史，也不能覆盖已接受反馈。
  JointFeedbackSample bad = make_sample({0.0, 0.0});
  bad.positions[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(core.ingest_joint_feedback(bad, 0.1));
  EXPECT_EQ(core.feedback_, (std::vector<double>{0.02, -0.01}));
}

TEST(JtacCoreInputTest, takeover_snapshot_and_hold_baseline)
{
  JtacCore core;
  ASSERT_TRUE(core.configure(make_configuration()).ok());
  ASSERT_TRUE(
    core.activate(make_sample({0.0, 0.0}, {0.01, -0.01})).ok());
  core.publish_takeover_state();
  EXPECT_TRUE(core.takeover_state_stationary());

  TrajectoryStartState start;
  StartStateCheck check;
  ASSERT_TRUE(core.make_start_state(start, check));
  EXPECT_EQ(check.rejection, StartStateRejection::None);
  EXPECT_EQ(start.position, (std::vector<double>{0.0, 0.0}));
  ASSERT_EQ(start.velocity.size(), 2u);
  EXPECT_DOUBLE_EQ(start.velocity[0], 0.01);

  core.last_written_positions_ = {0.3, 0.4};
  EXPECT_TRUE(core.establish_hold_baseline());
  EXPECT_EQ(core.hold_positions_, (std::vector<double>{0.3, 0.4}));

  ASSERT_TRUE(core.ingest_joint_feedback(
    make_sample({0.6, 0.4}, {0.0, 0.0}), 0.1));
  core.publish_takeover_state();
  EXPECT_FALSE(core.make_start_state(start, check));
  EXPECT_EQ(check.rejection, StartStateRejection::PositionOffset);
}

TEST(JtacCoreInputTest, start_snapshot_checks_versions_and_motion)
{
  JtacCore core;
  ASSERT_TRUE(core.configure(make_configuration()).ok());
  ASSERT_TRUE(
    core.activate(make_sample({0.0, 0.0}, {0.0, 0.0})).ok());
  EXPECT_TRUE(core.ingest_joint_feedback(
    make_sample({0.0, 0.0}, {0.0, 0.0}), 0.1));

  GoalContext context = make_context(core, {0.0, 0.0}, {0.0, 0.0});
  EXPECT_EQ(core.start_snapshot_matches(context), StopReason::None);

  GoalContext version_mismatch = context;
  version_mismatch.admittance_parameter_version += 1;
  EXPECT_EQ(
    core.start_snapshot_matches(version_mismatch),
    StopReason::ParameterChanged);

  GoalContext bad_position = context;
  bad_position.start_position = {0.5, 0.0};
  EXPECT_EQ(
    core.start_snapshot_matches(bad_position), StopReason::StartRejected);

  GoalContext bad_state = context;
  bad_state.prepared_execution_state =
    static_cast<int32_t>(admittance_controller::ExecutionState::Running);
  EXPECT_EQ(
    core.start_snapshot_matches(bad_state),
    StopReason::ExecutionNotReady);
}

TEST(JtacCoreInputTest, ft_freshness_requires_hardware_evidence)
{
  JtacCore core;
  ASSERT_TRUE(core.configure(make_configuration()).ok());

  FtFreshnessEvidence sample;
  sample.valid_present = true;
  sample.age_present = true;
  sample.sequence_present = true;
  sample.values_finite = true;
  sample.valid = 1.0;
  sample.age = 0.1;
  sample.sequence = 5.0;
  sample.freshness = FreshnessEvidence::Hardware;
  admittance_controller::FaultDetail detail;
  EXPECT_TRUE(core.ingest_ft_freshness(sample, detail));
  EXPECT_TRUE(core.ft_freshness_valid_);
  EXPECT_TRUE(core.ft_freshness_fresh_);

  FtFreshnessEvidence missing = sample;
  missing.sequence_present = false;
  missing.freshness = FreshnessEvidence::Unknown;
  EXPECT_FALSE(core.ingest_ft_freshness(missing, detail));
  EXPECT_EQ(detail.reason, StopReason::FtInputInvalid);

  FtFreshnessEvidence invalid = sample;
  invalid.valid = 0.0;
  EXPECT_FALSE(core.ingest_ft_freshness(invalid, detail));
  EXPECT_DOUBLE_EQ(detail.limit, 1.0);

  FtFreshnessEvidence unknown_age = sample;
  unknown_age.age = -1.0;
  EXPECT_FALSE(core.ingest_ft_freshness(unknown_age, detail));

  FtFreshnessEvidence stale = sample;
  stale.age = core.ft_freshness_max_age_ + 0.1;
  EXPECT_FALSE(core.ingest_ft_freshness(stale, detail));

  FtFreshnessEvidence unknown_sequence = sample;
  unknown_sequence.sequence = -1.0;
  EXPECT_FALSE(core.ingest_ft_freshness(unknown_sequence, detail));

  FtFreshnessEvidence non_finite = sample;
  non_finite.values_finite = false;
  EXPECT_FALSE(core.ingest_ft_freshness(non_finite, detail));
}

TEST(JtacCoreInputTest, ft_freshness_checks_actual_values_not_only_host_flag)
{
  JtacCore core;
  ASSERT_TRUE(core.configure(make_configuration()).ok());

  FtFreshnessEvidence good;
  good.valid_present = true;
  good.age_present = true;
  good.sequence_present = true;
  good.values_finite = true;
  good.valid = 1.0;
  good.age = 0.1;
  good.sequence = 5.0;
  good.freshness = FreshnessEvidence::Hardware;

  const auto expect_rejected = [&core](const FtFreshnessEvidence & sample) {
      admittance_controller::FaultDetail detail;
      EXPECT_FALSE(core.ingest_ft_freshness(sample, detail));
      EXPECT_EQ(detail.reason, StopReason::FtInputInvalid);
      EXPECT_FALSE(core.ft_freshness_valid_);
    };

  const double non_finite_values[] = {
    std::numeric_limits<double>::quiet_NaN(),
    std::numeric_limits<double>::infinity(),
    -std::numeric_limits<double>::infinity(),
  };
  for (const double value : non_finite_values)
  {
    // 宿主标志为 true 时，核心仍必须检查实际数值。
    FtFreshnessEvidence sample = good;
    sample.valid = value;
    EXPECT_TRUE(sample.values_finite);
    expect_rejected(sample);

    sample = good;
    sample.age = value;
    expect_rejected(sample);

    sample = good;
    sample.sequence = value;
    expect_rejected(sample);
  }

  // 数值合法但宿主明确声明无效时继续拒绝。
  FtFreshnessEvidence flag_false = good;
  flag_false.values_finite = false;
  expect_rejected(flag_false);

  // 原有年龄边界语义：0 与最大年龄接受，严格大于拒绝。
  admittance_controller::FaultDetail detail;
  FtFreshnessEvidence zero_age = good;
  zero_age.age = 0.0;
  EXPECT_TRUE(core.ingest_ft_freshness(zero_age, detail));
  EXPECT_TRUE(core.ft_freshness_valid_);

  FtFreshnessEvidence at_limit = good;
  at_limit.age = core.ft_freshness_max_age_;
  EXPECT_TRUE(core.ingest_ft_freshness(at_limit, detail));
  EXPECT_TRUE(core.ft_freshness_valid_);

  FtFreshnessEvidence past_limit = good;
  past_limit.age = std::nextafter(
    core.ft_freshness_max_age_, std::numeric_limits<double>::infinity());
  EXPECT_FALSE(core.ingest_ft_freshness(past_limit, detail));
  EXPECT_FALSE(core.ft_freshness_valid_);
}

TEST(JtacCoreStopTest, parameter_update_is_atomic_on_failure)
{
  JtacCore core;
  ASSERT_TRUE(core.configure(make_configuration(false, true)).ok());
  EXPECT_TRUE(core.stop_configured_);
  EXPECT_EQ(core.stop_deceleration_, (std::vector<double>{1.0, 1.0}));

  StopParameterInput valid;
  valid.deceleration = {2.0, 3.0};
  valid.stopped_velocity_tolerance = {0.001, 0.001};
  valid.position_tolerance = {0.001, 0.001};
  valid.following_error = {0.1, 0.1};
  valid.position_margin = {0.0, 0.0};
  valid.settle_duration = 0.1;
  valid.timeout = 1.0;
  ASSERT_TRUE(core.apply_stop_parameters(valid));
  EXPECT_EQ(core.stop_deceleration_, (std::vector<double>{2.0, 3.0}));

  StopParameterInput invalid = valid;
  invalid.deceleration = {0.0, 3.0};
  EXPECT_FALSE(core.apply_stop_parameters(invalid));
  EXPECT_EQ(core.stop_deceleration_, (std::vector<double>{2.0, 3.0}));

  StopParameterInput wrong_size = valid;
  wrong_size.position_margin = {0.0};
  EXPECT_FALSE(core.apply_stop_parameters(wrong_size));
  EXPECT_EQ(core.stop_deceleration_, (std::vector<double>{2.0, 3.0}));
}

TEST(JtacCoreStopTest, capability_requires_written_history_and_generator)
{
  JtacCore core;
  ASSERT_TRUE(core.configure(make_configuration(false, true)).ok());

  // 配置完成但尚未建立命令基准：不能从反馈或保持点伪造停止初值。
  admittance_controller::FaultDetail detail;
  EXPECT_FALSE(core.stop_capability_available(detail));
  EXPECT_EQ(detail.reason, StopReason::StopNotAvailable);
  EXPECT_EQ(detail.status, admittance_controller::CheckStatus::NotReady);

  ASSERT_TRUE(core.activate(make_sample({0.0, 0.0})).ok());
  EXPECT_TRUE(core.stop_capability_available(detail));

  // 命令历史的速度差分基准失效（例如写入失败后被显式作废）：不能停止。
  core.command_history_.velocity_valid = false;
  EXPECT_FALSE(core.stop_capability_available(detail));
  EXPECT_EQ(detail.reason, StopReason::StopNotAvailable);
  EXPECT_EQ(detail.status, admittance_controller::CheckStatus::NotReady);
  core.command_history_.velocity_valid = true;

  // 生成器未按当前关节数配置：即使历史可用也不能生成停止曲线。
  core.stop_generator_ = admittance_controller::StopGenerator{};
  EXPECT_FALSE(core.stop_capability_available(detail));
  EXPECT_EQ(detail.reason, StopReason::StopNotAvailable);
  EXPECT_EQ(detail.status, admittance_controller::CheckStatus::NotReady);

  // 配置失败只报告原因，不得改动状态机或停止运行状态。
  EXPECT_EQ(
    core.state_machine_.state(), admittance_controller::ExecutionState::Hold);
  EXPECT_FALSE(core.stop_runtime_.active);
}

TEST(JtacCoreStopTest, start_stop_freezes_first_task_reason)
{
  JtacCore core;
  prepare_running_core(core, {0.1, 0.2}, {0.3, -0.2});

  admittance_controller::FaultDetail failure;
  ASSERT_TRUE(core.start_controlled_stop(
    GoalOutcome::Cancelled, StopReason::Cancel, nullptr, failure));
  EXPECT_EQ(
    core.state_machine_.state(), admittance_controller::ExecutionState::Stopping);
  EXPECT_EQ(
    core.state_machine_.phase(), admittance_controller::StopPhase::Requested);
  ASSERT_TRUE(core.stop_runtime_.active);
  EXPECT_EQ(core.stop_runtime_.stop_id, 1u);
  EXPECT_EQ(core.stop_runtime_.outcome, GoalOutcome::Cancelled);
  EXPECT_EQ(core.stop_runtime_.task_reason, StopReason::Cancel);

  // 第二次请求（参数变化/超限等）不能重置正在进行的停止，更不能覆盖首次原因。
  EXPECT_FALSE(core.start_controlled_stop(
    GoalOutcome::Aborted, StopReason::ParameterChanged, nullptr, failure));
  EXPECT_EQ(failure.reason, StopReason::ExecutionNotReady);
  EXPECT_EQ(failure.status, admittance_controller::CheckStatus::NotReady);
  EXPECT_EQ(core.stop_runtime_.stop_id, 1u);
  EXPECT_EQ(core.stop_runtime_.outcome, GoalOutcome::Cancelled);
  EXPECT_EQ(core.stop_runtime_.task_reason, StopReason::Cancel);
  EXPECT_EQ(
    core.state_machine_.state(), admittance_controller::ExecutionState::Stopping);
}

TEST(JtacCoreStopTest, start_without_capability_keeps_fault_semantics)
{
  JtacCore core;
  prepare_running_core(core, {0.1, 0.2}, {0.3, -0.2});
  // 历史速度失效：停止生成无法确定初速度。
  core.command_history_.velocity_valid = false;

  admittance_controller::FaultDetail failure;
  EXPECT_FALSE(core.start_controlled_stop(
    GoalOutcome::Cancelled, StopReason::Cancel, nullptr, failure));
  EXPECT_EQ(failure.reason, StopReason::StopNotAvailable);
  EXPECT_EQ(failure.status, admittance_controller::CheckStatus::NotReady);
  EXPECT_EQ(core.state_machine_.state(), admittance_controller::ExecutionState::Fault);
  EXPECT_EQ(core.state_machine_.phase(), admittance_controller::StopPhase::Failed);
  EXPECT_FALSE(core.stop_runtime_.active);
}

TEST(JtacCoreStopTest, stop_profile_starts_from_last_written_history)
{
  JtacCore core;
  prepare_running_core(core, {0.1, 0.2}, {0.3, -0.2});
  admittance_controller::FaultDetail detail;
  ASSERT_TRUE(core.start_controlled_stop(
    GoalOutcome::Cancelled, StopReason::Cancel, nullptr, detail));
  ASSERT_TRUE(core.start_stop_profile(detail));

  EXPECT_EQ(core.stop_state_.stop_id, core.stop_runtime_.stop_id);
  EXPECT_TRUE(core.stop_state_.active);
  // 非零初速度：曲线尚未完成，终点要等最后一条停止命令写入后才锁存。
  EXPECT_FALSE(core.stop_state_.complete);
  EXPECT_FALSE(core.stop_runtime_.command_complete);
  EXPECT_FALSE(core.stop_runtime_.endpoint_valid);
  // 停止目标由最后写入的位置/速度与减速度决定：0.1 + 0.3²/2、0.2 - 0.2²/2。
  ASSERT_EQ(core.stop_generator_.target().size(), 2u);
  EXPECT_NEAR(core.stop_generator_.target()[0], 0.145, 1e-12);
  EXPECT_NEAR(core.stop_generator_.target()[1], 0.18, 1e-12);
}

TEST(JtacCoreStopTest, zero_velocity_profile_completes_at_history_position)
{
  JtacCore core;
  prepare_running_core(core, {0.4, -0.3});
  admittance_controller::FaultDetail detail;
  ASSERT_TRUE(core.start_controlled_stop(
    GoalOutcome::Cancelled, StopReason::Cancel, nullptr, detail));
  ASSERT_TRUE(core.start_stop_profile(detail));

  // 初始速度为零：停止曲线已在起点完成，终点就是最后一条已写命令。
  EXPECT_TRUE(core.stop_state_.complete);
  EXPECT_TRUE(core.stop_runtime_.command_complete);
  EXPECT_TRUE(core.stop_runtime_.endpoint_valid);
  EXPECT_EQ(core.stop_endpoint_position_, (std::vector<double>{0.4, -0.3}));
}

TEST(JtacCoreStopTest, stop_candidate_is_continuous_from_history)
{
  JtacCore core;
  prepare_running_core(core, {0.1, 0.2}, {0.3, -0.2});
  admittance_controller::FaultDetail detail;
  ASSERT_TRUE(core.start_controlled_stop(
    GoalOutcome::Cancelled, StopReason::Cancel, nullptr, detail));
  ASSERT_TRUE(core.prepare_stop_candidate(0.01, detail));

  // 第一次停止候选：v_next = v - b*dt（b=1），q_next = q + v_next*dt。
  // 位置/速度都从最后写入的历史连续衰减，不得回跳。
  EXPECT_NEAR(core.stop_velocities_[0], 0.29, 1e-12);
  EXPECT_NEAR(core.stop_velocities_[1], -0.19, 1e-12);
  EXPECT_NEAR(core.stop_positions_[0], 0.1 + 0.29 * 0.01, 1e-12);
  EXPECT_NEAR(core.stop_positions_[1], 0.2 - 0.19 * 0.01, 1e-12);
  EXPECT_NEAR(core.stop_accelerations_[0], -1.0, 1e-12);
  EXPECT_NEAR(core.stop_accelerations_[1], 1.0, 1e-12);
  EXPECT_LT(core.stop_positions_[0], 0.1 + 0.3 * 0.01);
  EXPECT_TRUE(core.stop_candidate_ready_);
  EXPECT_FALSE(core.stop_candidate_complete_);
  // 生成候选不等于提交：正式停止状态仍停在起点。
  EXPECT_DOUBLE_EQ(core.stop_state_.elapsed_time, 0.0);
  EXPECT_FALSE(core.stop_state_.complete);
}

TEST(JtacCoreStopTest, repeated_stop_candidates_do_not_advance_formal_state)
{
  JtacCore core;
  prepare_running_core(core, {0.1, 0.2}, {0.3, -0.2});
  admittance_controller::FaultDetail detail;
  ASSERT_TRUE(core.start_controlled_stop(
    GoalOutcome::Cancelled, StopReason::Cancel, nullptr, detail));
  ASSERT_TRUE(core.prepare_stop_candidate(0.01, detail));
  const std::vector<double> first_positions = core.stop_positions_;
  const std::vector<double> first_velocities = core.stop_velocities_;
  const admittance_controller::StopState first_formal_state = core.stop_state_;

  // 未提交时再次生成：候选可重复计算，但正式停止状态不得前进。
  ASSERT_TRUE(core.prepare_stop_candidate(0.01, detail));
  EXPECT_EQ(core.stop_positions_, first_positions);
  EXPECT_EQ(core.stop_velocities_, first_velocities);
  EXPECT_EQ(core.stop_state_.elapsed_time, first_formal_state.elapsed_time);
  EXPECT_EQ(core.stop_state_.complete, first_formal_state.complete);

  // 即使阶段被外部推进到 Generated，候选生成仍只读正式状态、不写回。
  admittance_controller::TransitionConditions conditions;
  conditions.stop_capable = true;
  conditions.reference_synced = true;
  conditions.blocking_fault = false;
  core.state_machine_.handle(
    admittance_controller::ExecutionEvent::StopCommandReady, conditions);
  ASSERT_EQ(
    core.state_machine_.phase(), admittance_controller::StopPhase::Generated);
  ASSERT_TRUE(core.prepare_stop_candidate(0.01, detail));
  EXPECT_EQ(core.stop_positions_, first_positions);
  EXPECT_DOUBLE_EQ(core.stop_state_.elapsed_time, 0.0);
}

TEST(JtacCoreStopTest, stop_candidate_failures_keep_original_reason_mapping)
{
  {
    JtacCore core;
    prepare_running_core(core, {0.1, 0.2}, {0.3, -0.2});
    admittance_controller::FaultDetail detail;
    ASSERT_TRUE(core.start_controlled_stop(
      GoalOutcome::Cancelled, StopReason::Cancel, nullptr, detail));
    core.stop_positions_.clear();  // 候选输出缓冲失效
    EXPECT_FALSE(core.prepare_stop_candidate(0.01, detail));
    EXPECT_EQ(detail.reason, StopReason::StopNotAvailable);
    EXPECT_EQ(detail.status, admittance_controller::CheckStatus::NotReady);
    EXPECT_FALSE(core.stop_candidate_ready_);
    EXPECT_FALSE(core.stop_candidate_complete_);
  }
  {
    JtacCore core;
    prepare_running_core(core, {0.1, 0.2}, {0.3, -0.2});
    admittance_controller::FaultDetail detail;
    ASSERT_TRUE(core.start_controlled_stop(
      GoalOutcome::Cancelled, StopReason::Cancel, nullptr, detail));
    core.stop_lower_[0] = 1.0;  // 停止目标超出位置边界
    EXPECT_FALSE(core.prepare_stop_candidate(0.01, detail));
    EXPECT_EQ(detail.reason, StopReason::BrakeInfeasible);
    EXPECT_EQ(
      detail.status, admittance_controller::CheckStatus::ConstraintViolation);
    EXPECT_EQ(
      detail.constraint, admittance_controller::ConstraintType::CommandPosition);
    EXPECT_FALSE(core.stop_candidate_ready_);
  }
  {
    JtacCore core;
    prepare_running_core(core, {0.1, 0.2}, {0.3, -0.2});
    admittance_controller::FaultDetail detail;
    ASSERT_TRUE(core.start_controlled_stop(
      GoalOutcome::Cancelled, StopReason::Cancel, nullptr, detail));
    EXPECT_FALSE(core.prepare_stop_candidate(0.0, detail));
    EXPECT_EQ(detail.reason, StopReason::NumericalFailure);
    EXPECT_EQ(detail.status, admittance_controller::CheckStatus::InputError);
    EXPECT_FALSE(core.stop_candidate_ready_);
  }
}

TEST(JtacCoreStopTest, commit_requires_generated_candidate)
{
  JtacCore core;
  prepare_running_core(core, {0.4, -0.3});
  admittance_controller::FaultDetail detail;
  ASSERT_TRUE(core.start_controlled_stop(
    GoalOutcome::Cancelled, StopReason::Cancel, nullptr, detail));

  // 没有生成候选（或写入失败未调用 commit）：正式停止状态不推进。
  EXPECT_FALSE(core.commit_stop_candidate());
  EXPECT_DOUBLE_EQ(core.stop_state_.elapsed_time, 0.0);
  EXPECT_FALSE(core.stop_runtime_.command_complete);
}

TEST(JtacCoreStopTest, commit_advances_state_only_after_written_candidate)
{
  JtacCore core;
  prepare_running_core(core, {0.1, 0.2}, {0.3, -0.2});
  admittance_controller::FaultDetail detail;
  ASSERT_TRUE(core.start_controlled_stop(
    GoalOutcome::Cancelled, StopReason::Cancel, nullptr, detail));

  // 逐周期“生成 → 写入 → 提交”。模型写成功后同步最后写入位置。
  admittance_controller::TransitionConditions conditions;
  conditions.stop_capable = true;
  conditions.reference_synced = true;
  conditions.blocking_fault = false;
  bool committed_any = false;
  for (size_t cycle = 0; cycle < 40 && !core.stop_runtime_.command_complete; ++cycle)
  {
    const admittance_controller::StopState before = core.stop_state_;
    ASSERT_TRUE(core.prepare_stop_candidate(0.01, detail));
    // 未提交前正式状态不变。
    EXPECT_EQ(core.stop_state_.elapsed_time, before.elapsed_time);
    // 模拟命令出口接受：正式命令历史与最后写入位置都更新为停止候选，
    // 下一周期停止生成必须从这个新历史继续衰减。
    core.command_history_.position = core.stop_positions_;
    core.command_history_.velocity = core.stop_velocities_;
    core.last_written_positions_ = core.stop_positions_;
    ASSERT_TRUE(core.commit_stop_candidate());
    committed_any = true;
    // 提交后正式状态等于候选状态，只前进一个周期。
    EXPECT_NEAR(core.stop_state_.elapsed_time, before.elapsed_time + 0.01, 1e-12);
    EXPECT_FALSE(core.stop_candidate_ready_);
    core.state_machine_.handle(
      admittance_controller::ExecutionEvent::StopCommandReady, conditions);
  }
  EXPECT_TRUE(committed_any);
  // 曲线最后一条命令提交后才锁存终点并进入反馈确认。
  EXPECT_TRUE(core.stop_runtime_.command_complete);
  EXPECT_TRUE(core.stop_runtime_.endpoint_valid);
  EXPECT_EQ(core.stop_endpoint_position_, core.last_written_positions_);
  EXPECT_EQ(core.stop_runtime_.confirm_count, 0u);
  EXPECT_DOUBLE_EQ(core.stop_runtime_.settle_elapsed, 0.0);
}

TEST(JtacCoreStopTest, feedback_confirmation_requires_continuous_window)
{
  JtacCore core;
  prepare_running_core(core, {0.4, -0.3});
  admittance_controller::FaultDetail detail;
  ASSERT_TRUE(core.start_controlled_stop(
    GoalOutcome::Cancelled, StopReason::Cancel, nullptr, detail));
  // 零初速度：计划在起点完成；首个停止命令写入后提交，终点即最后已写命令。
  ASSERT_TRUE(core.prepare_stop_candidate(0.01, detail));
  core.last_written_positions_ = {0.4, -0.3};
  ASSERT_TRUE(core.commit_stop_candidate());
  core.feedback_ = {0.4, -0.3};
  core.actual_velocities_ = {0.0, 0.0};
  core.velocity_source_ = VelocitySource::Hardware;
  ASSERT_DOUBLE_EQ(core.stop_settle_duration_, 0.1);

  EXPECT_FALSE(core.confirm_stop_feedback(0.06, detail));
  EXPECT_EQ(core.stop_runtime_.confirm_count, 1u);
  EXPECT_NEAR(core.stop_runtime_.settle_elapsed, 0.06, 1e-12);
  EXPECT_FALSE(core.confirm_stop_feedback(0.03, detail));
  EXPECT_EQ(core.stop_runtime_.confirm_count, 2u);
  EXPECT_NEAR(core.stop_runtime_.settle_elapsed, 0.09, 1e-12);

  // 曲线已结束但反馈仍在运动：不确认，窗口重新计时。
  core.actual_velocities_[0] = 0.01;
  EXPECT_FALSE(core.confirm_stop_feedback(0.01, detail));
  EXPECT_EQ(detail.reason, StopReason::StopConfirmationTimeout);
  EXPECT_EQ(detail.status, admittance_controller::CheckStatus::NotReady);
  EXPECT_EQ(detail.joint, 0);
  EXPECT_DOUBLE_EQ(detail.value, 0.01);
  EXPECT_DOUBLE_EQ(detail.limit, 1e-3);
  EXPECT_EQ(core.stop_runtime_.confirm_count, 0u);
  EXPECT_DOUBLE_EQ(core.stop_runtime_.settle_elapsed, 0.0);
  EXPECT_EQ(core.stop_runtime_.settle_reset_count, 1u);
  EXPECT_FALSE(core.stop_runtime_.confirmed);

  // 恢复静止后必须重新累计完整窗口，不能在旧进度上确认。
  core.actual_velocities_[0] = 0.0;
  EXPECT_FALSE(core.confirm_stop_feedback(0.05, detail));
  EXPECT_NEAR(core.stop_runtime_.settle_elapsed, 0.05, 1e-12);
  EXPECT_TRUE(core.confirm_stop_feedback(0.05, detail));
  EXPECT_NEAR(core.stop_runtime_.settle_elapsed, 0.1, 1e-12);
  EXPECT_TRUE(core.stop_runtime_.confirmed);
  EXPECT_EQ(detail.reason, StopReason::None);
}

TEST(JtacCoreStopTest, confirmation_never_substitutes_unavailable_velocity)
{
  JtacCore core;
  prepare_running_core(core, {0.4, -0.3});
  admittance_controller::FaultDetail detail;
  ASSERT_TRUE(core.start_controlled_stop(
    GoalOutcome::Cancelled, StopReason::Cancel, nullptr, detail));
  ASSERT_TRUE(core.prepare_stop_candidate(0.01, detail));
  core.last_written_positions_ = {0.4, -0.3};
  ASSERT_TRUE(core.commit_stop_candidate());
  core.feedback_ = {0.4, -0.3};
  core.actual_velocities_ = {0.0, 0.0};
  core.velocity_source_ = VelocitySource::Unavailable;

  // 速度来源不可用：不能用零速度冒充“已停止”。
  EXPECT_FALSE(core.confirm_stop_feedback(0.05, detail));
  EXPECT_EQ(detail.reason, StopReason::InvalidInput);
  EXPECT_EQ(detail.status, admittance_controller::CheckStatus::InputError);
  EXPECT_EQ(core.stop_runtime_.confirm_count, 0u);
  EXPECT_FALSE(core.stop_runtime_.feedback_settled);
  EXPECT_FALSE(core.stop_runtime_.confirmed);

  // 非有限反馈同样按输入错误处理，并记录关节。
  core.velocity_source_ = VelocitySource::Hardware;
  core.feedback_[1] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(core.confirm_stop_feedback(0.05, detail));
  EXPECT_EQ(detail.reason, StopReason::InvalidInput);
  EXPECT_EQ(detail.status, admittance_controller::CheckStatus::InputError);
  EXPECT_EQ(detail.joint, 1);
  EXPECT_FALSE(core.stop_runtime_.confirmed);
}

TEST(JtacCoreStopTest, following_error_keeps_original_reason_and_limit)
{
  JtacCore core;
  prepare_running_core(core, {0.4, -0.3});
  admittance_controller::FaultDetail detail;
  ASSERT_TRUE(core.start_controlled_stop(
    GoalOutcome::Cancelled, StopReason::Cancel, nullptr, detail));
  ASSERT_TRUE(core.prepare_stop_candidate(0.01, detail));
  core.last_written_positions_ = {0.4, -0.3};
  ASSERT_TRUE(core.commit_stop_candidate());
  core.stop_endpoint_position_ = {0.4, -0.3};
  core.last_written_positions_ = {0.5, -0.3};
  core.feedback_ = {0.4, -0.3};
  core.actual_velocities_ = {0.0, 0.0};
  core.velocity_source_ = VelocitySource::Hardware;
  core.stop_following_error_[0] = 0.05;

  EXPECT_FALSE(core.confirm_stop_feedback(0.05, detail));
  EXPECT_EQ(detail.reason, StopReason::StopFollowingError);
  EXPECT_EQ(
    detail.status, admittance_controller::CheckStatus::ConstraintViolation);
  EXPECT_EQ(detail.joint, 0);
  EXPECT_NEAR(detail.value, 0.1, 1e-12);
  EXPECT_DOUBLE_EQ(detail.limit, 0.05);
}

TEST(JtacCoreAdmittanceTest, injected_runtime_is_owned_and_reset_for_hold)
{
  JtacCore core;
  auto input = std::make_unique<FakeAdmittanceInput>();
  FakeAdmittanceInput * fake = input.get();
  core.set_admittance_input(std::move(input));

  ASSERT_TRUE(core.configure(make_configuration(true)).ok());
  EXPECT_TRUE(core.admittance_enabled_);
  EXPECT_EQ(fake->configure_calls, 1);
  EXPECT_EQ(fake->configured_joints, 2u);
  EXPECT_EQ(fake->update_parameters_calls, 1);
  EXPECT_EQ(core.admittance_parameter_version_.load(), fake->version);
  EXPECT_EQ(core.raw_wrench_frame_, "ft_link");

  ASSERT_TRUE(core.activate(make_sample({0.1, 0.2})).ok());
  core.last_written_positions_ = {0.2, 0.3};
  EXPECT_TRUE(core.establish_hold_baseline());
  EXPECT_EQ(fake->reset_calls, 1);
  EXPECT_EQ(fake->last_hold, (std::vector<double>{0.2, 0.3}));
}

TEST(JtacCoreTest, two_instances_keep_state_isolated)
{
  JtacCore left;
  JtacCore right;
  ASSERT_TRUE(left.configure(make_configuration()).ok());
  ASSERT_TRUE(right.configure(make_configuration()).ok());
  ASSERT_TRUE(left.activate(make_sample({0.1, 0.2})).ok());
  ASSERT_TRUE(right.activate(make_sample({0.7, 0.8})).ok());

  ASSERT_TRUE(left.ingest_joint_feedback(make_sample({0.2, 0.3}), 0.1));
  ASSERT_TRUE(right.ingest_joint_feedback(make_sample({0.8, 0.9}), 0.1));
  EXPECT_EQ(left.feedback_, (std::vector<double>{0.2, 0.3}));
  EXPECT_EQ(right.feedback_, (std::vector<double>{0.8, 0.9}));

  GoalContext left_context = make_context(left, {0.1, 0.2});
  EXPECT_EQ(left.goal_ledger_.admit(left_context), 0u);
  EXPECT_EQ(right.goal_ledger_.active_slot(), GoalLedger::kInvalidSlot);
  left.parameter_version_.fetch_add(1);
  EXPECT_NE(left.current_parameter_versions().motion, 0u);
  EXPECT_EQ(right.current_parameter_versions().motion, 1u);
}

TEST(JtacCoreTest, control_period_bounds_are_enforced)
{
  JtacConfiguration configuration = make_configuration();
  configuration.timing.control_period_min = 0.01;
  configuration.timing.control_period_max = 0.02;
  JtacCore core;
  ASSERT_TRUE(core.configure(configuration).ok());
  EXPECT_FALSE(core.control_period_valid(0.0));
  EXPECT_FALSE(core.control_period_valid(std::nan("")));
  EXPECT_FALSE(core.control_period_valid(0.005));
  EXPECT_TRUE(core.control_period_valid(0.01));
  EXPECT_TRUE(core.control_period_valid(0.02));
  EXPECT_FALSE(core.control_period_valid(0.021));
}

TEST(JtacCoreTest, periodic_input_does_not_resize_preallocated_buffers)
{
  JtacCore core;
  ASSERT_TRUE(core.configure(make_configuration(false, true)).ok());
  ASSERT_TRUE(core.activate(make_sample({0.0, 0.0})).ok());
  const size_t feedback_capacity = core.feedback_.capacity();
  const size_t command_capacity = core.command_positions_.capacity();
  const size_t stop_capacity = core.stop_positions_.capacity();
  for (int cycle = 0; cycle < 100; ++cycle)
  {
    const double position = 0.001 * static_cast<double>(cycle);
    ASSERT_TRUE(core.ingest_joint_feedback(
      make_sample({position, position}), 0.01));
    core.publish_takeover_state();
  }
  EXPECT_EQ(core.feedback_.capacity(), feedback_capacity);
  EXPECT_EQ(core.command_positions_.capacity(), command_capacity);
  EXPECT_EQ(core.stop_positions_.capacity(), stop_capacity);
  EXPECT_EQ(core.feedback_.size(), 2u);
}

TEST(JtacCoreDeliveryTest, ledger_reset_waits_for_realtime_access)
{
  GoalLedger ledger;
  GoalContext context;
  context.uuid.fill(2);
  context.goal_id = 3;
  context.execution_generation = 4;
  const size_t slot = ledger.admit(context);
  ASSERT_NE(slot, GoalLedger::kInvalidSlot);
  ledger.rt_enter(slot);

  std::atomic<bool> reset_done{false};
  std::thread resetter([&ledger, &reset_done]() {
      ledger.reset();
      reset_done.store(true, std::memory_order_release);
    });
  for (int attempt = 0; attempt < 50 && !reset_done.load(std::memory_order_acquire);
    ++attempt)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  EXPECT_FALSE(reset_done.load(std::memory_order_acquire));
  EXPECT_EQ(ledger.rt_access_count(slot), 1u);

  ledger.rt_exit(slot);
  resetter.join();
  EXPECT_TRUE(reset_done.load(std::memory_order_acquire));
  EXPECT_FALSE(ledger.has_active_goal());
  EXPECT_FALSE(ledger.has_pending_results());
  EXPECT_EQ(ledger.find_by_uuid(context.uuid), GoalLedger::kInvalidSlot);
}

TEST(JtacCoreDeliveryTest, deactivate_keeps_results_until_acknowledged)
{
  JtacCore core;
  ASSERT_TRUE(core.configure(make_configuration()).ok());
  ASSERT_TRUE(core.activate(make_sample({0.0, 0.0})).ok());

  GoalContext context;
  context.uuid.fill(7);
  context.goal_id = 1;
  context.execution_generation = 1;
  context.phase = GoalPhase::Pending;
  core.capture_parameter_versions(context);
  const size_t slot = core.goal_ledger_.admit(context);
  ASSERT_NE(slot, GoalLedger::kInvalidSlot);
  ASSERT_TRUE(core.goal_ledger_.start(slot));

  const auto deactivated = core.deactivate();
  ASSERT_TRUE(deactivated.ok());
  EXPECT_FALSE(core.active());
  EXPECT_TRUE(core.configured());
  EXPECT_FALSE(core.goal_ledger_.has_active_goal());
  EXPECT_EQ(core.pending_result_count(), 1u);
  const auto * ended = core.goal_ledger_.context(slot);
  ASSERT_NE(ended, nullptr);
  EXPECT_EQ(ended->outcome, GoalOutcome::Aborted);
  EXPECT_EQ(ended->stop_failure_reason, StopReason::Deactivated);
  EXPECT_TRUE(ended->result_decided());

  // 未送达结果阻止重新配置/激活，完整清理返回明确未完成状态。
  EXPECT_EQ(
    core.configure(make_configuration()).status,
    CoreOperationStatus::ResultsPending);
  EXPECT_EQ(
    core.activate(make_sample({0.0, 0.0})).status,
    CoreOperationStatus::ResultsPending);
  EXPECT_EQ(core.cleanup().status, CoreOperationStatus::ResultsPending);
  EXPECT_TRUE(core.configured());
  EXPECT_EQ(core.joint_names_.size(), 2u);
  EXPECT_TRUE(core.goal_ledger_.context(slot) != nullptr);

  GoalLedger::ResultReceipt receipt;
  ASSERT_TRUE(core.goal_ledger_.take_ready(receipt));
  EXPECT_EQ(receipt.slot, slot);
  ASSERT_TRUE(core.goal_ledger_.acknowledge_result(receipt));
  EXPECT_EQ(core.pending_result_count(), 0u);

  EXPECT_TRUE(core.cleanup().ok());
  EXPECT_FALSE(core.configured());
  EXPECT_TRUE(core.joint_names_.empty());
  EXPECT_FALSE(core.goal_ledger_.is_ready(slot));
  EXPECT_EQ(core.goal_ledger_.context(slot)->goal_id, 0u);
}

TEST(JtacCoreDeliveryTest, multiple_results_are_released_individually)
{
  JtacCore core;
  ASSERT_TRUE(core.configure(make_configuration()).ok());
  ASSERT_TRUE(core.activate(make_sample({0.0, 0.0})).ok());

  const auto admit = [&core](uint64_t id) {
      GoalContext context;
      context.uuid.fill(static_cast<uint8_t>(id));
      context.goal_id = id;
      context.execution_generation = id * 10;
      context.phase = GoalPhase::Pending;
      core.capture_parameter_versions(context);
      const size_t slot = core.goal_ledger_.admit(context);
      EXPECT_NE(slot, GoalLedger::kInvalidSlot);
      EXPECT_TRUE(core.goal_ledger_.start(slot));
      return slot;
    };
  const size_t first = admit(1);
  ASSERT_TRUE(core.goal_ledger_.finish(
    first, GoalOutcome::Succeeded, StopReason::None));
  const size_t second = admit(2);
  ASSERT_TRUE(core.goal_ledger_.finish(
    second, GoalOutcome::Aborted, StopReason::InvalidInput));
  const size_t third = admit(3);

  ASSERT_TRUE(core.deactivate().ok());
  EXPECT_EQ(core.pending_result_count(), 3u);

  // 只确认一个结果：对应槽位释放，另外两个仍然待发送。
  GoalLedger::ResultReceipt receipt;
  ASSERT_TRUE(core.goal_ledger_.take_ready(receipt));
  ASSERT_TRUE(core.goal_ledger_.acknowledge_result(receipt));
  EXPECT_EQ(core.pending_result_count(), 2u);
  EXPECT_EQ(core.cleanup().status, CoreOperationStatus::ResultsPending);
  EXPECT_TRUE(core.goal_ledger_.is_ready(third));

  while (core.goal_ledger_.take_ready(receipt))
  {
    ASSERT_TRUE(core.goal_ledger_.acknowledge_result(receipt));
  }
  EXPECT_EQ(core.pending_result_count(), 0u);
  EXPECT_TRUE(core.cleanup().ok());
}

TEST(JtacCoreDeliveryTest, accepted_goal_is_found_by_uuid_after_deactivate)
{
  JtacCore core;
  ASSERT_TRUE(core.configure(make_configuration()).ok());
  ASSERT_TRUE(core.activate(make_sample({0.0, 0.0})).ok());

  GoalContext context;
  context.uuid.fill(9);
  context.goal_id = 44;
  context.execution_generation = 55;
  context.phase = GoalPhase::Pending;
  core.capture_parameter_versions(context);
  const size_t slot = core.goal_ledger_.admit(context);
  ASSERT_NE(slot, GoalLedger::kInvalidSlot);

  // handle_accepted 尚未到达就停用：运动结束，但账本保留终态。
  ASSERT_TRUE(core.deactivate().ok());
  EXPECT_TRUE(core.goal_ledger_.is_ready(slot));
  EXPECT_EQ(core.goal_ledger_.find_by_uuid(context.uuid), slot);
  EXPECT_EQ(core.pending_result_count(), 1u);
  EXPECT_EQ(core.cleanup().status, CoreOperationStatus::ResultsPending);
}

TEST(JtacCoreDeliveryTest, deactivate_preserves_final_feedback_for_pending_slot)
{
  JtacCore core;
  ASSERT_TRUE(core.configure(make_configuration()).ok());
  ASSERT_TRUE(core.activate(make_sample({0.0, 0.0})).ok());

  GoalContext context;
  context.uuid.fill(3);
  context.goal_id = 5;
  context.execution_generation = 6;
  context.phase = GoalPhase::Pending;
  core.capture_parameter_versions(context);
  const size_t slot = core.goal_ledger_.admit(context);
  ASSERT_NE(slot, GoalLedger::kInvalidSlot);
  ASSERT_TRUE(core.goal_ledger_.start(slot));

  core.final_feedback_slots_[slot].sequence = 99;
  core.final_feedback_slots_[slot].slot = slot;
  core.final_feedback_sequences_[slot].store(99, std::memory_order_release);

  ASSERT_TRUE(core.deactivate().ok());
  // 按槽位锁存的 final 反馈属于未送达结果，不能随运动期复位清空。
  EXPECT_EQ(core.final_feedback_slots_[slot].sequence, 99u);
  EXPECT_EQ(core.final_feedback_sequences_[slot].load(), 99u);
  EXPECT_EQ(core.cleanup().status, CoreOperationStatus::ResultsPending);
  EXPECT_EQ(core.final_feedback_slots_[slot].sequence, 99u);

  GoalLedger::ResultReceipt receipt;
  ASSERT_TRUE(core.goal_ledger_.take_ready(receipt));
  ASSERT_TRUE(core.goal_ledger_.acknowledge_result(receipt));
  EXPECT_TRUE(core.cleanup().ok());
  EXPECT_EQ(core.final_feedback_slots_[slot].sequence, 0u);
}

TEST(JtacCoreConfigurationTest, capacity_accepts_sixteen_and_rejects_seventeen)
{
  JtacCore core;
  ASSERT_TRUE(core.configure(make_configuration(false, false, kMaxJtacJoints)).ok());
  ASSERT_TRUE(core.activate(
    make_sample(std::vector<double>(kMaxJtacJoints, 0.0))).ok());
  EXPECT_EQ(core.joint_names_.size(), kMaxJtacJoints);

  // 直接构造超容量配置，绕过构建器也必须被核心拒绝。
  JtacConfiguration overflow;
  overflow.command_interfaces = {"position"};
  overflow.state_interfaces = {"position"};
  for (size_t joint = 0; joint <= kMaxJtacJoints; ++joint)
  {
    overflow.joints.push_back("joint_" + std::to_string(joint + 1));
  }
  JtacCore rejected;
  const auto result = rejected.configure(overflow);
  EXPECT_EQ(result.status, CoreOperationStatus::InvalidConfiguration);
  EXPECT_FALSE(rejected.configured());
  EXPECT_TRUE(rejected.joint_names_.empty());
  EXPECT_TRUE(rejected.feedback_.empty());
}

TEST(JtacCoreConfigurationTest, direct_configuration_bypass_is_rejected)
{
  const auto expect_rejected = [](JtacConfiguration configuration) {
      JtacCore core;
      const auto result = core.configure(configuration);
      EXPECT_EQ(result.status, CoreOperationStatus::InvalidConfiguration)
        << result.detail;
      EXPECT_FALSE(core.configured());
      EXPECT_TRUE(core.joint_names_.empty());
      EXPECT_TRUE(core.configuration_.joints.empty());
      EXPECT_TRUE(core.feedback_.empty());
      // 失败后输入入口不能向空缓冲复制。
      EXPECT_FALSE(core.ingest_joint_feedback(make_sample({0.0, 0.0}), 0.1));
      EXPECT_TRUE(core.feedback_.empty());
    };

  {
    JtacConfiguration configuration = make_configuration();
    configuration.timing.start_velocity_tolerance =
      std::numeric_limits<double>::quiet_NaN();
    expect_rejected(configuration);
  }
  {
    JtacConfiguration configuration = make_configuration();
    configuration.timing.control_period_min =
      std::numeric_limits<double>::infinity();
    expect_rejected(configuration);
  }
  {
    JtacConfiguration configuration = make_configuration();
    configuration.ft.freshness_max_age =
      std::numeric_limits<double>::quiet_NaN();
    expect_rejected(configuration);
  }
  {
    JtacConfiguration configuration = make_configuration();
    configuration.joints[1] = configuration.joints[0];
    expect_rejected(configuration);
  }
  {
    JtacConfiguration configuration = make_configuration();
    configuration.joint_limits.max_velocity = {1.0};
    expect_rejected(configuration);
  }
  {
    JtacConfiguration configuration = make_configuration();
    configuration.joint_limits.position_min = {0.5, 0.0};
    configuration.joint_limits.position_max = {0.1, 1.0};
    expect_rejected(configuration);
  }
  {
    JtacConfiguration configuration = make_configuration();
    configuration.stop.configured = true;
    configuration.stop.deceleration.clear();
    expect_rejected(configuration);
  }
  {
    JtacConfiguration configuration = make_configuration();
    configuration.stop.timeout = 0.0;
    expect_rejected(configuration);
  }
}

TEST(JtacCoreConfigurationTest, failed_reconfigure_leaves_no_partial_state)
{
  JtacCore core;
  ASSERT_TRUE(core.configure(make_configuration()).ok());
  ASSERT_TRUE(core.activate(make_sample({0.0, 0.0})).ok());

  // 活动期配置被拒绝时保留现有有效状态。
  const auto active_reject = core.configure(make_configuration());
  EXPECT_EQ(active_reject.status, CoreOperationStatus::WrongState);
  EXPECT_TRUE(core.active());
  EXPECT_EQ(core.joint_names_.size(), 2u);

  ASSERT_TRUE(core.deactivate().ok());
  JtacConfiguration invalid = make_configuration();
  invalid.timing.start_velocity_tolerance =
    std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(
    core.configure(invalid).status, CoreOperationStatus::InvalidConfiguration);
  EXPECT_FALSE(core.configured());
  EXPECT_EQ(core.lifecycle_state(), CoreLifecycleState::Unconfigured);
  EXPECT_TRUE(core.joint_names_.empty());
  EXPECT_TRUE(core.feedback_.empty());
  EXPECT_FALSE(core.ingest_joint_feedback(make_sample({0.0, 0.0}), 0.1));
  EXPECT_TRUE(core.feedback_.empty());

  // 失败清理后仍可从明确的未配置状态重新配置。
  ASSERT_TRUE(core.configure(make_configuration()).ok());
  EXPECT_TRUE(core.activate(make_sample({0.0, 0.0})).ok());
}

TEST(JtacCoreConfigurationTest, input_ingestion_requires_configured_buffers)
{
  JtacCore core;
  EXPECT_FALSE(core.ingest_joint_feedback(make_sample({0.0, 0.0}), 0.1));
  EXPECT_TRUE(core.feedback_.empty());
  EXPECT_EQ(core.velocity_source_, VelocitySource::Unavailable);

  FtFreshnessEvidence ft;
  ft.valid_present = true;
  ft.age_present = true;
  ft.sequence_present = true;
  ft.values_finite = true;
  ft.valid = 1.0;
  ft.age = 0.1;
  ft.sequence = 5.0;
  admittance_controller::FaultDetail detail;
  EXPECT_FALSE(core.ingest_ft_freshness(ft, detail));
  EXPECT_EQ(detail.reason, StopReason::FtInputInvalid);
}

TEST(JtacCoreConfigurationTest, inline_and_injected_admittance_modes)
{
  // Inline：完整参数由统一验证器检查。
  JtacConfiguration inline_configuration =
    make_configuration(true, false, 2, false);
  EXPECT_EQ(
    inline_configuration.admittance_source,
    AdmittanceConfigurationSource::Inline);
  {
    JtacCore core;
    core.set_admittance_input(std::make_unique<FakeAdmittanceInput>());
    ASSERT_TRUE(core.configure(inline_configuration).ok());
  }
  inline_configuration.admittance.mass[0] =
    std::numeric_limits<double>::quiet_NaN();
  {
    JtacCore core;
    core.set_admittance_input(std::make_unique<FakeAdmittanceInput>());
    EXPECT_EQ(
      core.configure(inline_configuration).status,
      CoreOperationStatus::InvalidConfiguration);
    EXPECT_FALSE(core.configured());
  }
  {
    // 负阻尼比在最终配置入口同样被拒绝。
    JtacConfiguration negative = make_configuration(true, false, 2, false);
    negative.admittance.damping_ratio[0] = -0.1;
    JtacCore core;
    core.set_admittance_input(std::make_unique<FakeAdmittanceInput>());
    EXPECT_EQ(
      core.configure(negative).status,
      CoreOperationStatus::InvalidConfiguration);
    EXPECT_FALSE(core.configured());
  }

  // Injected：数值由注入对象校验；核心检查对象存在/配置成功。
  const JtacConfiguration injected = make_configuration(true);
  EXPECT_EQ(
    injected.admittance_source, AdmittanceConfigurationSource::Injected);
  {
    JtacCore core;
    EXPECT_EQ(
      core.configure(injected).status,
      CoreOperationStatus::AdmittanceUnavailable);
  }
  {
    JtacCore core;
    auto input = std::make_unique<FakeAdmittanceInput>();
    input->configure_result = false;
    core.set_admittance_input(std::move(input));
    EXPECT_EQ(
      core.configure(injected).status,
      CoreOperationStatus::AdmittanceConfigureFailed);
  }
  {
    JtacCore core;
    core.set_admittance_input(std::make_unique<FakeAdmittanceInput>());
    EXPECT_TRUE(core.configure(injected).ok());
  }
}

TEST(CycleInterfaceTest, pending_requests_are_pod_identity_snapshots)
{
  const PendingGoal goal{3, 11, 22, 33};
  const PendingGoal goal_copy = goal;
  EXPECT_EQ(goal_copy.slot, 3u);
  EXPECT_EQ(goal_copy.goal_id, 11u);
  EXPECT_EQ(goal_copy.execution_generation, 22u);
  EXPECT_EQ(goal_copy.request_sequence, 33u);

  const PendingCancel cancel{4, 44, 55, 66};
  const PendingCancel cancel_copy = cancel;
  EXPECT_EQ(cancel_copy.slot, 4u);
  EXPECT_EQ(cancel_copy.goal_id, 44u);
  EXPECT_EQ(cancel_copy.execution_generation, 55u);
  EXPECT_EQ(cancel_copy.request_sequence, 66u);
}

TEST(CycleInterfaceTest, input_views_borrow_without_owning)
{
  const std::array<double, 2> positions{0.1, 0.2};
  const std::array<double, 2> velocities{0.3, 0.4};
  JointFeedbackView feedback;
  feedback.positions = {positions.data(), positions.size()};
  feedback.velocities = {velocities.data(), velocities.size()};
  feedback.positions_available = true;
  feedback.velocities_available = true;
  EXPECT_EQ(feedback.positions.data, positions.data());
  EXPECT_EQ(feedback.positions.size, positions.size());
  EXPECT_EQ(feedback.velocities.data, velocities.data());
  EXPECT_EQ(feedback.velocities.size, velocities.size());

  WrenchView wrench;
  wrench.raw_valid = true;
  wrench.raw = {1.0, 2.0, 3.0, 4.0, 5.0, 6.0};
  EXPECT_EQ(wrench.raw[0], 1.0);
  EXPECT_EQ(wrench.raw[5], 6.0);

  admittance_controller::JointCommand command;
  command.position = {0.5, 0.6};
  command.position_available = true;
  CycleOutput output;
  output.command = admittance_controller::view(command);
  EXPECT_EQ(output.command.position.data, command.position.data());
  EXPECT_EQ(output.command.joint_count(), 2u);
}

TEST(CycleInterfaceTest, cycle_status_keeps_ok_distinct)
{
  EXPECT_TRUE(cycle_status_ok(CycleStatus::Ok));
  EXPECT_FALSE(cycle_status_ok(CycleStatus::NotConfigured));
  EXPECT_FALSE(cycle_status_ok(CycleStatus::InvalidPeriod));
  EXPECT_FALSE(cycle_status_ok(CycleStatus::FeedbackUnavailable));
  EXPECT_FALSE(cycle_status_ok(CycleStatus::InternalStateMismatch));
  EXPECT_FALSE(cycle_status_ok(CycleStatus::InvalidBuffers));
  EXPECT_FALSE(cycle_status_ok(CycleStatus::CommandWriteFailed));
}

TEST(JtacCoreAdmittanceTest, normal_candidate_uses_real_runtime_adapter)
{
  jtac_test::SimpleKinematics kinematics;
  JtacCore core;
  core.set_admittance_input(std::make_unique<AdmittanceRuntimeAdapter>(
    jtac_test::make_admittance_parameters(), kinematics, "ft", "ft", "base"));
  ASSERT_TRUE(core.configure(make_configuration(true, false, 6, true)).ok());
  ASSERT_TRUE(
    core.activate(make_sample(
      {0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
      {0.0, 0.0, 0.0, 0.0, 0.0, 0.0})).ok());

  core.reference_positions_.assign(6, 0.0);
  core.reference_velocities_.assign(6, 0.0);
  core.reference_accelerations_.assign(6, 0.0);
  core.reference_acceleration_source_ =
    ReferenceAccelerationSource::Polynomial;
  core.reference_acceleration_valid_ = true;

  ExecutionTrace trace;
  admittance_controller::FaultDetail detail;
  TestCycleInputSource input_source;
  ASSERT_TRUE(
    core.prepare_normal_candidate(0.01, input_source, trace, detail));
  EXPECT_TRUE(trace.admittance_candidate_prepared);
  EXPECT_TRUE(core.admittance_candidate_prepared_);
  EXPECT_TRUE(core.wrench_sample_fresh_);
  EXPECT_TRUE(core.wrench_sample_.compensated_valid);
  double max_correction = 0.0;
  for (const double value : core.admittance_candidate_.position)
  {
    max_correction = std::max(max_correction, std::abs(value));
  }
  EXPECT_GT(max_correction, 0.0);
}

TEST(JtacCoreAdmittanceTest, ft_sequence_is_validated_before_uint64_conversion)
{
  RealAdmittanceCore rig;
  ASSERT_TRUE(configure_running_admittance_core(rig));
  FtSequenceCycleInputSource input_source;
  const std::vector<double> commands_before = rig.core.command_positions_;

  const auto expect_rejected = [&](double sequence, bool values_finite) {
      input_source.sequence = sequence;
      input_source.values_finite = values_finite;
      ExecutionTrace trace;
      admittance_controller::FaultDetail detail;
      EXPECT_FALSE(
        rig.core.prepare_normal_candidate(0.01, input_source, trace, detail));
      EXPECT_EQ(detail.reason, StopReason::FtInputInvalid);
      EXPECT_EQ(trace.reason, static_cast<int32_t>(StopReason::FtInputInvalid));
      EXPECT_FALSE(trace.admittance_candidate_prepared);
      EXPECT_FALSE(rig.core.admittance_candidate_prepared_);
      // 拒绝发生在转换与导纳准备之前：滤波/积分候选没有推进。
      EXPECT_EQ(rig.counter->prepares, 0);
      EXPECT_EQ(rig.counter->commits, 0);
      EXPECT_EQ(rig.core.command_positions_, commands_before);
    };

  // 有限但超出 uint64 可表示范围。
  expect_rejected(1e30, true);
  // 宿主保留陈旧的 values_finite=true：仍按实际数值拒绝。
  expect_rejected(std::numeric_limits<double>::infinity(), true);
  expect_rejected(-std::numeric_limits<double>::infinity(), true);
  expect_rejected(std::numeric_limits<double>::quiet_NaN(), true);
  // 恰好 2^64：double(UINT64_MAX) 也舍入到该值，必须拒绝。
  expect_rejected(18446744073709551616.0, true);

  // 最大可安全表示的 double（2^64 - 2048）可转换并进入正常候选路径。
  input_source.sequence = std::nextafter(18446744073709551616.0, 0.0);
  input_source.values_finite = true;
  ExecutionTrace trace;
  admittance_controller::FaultDetail detail;
  ASSERT_TRUE(
    rig.core.prepare_normal_candidate(0.01, input_source, trace, detail));
  EXPECT_EQ(rig.core.ft_sequence_number_, UINT64_C(18446744073709549568));
  EXPECT_EQ(rig.counter->prepares, 1);
}

TEST(JtacCoreAdmittanceTest, raw_wrench_validity_is_enforced_before_admittance)
{
  RealAdmittanceCore rig;
  ASSERT_TRUE(configure_running_admittance_core(rig));
  InjectWrenchCycleInputSource input_source;
  admittance_controller::FaultDetail detail;
  ExecutionTrace trace;

  // 读取成功、六维值有限，但宿主声明 raw_valid=false。
  input_source.raw_valid = false;
  EXPECT_FALSE(
    rig.core.prepare_normal_candidate(0.01, input_source, trace, detail));
  EXPECT_EQ(detail.reason, StopReason::InvalidInput);
  EXPECT_EQ(detail.status, admittance_controller::CheckStatus::InputError);
  EXPECT_EQ(detail.component, -1);
  EXPECT_EQ(trace.reason, static_cast<int32_t>(StopReason::InvalidInput));
  EXPECT_FALSE(trace.admittance_candidate_prepared);
  EXPECT_EQ(rig.counter->prepares, 0);
  EXPECT_EQ(rig.counter->commits, 0);

  // 宿主声称有效但分量非有限：同样在导纳准备之前拒绝并记录分量。
  input_source.raw_valid = true;
  input_source.raw[2] = std::numeric_limits<double>::infinity();
  trace = ExecutionTrace{};
  detail = admittance_controller::FaultDetail{};
  EXPECT_FALSE(
    rig.core.prepare_normal_candidate(0.01, input_source, trace, detail));
  EXPECT_EQ(detail.reason, StopReason::InvalidInput);
  EXPECT_EQ(detail.component, 2);
  EXPECT_TRUE(std::isinf(detail.value));
  EXPECT_FALSE(trace.admittance_candidate_prepared);
  EXPECT_EQ(rig.counter->prepares, 0);

  // 有效视图仍按原路径准备候选。
  input_source.raw = {10.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  trace = ExecutionTrace{};
  detail = admittance_controller::FaultDetail{};
  ASSERT_TRUE(
    rig.core.prepare_normal_candidate(0.01, input_source, trace, detail));
  EXPECT_TRUE(trace.admittance_candidate_prepared);
  EXPECT_EQ(rig.counter->prepares, 1);
}

TEST(JtacCoreAdmittanceTest, endpoint_candidate_holds_tau_and_uses_admittance)
{
  jtac_test::SimpleKinematics kinematics;
  JtacCore core;
  core.set_admittance_input(std::make_unique<AdmittanceRuntimeAdapter>(
    jtac_test::make_admittance_parameters(), kinematics, "ft", "ft", "base"));
  ASSERT_TRUE(core.configure(make_configuration(true, false, 6, true)).ok());
  ASSERT_TRUE(
    core.activate(make_sample(
      {0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
      {0.0, 0.0, 0.0, 0.0, 0.0, 0.0})).ok());

  const std::vector<double> endpoint = {0.1, 0.2, 0.3, 0.4, 0.5, 0.6};
  core.endpoint_positions_ = endpoint;
  core.endpoint_velocities_.assign(6, 0.0);
  core.reference_positions_.assign(6, 0.0);
  core.reference_velocities_.assign(6, 1.0);
  core.reference_accelerations_.assign(6, 1.0);
  core.reference_acceleration_valid_ = false;

  ExecutionTrace trace;
  admittance_controller::FaultDetail detail;
  TestCycleInputSource input_source;
  ASSERT_TRUE(
    core.prepare_endpoint_candidate(0.01, input_source, trace, detail));
  EXPECT_FALSE(trace.sampled);
  EXPECT_EQ(core.reference_positions_, endpoint);
  for (const double velocity : core.reference_velocities_)
  {
    EXPECT_DOUBLE_EQ(velocity, 0.0);
  }
  for (const double acceleration : core.reference_accelerations_)
  {
    EXPECT_DOUBLE_EQ(acceleration, 0.0);
  }
  EXPECT_EQ(
    core.reference_acceleration_source_,
    ReferenceAccelerationSource::HoldConstant);
  EXPECT_TRUE(core.reference_acceleration_valid_);
  EXPECT_TRUE(trace.admittance_candidate_prepared);
  EXPECT_TRUE(core.admittance_candidate_prepared_);
}

TEST(JtacCoreGoalFinishTest, finish_decides_once_and_keeps_result_slot)
{
  JtacCore core;
  const size_t slot = activate_ledger_goal(core);
  ASSERT_NE(slot, GoalLedger::kInvalidSlot);

  admittance_controller::FaultDetail detail;
  detail.reason = StopReason::None;
  core.finish_goal(GoalOutcome::Succeeded, StopReason::None, &detail);

  auto * context = core.goal_ledger_.context(slot);
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(context->outcome, GoalOutcome::Succeeded);
  EXPECT_EQ(context->original_reason, StopReason::None);
  EXPECT_EQ(context->phase, GoalPhase::ResultPending);
  EXPECT_TRUE(context->result_decided());
  // 结果已决定：槽位变为 ResultReady，不再持有运动输出权。
  EXPECT_TRUE(core.goal_ledger_.is_ready(slot));
  EXPECT_FALSE(core.goal_ledger_.has_active_goal());
  EXPECT_FALSE(core.goal_active_.load(std::memory_order_acquire));
  EXPECT_EQ(core.current_goal_slot_, GoalLedger::kInvalidSlot);

  // 重复结案不产生第二个终态，也不覆盖已决定的结果。
  core.finish_goal(GoalOutcome::Aborted, StopReason::Cancel);
  EXPECT_EQ(context->outcome, GoalOutcome::Succeeded);
  EXPECT_EQ(context->original_reason, StopReason::None);

  // 结果槽位保留到领取凭据确认；释放运动输出权后新目标可以先入账。
  const size_t next_slot = activate_ledger_goal(core, 2);
  ASSERT_NE(next_slot, GoalLedger::kInvalidSlot);
  EXPECT_NE(next_slot, slot);
  EXPECT_TRUE(core.goal_ledger_.has_active_goal());
  core.current_goal_slot_ = GoalLedger::kInvalidSlot;

  GoalLedger::ResultReceipt receipt;
  ASSERT_TRUE(core.goal_ledger_.take_ready(receipt));
  EXPECT_EQ(receipt.slot, slot);
  EXPECT_EQ(receipt.goal_id, 1u);
  ASSERT_TRUE(core.goal_ledger_.acknowledge_result(receipt));
  // 旧领取凭据在确认后失效，不能再次回收槽位。
  EXPECT_FALSE(core.goal_ledger_.acknowledge_result(receipt));
  EXPECT_TRUE(core.goal_ledger_.is_active(next_slot));
}

TEST(JtacCoreGoalFinishTest, stop_failure_keeps_reasons_separate_and_decides_once)
{
  JtacCore core;
  const size_t slot = activate_ledger_goal(core);
  ASSERT_NE(slot, GoalLedger::kInvalidSlot);

  admittance_controller::FaultDetail stop_detail;
  stop_detail.reason = StopReason::StopConfirmationTimeout;
  stop_detail.status = admittance_controller::CheckStatus::NotReady;
  stop_detail.joint = 1;
  stop_detail.value = 0.2;
  stop_detail.limit = 0.1;
  EXPECT_TRUE(core.finish_goal_with_stop_failure(
    StopReason::ParameterChanged, StopReason::StopConfirmationTimeout,
    stop_detail));

  auto * context = core.goal_ledger_.context(slot);
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(context->outcome, GoalOutcome::Aborted);
  EXPECT_EQ(context->original_reason, StopReason::ParameterChanged);
  EXPECT_EQ(context->stop_failure_reason, StopReason::StopConfirmationTimeout);
  EXPECT_TRUE(context->stop_unconfirmed);
  EXPECT_EQ(context->stop_failure_detail.joint, 1);
  EXPECT_DOUBLE_EQ(context->stop_failure_detail.value, 0.2);
  EXPECT_EQ(context->phase, GoalPhase::ResultPending);
  EXPECT_TRUE(core.goal_ledger_.is_ready(slot));
  EXPECT_FALSE(core.goal_ledger_.has_active_goal());
  EXPECT_FALSE(core.goal_active_.load(std::memory_order_acquire));

  // 再次结案失败且不改变原因。
  EXPECT_FALSE(core.finish_goal_with_stop_failure(
    StopReason::Cancel, StopReason::StopNotAvailable, stop_detail));
  EXPECT_EQ(context->original_reason, StopReason::ParameterChanged);
  EXPECT_EQ(context->stop_failure_reason, StopReason::StopConfirmationTimeout);
}

TEST(JtacCoreGoalFinishTest, return_to_hold_uses_confirmed_stop_sequence)
{
  JtacCore core;
  prepare_running_core(core, {0.1, 0.2}, {0.3, -0.2});
  ASSERT_EQ(
    core.state_machine_.state(), admittance_controller::ExecutionState::Running);

  core.return_to_hold();
  EXPECT_EQ(
    core.state_machine_.state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(
    core.state_machine_.phase(), admittance_controller::StopPhase::Confirmed);
  // Hold 只能由显式 StopConfirmed 事件到达，不以 final/Hold 标签代替确认。
  EXPECT_EQ(
    core.state_machine_.last_transition().event,
    admittance_controller::ExecutionEvent::StopConfirmed);
  EXPECT_TRUE(core.state_machine_.last_transition().accepted);
}

TEST(JtacCoreCycleEntryTest, invalid_period_does_not_advance_state)
{
  JtacCore core;
  ASSERT_TRUE(core.configure(make_configuration()).ok());
  ASSERT_TRUE(core.activate(make_sample({0.1, 0.2}, {0.0, 0.0})).ok());
  const uint64_t state_sequence = core.state_machine_.sequence();
  const uint64_t history_sequence = core.command_history_.sequence;

  ExecutionTrace trace;
  trace.cycle = 7;
  EXPECT_EQ(core.begin_cycle(123, 0.0, trace), CycleStatus::InvalidPeriod);
  EXPECT_EQ(trace.kind, TraceKind::PeriodAnomaly);
  EXPECT_EQ(trace.reason, static_cast<int32_t>(StopReason::PeriodAnomaly));
  EXPECT_DOUBLE_EQ(trace.dt, 0.0);
  // 非法周期不推进状态机、命令历史或轨迹时间；只记录诊断采样时间戳。
  EXPECT_EQ(core.state_machine_.sequence(), state_sequence);
  EXPECT_EQ(core.command_history_.sequence, history_sequence);
  EXPECT_EQ(core.current_cycle_time_ns_, 123);

  ExecutionTrace nan_trace;
  EXPECT_EQ(
    core.begin_cycle(
      124, std::numeric_limits<double>::quiet_NaN(), nan_trace),
    CycleStatus::InvalidPeriod);
  EXPECT_EQ(nan_trace.kind, TraceKind::PeriodAnomaly);
  EXPECT_EQ(core.state_machine_.sequence(), state_sequence);
}

TEST(JtacCoreCycleEntryTest, future_pending_goal_is_not_consumed)
{
  JtacCore core;
  ASSERT_TRUE(core.configure(make_configuration()).ok());
  ASSERT_TRUE(core.activate(make_sample({0.1, 0.2}, {0.0, 0.0})).ok());
  const auto setup = admit_pending_goal(
    core, 3, 1, 5000000000LL, {0.1, 0.2}, {0.0, 0.0});

  ExecutionTrace trace;
  core.process_pending_requests(&setup.request, nullptr, false, 1.0, trace);
  // 未来启动时刻：请求保持、不消费，也不改变当前状态。
  EXPECT_EQ(core.last_consumed_request_, 0u);
  EXPECT_TRUE(core.goal_ledger_.is_active(setup.slot));
  EXPECT_EQ(core.current_goal_slot_, GoalLedger::kInvalidSlot);
  EXPECT_EQ(
    core.state_machine_.state(), admittance_controller::ExecutionState::Hold);
  // 等待中的目标仍进入本周期诊断身份。
  EXPECT_TRUE(trace.have_goal);
  EXPECT_EQ(trace.goal_id, 3u);
}

TEST(JtacCoreCycleEntryTest, expired_pending_goal_is_rejected_once)
{
  JtacCore core;
  ASSERT_TRUE(core.configure(make_configuration()).ok());
  ASSERT_TRUE(core.activate(make_sample({0.1, 0.2}, {0.0, 0.0})).ok());
  const auto setup = admit_pending_goal(
    core, 4, 1, 100000000LL, {0.1, 0.2}, {0.0, 0.0});

  ExecutionTrace trace;
  core.process_pending_requests(&setup.request, nullptr, false, 1.0, trace);
  EXPECT_EQ(core.last_consumed_request_, 1u);
  EXPECT_TRUE(core.goal_ledger_.is_ready(setup.slot));
  EXPECT_FALSE(core.goal_ledger_.has_active_goal());
  auto * context = core.goal_ledger_.context(setup.slot);
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(context->outcome, GoalOutcome::Aborted);
  EXPECT_EQ(context->original_reason, StopReason::OldHeaderTimestamp);
  EXPECT_EQ(trace.kind, TraceKind::Abort);
  EXPECT_EQ(
    trace.reason, static_cast<int32_t>(StopReason::OldHeaderTimestamp));
  // 过期拒绝不进入执行，也不生成任何轨迹运动。
  EXPECT_EQ(
    core.state_machine_.state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(core.current_goal_slot_, GoalLedger::kInvalidSlot);
}

TEST(JtacCoreCycleEntryTest, cancel_before_start_decides_without_motion)
{
  JtacCore core;
  ASSERT_TRUE(core.configure(make_configuration()).ok());
  ASSERT_TRUE(core.activate(make_sample({0.1, 0.2}, {0.0, 0.0})).ok());
  const auto setup = admit_pending_goal(
    core, 5, 1, 0, {0.1, 0.2}, {0.0, 0.0});
  const PendingCancel cancel{setup.slot, 5, 5, 2};

  ExecutionTrace trace;
  core.process_pending_requests(&setup.request, &cancel, false, 0.0, trace);
  EXPECT_EQ(core.last_consumed_request_, 1u);
  EXPECT_EQ(core.last_consumed_cancel_, 2u);
  EXPECT_TRUE(core.goal_ledger_.is_ready(setup.slot));
  auto * context = core.goal_ledger_.context(setup.slot);
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(context->outcome, GoalOutcome::Cancelled);
  EXPECT_EQ(context->original_reason, StopReason::Cancel);
  EXPECT_EQ(context->phase, GoalPhase::ResultPending);
  EXPECT_EQ(trace.kind, TraceKind::Cancel);
  // 启动前取消不启动目标，也不生成运动。
  EXPECT_EQ(
    core.state_machine_.state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(core.current_goal_slot_, GoalLedger::kInvalidSlot);
  EXPECT_EQ(core.current_trajectory_slot_, 0u);
}

TEST(JtacCoreCycleEntryTest, stale_pending_and_cancel_do_not_affect_current_goal)
{
  {
    JtacCore core;
    prepare_running_core(core, {0.1, 0.2}, {0.0, 0.0});
    const size_t current = activate_ledger_goal(core, 7);
    // 序号与上下文发布时不一致：只能消费，不能启动/结束当前目标。
    const PendingGoal stale{current, 7, 7, 3};
    ExecutionTrace trace;
    core.process_pending_requests(&stale, nullptr, false, 0.0, trace);
    EXPECT_EQ(core.last_consumed_request_, 3u);
    EXPECT_TRUE(core.goal_ledger_.is_active(current));
    EXPECT_EQ(core.current_goal_slot_, current);
    EXPECT_EQ(
      core.state_machine_.state(), admittance_controller::ExecutionState::Running);
  }
  {
    JtacCore core;
    ASSERT_TRUE(core.configure(make_configuration()).ok());
    ASSERT_TRUE(core.activate(make_sample({0.1, 0.2}, {0.0, 0.0})).ok());
    const auto setup = admit_pending_goal(
      core, 3, 1, 5000000000LL, {0.1, 0.2}, {0.0, 0.0});
    // 旧目标的取消（身份不匹配）不能取消新目标，也不能消费新请求。
    const PendingCancel old_cancel{setup.slot, 99, 99, 2};
    ExecutionTrace trace;
    core.process_pending_requests(
      &setup.request, &old_cancel, false, 1.0, trace);
    EXPECT_EQ(core.last_consumed_request_, 0u);
    EXPECT_EQ(core.last_consumed_cancel_, 0u);
    EXPECT_TRUE(core.goal_ledger_.is_active(setup.slot));
    EXPECT_EQ(
      core.state_machine_.state(), admittance_controller::ExecutionState::Hold);
  }
}

TEST(JtacCoreCycleEntryTest, start_establishes_fresh_baselines_and_clears_stop_state)
{
  JtacCore core;
  auto admittance = std::make_unique<FakeAdmittanceInput>();
  FakeAdmittanceInput * fake = admittance.get();
  core.set_admittance_input(std::move(admittance));
  ASSERT_TRUE(core.configure(make_configuration(true)).ok());
  ASSERT_TRUE(
    core.activate(make_sample({0.1, 0.2}, {0.05, -0.05})).ok());
  const int resets_before = fake->reset_calls;

  // 旧目标的停止确认/原因/ID 不能延续到新目标。
  core.stop_runtime_.active = true;
  core.stop_runtime_.confirmed = true;
  core.stop_runtime_.outcome = GoalOutcome::Cancelled;
  core.stop_runtime_.task_reason = StopReason::Cancel;
  core.stop_runtime_.stop_id = 9;

  const auto setup = admit_pending_goal(
    core, 11, 1, 0, {0.1, 0.2}, {0.05, -0.05});
  ExecutionTrace trace;
  core.process_pending_requests(&setup.request, nullptr, false, 0.0, trace);

  EXPECT_EQ(
    core.state_machine_.state(), admittance_controller::ExecutionState::Running);
  EXPECT_EQ(
    core.state_machine_.last_transition().event,
    admittance_controller::ExecutionEvent::StartRequested);
  EXPECT_EQ(core.current_goal_slot_, setup.slot);
  EXPECT_EQ(core.current_trajectory_slot_, 11u);
  EXPECT_EQ(core.last_consumed_request_, 1u);
  EXPECT_EQ(trace.kind, TraceKind::Start);

  // 停止运行状态清空，命令历史与导纳基准来自本次接管点。
  EXPECT_FALSE(core.stop_runtime_.active);
  EXPECT_FALSE(core.stop_runtime_.confirmed);
  EXPECT_EQ(core.stop_runtime_.outcome, GoalOutcome::None);
  EXPECT_EQ(core.stop_runtime_.task_reason, StopReason::None);
  EXPECT_EQ(core.stop_runtime_.stop_id, 0u);
  EXPECT_EQ(fake->reset_calls, resets_before + 1);
  EXPECT_EQ(fake->last_hold, (std::vector<double>{0.1, 0.2}));
  EXPECT_EQ(core.command_history_.position, (std::vector<double>{0.1, 0.2}));
  EXPECT_EQ(core.command_history_.velocity, (std::vector<double>{0.05, -0.05}));
  EXPECT_TRUE(core.command_history_.velocity_valid);
}

TEST(JtacCoreCycleEntryTest, feedback_failure_decides_without_generating_stop_command)
{
  JtacCore core;
  prepare_running_core(core, {0.1, 0.2}, {0.0, 0.0});
  const size_t slot = activate_ledger_goal(core, 3);
  const std::vector<double> history_before = core.command_history_.position;
  const std::vector<double> last_commanded_before =
    core.last_commanded_.position;

  JointFeedbackSample bad = make_sample({0.1, 0.2});
  bad.positions[0] = std::numeric_limits<double>::quiet_NaN();
  ExecutionTrace trace;
  EXPECT_EQ(
    core.ingest_cycle_feedback(bad, 0.01, trace),
    CycleStatus::FeedbackUnavailable);
  EXPECT_EQ(trace.kind, TraceKind::Anomaly);
  EXPECT_EQ(trace.reason, static_cast<int32_t>(StopReason::FeedbackStale));
  EXPECT_EQ(
    trace.stop_failure_reason,
    static_cast<int32_t>(StopReason::StopNotAvailable));

  // 反馈失效直接用“停止未确认”结案，不启动停止运行、不生成停止命令。
  auto * context = core.goal_ledger_.context(slot);
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(context->outcome, GoalOutcome::Aborted);
  EXPECT_EQ(context->original_reason, StopReason::FeedbackStale);
  EXPECT_EQ(context->stop_failure_reason, StopReason::StopNotAvailable);
  EXPECT_TRUE(context->stop_unconfirmed);
  EXPECT_FALSE(core.stop_runtime_.active);
  EXPECT_EQ(core.command_history_.position, history_before);
  EXPECT_EQ(core.last_commanded_.position, last_commanded_before);
  // 状态机不被这次结案推进（仍在运行/停止前状态）。
  EXPECT_EQ(
    core.state_machine_.state(), admittance_controller::ExecutionState::Running);
}

TEST(JtacCoreDecisionTest, cancel_wins_over_parameter_version_change)
{
  JtacCore core;
  prepare_running_core(core, {0.1, 0.2}, {0.0, 0.0});
  const auto goal = start_running_goal(core);
  // 同时存在取消与参数版本变化：取消先处理，第一原因必须是 Cancel。
  core.parameter_version_.fetch_add(1, std::memory_order_acq_rel);

  TestCycleInputSource input;
  ExecutionTrace trace;
  CycleScratch scratch;
  ASSERT_EQ(
    core.select_cycle_output(
      0.01, true, &goal.cancel, input, trace, scratch),
    CycleStatus::Ok);
  EXPECT_TRUE(scratch.stop_requested);
  EXPECT_EQ(scratch.pending_outcome, GoalOutcome::Cancelled);
  EXPECT_EQ(scratch.pending_reason, StopReason::Cancel);
  EXPECT_EQ(core.stop_runtime_.task_reason, StopReason::Cancel);
  EXPECT_EQ(
    core.state_machine_.state(), admittance_controller::ExecutionState::Stopping);
}

TEST(JtacCoreDecisionTest, path_violation_wins_over_following_when_both_fail)
{
  JtacCore core;
  prepare_running_core(core, {0.0, 0.0});
  const auto goal = start_running_goal(core);
  enable_position_tolerances(core, *goal.context, 0.01, 0.01);
  // 反馈同时偏离名义参考与最后写入命令：两者都超限，路径原因优先。
  core.feedback_ = {1.0, 1.0};
  core.actual_velocities_ = {0.0, 0.0};
  core.velocity_source_ = VelocitySource::Hardware;
  core.last_written_positions_ = {0.0, 0.0};

  ConstantReferenceHookUser hook_user{&core, 0.0};
  const auto hook = constant_reference_hook(hook_user);
  TestCycleInputSource input;
  ExecutionTrace trace;
  CycleScratch scratch;
  ASSERT_EQ(
    core.select_cycle_output(
      0.01, false, nullptr, input, trace, scratch, hook),
    CycleStatus::Ok);
  EXPECT_TRUE(scratch.stop_requested);
  EXPECT_EQ(scratch.pending_reason, StopReason::PathToleranceViolation);
  EXPECT_EQ(scratch.detail.reason, StopReason::PathToleranceViolation);
  EXPECT_EQ(core.stop_runtime_.task_reason, StopReason::PathToleranceViolation);
  EXPECT_NE(trace.path_check, 0);
  EXPECT_NE(trace.following_check, 0);
  EXPECT_EQ(
    core.state_machine_.state(), admittance_controller::ExecutionState::Stopping);
}

TEST(JtacCoreDecisionTest, cancel_wins_over_endpoint_wait_timeout)
{
  // 无取消：末端等待超限产生 GoalTimeToleranceViolation。
  {
    JtacCore core;
    prepare_running_core(core, {0.0, 0.0});
    const auto goal = start_running_goal(core, GoalPhase::EndpointWait);
    // 路径/跟随容差缓冲存在但未启用；目标容差故意不满足。
    goal.context->tolerances.path.resize(core.joint_names_.size());
    goal.context->tolerances.following.resize(core.joint_names_.size());
    goal.context->tolerances.goal.resize(core.joint_names_.size());
    for (size_t joint = 0; joint < core.joint_names_.size(); ++joint)
    {
      goal.context->tolerances.goal[joint].position.enabled = true;
      goal.context->tolerances.goal[joint].position.value = 0.001;
      goal.context->tolerances.goal[joint].position.source =
        ToleranceSource::Action;
    }
    goal.context->tolerances.action_goal_time_tolerance = 0.01;
    goal.context->wait_elapsed = 1.0;
    core.feedback_ = {0.5, 0.5};
    core.actual_velocities_ = {0.0, 0.0};
    core.velocity_source_ = VelocitySource::Hardware;

    TestCycleInputSource input;
    ExecutionTrace trace;
    CycleScratch scratch;
    ASSERT_EQ(
      core.select_cycle_output(
        0.01, false, nullptr, input, trace, scratch),
      CycleStatus::Ok);
    EXPECT_EQ(scratch.pending_reason, StopReason::GoalTimeToleranceViolation);
  }

  // 同一周期同时取消：取消先处理，超时原因不能抢先。
  {
    JtacCore core;
    prepare_running_core(core, {0.0, 0.0});
    const auto goal = start_running_goal(core, GoalPhase::EndpointWait);
    // 路径/跟随容差缓冲存在但未启用；目标容差故意不满足。
    goal.context->tolerances.path.resize(core.joint_names_.size());
    goal.context->tolerances.following.resize(core.joint_names_.size());
    goal.context->tolerances.goal.resize(core.joint_names_.size());
    for (size_t joint = 0; joint < core.joint_names_.size(); ++joint)
    {
      goal.context->tolerances.goal[joint].position.enabled = true;
      goal.context->tolerances.goal[joint].position.value = 0.001;
      goal.context->tolerances.goal[joint].position.source =
        ToleranceSource::Action;
    }
    goal.context->tolerances.action_goal_time_tolerance = 0.01;
    goal.context->wait_elapsed = 1.0;
    core.feedback_ = {0.5, 0.5};
    core.actual_velocities_ = {0.0, 0.0};
    core.velocity_source_ = VelocitySource::Hardware;

    TestCycleInputSource input;
    ExecutionTrace trace;
    CycleScratch scratch;
    ASSERT_EQ(
      core.select_cycle_output(
        0.01, true, &goal.cancel, input, trace, scratch),
      CycleStatus::Ok);
    EXPECT_TRUE(scratch.stop_requested);
    EXPECT_EQ(scratch.pending_reason, StopReason::Cancel);
    EXPECT_EQ(core.stop_runtime_.task_reason, StopReason::Cancel);
    // 进入停止后等待时钟由 mark_waiting_stop_result 清零；超时原因未覆盖取消。
    EXPECT_EQ(
      goal.context->phase, GoalPhase::WaitingStopResult);
  }
}
}  // namespace


TEST(JtacCoreWriteAttemptTest, normal_accept_writes_once)
{
  JtacCore core;
  prepare_running_core(core, {0.1, 0.2}, {0.3, -0.2});
  core.last_written_positions_ = {0.1, 0.2};
  core.command_positions_ = {0.5, 0.6};
  core.command_velocities_ = {0.1, 0.1};
  core.command_accelerations_ = {0.0, 0.0};

  CycleScratch scratch;
  scratch.source = OutputSource::Trajectory;
  scratch.require_normal_tracking = true;
  ScriptedWriteAttempts writes{&core, {true}, {}, -1};
  ExecutionTrace trace;
  ASSERT_EQ(
    core.execute_write_attempts(0.01, trace, scratch, writes.hook()),
    CycleStatus::Ok);
  EXPECT_TRUE(scratch.write_ok);
  EXPECT_EQ(writes.calls, 1u);
  EXPECT_EQ(writes.attempt_positions[0], (std::vector<double>{0.5, 0.6}));
  EXPECT_EQ(scratch.source, OutputSource::Trajectory);
  EXPECT_TRUE(trace.candidate_write_ok);
  EXPECT_FALSE(core.stop_runtime_.active);
}

TEST(JtacCoreWriteAttemptTest, normal_reject_falls_back_to_stop_in_same_cycle)
{
  JtacCore core;
  prepare_running_core(core, {0.1, 0.2}, {0.3, -0.2});
  core.last_written_positions_ = {0.1, 0.2};
  core.command_positions_ = {0.5, 0.6};

  CycleScratch scratch;
  scratch.source = OutputSource::Trajectory;
  scratch.require_normal_tracking = true;
  ScriptedWriteAttempts writes{
    &core, {false, true}, {admittance_controller::StopReason::NumericalFailure},
    -1};
  ExecutionTrace trace;
  ASSERT_EQ(
    core.execute_write_attempts(0.01, trace, scratch, writes.hook()),
    CycleStatus::Ok);
  EXPECT_TRUE(scratch.write_ok);
  EXPECT_EQ(writes.calls, 2u);
  EXPECT_EQ(scratch.source, OutputSource::Stopping);
  EXPECT_FALSE(trace.candidate_write_ok);
  EXPECT_EQ(scratch.pending_reason, StopReason::NumericalFailure);
  // 第二个尝试是同一周期生成的停止减速命令（来自最后写入历史）。
  EXPECT_NEAR(writes.attempt_positions[1][0], 0.1 + 0.29 * 0.01, 1e-12);
  EXPECT_NEAR(writes.attempt_positions[1][1], 0.2 - 0.19 * 0.01, 1e-12);
  EXPECT_NEAR(core.stop_state_.elapsed_time, 0.01, 1e-12);
  EXPECT_EQ(core.command_history_.position, writes.attempt_positions[1]);
}

TEST(JtacCoreWriteAttemptTest, stop_reject_falls_back_to_fault_hold)
{
  JtacCore core;
  prepare_running_core(core, {0.1, 0.2});
  core.last_written_positions_ = {0.1, 0.2};
  core.command_positions_ = {0.5, 0.6};

  CycleScratch scratch;
  scratch.source = OutputSource::Trajectory;
  scratch.require_normal_tracking = true;
  ScriptedWriteAttempts writes{
    &core, {false, false, true},
    {admittance_controller::StopReason::NumericalFailure,
      admittance_controller::StopReason::StopNotAvailable},
    -1};
  ExecutionTrace trace;
  ASSERT_EQ(
    core.execute_write_attempts(0.01, trace, scratch, writes.hook()),
    CycleStatus::Ok);
  EXPECT_TRUE(scratch.write_ok);
  EXPECT_EQ(writes.calls, 3u);
  EXPECT_EQ(scratch.source, OutputSource::Fault);
  // 每次尝试的原因分别保留：任务原因与停止失败原因不混用。
  EXPECT_EQ(scratch.pending_reason, StopReason::NumericalFailure);
  EXPECT_TRUE(scratch.pending_stop_failure);
  EXPECT_EQ(scratch.pending_stop_failure_reason, StopReason::StopNotAvailable);
  EXPECT_EQ(
    trace.stop_failure_reason,
    static_cast<int32_t>(StopReason::StopNotAvailable));
  // 故障保持命令来自最后一条成功写入（此处仍为初始历史点）。
  EXPECT_EQ(writes.attempt_positions[2], (std::vector<double>{0.1, 0.2}));
}

TEST(JtacCoreWriteAttemptTest, all_attempts_rejected_never_fake_write_success)
{
  JtacCore core;
  prepare_running_core(core, {0.1, 0.2});
  core.last_written_positions_ = {0.1, 0.2};
  core.command_positions_ = {0.5, 0.6};

  CycleScratch scratch;
  scratch.source = OutputSource::Trajectory;
  scratch.require_normal_tracking = true;
  ScriptedWriteAttempts writes{
    &core, {false, false, false},
    {admittance_controller::StopReason::NumericalFailure,
      admittance_controller::StopReason::StopNotAvailable,
      admittance_controller::StopReason::WriteFailure},
    -1};
  ExecutionTrace trace;
  ASSERT_EQ(
    core.execute_write_attempts(0.01, trace, scratch, writes.hook()),
    CycleStatus::Ok);
  EXPECT_FALSE(scratch.write_ok);
  EXPECT_EQ(writes.calls, 3u);
  EXPECT_EQ(scratch.source, OutputSource::Fault);
  // 没有成功写入：正式历史与最后写入位置保持原值。
  EXPECT_EQ(core.last_written_positions_, (std::vector<double>{0.1, 0.2}));
  EXPECT_EQ(core.command_history_.position, (std::vector<double>{0.1, 0.2}));
}

TEST(JtacCoreWriteAttemptTest, stop_write_accepted_survives_commit_failure)
{
  JtacCore core;
  prepare_running_core(core, {0.1, 0.2}, {0.3, -0.2});
  core.last_written_positions_ = {0.1, 0.2};
  core.command_positions_ = {0.5, 0.6};

  CycleScratch scratch;
  scratch.source = OutputSource::Trajectory;
  scratch.require_normal_tracking = true;
  // 第 2 次尝试（停止命令）写入成功，但随后停止候选提交失败。
  ScriptedWriteAttempts writes{
    &core, {false, true, true},
    {admittance_controller::StopReason::NumericalFailure}, 1};
  ExecutionTrace trace;
  ASSERT_EQ(
    core.execute_write_attempts(0.01, trace, scratch, writes.hook()),
    CycleStatus::Ok);
  EXPECT_TRUE(scratch.write_ok);
  EXPECT_EQ(writes.calls, 3u);
  EXPECT_EQ(scratch.source, OutputSource::Fault);
  // 停止命令实际已被接受：最后写入位置反映该命令，故障保持从它衔接。
  EXPECT_EQ(core.last_written_positions_, writes.attempt_positions[1]);
  EXPECT_EQ(writes.attempt_positions[2], writes.attempt_positions[1]);
  EXPECT_TRUE(scratch.pending_stop_failure);
  EXPECT_EQ(scratch.pending_stop_failure_reason, StopReason::StopNotAvailable);
}

TEST(JtacCoreWriteAttemptTest, ft_failure_before_candidate_never_writes_normal_command)
{
  JtacCore core;
  auto admittance = std::make_unique<FakeAdmittanceInput>();
  FakeAdmittanceInput * fake = admittance.get();
  fake->sensor_name_ = "ft_link";
  core.set_admittance_input(std::move(admittance));
  ASSERT_TRUE(core.configure(make_configuration(true, true)).ok());
  ASSERT_TRUE(core.activate(make_sample({0.0, 0.0}, {0.0, 0.0})).ok());
  admittance_controller::TransitionConditions conditions;
  conditions.reference_synced = true;
  conditions.blocking_fault = false;
  core.state_machine_.handle(
    admittance_controller::ExecutionEvent::StartRequested, conditions);
  ASSERT_EQ(
    core.state_machine_.state(), admittance_controller::ExecutionState::Running);
  const auto goal = start_running_goal(core);
  goal.context->tolerances.path.resize(core.joint_names_.size());
  goal.context->tolerances.following.resize(core.joint_names_.size());

  ConstantReferenceHookUser hook_user{&core, 0.0};
  const auto sampling_hook = constant_reference_hook(hook_user);
  BadFtCycleInputSource input;
  ExecutionTrace trace;
  CycleScratch scratch;
  ASSERT_EQ(
    core.select_cycle_output(
      0.01, false, nullptr, input, trace, scratch, sampling_hook),
    CycleStatus::Ok);
  EXPECT_TRUE(scratch.stop_requested);
  EXPECT_EQ(scratch.pending_reason, StopReason::FtInputInvalid);
  EXPECT_EQ(scratch.source, OutputSource::Stopping);

  ScriptedWriteAttempts writes{&core, {true}, {}, -1};
  ASSERT_EQ(
    core.execute_write_attempts(0.01, trace, scratch, writes.hook()),
    CycleStatus::Ok);
  // 只有停止命令被尝试；正常候选未生成，不能写入不存在的命令。
  EXPECT_EQ(writes.calls, 1u);
  EXPECT_FALSE(trace.candidate_write_attempted);
}



TEST(JtacCoreCommitTest, normal_accept_commits_tau_and_admittance_once)
{
  JtacCore core;
  auto admittance = std::make_unique<FakeAdmittanceInput>();
  FakeAdmittanceInput * fake = admittance.get();
  core.set_admittance_input(std::move(admittance));
  ASSERT_TRUE(core.configure(make_configuration(true, true)).ok());
  ASSERT_TRUE(core.activate(make_sample({0.0, 0.0}, {0.0, 0.0})).ok());
  admittance_controller::TransitionConditions conditions;
  conditions.reference_synced = true;
  conditions.blocking_fault = false;
  core.state_machine_.handle(
    admittance_controller::ExecutionEvent::StartRequested, conditions);
  const auto goal = start_running_goal(core);
  core.admittance_candidate_prepared_ = true;

  CycleScratch scratch;
  scratch.source = OutputSource::Trajectory;
  scratch.commit_trajectory_progress = true;
  scratch.progress_time = 0.5;
  scratch.progress_segment = 1;
  scratch.write_ok = true;
  ExecutionTrace trace;
  trace.first_sample = true;
  SnapshotCaptureCounter capture;
  const auto completion =
    core.complete_cycle(0.01, trace, scratch, capture.hook());

  EXPECT_EQ(completion.status, CycleStatus::Ok);
  EXPECT_EQ(completion.exit_state, CycleExitState::None);
  EXPECT_DOUBLE_EQ(goal.context->trajectory_time, 0.5);
  EXPECT_EQ(goal.context->segment_index, 1u);
  EXPECT_EQ(trace.kind, TraceKind::FirstCommit);
  EXPECT_TRUE(trace.committed);
  EXPECT_EQ(fake->commit_calls, 1);
  EXPECT_FALSE(core.admittance_candidate_prepared_);
  EXPECT_EQ(capture.calls, 1);
  EXPECT_FALSE(capture.final);
  EXPECT_TRUE(capture.candidate_valid);
  EXPECT_TRUE(capture.candidate_committed);
  EXPECT_EQ(capture.kind, DiagnosticEventKind::None);
}

TEST(JtacCoreCommitTest, stop_cycle_does_not_commit_trajectory_or_admittance)
{
  JtacCore core;
  prepare_running_core(core, {0.1, 0.2}, {0.3, -0.2});
  const auto goal = start_running_goal(core);
  admittance_controller::FaultDetail detail;
  ASSERT_TRUE(core.start_controlled_stop(
    GoalOutcome::Cancelled, StopReason::Cancel, nullptr, detail));

  CycleScratch scratch;
  scratch.source = OutputSource::Stopping;
  ScriptedWriteAttempts writes{&core, {true}, {}, -1};
  ExecutionTrace trace;
  ASSERT_EQ(
    core.execute_write_attempts(0.01, trace, scratch, writes.hook()),
    CycleStatus::Ok);
  SnapshotCaptureCounter capture;
  const auto completion =
    core.complete_cycle(0.01, trace, scratch, capture.hook());

  EXPECT_EQ(completion.status, CycleStatus::Ok);
  EXPECT_EQ(completion.exit_state, CycleExitState::None);
  EXPECT_DOUBLE_EQ(goal.context->trajectory_time, 0.0);
  EXPECT_EQ(goal.context->segment_index, 0u);
  EXPECT_FALSE(trace.committed);
  EXPECT_EQ(
    core.state_machine_.state(), admittance_controller::ExecutionState::Stopping);
  EXPECT_EQ(
    core.state_machine_.phase(), admittance_controller::StopPhase::Generated);
  EXPECT_EQ(capture.calls, 0);
}

TEST(JtacCoreCommitTest, confirmed_stop_decides_success_once_and_captures_result)
{
  JtacCore core;
  prepare_running_core(core, {0.4, -0.3});
  const auto goal = start_running_goal(core);
  goal.context->tolerances.goal.resize(core.joint_names_.size());
  goal.context->tolerances.completion.resize(core.joint_names_.size());
  core.feedback_ = {0.4, -0.3};
  core.actual_velocities_ = {0.0, 0.0};
  core.velocity_source_ = VelocitySource::Hardware;
  core.last_written_positions_ = {0.4, -0.3};
  core.stop_settle_duration_ = 0.0;

  admittance_controller::FaultDetail detail;
  ASSERT_TRUE(core.start_controlled_stop(
    GoalOutcome::Succeeded, StopReason::None, nullptr, detail));
  CycleScratch scratch;
  scratch.source = OutputSource::Stopping;
  ScriptedWriteAttempts writes{&core, {true}, {}, -1};
  ExecutionTrace trace;
  ASSERT_EQ(
    core.execute_write_attempts(0.01, trace, scratch, writes.hook()),
    CycleStatus::Ok);

  SnapshotCaptureCounter capture;
  const auto completion =
    core.complete_cycle(0.01, trace, scratch, capture.hook());
  EXPECT_EQ(completion.status, CycleStatus::Ok);
  EXPECT_EQ(completion.exit_state, CycleExitState::Stopped);
  EXPECT_EQ(
    core.state_machine_.state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(
    core.state_machine_.phase(), admittance_controller::StopPhase::Confirmed);
  auto * context = core.goal_ledger_.context(goal.slot);
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(context->outcome, GoalOutcome::Succeeded);
  EXPECT_EQ(context->original_reason, StopReason::None);
  EXPECT_TRUE(core.goal_ledger_.is_ready(goal.slot));
  EXPECT_FALSE(core.goal_ledger_.has_active_goal());
  EXPECT_FALSE(core.stop_runtime_.active);
  EXPECT_EQ(capture.calls, 1);
  EXPECT_TRUE(capture.final);
  EXPECT_EQ(capture.kind, DiagnosticEventKind::Result);
}

TEST(JtacCoreCommitTest, hold_baseline_failure_downgrades_success)
{
  JtacCore core;
  auto admittance = std::make_unique<FakeAdmittanceInput>();
  FakeAdmittanceInput * fake = admittance.get();
  core.set_admittance_input(std::move(admittance));
  ASSERT_TRUE(core.configure(make_configuration(true, true)).ok());
  ASSERT_TRUE(core.activate(make_sample({0.4, -0.3}, {0.0, 0.0})).ok());
  admittance_controller::TransitionConditions conditions;
  conditions.reference_synced = true;
  conditions.blocking_fault = false;
  core.state_machine_.handle(
    admittance_controller::ExecutionEvent::StartRequested, conditions);
  const auto goal = start_running_goal(core);
  goal.context->tolerances.goal.resize(core.joint_names_.size());
  goal.context->tolerances.completion.resize(core.joint_names_.size());
  core.feedback_ = {0.4, -0.3};
  core.actual_velocities_ = {0.0, 0.0};
  core.velocity_source_ = VelocitySource::Hardware;
  core.last_written_positions_ = {0.4, -0.3};
  core.stop_settle_duration_ = 0.0;

  admittance_controller::FaultDetail detail;
  ASSERT_TRUE(core.start_controlled_stop(
    GoalOutcome::Succeeded, StopReason::None, nullptr, detail));
  CycleScratch scratch;
  scratch.source = OutputSource::Stopping;
  ScriptedWriteAttempts writes{&core, {true}, {}, -1};
  ExecutionTrace trace;
  ASSERT_EQ(
    core.execute_write_attempts(0.01, trace, scratch, writes.hook()),
    CycleStatus::Ok);

  // 建立保持基准失败：不能继续报告成功。
  fake->reset_result = false;
  SnapshotCaptureCounter capture;
  const auto completion =
    core.complete_cycle(0.01, trace, scratch, capture.hook());
  EXPECT_EQ(completion.exit_state, CycleExitState::Stopped);
  auto * context = core.goal_ledger_.context(goal.slot);
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(context->outcome, GoalOutcome::Aborted);
  EXPECT_EQ(context->original_reason, StopReason::ExecutionNotReady);
  EXPECT_EQ(capture.calls, 1);
}

TEST(JtacCoreCommitTest, stop_timeout_reports_stop_failure_not_cancel)
{
  JtacCore core;
  prepare_running_core(core, {0.1, 0.2}, {0.3, -0.2});
  const auto goal = start_running_goal(core);
  core.stop_timeout_ = 0.0;

  admittance_controller::FaultDetail detail;
  ASSERT_TRUE(core.start_controlled_stop(
    GoalOutcome::Cancelled, StopReason::Cancel, nullptr, detail));
  CycleScratch scratch;
  scratch.source = OutputSource::Stopping;
  ScriptedWriteAttempts writes{&core, {true}, {}, -1};
  ExecutionTrace trace;
  ASSERT_EQ(
    core.execute_write_attempts(0.01, trace, scratch, writes.hook()),
    CycleStatus::Ok);

  SnapshotCaptureCounter capture;
  const auto completion =
    core.complete_cycle(0.01, trace, scratch, capture.hook());
  EXPECT_EQ(completion.status, CycleStatus::Ok);
  EXPECT_EQ(completion.exit_state, CycleExitState::Fault);
  auto * context = core.goal_ledger_.context(goal.slot);
  ASSERT_NE(context, nullptr);
  // 停止未确认：不能把取消报告为正常完成。
  EXPECT_EQ(context->outcome, GoalOutcome::Aborted);
  EXPECT_EQ(context->original_reason, StopReason::Cancel);
  EXPECT_EQ(context->stop_failure_reason, StopReason::StopConfirmationTimeout);
  EXPECT_TRUE(context->stop_unconfirmed);
  EXPECT_EQ(capture.calls, 1);
  EXPECT_TRUE(capture.final);
  EXPECT_EQ(capture.kind, DiagnosticEventKind::Result);
}

TEST(JtacCoreCommitTest, commit_failure_result_keeps_accepted_write)
{
  JtacCore core;
  prepare_running_core(core, {0.1, 0.2}, {0.3, -0.2});
  const auto goal = start_running_goal(core);
  core.last_written_positions_ = {0.1, 0.2};
  core.command_positions_ = {0.5, 0.6};

  CycleScratch scratch;
  scratch.source = OutputSource::Trajectory;
  scratch.require_normal_tracking = true;
  ScriptedWriteAttempts writes{
    &core, {false, true, true},
    {admittance_controller::StopReason::NumericalFailure}, 1};
  ExecutionTrace trace;
  ASSERT_EQ(
    core.execute_write_attempts(0.01, trace, scratch, writes.hook()),
    CycleStatus::Ok);
  const auto accepted_stop = core.last_written_positions_;

  SnapshotCaptureCounter capture;
  const auto completion =
    core.complete_cycle(0.01, trace, scratch, capture.hook());
  EXPECT_EQ(completion.status, CycleStatus::Ok);
  EXPECT_EQ(completion.exit_state, CycleExitState::Fault);
  auto * context = core.goal_ledger_.context(goal.slot);
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(context->outcome, GoalOutcome::Aborted);
  EXPECT_TRUE(context->stop_unconfirmed);
  // 已接受的停止写入不能被后续提交失败抹掉。
  EXPECT_EQ(core.last_written_positions_, accepted_stop);
  EXPECT_EQ(capture.calls, 1);
  EXPECT_EQ(capture.kind, DiagnosticEventKind::Result);
}



TEST(JtacCoreUpdateTest, hold_cycle_calls_sink_once_and_fills_trace)
{
  JtacCore core;
  ASSERT_TRUE(core.configure(make_configuration()).ok());
  ASSERT_TRUE(core.activate(make_sample({0.1, 0.2}, {0.0, 0.0})).ok());

  CycleClock clock;
  clock.dt_seconds = 0.01;
  clock.cycle_index = 7;
  clock.scheduled_now_ns = 123;
  CycleInput input;
  JointFeedbackSample feedback = make_sample({0.1, 0.2}, {0.0, 0.0});
  TestCycleInputSource source;
  input.joint_feedback = &feedback;
  input.input_source = &source;
  ExecutionTrace trace;
  input.trace = &trace;
  CountingCommandSink sink;
  sink.result.outcome = WriteOutcome::Accepted;

  EXPECT_EQ(core.update(clock, input, sink), CycleStatus::Ok);
  EXPECT_EQ(sink.calls, 1);
  EXPECT_EQ(sink.positions, (std::vector<double>{0.1, 0.2}));
  EXPECT_EQ(trace.cycle, 7u);
  EXPECT_TRUE(trace.write_ok);
  EXPECT_EQ(trace.execution_state, static_cast<int32_t>(
    admittance_controller::ExecutionState::Hold));
  EXPECT_EQ(trace.output_source, static_cast<uint8_t>(OutputSource::Hold));
  EXPECT_EQ(core.written_command_sequence_, 1u);
  EXPECT_EQ(core.cycle_exit_state(), CycleExitState::None);
}

TEST(JtacCoreUpdateTest, invalid_period_never_writes_and_does_not_advance)
{
  JtacCore core;
  ASSERT_TRUE(core.configure(make_configuration()).ok());
  ASSERT_TRUE(core.activate(make_sample({0.1, 0.2}, {0.0, 0.0})).ok());
  const uint64_t state_sequence = core.state_machine_.sequence();
  const uint64_t history_sequence = core.command_history_.sequence;

  CycleClock clock;
  clock.dt_seconds = 0.0;
  CycleInput input;
  JointFeedbackSample feedback = make_sample({0.1, 0.2});
  TestCycleInputSource source;
  input.joint_feedback = &feedback;
  input.input_source = &source;
  ExecutionTrace trace;
  input.trace = &trace;
  CountingCommandSink sink;

  EXPECT_EQ(core.update(clock, input, sink), CycleStatus::InvalidPeriod);
  EXPECT_EQ(sink.calls, 0);
  EXPECT_EQ(trace.kind, TraceKind::PeriodAnomaly);
  EXPECT_EQ(core.state_machine_.sequence(), state_sequence);
  EXPECT_EQ(core.command_history_.sequence, history_sequence);
  EXPECT_EQ(core.written_command_sequence_, 0u);
}

TEST(JtacCoreUpdateTest, stopping_cycle_advances_once_per_core_entry)
{
  JtacCore core;
  prepare_running_core(core, {0.1, 0.2});  // 零速度历史
  static_cast<void>(start_running_goal(core));
  admittance_controller::FaultDetail detail;
  ASSERT_TRUE(core.start_controlled_stop(
    GoalOutcome::Cancelled, StopReason::Cancel, nullptr, detail));

  CycleClock clock;
  clock.dt_seconds = 0.01;
  clock.cycle_index = 3;
  CycleInput input;
  JointFeedbackSample feedback = make_sample({0.1, 0.2}, {0.0, 0.0});
  TestCycleInputSource source;
  input.joint_feedback = &feedback;
  input.input_source = &source;
  ExecutionTrace trace;
  input.trace = &trace;
  CountingCommandSink sink;
  sink.result.outcome = WriteOutcome::Accepted;

  EXPECT_EQ(core.update(clock, input, sink), CycleStatus::Ok);
  EXPECT_EQ(sink.calls, 1);
  // 一次核心入口只推进一个 dt，不重复推进停止时间。
  EXPECT_NEAR(core.stop_runtime_.elapsed, 0.01, 1e-12);
  EXPECT_EQ(trace.output_source, static_cast<uint8_t>(OutputSource::Stopping));
  // 零初速度：停止曲线在起点完成，写入成功后同时推进到 Confirming。
  EXPECT_EQ(
    core.state_machine_.phase(), admittance_controller::StopPhase::Confirming);
}

TEST(JtacCoreUpdateTest, feedback_failure_maps_to_error_without_write)
{
  JtacCore core;
  ASSERT_TRUE(core.configure(make_configuration()).ok());
  ASSERT_TRUE(core.activate(make_sample({0.1, 0.2}, {0.0, 0.0})).ok());

  CycleClock clock;
  clock.dt_seconds = 0.01;
  CycleInput input;
  JointFeedbackSample feedback = make_sample({0.1, 0.2});
  feedback.positions[0] = std::numeric_limits<double>::quiet_NaN();
  TestCycleInputSource source;
  input.joint_feedback = &feedback;
  input.input_source = &source;
  ExecutionTrace trace;
  input.trace = &trace;
  CountingCommandSink sink;

  EXPECT_EQ(core.update(clock, input, sink), CycleStatus::FeedbackUnavailable);
  EXPECT_EQ(sink.calls, 0);
  EXPECT_EQ(trace.kind, TraceKind::Anomaly);
  EXPECT_EQ(core.cycle_exit_state(), CycleExitState::None);
}



TEST(JtacCoreFullLoopTest, normal_goal_with_real_admittance_runtime)
{
  jtac_test::PureCoreGoalOptions options;
  options.joint_count = 6;
  options.enable_admittance = true;
  jtac_test::PureCoreGoalRunner runner(options);
  ASSERT_TRUE(runner.setup()) << runner.setup_error();
  int cycles = 0;
  while (!runner.finished() && cycles < static_cast<int>(options.max_cycles))
  {
    ASSERT_EQ(runner.step(), CycleStatus::Ok);
    ++cycles;
  }
  ASSERT_TRUE(runner.finished());
  const auto result = runner.result();
  EXPECT_EQ(result.outcome, GoalOutcome::Succeeded);
  EXPECT_GT(result.admittance_prepares, 0);
  EXPECT_GT(result.admittance_commits, 0);
  EXPECT_GT(result.sink_calls, 0);
  bool saw_correction = false;
  for (const auto & cycle : result.cycles)
  {
    saw_correction = saw_correction || std::abs(cycle.correction_position0) > 1e-9;
  }
  EXPECT_TRUE(saw_correction);
}



namespace
{
double percentile_us(std::vector<double> values, double fraction)
{
  if (values.empty())
  {
    return 0.0;
  }
  std::sort(values.begin(), values.end());
  const size_t index = std::min(
    values.size() - 1,
    static_cast<size_t>(std::floor(fraction * static_cast<double>(values.size() - 1))));
  return values[index];
}

double mean_us(const std::vector<double> & values)
{
  if (values.empty())
  {
    return 0.0;
  }
  double total = 0.0;
  for (const double value : values)
  {
    total += value;
  }
  return total / static_cast<double>(values.size());
}

double max_us(const std::vector<double> & values)
{
  return values.empty() ? 0.0 : *std::max_element(values.begin(), values.end());
}
}  // namespace

TEST(JtacCoreFullLoopTest, cancel_goal_reaches_stopped_cancelled)
{
  jtac_test::PureCoreGoalOptions options;
  options.joint_count = 6;
  options.enable_admittance = true;
  options.cancel_cycle = 10;
  jtac_test::PureCoreGoalRunner runner(options);
  ASSERT_TRUE(runner.setup()) << runner.setup_error();
  int cycles = 0;
  bool saw_stopping = false;
  while (!runner.finished() && cycles < static_cast<int>(options.max_cycles))
  {
    ASSERT_EQ(runner.step(), CycleStatus::Ok);
    saw_stopping = saw_stopping ||
      runner.core().state_machine_.state() ==
      admittance_controller::ExecutionState::Stopping;
    ++cycles;
  }
  ASSERT_TRUE(runner.finished());
  const auto result = runner.result();
  EXPECT_TRUE(saw_stopping);
  EXPECT_EQ(result.outcome, GoalOutcome::Cancelled);
  EXPECT_EQ(result.reason, StopReason::Cancel);
  EXPECT_EQ(
    runner.core().state_machine_.state(),
    admittance_controller::ExecutionState::Hold);
}

TEST(JtacCoreFullLoopTest, fault_then_recovery_reaches_success)
{
  jtac_test::PureCoreGoalOptions options;
  options.joint_count = 6;
  options.enable_admittance = true;
  options.fail_sampling_cycle = 15;
  jtac_test::PureCoreGoalRunner runner(options);
  ASSERT_TRUE(runner.setup()) << runner.setup_error();
  int cycles = 0;
  while (!runner.finished() && cycles < static_cast<int>(options.max_cycles))
  {
    ASSERT_EQ(runner.step(), CycleStatus::Ok);
    ++cycles;
  }
  ASSERT_TRUE(runner.finished());
  auto fault_result = runner.result();
  EXPECT_EQ(fault_result.outcome, GoalOutcome::Aborted);
  EXPECT_EQ(fault_result.reason, StopReason::NumericalFailure);
  EXPECT_EQ(
    runner.core().state_machine_.state(),
    admittance_controller::ExecutionState::Hold);

  ASSERT_TRUE(runner.start_next_goal()) << runner.setup_error();
  cycles = 0;
  while (!runner.finished() && cycles < static_cast<int>(options.max_cycles))
  {
    ASSERT_EQ(runner.step(), CycleStatus::Ok);
    ++cycles;
  }
  ASSERT_TRUE(runner.finished());
  const auto recovered = runner.result();
  EXPECT_EQ(recovered.outcome, GoalOutcome::Succeeded);
  EXPECT_EQ(
    runner.core().state_machine_.state(),
    admittance_controller::ExecutionState::Hold);
}

TEST(JtacCoreFullLoopTest, invalid_raw_wrench_rejects_candidate_and_stops)
{
  jtac_test::PureCoreGoalOptions options;
  options.joint_count = 6;
  options.enable_admittance = true;
  // 读取成功、六维值有限，但宿主声明该原始力视图无效。
  options.wrench_raw_valid = false;
  jtac_test::PureCoreGoalRunner runner(options);
  ASSERT_TRUE(runner.setup()) << runner.setup_error();

  ASSERT_EQ(runner.step(), CycleStatus::Ok);
  ASSERT_FALSE(runner.records().empty());
  const auto & first = runner.records().front();
  // 候选被拒绝后按既有规则在同一周期写入停止命令，而不是正常候选。
  EXPECT_EQ(first.source, static_cast<uint8_t>(OutputSource::Stopping));
  EXPECT_TRUE(first.write_attempted);
  EXPECT_FALSE(first.committed);
  EXPECT_EQ(first.trace_reason, static_cast<int>(StopReason::InvalidInput));

  int cycles = 1;
  while (!runner.finished() && cycles < static_cast<int>(options.max_cycles))
  {
    ASSERT_EQ(runner.step(), CycleStatus::Ok);
    ++cycles;
  }
  ASSERT_TRUE(runner.finished());
  const auto result = runner.result();
  EXPECT_EQ(result.outcome, GoalOutcome::Aborted);
  EXPECT_EQ(result.reason, StopReason::InvalidInput);
  // 导纳准备与提交都没有发生：无效力数据未进入滤波/积分。
  EXPECT_EQ(result.admittance_prepares, 0);
  EXPECT_EQ(result.admittance_commits, 0);
  EXPECT_GT(result.sink_calls, 0);
}

TEST(JtacCoreFullLoopTest, out_of_range_ft_sequence_rejects_candidate_and_stops)
{
  jtac_test::PureCoreGoalOptions options;
  options.joint_count = 6;
  options.enable_admittance = true;
  // 有限但超出 uint64 可表示范围；宿主仍声明 values_finite=true。
  options.ft_sequence = 1e30;
  options.ft_values_finite = true;
  jtac_test::PureCoreGoalRunner runner(options);
  ASSERT_TRUE(runner.setup()) << runner.setup_error();

  ASSERT_EQ(runner.step(), CycleStatus::Ok);
  ASSERT_FALSE(runner.records().empty());
  const auto & first = runner.records().front();
  EXPECT_EQ(first.source, static_cast<uint8_t>(OutputSource::Stopping));
  EXPECT_TRUE(first.write_attempted);
  EXPECT_FALSE(first.committed);
  EXPECT_EQ(first.trace_reason, static_cast<int>(StopReason::FtInputInvalid));

  int cycles = 1;
  while (!runner.finished() && cycles < static_cast<int>(options.max_cycles))
  {
    ASSERT_EQ(runner.step(), CycleStatus::Ok);
    ++cycles;
  }
  ASSERT_TRUE(runner.finished());
  const auto result = runner.result();
  EXPECT_EQ(result.outcome, GoalOutcome::Aborted);
  EXPECT_EQ(result.reason, StopReason::FtInputInvalid);
  EXPECT_EQ(result.admittance_prepares, 0);
  EXPECT_EQ(result.admittance_commits, 0);
  EXPECT_GT(result.sink_calls, 0);
}

TEST(JtacCoreFeedbackTest, default_update_emits_periodic_and_final_snapshots)
{
  // 不设置 event/result 回调：核心必须自行生成周期反馈、成功/取消/失败最终
  // 快照并锁存，纯核心入口不能只完成账本结案。
  const auto run_case = [](
    const jtac_test::PureCoreGoalOptions & options, GoalOutcome expected_outcome,
    StopReason expected_reason) {
      jtac_test::PureCoreGoalRunner runner(options);
      ASSERT_TRUE(runner.setup()) << runner.setup_error();
      bool saw_periodic = false;
      int cycles = 0;
      while (
        !runner.finished() && cycles < static_cast<int>(options.max_cycles))
      {
        ASSERT_EQ(runner.step(), CycleStatus::Ok);
        const auto latest = runner.core().feedback_buffer_.read();
        saw_periodic = saw_periodic || (latest.sequence != 0 && !latest.final);
        ++cycles;
      }
      ASSERT_TRUE(runner.finished());
      EXPECT_TRUE(saw_periodic);
      const auto result = runner.result();
      EXPECT_EQ(result.outcome, expected_outcome);
      EXPECT_EQ(result.reason, expected_reason);

      size_t final_slot = GoalLedger::kInvalidSlot;
      for (size_t slot = 0; slot < GoalLedger::kSlotCount; ++slot)
      {
        if (
          runner.core().final_feedback_sequences_[slot].load(
            std::memory_order_acquire) != 0)
        {
          final_slot = slot;
          break;
        }
      }
      ASSERT_NE(final_slot, GoalLedger::kInvalidSlot);
      const auto final_snapshot =
        runner.core().final_feedback_slots_[final_slot];
      EXPECT_TRUE(final_snapshot.final);
      EXPECT_TRUE(final_snapshot.event);
      EXPECT_EQ(
        static_cast<DiagnosticEventKind>(final_snapshot.event_kind),
        DiagnosticEventKind::Result);
      EXPECT_EQ(
        final_snapshot.sequence,
        runner.core().final_feedback_sequences_[final_slot].load(
          std::memory_order_acquire));
      EXPECT_GT(final_snapshot.goal_id, 0u);
      EXPECT_GT(final_snapshot.cycle_sequence, 0u);

      bool found_final_event = false;
      GoalFeedbackSnapshot event;
      while (runner.core().diagnostic_events_.pop(event))
      {
        found_final_event =
          found_final_event ||
          (event.final && event.sequence == final_snapshot.sequence);
      }
      EXPECT_TRUE(found_final_event);
    };

  jtac_test::PureCoreGoalOptions success;
  success.joint_count = 6;
  success.enable_admittance = true;
  success.duration = 1.0;
  run_case(success, GoalOutcome::Succeeded, StopReason::None);

  jtac_test::PureCoreGoalOptions cancel = success;
  cancel.cancel_cycle = 10;
  run_case(cancel, GoalOutcome::Cancelled, StopReason::Cancel);

  jtac_test::PureCoreGoalOptions failure = success;
  failure.fail_sampling_cycle = 15;
  run_case(failure, GoalOutcome::Aborted, StopReason::NumericalFailure);
}

TEST(JtacCoreFeedbackTest, candidate_rejection_event_is_generated_without_hooks)
{
  jtac_test::PureCoreGoalOptions options;
  options.joint_count = 6;
  options.enable_admittance = true;
  options.duration = 1.0;
  options.fail_normal_write_cycle = 10;
  jtac_test::PureCoreGoalRunner runner(options);
  ASSERT_TRUE(runner.setup()) << runner.setup_error();
  int cycles = 0;
  while (!runner.finished() && cycles < static_cast<int>(options.max_cycles))
  {
    ASSERT_EQ(runner.step(), CycleStatus::Ok);
    ++cycles;
  }
  ASSERT_TRUE(runner.finished());
  const auto result = runner.result();
  EXPECT_EQ(result.outcome, GoalOutcome::Aborted);
  EXPECT_EQ(result.reason, StopReason::WriteFailure);

  bool found_rejection = false;
  GoalFeedbackSnapshot event;
  while (runner.core().diagnostic_events_.pop(event))
  {
    if (static_cast<DiagnosticEventKind>(event.event_kind) !=
      DiagnosticEventKind::CandidateRejected)
    {
      continue;
    }
    found_rejection = true;
    EXPECT_TRUE(event.event);
    EXPECT_FALSE(event.final);
    EXPECT_TRUE(event.candidate_rejected);
    EXPECT_EQ(
      event.candidate_rejection.reason,
      static_cast<int32_t>(StopReason::WriteFailure));
    EXPECT_TRUE(event.admittance_candidate_valid);
    EXPECT_FALSE(event.admittance_candidate_committed);
    EXPECT_EQ(event.goal_id, 1u);
  }
  EXPECT_TRUE(found_rejection);

  // 注入周期必须记录“正常候选被拒 → 同周期停止回退”的完整尝试序列。
  const auto & records = runner.records();
  const jtac_test::PureCoreCycleRecord * injection = nullptr;
  for (const auto & record : records)
  {
    if (record.cycle == options.fail_normal_write_cycle + 1)
    {
      injection = &record;
      break;
    }
  }
  ASSERT_NE(injection, nullptr);
  ASSERT_GE(injection->write_attempt_count, 2u);
  EXPECT_TRUE(injection->write_attempts[0].require_normal_tracking);
  EXPECT_FALSE(injection->write_attempts[0].accepted);
  EXPECT_FALSE(injection->write_attempts[1].require_normal_tracking);
  EXPECT_TRUE(injection->write_attempts[1].accepted);
}

TEST(JtacCoreFeedbackTest, final_snapshot_retained_until_result_reclaim)
{
  jtac_test::PureCoreGoalOptions options;
  options.joint_count = 6;
  options.enable_admittance = true;
  options.duration = 0.5;
  jtac_test::PureCoreGoalRunner runner(options);
  ASSERT_TRUE(runner.setup()) << runner.setup_error();
  int cycles = 0;
  while (!runner.finished() && cycles < static_cast<int>(options.max_cycles))
  {
    ASSERT_EQ(runner.step(), CycleStatus::Ok);
    ++cycles;
  }
  ASSERT_TRUE(runner.finished());

  size_t old_slot = GoalLedger::kInvalidSlot;
  for (size_t slot = 0; slot < GoalLedger::kSlotCount; ++slot)
  {
    if (
      runner.core().final_feedback_sequences_[slot].load(
        std::memory_order_acquire) != 0)
    {
      old_slot = slot;
      break;
    }
  }
  ASSERT_NE(old_slot, GoalLedger::kInvalidSlot);
  const uint64_t old_sequence =
    runner.core().final_feedback_sequences_[old_slot].load(
    std::memory_order_acquire);
  const uint64_t old_goal_id = runner.core().final_feedback_slots_[old_slot].goal_id;

  // 旧结果尚未领取时启动新目标：旧槽位的最终快照不能被新目标覆盖。
  ASSERT_TRUE(runner.start_next_goal()) << runner.setup_error();
  cycles = 0;
  while (!runner.finished() && cycles < static_cast<int>(options.max_cycles))
  {
    ASSERT_EQ(runner.step(), CycleStatus::Ok);
    ++cycles;
  }
  ASSERT_TRUE(runner.finished());
  EXPECT_EQ(
    runner.core().final_feedback_sequences_[old_slot].load(
      std::memory_order_acquire),
    old_sequence);
  EXPECT_EQ(runner.core().final_feedback_slots_[old_slot].goal_id, old_goal_id);

  // 取走旧目标凭据但尚未确认回收时，快照继续保留。
  std::vector<GoalLedger::ResultReceipt> taken;
  GoalLedger::ResultReceipt receipt;
  while (runner.core().goal_ledger_.take_ready(receipt))
  {
    taken.push_back(receipt);
  }
  GoalLedger::ResultReceipt old_receipt;
  bool found_receipt = false;
  for (const auto & candidate : taken)
  {
    if (candidate.slot == old_slot && candidate.goal_id == old_goal_id)
    {
      old_receipt = candidate;
      found_receipt = true;
    }
    else
    {
      EXPECT_TRUE(runner.core().goal_ledger_.requeue(candidate));
    }
  }
  ASSERT_TRUE(found_receipt);
  EXPECT_EQ(
    runner.core().final_feedback_sequences_[old_slot].load(
      std::memory_order_acquire),
    old_sequence);
  EXPECT_TRUE(runner.core().goal_ledger_.acknowledge_result(old_receipt));
}

TEST(JtacCoreFullLoopTest, two_instances_interleave_without_shared_state)
{
  jtac_test::PureCoreGoalOptions first;
  first.joint_count = 6;
  first.enable_admittance = true;
  first.position_delta = 0.2;
  first.duration = 1.0;
  first.start_positions = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  jtac_test::PureCoreGoalOptions second;
  second.joint_count = 6;
  second.enable_admittance = false;
  second.position_delta = 0.3;
  second.duration = 2.0;
  second.start_positions = {0.1, 0.1, 0.1, 0.1, 0.1, 0.1};

  jtac_test::PureCoreGoalRunner first_runner(first);
  jtac_test::PureCoreGoalRunner second_runner(second);
  ASSERT_TRUE(first_runner.setup()) << first_runner.setup_error();
  ASSERT_TRUE(second_runner.setup()) << second_runner.setup_error();

  int cycles = 0;
  while (
    (!first_runner.finished() || !second_runner.finished()) &&
    cycles < static_cast<int>(first.max_cycles))
  {
    if (!first_runner.finished())
    {
      ASSERT_EQ(first_runner.step(), CycleStatus::Ok);
    }
    if (!second_runner.finished())
    {
      ASSERT_EQ(second_runner.step(), CycleStatus::Ok);
    }
    ++cycles;
  }
  ASSERT_TRUE(first_runner.finished());
  ASSERT_TRUE(second_runner.finished());
  EXPECT_EQ(first_runner.result().outcome, GoalOutcome::Succeeded);
  EXPECT_EQ(second_runner.result().outcome, GoalOutcome::Succeeded);
  const auto & first_cycles = first_runner.records();
  const auto & second_cycles = second_runner.records();
  ASSERT_FALSE(first_cycles.empty());
  ASSERT_FALSE(second_cycles.empty());
  EXPECT_NE(
    first_cycles.front().command_positions,
    second_cycles.front().command_positions);
  EXPECT_EQ(
    first_runner.core().goal_ledger_.has_active_goal(), false);
  EXPECT_EQ(
    second_runner.core().goal_ledger_.has_active_goal(), false);
}

TEST(JtacCoreFullLoopTest, realtime_paths_do_not_allocate_and_stay_within_budget)
{
  // 9.1 冻结了“零分配 + 报告 mean/p99/max/超周期”的口径，没有冻结数值上限。
  // 这里在测量前固定保守上限，不按结果调整：核心 p99 <= 2 ms、max <= 20 ms。
  // 同条件基线：9.15 同一 Release 构建/输入下 core p99=1.971 µs、max=2.018 µs。
  constexpr double kP99LimitUs = 2000.0;
  constexpr double kMaxLimitUs = 20000.0;
  constexpr double kBaselineP99Us = 1.971;
  constexpr double kBaselineMaxUs = 2.018;

  struct PhaseMeasurement
  {
    size_t allocations = 0;
    std::vector<double> all_us;
    std::vector<double> normal_us;
    std::vector<double> stopping_us;
    std::vector<double> fault_us;
    size_t overruns = 0;
  };
  std::vector<PhaseMeasurement> measurements;

  const auto measure = [](
    const jtac_test::PureCoreGoalOptions & options,
    jtac_test::PureCoreGoalRunner & runner, size_t extra_fault_cycles) {
      PhaseMeasurement measurement;
      const double period_us = options.dt * 1e6;
      // 预热固定 20 个周期，不计数、不计时。
      for (int warmup = 0; warmup < 20 && !runner.finished(); ++warmup)
      {
        if (runner.step(false) != CycleStatus::Ok)
        {
          break;
        }
      }
      const size_t capacity = options.max_cycles + extra_fault_cycles;
      measurement.all_us.reserve(capacity);
      measurement.normal_us.reserve(capacity);
      measurement.stopping_us.reserve(capacity);
      measurement.fault_us.reserve(capacity);
      const auto record = [&](double elapsed_us) {
          measurement.all_us.push_back(elapsed_us);
          // 与报告口径一致：一次样本只归入一个阶段。
          const auto state = runner.core().state_machine_.state();
          if (state == admittance_controller::ExecutionState::Stopping)
          {
            measurement.stopping_us.push_back(elapsed_us);
          }
          else if (state == admittance_controller::ExecutionState::Fault)
          {
            measurement.fault_us.push_back(elapsed_us);
          }
          else
          {
            measurement.normal_us.push_back(elapsed_us);
          }
          if (elapsed_us > period_us)
          {
            ++measurement.overruns;
          }
        };
      const auto timed_step = [&]() {
          const auto start = std::chrono::steady_clock::now();
          const auto status = runner.step(false);
          const auto finish = std::chrono::steady_clock::now();
          record(
            std::chrono::duration<double, std::micro>(finish - start).count());
          return status;
        };

      const size_t before = g_core_allocations.load(std::memory_order_relaxed);
      g_count_core_allocations = true;
      int cycles = 0;
      while (!runner.finished() && cycles < static_cast<int>(options.max_cycles))
      {
        if (timed_step() != CycleStatus::Ok)
        {
          break;
        }
        ++cycles;
      }
      // 已结案后继续执行故障保持：验证 Fault 周期的真实耗时，而不是空集合。
      for (size_t fault_cycle = 0; fault_cycle < extra_fault_cycles; ++fault_cycle)
      {
        if (timed_step() != CycleStatus::Ok)
        {
          break;
        }
      }
      g_count_core_allocations = false;
      measurement.allocations =
        g_core_allocations.load(std::memory_order_relaxed) - before;
      return measurement;
    };

  jtac_test::PureCoreGoalOptions normal;
  normal.joint_count = 6;
  normal.enable_admittance = true;
  normal.duration = 1.0;
  jtac_test::PureCoreGoalRunner normal_runner(normal);
  ASSERT_TRUE(normal_runner.setup()) << normal_runner.setup_error();
  measurements.push_back(measure(normal, normal_runner, 0));
  EXPECT_TRUE(normal_runner.finished());

  jtac_test::PureCoreGoalOptions cancel;
  cancel.joint_count = 6;
  cancel.enable_admittance = true;
  cancel.duration = 1.0;
  cancel.cancel_cycle = 30;
  jtac_test::PureCoreGoalRunner cancel_runner(cancel);
  ASSERT_TRUE(cancel_runner.setup()) << cancel_runner.setup_error();
  measurements.push_back(measure(cancel, cancel_runner, 0));
  EXPECT_TRUE(cancel_runner.finished());

  jtac_test::PureCoreGoalOptions sampling_failure;
  sampling_failure.joint_count = 6;
  sampling_failure.enable_admittance = true;
  sampling_failure.fail_sampling_cycle = 25;
  jtac_test::PureCoreGoalRunner sampling_failure_runner(sampling_failure);
  ASSERT_TRUE(sampling_failure_runner.setup())
    << sampling_failure_runner.setup_error();
  measurements.push_back(measure(sampling_failure, sampling_failure_runner, 0));
  EXPECT_TRUE(sampling_failure_runner.finished());

  // 恢复：在故障结果后启动新目标并继续测量。
  ASSERT_TRUE(sampling_failure_runner.start_next_goal())
    << sampling_failure_runner.setup_error();
  measurements.push_back(measure(sampling_failure, sampling_failure_runner, 0));
  EXPECT_TRUE(sampling_failure_runner.finished());

  // 真实 Fault 保持：取消周期同时拒绝停止写入，进入 Fault 后继续执行保持命令。
  jtac_test::PureCoreGoalOptions fault_hold;
  fault_hold.joint_count = 6;
  fault_hold.enable_admittance = true;
  fault_hold.duration = 1.0;
  fault_hold.cancel_cycle = 40;
  fault_hold.fail_stop_write_cycle = 40;
  jtac_test::PureCoreGoalRunner fault_hold_runner(fault_hold);
  ASSERT_TRUE(fault_hold_runner.setup()) << fault_hold_runner.setup_error();
  measurements.push_back(measure(fault_hold, fault_hold_runner, 30));
  EXPECT_TRUE(fault_hold_runner.finished());
  EXPECT_EQ(
    fault_hold_runner.core().state_machine_.state(),
    admittance_controller::ExecutionState::Fault);

  size_t allocations = 0;
  size_t overruns = 0;
  std::vector<double> all_us;
  std::vector<double> normal_us;
  std::vector<double> stopping_us;
  std::vector<double> fault_us;
  for (const auto & phase : measurements)
  {
    allocations += phase.allocations;
    overruns += phase.overruns;
    all_us.insert(all_us.end(), phase.all_us.begin(), phase.all_us.end());
    normal_us.insert(
      normal_us.end(), phase.normal_us.begin(), phase.normal_us.end());
    stopping_us.insert(
      stopping_us.end(), phase.stopping_us.begin(), phase.stopping_us.end());
    fault_us.insert(fault_us.end(), phase.fault_us.begin(), phase.fault_us.end());
  }

  const auto report = [](const char * name, const std::vector<double> & values) {
      std::cerr << " " << name << "_n=" << values.size()
                << " " << name << "_mean_us=" << mean_us(values)
                << " " << name << "_p99_us=" << percentile_us(values, 0.99)
                << " " << name << "_max_us=" << max_us(values);
    };
  std::cerr << "[rt] core allocations=" << allocations
            << " cycles=" << all_us.size()
            << " overruns=" << overruns
            << " baseline_p99_us=" << kBaselineP99Us
            << " baseline_max_us=" << kBaselineMaxUs;
  report("all", all_us);
  report("normal", normal_us);
  report("stop", stopping_us);
  report("fault", fault_us);
  std::cerr << std::endl;
  for (size_t index = 0; index < measurements.size(); ++index)
  {
    const auto & phase = measurements[index];
    std::cerr << "[rt] phase" << index
              << " n=" << phase.all_us.size()
              << " allocations=" << phase.allocations
              << " overruns=" << phase.overruns
              << " mean_us=" << mean_us(phase.all_us)
              << " p99_us=" << percentile_us(phase.all_us, 0.99)
              << " max_us=" << max_us(phase.all_us) << std::endl;
    EXPECT_EQ(phase.allocations, 0u);
  }

  EXPECT_EQ(allocations, 0u);
  EXPECT_GE(all_us.size(), 4u);
  // 每一类阶段都必须有真实样本，不能用空集合当作通过。
  EXPECT_GT(normal_us.size(), 0u);
  EXPECT_GT(stopping_us.size(), 0u);
  EXPECT_GT(fault_us.size(), 0u);
  // 地址检查等慢速构建只做分配与正确性验收，不适用 Release 的耗时门槛。
#ifndef __SANITIZE_ADDRESS__
  EXPECT_LE(percentile_us(all_us, 0.99), kP99LimitUs);
  EXPECT_LE(max_us(all_us), kMaxLimitUs);
  EXPECT_LE(percentile_us(stopping_us, 0.99), kP99LimitUs);
  EXPECT_LE(percentile_us(fault_us, 0.99), kP99LimitUs);
  EXPECT_LE(max_us(fault_us), kMaxLimitUs);
  EXPECT_EQ(overruns, 0u);
#else
  static_cast<void>(kP99LimitUs);
  static_cast<void>(kMaxLimitUs);
  static_cast<void>(kBaselineP99Us);
  static_cast<void>(kBaselineMaxUs);
#endif
}

}  // namespace moon_jtac_controller

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
