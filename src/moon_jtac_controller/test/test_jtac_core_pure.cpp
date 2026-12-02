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
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "moon_jtac_controller/jtac_core.hpp"
#include "moon_jtac_controller/types/jtac_configuration.hpp"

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

  const std::string & ft_sensor_name() const override
  {
    static const std::string empty;
    return empty;
  }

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

  bool commit_candidate() override { return true; }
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
  size_t configured_joints = 0;
  uint64_t version = 7;
  bool configure_result = true;
  bool reset_result = true;
  std::vector<double> last_hold;
  admittance_controller::FaultDetail detail;
};

JtacConfiguration make_configuration(
  bool enable_admittance = false, bool configured_stop = false)
{
  JtacConfigurationInput input;
  input.joints = {"joint_a", "joint_b"};
  input.command_interfaces = {"position"};
  input.state_interfaces = {"position"};
  input.action_name = "follow_joint_trajectory";
  input.enable_admittance = enable_admittance;
  input.admittance_parameters_external = enable_admittance;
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
  if (configured_stop)
  {
    input.stop_deceleration = {1.0, 1.0};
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

  FtFreshnessSample sample;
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

  FtFreshnessSample missing = sample;
  missing.sequence_present = false;
  missing.freshness = FreshnessEvidence::Unknown;
  EXPECT_FALSE(core.ingest_ft_freshness(missing, detail));
  EXPECT_EQ(detail.reason, StopReason::FtInputInvalid);

  FtFreshnessSample invalid = sample;
  invalid.valid = 0.0;
  EXPECT_FALSE(core.ingest_ft_freshness(invalid, detail));
  EXPECT_DOUBLE_EQ(detail.limit, 1.0);

  FtFreshnessSample unknown_age = sample;
  unknown_age.age = -1.0;
  EXPECT_FALSE(core.ingest_ft_freshness(unknown_age, detail));

  FtFreshnessSample stale = sample;
  stale.age = core.ft_freshness_max_age_ + 0.1;
  EXPECT_FALSE(core.ingest_ft_freshness(stale, detail));

  FtFreshnessSample unknown_sequence = sample;
  unknown_sequence.sequence = -1.0;
  EXPECT_FALSE(core.ingest_ft_freshness(unknown_sequence, detail));

  FtFreshnessSample non_finite = sample;
  non_finite.values_finite = false;
  EXPECT_FALSE(core.ingest_ft_freshness(non_finite, detail));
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

}  // namespace
}  // namespace moon_jtac_controller

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
