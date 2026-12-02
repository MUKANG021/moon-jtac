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

// 纯导纳运行接入测试：适配器只调用 AdmittanceRuntime，运动学由测试宿主提供。

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "admittance_controller/admittance_runtime.hpp"
#include "moon_jtac_controller/admittance_runtime_adapter.hpp"

namespace
{
using admittance_controller::KinematicsFrameId;
using admittance_controller::KinematicsFrameSet;
using admittance_controller::KinematicsModel;
using admittance_controller::KinematicsModelIdentity;
using admittance_controller::Vector6d;

class SimpleKinematics final : public KinematicsModel
{
public:
  SimpleKinematics()
  {
    frames_.ft = "ft";
    frames_.tip = "tip";
    frames_.control = "control";
    frames_.cog = "cog";
    frames_.world_base = "world";
  }

  bool ready() const override { return true; }
  const KinematicsFrameSet & frames() const override { return frames_; }
  const KinematicsModelIdentity & identity() const override { return identity_; }

  bool calculate_frame(
    KinematicsFrameId /*frame*/, const Eigen::VectorXd & /*joint_positions*/,
    Eigen::Isometry3d & transform) override
  {
    transform = Eigen::Isometry3d::Identity();
    return true;
  }

  bool cartesian_to_joint(
    const Eigen::VectorXd & joint_positions, const Vector6d & cartesian_deltas,
    Eigen::VectorXd & joint_deltas) override
  {
    if (joint_positions.size() < 6)
    {
      return false;
    }
    joint_deltas.setZero(joint_positions.size());
    joint_deltas.head<6>() = 0.5 * cartesian_deltas;
    return true;
  }

  bool joint_to_cartesian(
    const Eigen::VectorXd & joint_positions, const Eigen::VectorXd & joint_deltas,
    Vector6d & cartesian_deltas) override
  {
    if (joint_positions.size() < 6 || joint_deltas.size() != joint_positions.size())
    {
      return false;
    }
    cartesian_deltas = 2.0 * joint_deltas.head<6>();
    return true;
  }

private:
  KinematicsFrameSet frames_;
  KinematicsModelIdentity identity_;
};

admittance_controller::AdmittanceRuntimeParameters make_parameters(
  double position_offset_limit = 0.0)
{
  admittance_controller::AdmittanceRuntimeParameters parameters;
  parameters.core.mass_inv << 0.2, 0.16, 0.14, 1.2, 1.1, 1.0;
  parameters.core.damping << 11.0, 13.2, 15.4, 1.6, 1.8, 2.0;
  parameters.core.stiffness << 214.1, 214.2, 214.3, 21.4, 21.5, 21.6;
  parameters.core.selected_axes << 1.0, 1.0, 1.0, 1.0, 1.0, 1.0;
  parameters.core.joint_damping = 5.0;
  parameters.wrench.filter_coefficient = 1.0;
  if (position_offset_limit > 0.0)
  {
    parameters.limits.position_offset_enabled = true;
    parameters.limits.max_position_offset = position_offset_limit;
  }
  else
  {
    parameters.limits.position_offset_enabled = false;
    parameters.limits.velocity_offset_enabled = false;
    parameters.limits.acceleration_offset_enabled = false;
  }
  return parameters;
}

moon_jtac_controller::AdmittanceCycleInput make_input(double force_x = 10.0)
{
  moon_jtac_controller::AdmittanceCycleInput input;
  input.current_joint_positions = Eigen::VectorXd::Zero(6);
  input.reference_joint_positions = Eigen::VectorXd::Zero(6);
  input.reference_joint_velocities = Eigen::VectorXd::Zero(6);
  input.reference_joint_accelerations = Eigen::VectorXd::Zero(6);
  input.measured_wrench.setZero();
  input.measured_wrench[0] = force_x;
  return input;
}

moon_jtac_controller::AdmittanceCandidateCommand make_candidate()
{
  moon_jtac_controller::AdmittanceCandidateCommand candidate;
  candidate.positions = Eigen::VectorXd::Zero(6);
  candidate.velocities = Eigen::VectorXd::Zero(6);
  candidate.accelerations = Eigen::VectorXd::Zero(6);
  return candidate;
}

TEST(AdmittanceRuntimeAdapterTest, prepare_and_commit_use_real_runtime)
{
  SimpleKinematics kinematics;
  moon_jtac_controller::AdmittanceRuntimeAdapter adapter(
    make_parameters(), kinematics, "ft_sensor", "ft", "base");
  ASSERT_TRUE(adapter.configure(6));

  auto candidate = make_candidate();
  const auto input = make_input();
  ASSERT_EQ(
    adapter.prepare(input, 0.01, candidate),
    admittance_controller::StopReason::None);
  EXPECT_TRUE(adapter.commit_candidate());
  EXPECT_TRUE(
    candidate.positions.cwiseAbs().maxCoeff() > 0.0 ||
    candidate.velocities.cwiseAbs().maxCoeff() > 0.0);

  // 下一周期重新 prepare 后 discard，不得再提交上一周期候选。
  ASSERT_EQ(
    adapter.prepare(input, 0.01, candidate),
    admittance_controller::StopReason::None);
  adapter.discard_candidate();
  EXPECT_FALSE(adapter.commit_candidate());

  moon_jtac_controller::AdmittanceWrenchSample wrench;
  adapter.last_wrench_sample(wrench);
  EXPECT_TRUE(wrench.raw_valid);
  EXPECT_TRUE(wrench.compensated_valid);
  EXPECT_EQ(adapter.raw_wrench_frame(), "ft");
  EXPECT_EQ(adapter.compensated_wrench_frame(), "base");
}

TEST(AdmittanceRuntimeAdapterTest, filter_success_survives_candidate_limit_failure)
{
  SimpleKinematics kinematics;
  // 位置修正限值极小：滤波成功，但候选限值检查失败。
  moon_jtac_controller::AdmittanceRuntimeAdapter adapter(
    make_parameters(1e-12), kinematics);
  ASSERT_TRUE(adapter.configure(6));

  auto candidate = make_candidate();
  const auto input = make_input();
  EXPECT_EQ(
    adapter.prepare(input, 0.01, candidate),
    admittance_controller::StopReason::AdmittanceLimit);
  EXPECT_FALSE(adapter.commit_candidate());

  moon_jtac_controller::AdmittanceWrenchSample wrench;
  adapter.last_wrench_sample(wrench);
  EXPECT_TRUE(wrench.raw_valid);
  EXPECT_TRUE(wrench.compensated_valid);
  EXPECT_EQ(
    adapter.last_fault_detail().reason,
    admittance_controller::StopReason::AdmittanceLimit);
}

}  // namespace

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
