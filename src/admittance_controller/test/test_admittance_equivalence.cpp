// Copyright (c) 2025 ros2_control Development Team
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

// T09：多周期新旧实现对照。
// LegacyState/LegacyUpdate/LegacyWrenchState 是从基线 2a4a5d9 的
// AdmittanceRule::calculate_admittance_rule()/process_wrench_measurements() 冻结出的
// 参考实现，仅替换插件调用为 DifferentialKinematics 接口，其余公式与运算顺序保持一致。

#include <gtest/gtest.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "admittance_controller/admittance_core.hpp"
#include "admittance_controller/wrench_processor.hpp"
#include "test_core_harness.hpp"

namespace admittance_controller
{
namespace test
{

/// 确定性假运动学：关节增量与笛卡尔增量按比例互换。
/// 7 轴时第 7 轴不参与 6 维笛卡尔映射，正向映射写零；这是本测试明确约定的映射方式。
class VariableKinematics : public DifferentialKinematics
{
public:
  size_t num_joints = 6;
  double cartesian_to_joint_scale = 1.0;
  double joint_to_cartesian_scale = 1.0;

  bool cartesian_to_joint(
    const Eigen::VectorXd & joint_positions, const Vector6d & cartesian_deltas,
    Eigen::VectorXd & joint_deltas) override
  {
    if (joint_positions.size() != static_cast<Eigen::Index>(num_joints))
    {
      return false;
    }
    joint_deltas.setZero();
    joint_deltas.head<6>() = cartesian_to_joint_scale * cartesian_deltas;
    return true;
  }

  bool joint_to_cartesian(
    const Eigen::VectorXd & joint_positions, const Eigen::VectorXd & joint_deltas,
    Vector6d & cartesian_deltas) override
  {
    if (joint_positions.size() != static_cast<Eigen::Index>(num_joints))
    {
      return false;
    }
    cartesian_deltas = joint_to_cartesian_scale * joint_deltas.head<6>();
    return true;
  }
};

/// 冻结自 2a4a5d9 的 AdmittanceState 中参与计算的字段。
struct LegacyState
{
  Eigen::VectorXd current_joint_pos;
  Eigen::VectorXd joint_position_offset;
  Eigen::VectorXd joint_velocity_offset;
  Eigen::VectorXd joint_acceleration_offset;
  Vector6d damping = Vector6d::Zero();
  Vector6d mass = Vector6d::Ones();
  Vector6d mass_inv = Vector6d::Ones();
  Vector6d selected_axes = Vector6d::Ones();
  Vector6d stiffness = Vector6d::Zero();
  Vector6d wrench_base = Vector6d::Zero();
  Vector6d admittance_acceleration = Vector6d::Zero();
  Vector6d admittance_velocity = Vector6d::Zero();
  Eigen::Isometry3d admittance_position = Eigen::Isometry3d::Identity();
  Eigen::Matrix3d rot_base_control = Eigen::Matrix3d::Identity();
  Eigen::Isometry3d ref_trans_base_ft = Eigen::Isometry3d::Identity();

  explicit LegacyState(size_t num_joints)
  : current_joint_pos(Eigen::VectorXd::Zero(static_cast<Eigen::Index>(num_joints))),
    joint_position_offset(Eigen::VectorXd::Zero(static_cast<Eigen::Index>(num_joints))),
    joint_velocity_offset(Eigen::VectorXd::Zero(static_cast<Eigen::Index>(num_joints))),
    joint_acceleration_offset(Eigen::VectorXd::Zero(static_cast<Eigen::Index>(num_joints)))
  {
  }
};

/// 与 2a4a5d9 的 calculate_admittance_rule() 相同的公式与顺序。
/// 旧实现对末端变换查询忽略返回值，这里保持同样行为。
bool LegacyUpdate(
  LegacyState & state, DifferentialKinematics & kinematics,
  const Eigen::Isometry3d & current_ft_transform, double dt, double joint_damping)
{
  const Eigen::Matrix3d & rot_base_control = state.rot_base_control;
  Eigen::Matrix<double, 6, 6> K = Eigen::Matrix<double, 6, 6>::Zero();
  Eigen::Matrix3d K_pos = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d K_rot = Eigen::Matrix3d::Zero();
  K_pos.diagonal() = state.stiffness.block<3, 1>(0, 0);
  K_rot.diagonal() = state.stiffness.block<3, 1>(3, 0);
  K_pos = rot_base_control * K_pos * rot_base_control.transpose();
  K_rot = rot_base_control * K_rot * rot_base_control.transpose();
  K.block<3, 3>(0, 0) = K_pos;
  K.block<3, 3>(3, 3) = K_rot;

  Eigen::Matrix<double, 6, 6> D = Eigen::Matrix<double, 6, 6>::Zero();
  Eigen::Matrix3d D_pos = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d D_rot = Eigen::Matrix3d::Zero();
  D_pos.diagonal() = state.damping.block<3, 1>(0, 0);
  D_rot.diagonal() = state.damping.block<3, 1>(3, 0);
  D_pos = rot_base_control * D_pos * rot_base_control.transpose();
  D_rot = rot_base_control * D_rot * rot_base_control.transpose();
  D.block<3, 3>(0, 0) = D_pos;
  D.block<3, 3>(3, 3) = D_rot;

  // 旧实现每周期查询正运动学；新实现由上层算好放入输入，这里直接用同一变换。
  const Eigen::Isometry3d & desired_trans_base_ft = current_ft_transform;

  Vector6d X;
  X.block<3, 1>(0, 0) =
    desired_trans_base_ft.translation() - state.ref_trans_base_ft.translation();
  const Eigen::Matrix3d R_ref = state.ref_trans_base_ft.rotation();
  const Eigen::Matrix3d R_desired = desired_trans_base_ft.rotation();
  const Eigen::Matrix3d R = R_desired * R_ref.transpose();

  state.admittance_position.setIdentity();
  state.admittance_position.translation() = X.head<3>();
  state.admittance_position.linear() = R;

  const Eigen::AngleAxisd angle_axis(R);
  X.block<3, 1>(3, 0) = angle_axis.angle() * angle_axis.axis();

  const Vector6d X_dot = state.admittance_velocity;
  Vector6d F_base = state.wrench_base;
  Vector6d F_control;
  F_control.block<3, 1>(0, 0) = rot_base_control.transpose() * F_base.block<3, 1>(0, 0);
  F_control.block<3, 1>(3, 0) = rot_base_control.transpose() * F_base.block<3, 1>(3, 0);
  F_control = F_control.cwiseProduct(state.selected_axes);
  F_base.block<3, 1>(0, 0) = rot_base_control * F_control.block<3, 1>(0, 0);
  F_base.block<3, 1>(3, 0) = rot_base_control * F_control.block<3, 1>(3, 0);

  const Vector6d X_ddot = state.mass_inv.cwiseProduct(F_base - D * X_dot - K * X);
  bool success = kinematics.cartesian_to_joint(
    state.current_joint_pos, X_ddot, state.joint_acceleration_offset);

  for (Eigen::Index i = 0; i < state.joint_acceleration_offset.size(); ++i)
  {
    state.joint_acceleration_offset[i] -= joint_damping * state.joint_velocity_offset[i];
  }

  state.joint_velocity_offset += state.joint_acceleration_offset * dt;
  state.joint_position_offset += state.joint_velocity_offset * dt;

  success &= kinematics.joint_to_cartesian(
    state.current_joint_pos, state.joint_velocity_offset, state.admittance_velocity);
  success &= kinematics.joint_to_cartesian(
    state.current_joint_pos, state.joint_acceleration_offset, state.admittance_acceleration);

  return success;
}

/// 冻结自 2a4a5d9 的 WrenchProcessor 前身（process_wrench_measurements + world->base）。
struct LegacyWrenchState
{
  Vector6d wrench_world = Vector6d::Zero();
  Vector6d wrench_world_raw = Vector6d::Zero();
  Vector6d wrench_base = Vector6d::Zero();
  Vector6d wrench_base_raw = Vector6d::Zero();
  Eigen::Vector3d end_effector_weight = Eigen::Vector3d::Zero();
  Eigen::Vector3d cog_pos = Eigen::Vector3d::Zero();
  double filter_coefficient = 0.0;

  void process(
    const Vector6d & measured_wrench, const Eigen::Matrix3d & rot_world_sensor,
    const Eigen::Matrix3d & rot_world_cog, const Eigen::Matrix3d & rot_world_base)
  {
    Eigen::Matrix<double, 3, 2> new_wrench;
    new_wrench.col(0) = measured_wrench.head<3>();
    new_wrench.col(1) = measured_wrench.tail<3>();

    const Eigen::Matrix<double, 3, 2> new_wrench_base =
      rot_world_sensor * new_wrench;
    Eigen::Matrix<double, 3, 2> compensated = new_wrench_base;
    compensated(2, 0) -= end_effector_weight[2];
    compensated.col(1) -= (rot_world_cog * cog_pos).cross(end_effector_weight);

    wrench_world_raw.block<3, 1>(0, 0) = compensated.col(0);
    wrench_world_raw.block<3, 1>(3, 0) = compensated.col(1);
    for (Eigen::Index i = 0; i < 6; ++i)
    {
      wrench_world[i] = filter_coefficient * wrench_world_raw[i] +
                        (1.0 - filter_coefficient) * wrench_world[i];
    }

    const Eigen::Matrix3d world_to_base = rot_world_base.transpose();
    wrench_base_raw.block<3, 1>(0, 0) = world_to_base * wrench_world_raw.block<3, 1>(0, 0);
    wrench_base_raw.block<3, 1>(3, 0) = world_to_base * wrench_world_raw.block<3, 1>(3, 0);
    wrench_base.block<3, 1>(0, 0) = world_to_base * wrench_world.block<3, 1>(0, 0);
    wrench_base.block<3, 1>(3, 0) = world_to_base * wrench_world.block<3, 1>(3, 0);
  }
};

struct ScenarioConfig
{
  Vector6d mass;
  Vector6d mass_inv;
  Vector6d damping;
  Vector6d stiffness;
  Vector6d selected_axes;
  double joint_damping = 0.0;
  Eigen::Vector3d end_effector_weight = Eigen::Vector3d::Zero();
  Eigen::Vector3d cog_pos = Eigen::Vector3d::Zero();
  double filter_coefficient = 0.0;
};

ScenarioConfig makeScenarioConfig()
{
  ScenarioConfig config;
  config.mass << 5.5, 6.6, 7.7, 0.8, 0.9, 1.0;
  config.mass_inv = config.mass.cwiseInverse();
  config.damping << 11.0, 13.2, 15.4, 1.6, 1.8, 2.0;
  config.stiffness << 214.1, 214.2, 214.3, 21.4, 21.5, 21.6;
  config.selected_axes = Vector6d::Ones();
  config.joint_damping = 5.0;
  config.end_effector_weight << 0.3, -0.2, -23.0;
  config.cog_pos << 0.1, 0.0, 0.05;
  config.filter_coefficient = 0.05;
  return config;
}

AdmittanceParameters toCoreParameters(const ScenarioConfig & config)
{
  AdmittanceParameters parameters;
  parameters.mass_inv = config.mass_inv;
  parameters.damping = config.damping;
  parameters.stiffness = config.stiffness;
  parameters.selected_axes = config.selected_axes;
  parameters.joint_damping = config.joint_damping;
  return parameters;
}

void applyToLegacy(const ScenarioConfig & config, LegacyState & state, LegacyWrenchState & wrench)
{
  state.mass = config.mass;
  state.mass_inv = config.mass_inv;
  state.damping = config.damping;
  state.stiffness = config.stiffness;
  state.selected_axes = config.selected_axes;
  wrench.end_effector_weight = config.end_effector_weight;
  wrench.cog_pos = config.cog_pos;
  wrench.filter_coefficient = config.filter_coefficient;
}

bool closeEnough(double actual, double expected)
{
  return std::isfinite(actual) && std::isfinite(expected) &&
         std::abs(actual - expected) <= 1e-12 + 1e-10 * std::abs(expected);
}

bool closeMatrix(const Eigen::Matrix4d & actual, const Eigen::Matrix4d & expected)
{
  for (Eigen::Index row = 0; row < 4; ++row)
  {
    for (Eigen::Index col = 0; col < 4; ++col)
    {
      if (!closeEnough(actual(row, col), expected(row, col)))
      {
        return false;
      }
    }
  }
  return true;
}

void expectSameVector(
  int cycle, const char * name, const Eigen::VectorXd & actual, const Eigen::VectorXd & expected)
{
  ASSERT_EQ(actual.size(), expected.size()) << "cycle=" << cycle << " " << name;
  for (Eigen::Index i = 0; i < actual.size(); ++i)
  {
    ASSERT_TRUE(closeEnough(actual[i], expected[i]))
      << "first mismatch cycle=" << cycle << " variable=" << name << " component=" << i
      << " new=" << actual[i] << " old=" << expected[i];
  }
}

void expectSameWrench(
  int cycle, const char * name, const Vector6d & actual, const Vector6d & expected)
{
  for (Eigen::Index i = 0; i < 6; ++i)
  {
    ASSERT_TRUE(closeEnough(actual[i], expected[i]))
      << "first mismatch cycle=" << cycle << " variable=" << name << " component=" << i
      << " new=" << actual[i] << " old=" << expected[i];
  }
}

void runScenario(size_t num_joints, int cycles)
{
  ScenarioConfig config = makeScenarioConfig();

  CoreHarness core(num_joints);
  core.set_parameters(toCoreParameters(config));
  WrenchProcessor wrench_processor;
  {
    WrenchProcessorParameters parameters;
    parameters.end_effector_weight = config.end_effector_weight;
    parameters.cog_pos = config.cog_pos;
    parameters.filter_coefficient = config.filter_coefficient;
    wrench_processor.set_parameters(parameters);
  }
  wrench_processor.reset();

  LegacyState legacy(num_joints);
  LegacyWrenchState legacy_wrench;
  applyToLegacy(config, legacy, legacy_wrench);

  VariableKinematics new_kinematics;
  VariableKinematics old_kinematics;
  new_kinematics.num_joints = num_joints;
  old_kinematics.num_joints = num_joints;

  const double dt = 0.01;
  const Eigen::VectorXd q = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(num_joints));

  for (int cycle = 0; cycle < cycles; ++cycle)
  {
    // 定期更换参数（模拟运行时调参，不重置积分状态）。
    if (cycle == 300)
    {
      config.mass << 6.0, 7.0, 8.0, 0.7, 0.8, 0.9;
      config.mass_inv = config.mass.cwiseInverse();
      config.damping << 12.0, 14.0, 16.0, 1.5, 1.7, 1.9;
    }
    if (cycle == 700)
    {
      config.stiffness << 300.0, 280.0, 260.0, 30.0, 28.0, 26.0;
      config.joint_damping = 3.0;
    }
    if (cycle == 500)
    {
      config.selected_axes << 1.0, 1.0, 0.0, 1.0, 0.0, 1.0;
    }
    if (cycle == 800)
    {
      config.selected_axes = Vector6d::Ones();
    }
    core.set_parameters(toCoreParameters(config));
    legacy.mass = config.mass;
    legacy.mass_inv = config.mass_inv;
    legacy.damping = config.damping;
    legacy.stiffness = config.stiffness;
    legacy.selected_axes = config.selected_axes;
    legacy_wrench.end_effector_weight = config.end_effector_weight;
    legacy_wrench.cog_pos = config.cog_pos;
    legacy_wrench.filter_coefficient = config.filter_coefficient;

    // 变化雅可比；正/逆映射保持一致的缩放关系。
    const double scale = 0.6 + 0.4 * std::sin(0.02 * cycle);
    new_kinematics.cartesian_to_joint_scale = scale;
    old_kinematics.cartesian_to_joint_scale = scale;
    new_kinematics.joint_to_cartesian_scale = 1.0 / scale;
    old_kinematics.joint_to_cartesian_scale = 1.0 / scale;

    // 变化末端位姿/参考位姿。
    Eigen::Isometry3d tip = Eigen::Isometry3d::Identity();
    tip.translation() = Eigen::Vector3d(0.01 * std::sin(0.03 * cycle), 0.02, -0.03);
    tip.linear() =
      Eigen::AngleAxisd(0.1 * std::sin(0.017 * cycle), Eigen::Vector3d::UnitY()).toRotationMatrix();
    Eigen::Isometry3d reference = Eigen::Isometry3d::Identity();
    reference.translation() = Eigen::Vector3d(0.05, -0.01, 0.02);
    reference.linear() =
      Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitZ()).toRotationMatrix();

    // 变化控制系与世界基座旋转。
    Eigen::Matrix3d rot_base_control = Eigen::Matrix3d::Identity();
    if (cycle >= 200 && cycle < 600)
    {
      rot_base_control =
        Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitY()).toRotationMatrix();
    }
    else if (cycle >= 600)
    {
      rot_base_control =
        Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    }
    Eigen::Matrix3d rot_world_base = Eigen::Matrix3d::Identity();
    if (cycle >= 600)
    {
      rot_world_base =
        Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    }

    // 外力：先建立非零速度，再撤力，再持续受力并变化。
    Vector6d measured = Vector6d::Zero();
    if (cycle < 100)
    {
      measured << 3.0, -1.0, 2.0, 0.2, -0.3, 0.1;
    }
    else if (cycle >= 150 && cycle < 400)
    {
      measured << 5.0, 1.0, -2.0, 0.0, 0.4, 0.0;
    }
    else if (cycle >= 450 && cycle < 600)
    {
      measured << 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
    }
    else if (cycle >= 600)
    {
      measured << 2.0 * std::sin(0.05 * cycle), 1.0, 0.5, 0.1, 0.0, 0.2;
    }

    const Eigen::Matrix3d rot_world_sensor =
      Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitX()).toRotationMatrix();
    const Eigen::Matrix3d rot_world_cog =
      Eigen::AngleAxisd(-0.1, Eigen::Vector3d::UnitY()).toRotationMatrix();

    wrench_processor.process(
      measured, rot_world_sensor, rot_world_cog, rot_world_base);
    legacy_wrench.process(
      measured, rot_world_sensor, rot_world_cog, rot_world_base);

    AdmittanceInput input;
    input.current_joint_positions = q;
    input.current_ft_transform = tip;
    input.reference_ft_transform = reference;
    input.wrench_base = wrench_processor.wrench_base();
    input.rot_base_control = rot_base_control;

    legacy.current_joint_pos = q;
    legacy.ref_trans_base_ft = reference;
    legacy.wrench_base = legacy_wrench.wrench_base;
    legacy.rot_base_control = rot_base_control;

    const CoreStatus status = core.update(input, new_kinematics, dt);
    const bool legacy_status = LegacyUpdate(legacy, old_kinematics, tip, dt, config.joint_damping);

    ASSERT_EQ(status, CoreStatus::Ok) << "cycle=" << cycle;
    ASSERT_TRUE(legacy_status) << "cycle=" << cycle;

    expectSameVector(
      cycle, "joint_position_offset", core.memory().joint_position_offset,
      legacy.joint_position_offset);
    expectSameVector(
      cycle, "joint_velocity_offset", core.memory().joint_velocity_offset,
      legacy.joint_velocity_offset);
    expectSameVector(
      cycle, "joint_acceleration_offset", core.output().joint_acceleration_offset,
      legacy.joint_acceleration_offset);
    expectSameWrench(
      cycle, "admittance_velocity", core.memory().admittance_velocity, legacy.admittance_velocity);
    expectSameWrench(
      cycle, "admittance_acceleration", core.output().admittance_acceleration,
      legacy.admittance_acceleration);
    ASSERT_TRUE(closeMatrix(
      core.output().admittance_position.matrix(), legacy.admittance_position.matrix()))
      << "first mismatch cycle=" << cycle << " variable=admittance_position";

    expectSameWrench(
      cycle, "wrench_world", wrench_processor.wrench_world(), legacy_wrench.wrench_world);
    expectSameWrench(
      cycle, "wrench_world_raw", wrench_processor.wrench_world_raw(),
      legacy_wrench.wrench_world_raw);
    expectSameWrench(
      cycle, "wrench_base", wrench_processor.wrench_base(), legacy_wrench.wrench_base);
    expectSameWrench(
      cycle, "wrench_base_raw", wrench_processor.wrench_base_raw(),
      legacy_wrench.wrench_base_raw);
  }
}

TEST(AdmittanceEquivalenceTest, six_joint_multicycle_matches_baseline_2a4a5d9)
{
  runScenario(6, 1000);
}

TEST(AdmittanceEquivalenceTest, seven_joint_multicycle_matches_baseline_2a4a5d9)
{
  runScenario(7, 1000);
}

TEST(AdmittanceEquivalenceTest, reset_matches_fresh_instance)
{
  ScenarioConfig config = makeScenarioConfig();
  CoreHarness reused(6);
  reused.set_parameters(toCoreParameters(config));
  VariableKinematics kinematics;
  const Eigen::VectorXd q = Eigen::VectorXd::Zero(6);
  Vector6d force;
  force << 4.0, 0.0, 0.0, 0.0, 0.0, 0.0;
  AdmittanceInput input;
  input.current_joint_positions = q;
  input.wrench_base = force;
  input.rot_base_control = Eigen::Matrix3d::Identity();

  for (int cycle = 0; cycle < 200; ++cycle)
  {
    ASSERT_EQ(reused.update(input, kinematics, 0.01), CoreStatus::Ok);
  }
  reused.reset(6);
  reused.set_parameters(toCoreParameters(config));

  CoreHarness fresh(6);
  fresh.set_parameters(toCoreParameters(config));
  for (int cycle = 0; cycle < 50; ++cycle)
  {
    ASSERT_EQ(reused.update(input, kinematics, 0.01), CoreStatus::Ok);
    ASSERT_EQ(fresh.update(input, kinematics, 0.01), CoreStatus::Ok);
    expectSameVector(
      cycle, "reset_vs_fresh_position", reused.memory().joint_position_offset,
      fresh.memory().joint_position_offset);
    expectSameVector(
      cycle, "reset_vs_fresh_velocity", reused.memory().joint_velocity_offset,
      fresh.memory().joint_velocity_offset);
  }
}

TEST(AdmittanceEquivalenceTest, two_instances_do_not_share_state)
{
  ScenarioConfig config = makeScenarioConfig();
  CoreHarness core_a(6);
  CoreHarness core_b(6);
  core_a.set_parameters(toCoreParameters(config));
  core_b.set_parameters(toCoreParameters(config));
  VariableKinematics kinematics_a;
  VariableKinematics kinematics_b;
  const Eigen::VectorXd q = Eigen::VectorXd::Zero(6);
  AdmittanceInput input_a;
  input_a.current_joint_positions = q;
  input_a.wrench_base << 5.0, 0.0, 0.0, 0.0, 0.0, 0.0;
  AdmittanceInput input_b;
  input_b.current_joint_positions = q;
  input_b.wrench_base << 0.0, -3.0, 0.0, 0.0, 0.0, 0.0;

  CoreHarness solo_a(6);
  CoreHarness solo_b(6);
  solo_a.set_parameters(toCoreParameters(config));
  solo_b.set_parameters(toCoreParameters(config));
  VariableKinematics solo_kinematics_a;
  VariableKinematics solo_kinematics_b;

  for (int cycle = 0; cycle < 100; ++cycle)
  {
    ASSERT_EQ(core_a.update(input_a, kinematics_a, 0.01), CoreStatus::Ok);
    ASSERT_EQ(core_b.update(input_b, kinematics_b, 0.01), CoreStatus::Ok);
    ASSERT_EQ(solo_a.update(input_a, solo_kinematics_a, 0.01), CoreStatus::Ok);
    ASSERT_EQ(solo_b.update(input_b, solo_kinematics_b, 0.01), CoreStatus::Ok);
  }

  EXPECT_TRUE(
    core_a.memory().joint_position_offset.isApprox(solo_a.memory().joint_position_offset));
  EXPECT_TRUE(
    core_b.memory().joint_position_offset.isApprox(solo_b.memory().joint_position_offset));
  EXPECT_FALSE(
    core_a.memory().joint_position_offset.isApprox(core_b.memory().joint_position_offset));
}

}  // namespace test
}  // namespace admittance_controller

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
