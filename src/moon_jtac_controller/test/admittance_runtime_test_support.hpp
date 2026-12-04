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

#ifndef MOON_JTAC_CONTROLLER__TEST__ADMITTANCE_RUNTIME_TEST_SUPPORT_HPP_
#define MOON_JTAC_CONTROLLER__TEST__ADMITTANCE_RUNTIME_TEST_SUPPORT_HPP_

#include <algorithm>

#include <Eigen/Core>

#include "admittance_controller/admittance_runtime.hpp"
#include "admittance_controller/kinematics_contract.hpp"

namespace jtac_test
{
/// 纯导纳测试宿主运动学：不模拟真实机器人，只提供一致的 6 维映射。
class SimpleKinematics final : public admittance_controller::KinematicsModel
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
  const admittance_controller::KinematicsFrameSet & frames() const override
  {
    return frames_;
  }
  const admittance_controller::KinematicsModelIdentity & identity() const override
  {
    return identity_;
  }

  bool calculate_frame(
    admittance_controller::KinematicsFrameId /*frame*/,
    const Eigen::VectorXd & /*joint_positions*/,
    Eigen::Isometry3d & transform) override
  {
    transform = Eigen::Isometry3d::Identity();
    return true;
  }

  bool cartesian_to_joint(
    const Eigen::VectorXd & joint_positions,
    const admittance_controller::Vector6d & cartesian_deltas,
    Eigen::VectorXd & joint_deltas) override
  {
    if (joint_positions.size() == 0)
    {
      return false;
    }
    // 测试宿主只做一致映射：较少的关节取六维向量的前几维，其余补零。
    const Eigen::Index count = std::min<Eigen::Index>(6, joint_positions.size());
    joint_deltas.setZero(joint_positions.size());
    joint_deltas.head(count) = 0.5 * cartesian_deltas.head(count);
    return true;
  }

  bool joint_to_cartesian(
    const Eigen::VectorXd & joint_positions,
    const Eigen::VectorXd & joint_deltas,
    admittance_controller::Vector6d & cartesian_deltas) override
  {
    if (
      joint_positions.size() == 0 ||
      joint_deltas.size() != joint_positions.size())
    {
      return false;
    }
    const Eigen::Index count = std::min<Eigen::Index>(6, joint_positions.size());
    cartesian_deltas.setZero();
    cartesian_deltas.head(count) = 2.0 * joint_deltas.head(count);
    return true;
  }

private:
  admittance_controller::KinematicsFrameSet frames_;
  admittance_controller::KinematicsModelIdentity identity_;
};

inline admittance_controller::AdmittanceRuntimeParameters
make_admittance_parameters(double position_offset_limit = 0.0)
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

}  // namespace jtac_test

#endif  // MOON_JTAC_CONTROLLER__TEST__ADMITTANCE_RUNTIME_TEST_SUPPORT_HPP_
