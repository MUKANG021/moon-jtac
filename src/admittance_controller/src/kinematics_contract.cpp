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

#include "admittance_controller/kinematics_contract.hpp"

#include <utility>

namespace admittance_controller
{
const char * kinematics_contract_error_text(
  KinematicsContractStage stage) noexcept
{
  switch (stage)
  {
    case KinematicsContractStage::NotReady:
      return "运动学模型未就绪";
    case KinematicsContractStage::InvalidInput:
      return "关节位置尺寸不一致或非有限";
    case KinematicsContractStage::FrameFailure:
      return "正运动学查询失败";
    case KinematicsContractStage::InvalidTransform:
      return "变换非有限或旋转不正交";
  }
  return "未知运动学契约错误";
}

bool compute_kinematics_transforms(
  KinematicsModel & model, const Eigen::VectorXd & current_joint_positions,
  const Eigen::VectorXd & reference_joint_positions, bool use_external_world,
  const Eigen::Isometry3d & external_world_base, KinematicsTransforms & transforms,
  KinematicsContractError & error)
{
  error = KinematicsContractError{};
  transforms = KinematicsTransforms{};
  if (!model.ready())
  {
    error.stage = KinematicsContractStage::NotReady;
    return false;
  }
  if (
    current_joint_positions.size() <= 0 ||
    current_joint_positions.size() != reference_joint_positions.size() ||
    !current_joint_positions.allFinite() || !reference_joint_positions.allFinite())
  {
    error.stage = KinematicsContractStage::InvalidInput;
    return false;
  }

  const auto query = [&model, &error](
    KinematicsFrameId frame, const Eigen::VectorXd & positions,
    Eigen::Isometry3d & transform) {
      if (!model.calculate_frame(frame, positions, transform))
      {
        error.stage = KinematicsContractStage::FrameFailure;
        error.frame = frame;
        return false;
      }
      return true;
    };

  if (use_external_world)
  {
    transforms.world_base = external_world_base;
  } else if (
    !query(KinematicsFrameId::WorldBase, current_joint_positions,
      transforms.world_base))
  {
    return false;
  }
  if (
    !query(KinematicsFrameId::Ft, reference_joint_positions,
      transforms.ref_base_ft) ||
    !query(KinematicsFrameId::Ft, current_joint_positions, transforms.base_ft) ||
    !query(KinematicsFrameId::Tip, current_joint_positions, transforms.base_tip) ||
    !query(
      KinematicsFrameId::Control, current_joint_positions,
      transforms.base_control) ||
    !query(KinematicsFrameId::Cog, current_joint_positions, transforms.base_cog))
  {
    return false;
  }

  const std::pair<KinematicsFrameId, const Eigen::Isometry3d *> checks[] = {
    {KinematicsFrameId::WorldBase, &transforms.world_base},
    {KinematicsFrameId::Ft, &transforms.ref_base_ft},
    {KinematicsFrameId::Ft, &transforms.base_ft},
    {KinematicsFrameId::Tip, &transforms.base_tip},
    {KinematicsFrameId::Control, &transforms.base_control},
    {KinematicsFrameId::Cog, &transforms.base_cog},
  };
  for (const auto & check : checks)
  {
    if (!is_valid_transform(*check.second))
    {
      error.stage = KinematicsContractStage::InvalidTransform;
      error.frame = check.first;
      return false;
    }
  }
  return true;
}

}  // namespace admittance_controller
