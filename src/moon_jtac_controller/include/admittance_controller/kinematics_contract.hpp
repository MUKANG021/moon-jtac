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

#ifndef ADMITTANCE_CONTROLLER__KINEMATICS_CONTRACT_HPP_
#define ADMITTANCE_CONTROLLER__KINEMATICS_CONTRACT_HPP_

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cmath>
#include <cstdint>
#include <string>

#include "admittance_controller/admittance_core.hpp"

namespace admittance_controller
{
/// 配置期固定下来的 frame 标识。控制周期只使用枚举，不查找名称。
enum class KinematicsFrameId : std::uint8_t
{
  Ft = 0,
  Tip,
  Control,
  Cog,
  WorldBase,
};

/// 配置期解析一次的 frame 名称；仅用于初始化和诊断。
struct KinematicsFrameSet
{
  std::string ft;
  std::string tip;
  std::string control;
  std::string cog;
  std::string world_base;
};

/// 模型与求逆策略身份；进入配置身份/运行记录。
struct KinematicsModelIdentity
{
  std::string model_digest;
  std::string plugin_package;
  std::string plugin_name;
  std::string inverse_strategy;
};

struct KinematicsTransforms
{
  Eigen::Isometry3d ref_base_ft{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d base_ft{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d base_tip{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d base_control{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d base_cog{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d world_base{Eigen::Isometry3d::Identity()};
};

enum class KinematicsContractStage : std::uint8_t
{
  NotReady = 0,
  InvalidInput,
  FrameFailure,
  InvalidTransform,
};

struct KinematicsContractError
{
  KinematicsContractStage stage = KinematicsContractStage::NotReady;
  KinematicsFrameId frame = KinematicsFrameId::Ft;
};

/// 失败阶段的静态文本；只返回字符串字面量，不构造 std::string。
/// 实时路径只保存/比较枚举与帧标识；需要完整文本的非实时日志再调用本函数。
const char * kinematics_contract_error_text(
  KinematicsContractStage stage) noexcept;

/// 纯运动学模型：正运动学按固定帧枚举查询，增量映射沿用 DifferentialKinematics。
class KinematicsModel : public DifferentialKinematics
{
public:
  ~KinematicsModel() override = default;

  virtual bool ready() const = 0;
  virtual const KinematicsFrameSet & frames() const = 0;
  virtual const KinematicsModelIdentity & identity() const = 0;

  /// 正运动学：frame 是配置期绑定值，q 顺序与配置链一致。
  virtual bool calculate_frame(
    KinematicsFrameId frame, const Eigen::VectorXd & joint_positions,
    Eigen::Isometry3d & transform) = 0;
};

/// 同一次 q 上计算 FT/control/CoG/tip 正运动学，并校验所有变换有限且旋转正交。
/// use_external_world=true 时直接使用外部 T_world_base，不再向模型查询 world frame。
bool compute_kinematics_transforms(
  KinematicsModel & model, const Eigen::VectorXd & current_joint_positions,
  const Eigen::VectorXd & reference_joint_positions, bool use_external_world,
  const Eigen::Isometry3d & external_world_base, KinematicsTransforms & transforms,
  KinematicsContractError & error);

/// 变换有效性：有限、旋转正交、行列式为 1。
inline bool is_valid_transform(const Eigen::Isometry3d & transform)
{
  if (!transform.matrix().allFinite())
  {
    return false;
  }
  const Eigen::Matrix3d & rotation = transform.rotation();
  const Eigen::Matrix3d orthogonality_error =
    rotation.transpose() * rotation - Eigen::Matrix3d::Identity();
  return orthogonality_error.norm() < 1e-6 &&
         std::abs(rotation.determinant() - 1.0) < 1e-6;
}

}  // namespace admittance_controller

#endif  // ADMITTANCE_CONTROLLER__KINEMATICS_CONTRACT_HPP_
