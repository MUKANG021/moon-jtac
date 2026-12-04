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

#ifndef ADMITTANCE_CONTROLLER__ROS_KDL_KINEMATICS_MODEL_HPP_
#define ADMITTANCE_CONTROLLER__ROS_KDL_KINEMATICS_MODEL_HPP_

#include <memory>
#include <string>

#include "admittance_controller/kinematics_adapter.hpp"
#include "admittance_controller/kinematics_contract.hpp"
#include "rclcpp/node_interfaces/node_parameters_interface.hpp"

namespace admittance_controller
{
/// ROS/KDL 适配器：把现有插件包装成纯 KinematicsModel。
/// frame 名称在 initialize 时绑定，控制周期只按枚举访问，不再查参数。
class RosKdlKinematicsModel : public KinematicsModel
{
public:
  bool initialize(
    const std::shared_ptr<rclcpp::node_interfaces::NodeParametersInterface> &
      node_parameters,
    const KinematicsFrameSet & frames, const KinematicsModelIdentity & identity);

  bool ready() const override { return initialized_ && adapter_.ready(); }
  const KinematicsFrameSet & frames() const override { return frames_; }
  const KinematicsModelIdentity & identity() const override { return identity_; }

  bool calculate_frame(
    KinematicsFrameId frame, const Eigen::VectorXd & joint_positions,
    Eigen::Isometry3d & transform) override;

  bool cartesian_to_joint(
    const Eigen::VectorXd & joint_positions, const Vector6d & cartesian_deltas,
    Eigen::VectorXd & joint_deltas) override
  {
    return adapter_.cartesian_to_joint(
      joint_positions, cartesian_deltas, joint_deltas);
  }

  bool joint_to_cartesian(
    const Eigen::VectorXd & joint_positions, const Eigen::VectorXd & joint_deltas,
    Vector6d & cartesian_deltas) override
  {
    return adapter_.joint_to_cartesian(
      joint_positions, joint_deltas, cartesian_deltas);
  }

  const std::string & error_message() const { return adapter_.error_message(); }

private:
  const std::string * frame_name(KinematicsFrameId frame) const;

  KinematicsAdapter adapter_;
  KinematicsFrameSet frames_;
  KinematicsModelIdentity identity_;
  bool initialized_ = false;
};

}  // namespace admittance_controller

#endif  // ADMITTANCE_CONTROLLER__ROS_KDL_KINEMATICS_MODEL_HPP_
