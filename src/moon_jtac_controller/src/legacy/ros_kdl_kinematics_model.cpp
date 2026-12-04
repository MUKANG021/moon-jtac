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

#include "admittance_controller/ros_kdl_kinematics_model.hpp"

namespace admittance_controller
{
bool RosKdlKinematicsModel::initialize(
  const std::shared_ptr<rclcpp::node_interfaces::NodeParametersInterface> &
    node_parameters,
  const KinematicsFrameSet & frames, const KinematicsModelIdentity & identity)
{
  initialized_ = false;
  frames_ = frames;
  identity_ = identity;
  if (
    identity.plugin_package.empty() || identity.plugin_name.empty() ||
    frames.ft.empty() || frames.tip.empty())
  {
    return false;
  }
  if (!adapter_.initialize(
      node_parameters, identity.plugin_package, identity.plugin_name, frames.tip,
      frames.ft))
  {
    return false;
  }
  initialized_ = true;
  return true;
}

const std::string * RosKdlKinematicsModel::frame_name(
  KinematicsFrameId frame) const
{
  switch (frame)
  {
    case KinematicsFrameId::Ft:
      return &frames_.ft;
    case KinematicsFrameId::Tip:
      return &frames_.tip;
    case KinematicsFrameId::Control:
      return &frames_.control;
    case KinematicsFrameId::Cog:
      return &frames_.cog;
    case KinematicsFrameId::WorldBase:
      return &frames_.world_base;
    default:
      return nullptr;
  }
}

bool RosKdlKinematicsModel::calculate_frame(
  KinematicsFrameId frame, const Eigen::VectorXd & joint_positions,
  Eigen::Isometry3d & transform)
{
  const std::string * name = frame_name(frame);
  if (!ready() || name == nullptr || name->empty())
  {
    return false;
  }
  return adapter_.calculate_link_transform(*name, joint_positions, transform);
}

}  // namespace admittance_controller
