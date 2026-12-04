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

#ifndef ADMITTANCE_CONTROLLER__KINEMATICS_ADAPTER_HPP_
#define ADMITTANCE_CONTROLLER__KINEMATICS_ADAPTER_HPP_

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <memory>
#include <string>

#include "admittance_controller/admittance_core.hpp"
#include "kinematics_interface/kinematics_interface.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/node_interfaces/node_parameters_interface.hpp"

namespace admittance_controller
{
/// 运动学适配层：加载现有 KDL 插件，把 frame 名称与核心需要的接口隔离开。
/// 不决定停止、不接管轨迹；失败只通过返回值上报给上层。
class KinematicsAdapter : public DifferentialKinematics
{
public:
  /// 只能在配置/重新配置阶段调用。FT frame 是结构参数：
  /// 初始化成功后不可运行中修改；若需更换必须重新初始化并重建核心状态。
  bool initialize(
    const std::shared_ptr<rclcpp::node_interfaces::NodeParametersInterface> & node_parameters,
    const std::string & plugin_package, const std::string & plugin_name,
    const std::string & tip_frame, const std::string & ft_frame)
  {
    // 初始化开始即清除就绪标记，并销毁旧插件，避免失败后残留可用假象。
    initialized_ = false;
    error_message_.clear();
    kinematics_.reset();
    loader_.reset();

    try
    {
      auto loader =
        std::make_shared<pluginlib::ClassLoader<kinematics_interface::KinematicsInterface>>(
          plugin_package, "kinematics_interface::KinematicsInterface");
      auto kinematics = std::unique_ptr<kinematics_interface::KinematicsInterface>(
        loader->createUnmanagedInstance(plugin_name));
      if (!kinematics->initialize(node_parameters, tip_frame))
      {
        error_message_ = "kinematics plugin initialize() failed";
        return false;
      }

      // 全部成功后才提交插件对象与 frame。
      loader_ = std::move(loader);
      kinematics_ = std::move(kinematics);
    }
    catch (const pluginlib::PluginlibException & ex)
    {
      error_message_ = ex.what();
      return false;
    }

    ft_frame_ = ft_frame;
    initialized_ = true;
    return true;
  }

  /// “初始化成功且可计算”，而不是仅“插件对象存在”。
  bool ready() const { return initialized_ && kinematics_ != nullptr; }

  const std::string & error_message() const { return error_message_; }

  /// 配置期确定的 FT frame；正运动学查询与增量映射共用这一个值。
  const std::string & ft_frame() const { return ft_frame_; }

  /// 通用 frame 查询：仅供上层组装变换，不属于核心接口。
  bool calculate_link_transform(
    const std::string & frame, const Eigen::VectorXd & joint_positions,
    Eigen::Isometry3d & transform)
  {
    if (!ready())
    {
      return false;
    }
    return kinematics_->calculate_link_transform(joint_positions, frame, transform);
  }

  bool cartesian_to_joint(
    const Eigen::VectorXd & joint_positions, const Vector6d & cartesian_deltas,
    Eigen::VectorXd & joint_deltas) override
  {
    if (!ready())
    {
      return false;
    }
    return kinematics_->convert_cartesian_deltas_to_joint_deltas(
      joint_positions, cartesian_deltas, ft_frame_, joint_deltas);
  }

  bool joint_to_cartesian(
    const Eigen::VectorXd & joint_positions, const Eigen::VectorXd & joint_deltas,
    Vector6d & cartesian_deltas) override
  {
    if (!ready())
    {
      return false;
    }
    return kinematics_->convert_joint_deltas_to_cartesian_deltas(
      joint_positions, joint_deltas, ft_frame_, cartesian_deltas);
  }

private:
  std::shared_ptr<pluginlib::ClassLoader<kinematics_interface::KinematicsInterface>> loader_;
  std::unique_ptr<kinematics_interface::KinematicsInterface> kinematics_;
  std::string ft_frame_;
  std::string error_message_;
  bool initialized_ = false;
};

}  // namespace admittance_controller

#endif  // ADMITTANCE_CONTROLLER__KINEMATICS_ADAPTER_HPP_
