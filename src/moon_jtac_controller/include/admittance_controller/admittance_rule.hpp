// Copyright (c) 2021, PickNik, Inc.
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
//
/// \authors: Denis Stogl, Andy Zelenak, Paul Gesel

#ifndef ADMITTANCE_CONTROLLER__ADMITTANCE_RULE_HPP_
#define ADMITTANCE_CONTROLLER__ADMITTANCE_RULE_HPP_

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "admittance_controller/admittance_controller_parameters.hpp"
#include "admittance_controller/admittance_runtime.hpp"
#include "admittance_controller/fault_types.hpp"
#include "admittance_controller/ros_kdl_kinematics_model.hpp"
#include "control_msgs/msg/admittance_controller_state.hpp"
#include "controller_interface/controller_interface.hpp"
#include "geometry_msgs/msg/wrench.hpp"
#include "tf2_eigen/tf2_eigen.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

namespace admittance_controller
{
// StopReason / CheckStatus / ConstraintType / FaultDetail 定义在 fault_types.hpp，
// 由本头文件统一引入，保持原有包含路径可用。
// AdmittanceLimitSnapshot / AdmittanceLimitInput 定义在 admittance_runtime.hpp。

/// ROS 适配 facade：
/// - 读取 ROS 参数并映射为纯 AdmittanceRuntimeParameters；
/// - 配置期加载 RosKdlKinematicsModel；
/// - 把 ROS 消息转换为纯输入，再从纯候选复制回消息。
///
/// 所有导纳公式、滤波、运动学变换检查、限值解析、候选提交/丢弃均在
/// AdmittanceRuntime 中；本类不持有第二份积分、滤波或候选状态。
class AdmittanceRule
{
public:
  explicit AdmittanceRule(
    const std::shared_ptr<admittance_controller::ParamListener> & parameter_handler)
  {
    parameter_handler_ = parameter_handler;
    parameters_ = parameter_handler_->get_params();
    num_joints_ = parameters_.joints.size();
    reset(num_joints_);
  }

  /// Configure admittance rule memory using number of joints and load kinematics plugin.
  controller_interface::return_type configure(
    const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node, const size_t num_joint);

  /// Reset all values back to default（配置/停用路径，允许重新分配）
  controller_interface::return_type reset(const size_t num_joints);

  /**
   * @brief 停止后恢复专用：只操作预分配运行状态，不初始化消息、不调整容器。
   *
   * 把名义关节参考设为 hold_reference，并清零导纳位置/速度修正、笛卡尔修正速度和
   * 加速度修正、候选与工作区，同时清空力滤波记忆。参数、参数版本和诊断周期编号不变。
   * 缓冲尺寸不匹配或 hold_reference 非有限时返回 false。
   */
  bool reset_runtime_state_for_hold(const std::vector<double> & hold_reference);

  /**
   * 兼容旧调用形状：只计算并校验变换，返回是否成功。
   * 新运行路径在 AdmittanceRuntime::prepare() 内部完成同一计算。
   */
  bool get_all_transforms(
    const trajectory_msgs::msg::JointTrajectoryPoint & current_joint_state,
    const trajectory_msgs::msg::JointTrajectoryPoint & reference_joint_state);

  /**
   * Updates parameter_ struct if any parameters have changed since last update.
   * Converts ROS parameters into plain numeric parameters for AdmittanceRuntime.
   */
  void apply_parameters_update();

  /**
   * 准备本周期候选：把 ROS 消息转换为纯输入并调用 AdmittanceRuntime::prepare()。
   * 不提交正式积分/输出；成功时 candidate_valid() 为 true。
   */
  StopReason prepare_candidate(
    const trajectory_msgs::msg::JointTrajectoryPoint & current_joint_state,
    const geometry_msgs::msg::Wrench & measured_wrench,
    const trajectory_msgs::msg::JointTrajectoryPoint & reference_joint_state,
    const rclcpp::Duration & period,
    trajectory_msgs::msg::JointTrajectoryPoint & candidate_joint_states);

  /// 纯输入版本：宿主自己构造 AdmittanceRuntimeInput，不经过 ROS 消息。
  StopReason prepare_candidate(
    const AdmittanceRuntimeInput & input, double dt);

  /// 丢弃本周期候选：只清除候选有效标记，正式积分状态与正式输出保持不变。
  void discard_candidate();

  /// 提交本周期候选：仅当候选有效、周期与参数版本都匹配时才提交。
  bool commit_candidate();

  /**
   * Set fields of `state_message` from current admittance controller state.
   */
  const control_msgs::msg::AdmittanceControllerState & get_controller_state();

  /// 返回 base 系滤波前六维力（重力补偿已扣除、未做指数平滑）。
  const Vector6d & get_wrench_base_raw() const
  {
    return runtime_.wrench_base_raw();
  }

  /// 最近一个 prepare_candidate() 周期的故障/拒绝原因；只用于诊断记录。
  StopReason last_fault_reason() const { return runtime_.last_fault_reason(); }

  /// 最近一个 prepare_candidate() 周期的故障细节（关节/分量/触发值/阈值）。
  const FaultDetail & last_fault_detail() const { return runtime_.last_fault_detail(); }

  /// 本周期候选是否已完成计算且仍待提交。
  bool candidate_valid() const { return runtime_.candidate_valid(); }

  /// 候选是否属于当前周期，可用于写入前的最后检查。
  bool candidate_ready() const { return runtime_.candidate_ready(); }

  /// 候选所属周期编号；候选无效时为 0。
  uint64_t candidate_cycle() const { return runtime_.candidate_cycle(); }

  /// 本周期候选输出。仅在 candidate_valid() 为 true 时有意义。
  const AdmittanceOutput & candidate_output() const
  {
    return runtime_.candidate_output();
  }

  /// 本周期候选积分记忆。仅在 candidate_valid() 为 true 时有意义。
  const AdmittanceMemory & candidate_memory() const
  {
    return runtime_.candidate_memory();
  }

  /// 本周期候选命令（参考 + 修正）；仅在 candidate_valid() 为 true 时有意义。
  const AdmittanceCommandCandidate & candidate_command() const
  {
    return runtime_.candidate_command();
  }

  /// 最近一次成功提交滤波的 base 系补偿后六维力。
  const Vector6d & wrench_base() const { return runtime_.wrench_base(); }

  /// 由控制器订阅外部节点发布的 T_world_base（base_link ← 模型根），
  /// 替代 KDL 对 fixed_world_frame 的链内查询。
  void set_external_world_transform(const Eigen::Isometry3d & transform)
  {
    external_world_transform_ = transform;
    use_external_world_transform_ = true;
  }

  bool uses_external_world_transform() const { return use_external_world_transform_; }

  /// 本周期导纳修正限值快照；由 apply_parameters_update() 一次展开。
  const AdmittanceLimitSnapshot & limit_snapshot() const
  {
    return runtime_.limit_snapshot();
  }

  /// 诊断用周期编号：本次 prepare 所属周期、滤波最后成功周期、积分最后提交周期。
  uint64_t current_cycle() const { return runtime_.current_cycle(); }
  uint64_t filter_success_cycle() const { return runtime_.filter_success_cycle(); }
  uint64_t integration_commit_cycle() const
  {
    return runtime_.integration_commit_cycle();
  }
  /// 参数版本号；每次检测到参数变化递增。
  uint64_t parameter_version() const { return runtime_.parameter_version(); }

  /// 导纳候选检查：只读，不修改候选、不提交积分、不写历史。
  FaultDetail evaluate_candidate(
    const AdmittanceMemory & candidate, const AdmittanceOutput & output, double dt,
    const AdmittanceLimitSnapshot & limits) const
  {
    return runtime_.evaluate_candidate(candidate, output, dt, limits);
  }

  /// 已应用的 ROS 参数快照（只读）。
  const admittance_controller::Params & parameters() const { return parameters_; }

private:
  template <typename T1, typename T2>
  void vec_to_eigen(const std::vector<T1> & data, T2 & matrix);

  void refresh_runtime_parameters();

  std::shared_ptr<admittance_controller::ParamListener> parameter_handler_;
  admittance_controller::Params parameters_;
  size_t num_joints_ = 0;

  // 纯运行模块：唯一积分/滤波/候选状态。
  AdmittanceRuntime runtime_;

  // 参数映射缓冲：配置期分配；稳态只写元素，不重新分配。
  AdmittanceRuntimeParameters runtime_parameters_;

  // 配置期加载的纯运动学契约实现；运行期只按枚举访问。
  std::unique_ptr<RosKdlKinematicsModel> kinematics_;

  // 外部世界变换：由宿主读取后作为纯快照传给运行层。
  Eigen::Isometry3d external_world_transform_{Eigen::Isometry3d::Identity()};
  bool use_external_world_transform_{false};

  // 本周期纯输入复用缓冲，配置期按关节数预分配。
  AdmittanceRuntimeInput runtime_input_;

  // 限值错误只在状态切换时记录一次，避免每周期刷屏。
  bool joint_limit_error_logged_{false};

  // 配置期缓存的 FT frame 名称，避免状态消息组装时每周期构造临时字符串。
  std::string configured_ft_frame_name_;

  // ROS 状态消息快照：只由 get_controller_state() 从数值结果生成。
  control_msgs::msg::AdmittanceControllerState state_message_;
};

}  // namespace admittance_controller

#endif  // ADMITTANCE_CONTROLLER__ADMITTANCE_RULE_HPP_
