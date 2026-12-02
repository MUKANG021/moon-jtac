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

#ifndef MOON_JTAC_CONTROLLER__ADMITTANCE_INPUT_HPP_
#define MOON_JTAC_CONTROLLER__ADMITTANCE_INPUT_HPP_

#include <array>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include "admittance_controller/fault_types.hpp"
#include "geometry_msgs/msg/wrench.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

namespace moon_jtac_controller
{
/**
 * @brief 诊断用的单周期力输入记录。
 *
 * 六维顺序固定为 Fx,Fy,Fz,Tx,Ty,Tz。`raw` 是从硬件状态接口读到的传感器
 * 坐标系数值（固定零偏应已在硬件/驱动层扣除）；`compensated` 是重力补偿、
 * 滤波后进入导纳核心的 base 系控制输入。两者分开保存，不能互相替代。
 */
struct AdmittanceWrenchSample
{
  bool raw_valid = false;
  bool compensated_valid = false;
  std::array<double, 6> raw{};
  std::array<double, 6> compensated{};
};

/// 外部基座变换的本周期状态；required=false 表示该实现不依赖外部变换。
struct AdmittanceTransformSample
{
  bool required = false;
  bool valid = false;
};

/**
 * @brief 正常情况下“名义参考 → 导纳候选”的接口。
 *
 * 真实实现包装现有 `admittance_controller::AdmittanceRule`，保留其运动学、
 * 力滤波与导纳公式。控制器只依赖本接口：参考、当前状态和测量力是显式输入，
 * 候选命令是唯一输出；是否提交积分由控制器在最终命令写入成功后决定。
 * 停止/保持路径不调用本接口。
 */
class AdmittanceInput
{
public:
  virtual ~AdmittanceInput() = default;

  /// 配置期加载运动学插件、准备预分配缓冲；不得在实时周期调用。
  virtual bool configure(
    const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node, size_t num_joints) = 0;

  /// 配置期把 ROS 参数转换为数值参数；不得在实时周期调用。
  virtual void update_parameters() = 0;

  /// 已应用的导纳参数版本，只在非实时侧读取并固化进目标上下文。
  /// 版本变化表示运动/停止数值参数已经整体替换，不允许与新目标混用。
  virtual uint64_t parameter_version() const = 0;

  /// FT 传感器名称；空字符串表示该实现不需要 FT 状态接口（测试注入）。
  virtual const std::string & ft_sensor_name() const = 0;

  /// 新目标开始时建立一致的参考与积分基准：
  /// 名义参考 = hold_reference，位置/速度修正与笛卡尔修正速度清零。
  /// 只操作预分配状态，不分配内存。
  virtual bool reset_for_hold(const std::vector<double> & hold_reference) = 0;

  /// 用同一采样时刻的 q_ref/v_ref/a_ref 生成候选。返回 None 时候选有效，
  /// 但积分状态尚未提交；调用方必须在最终命令写入成功后 commit_candidate()。
  virtual admittance_controller::StopReason prepare(
    const trajectory_msgs::msg::JointTrajectoryPoint & current_joint_state,
    const geometry_msgs::msg::Wrench & measured_wrench,
    const trajectory_msgs::msg::JointTrajectoryPoint & reference_joint_state,
    const rclcpp::Duration & period,
    trajectory_msgs::msg::JointTrajectoryPoint & candidate) = 0;

  /// 最终命令写入成功后提交候选积分；失败路径必须调用 discard_candidate()。
  virtual bool commit_candidate() = 0;
  virtual void discard_candidate() = 0;

  /// 最近一次 prepare() 的故障细节；只在返回非 None 时有意义。
  virtual const admittance_controller::FaultDetail & last_fault_detail() const = 0;

  /// 最近一次 prepare() 实际使用的原始/补偿后六维力。只用于诊断记录，
  /// 不参与计算；失败的 prepare 也可能给出有效的 raw 输入。
  virtual void last_wrench_sample(AdmittanceWrenchSample & sample) const = 0;

  /// 最近一次 prepare() 的外部变换状态。超时判定沿用本机接收时刻，
  /// 不读取消息 header.stamp。
  virtual void last_transform(AdmittanceTransformSample & sample) const = 0;

  /// 原始力所在传感器坐标系；空字符串表示该实现没有实际力输入。
  virtual const std::string & raw_wrench_frame() const = 0;

  /// 补偿后控制输入所在的 base 坐标系。
  virtual const std::string & compensated_wrench_frame() const = 0;
};

/// 构造真实导纳规则。参数取自 `node` 上以 `prefix` 开头的
/// `admittance_controller` 参数块；`joints` 会预置并校验为控制器关节顺序。
/// 失败时返回 nullptr 并在 error 中给出原因（非实时配置路径）。
std::unique_ptr<AdmittanceInput> make_admittance_rule_input(
  const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node,
  const std::string & prefix,
  const std::vector<std::string> & joints,
  const std::vector<std::string> & command_interfaces,
  const std::vector<std::string> & state_interfaces,
  std::string & error);

}  // namespace moon_jtac_controller

#endif  // MOON_JTAC_CONTROLLER__ADMITTANCE_INPUT_HPP_
