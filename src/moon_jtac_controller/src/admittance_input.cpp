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

#include "moon_jtac_controller/admittance_input.hpp"

#include <chrono>
#include <cmath>
#include <string>
#include <utility>

#include "admittance_controller/admittance_rule_impl.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "moon_jtac_controller/external_transform_buffer.hpp"
#include "rclcpp/logging.hpp"
#include "tf2_eigen/tf2_eigen.hpp"

namespace moon_jtac_controller
{
namespace
{
/// 包装现有 AdmittanceRule：公式、运动学与力处理都复用其实现。
class AdmittanceRuleInput : public AdmittanceInput
{
public:
  AdmittanceRuleInput(
    std::shared_ptr<admittance_controller::ParamListener> parameter_handler,
    std::string prefix)
  : parameter_handler_(std::move(parameter_handler)), prefix_(std::move(prefix))
  {
    rule_ = std::make_unique<admittance_controller::AdmittanceRule>(parameter_handler_);
  }

  bool configure(
    const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node, size_t num_joints) override
  {
    base_transform_error_logged_ = false;
    transform_sample_ = AdmittanceTransformSample{};
    wrench_sample_ = AdmittanceWrenchSample{};
    if (rule_->configure(node, num_joints) != controller_interface::return_type::OK)
    {
      return false;
    }
    // 单臂模型根为 Waist_Link2；KDL 链内没有 base_link，世界/重力方向必须由
    // 外部变换提供。话题与前缀沿用旧控制器配置，便于直接复用现有发布器。
    const std::string topic_parameter = prefix_ + "base_transform_topic";
    if (!node->has_parameter(topic_parameter))
    {
      node->declare_parameter<std::string>(topic_parameter, "");
    }
    // 与旧控制器共用同一份配置；本版本只使用话题，超时参数先声明以接受覆盖。
    const std::string timeout_parameter = prefix_ + "base_transform_timeout_s";
    if (!node->has_parameter(timeout_parameter))
    {
      node->declare_parameter<double>(timeout_parameter, 0.5);
    }
    const double timeout_s = node->get_parameter(timeout_parameter).as_double();
    if (!std::isfinite(timeout_s) || timeout_s <= 0.0)
    {
      RCLCPP_ERROR(
        node->get_logger(),
        "参数 '%s' 必须为有限正数（当前 %g）",
        timeout_parameter.c_str(), timeout_s);
      return false;
    }
    base_transform_timeout_s_ = timeout_s;
    const std::string topic = node->get_parameter(topic_parameter).as_string();
    if (topic.empty())
    {
      requires_external_transform_ = false;
      return true;
    }
    requires_external_transform_ = true;
    base_transform_buffer_.reset();
    const std::string expected_parent =
      rule_->parameters_.fixed_world_frame.frame.id;
    const std::string expected_child = rule_->parameters_.kinematics.base;
    base_transform_subscription_ =
      node->create_subscription<geometry_msgs::msg::TransformStamped>(
        topic, rclcpp::SystemDefaultsQoS(),
        [this, node, expected_parent, expected_child](
          const geometry_msgs::msg::TransformStamped::SharedPtr message) {
          if (
            message->header.frame_id != expected_parent ||
            message->child_frame_id != expected_child)
          {
            if (!base_transform_error_logged_)
            {
              RCLCPP_ERROR(
                node->get_logger(),
                "外部基座变换方向错误：期望 %s ← %s，收到 %s ← %s；忽略该消息",
                expected_parent.c_str(), expected_child.c_str(),
                message->header.frame_id.c_str(),
                message->child_frame_id.c_str());
              base_transform_error_logged_ = true;
            }
            return;
          }
          const Eigen::Isometry3d transform = tf2::transformToEigen(*message);
          if (!transform.matrix().allFinite())
          {
            if (!base_transform_error_logged_)
            {
              RCLCPP_ERROR(
                node->get_logger(), "外部基座变换包含非有限值；忽略该消息");
              base_transform_error_logged_ = true;
            }
            return;
          }
          base_transform_error_logged_ = false;
          // 回调只写入交接缓冲，绝不直接修改导纳规则。
          base_transform_buffer_.update(
            transform, std::chrono::steady_clock::now());
        });
    RCLCPP_INFO(
      node->get_logger(), "JTAC 使用外部基座变换话题：%s（超时 %.3f s）",
      topic.c_str(), base_transform_timeout_s_);
    return true;
  }

  void update_parameters() override { rule_->apply_parameters_update(); }

  uint64_t parameter_version() const override { return rule_->parameter_version(); }

  const std::string & ft_sensor_name() const override
  {
    return rule_->parameters_.ft_sensor.name;
  }

  bool reset_for_hold(const std::vector<double> & hold_reference) override
  {
    return rule_->reset_runtime_state_for_hold(hold_reference);
  }

  admittance_controller::StopReason prepare(
    const trajectory_msgs::msg::JointTrajectoryPoint & current_joint_state,
    const geometry_msgs::msg::Wrench & measured_wrench,
    const trajectory_msgs::msg::JointTrajectoryPoint & reference_joint_state,
    const rclcpp::Duration & period,
    trajectory_msgs::msg::JointTrajectoryPoint & candidate) override
  {
    transform_fault_ = admittance_controller::FaultDetail{};
    // 原始输入先单独保存：即使随后运动学/核心失败，诊断仍能说明
    // 本周期读到的传感器数值与坐标系。
    wrench_sample_ = AdmittanceWrenchSample{};
    const std::array<double, 6> raw{
      measured_wrench.force.x, measured_wrench.force.y, measured_wrench.force.z,
      measured_wrench.torque.x, measured_wrench.torque.y, measured_wrench.torque.z};
    bool raw_finite = true;
    for (const double value : raw)
    {
      raw_finite = raw_finite && std::isfinite(value);
    }
    if (raw_finite)
    {
      wrench_sample_.raw = raw;
      wrench_sample_.raw_valid = true;
    }

    transform_sample_ = AdmittanceTransformSample{};
    transform_sample_.required = requires_external_transform_;
    if (requires_external_transform_)
    {
      Eigen::Isometry3d transform;
      if (!base_transform_buffer_.read(
            std::chrono::steady_clock::now(), base_transform_timeout_s_, transform))
      {
        // 断流、从未收到或无效输入：不能用上一份无限期有效的变换继续
        // 计算重力方向和坐标变换。明确返回运动学失败，由外层进入停止。
        transform_sample_.valid = false;
        transform_fault_.reason =
          admittance_controller::StopReason::KinematicsFailure;
        transform_fault_.status = admittance_controller::CheckStatus::NotReady;
        return admittance_controller::StopReason::KinematicsFailure;
      }
      // 只有实时线程写规则；回调只写上面的交接缓冲。
      rule_->set_external_world_transform(transform);
    }
    // 不需要外部变换时，本项没有缺失，记录为 valid=true。
    transform_sample_.valid = true;

    const auto reason = rule_->prepare_candidate(
      current_joint_state, measured_wrench, reference_joint_state, period, candidate);
    // WrenchProcessor 的提交独立于积分候选：只要本周期滤波成功，就可以
    // 记录实际进入核心的 base 系补偿后控制输入，即使核心随后失败。
    if (rule_->filter_success_cycle() == rule_->current_cycle())
    {
      const auto & state = rule_->get_controller_state();
      const auto & wrench = state.wrench_base.wrench;
      wrench_sample_.compensated = std::array<double, 6>{
        wrench.force.x, wrench.force.y, wrench.force.z,
        wrench.torque.x, wrench.torque.y, wrench.torque.z};
      wrench_sample_.compensated_valid = true;
    }
    return reason;
  }

  void last_wrench_sample(AdmittanceWrenchSample & sample) const override
  {
    sample = wrench_sample_;
  }

  void last_transform(AdmittanceTransformSample & sample) const override
  {
    sample = transform_sample_;
  }

  const std::string & raw_wrench_frame() const override
  {
    return rule_->parameters_.ft_sensor.frame.id;
  }

  const std::string & compensated_wrench_frame() const override
  {
    return rule_->parameters_.kinematics.base;
  }

  bool commit_candidate() override { return rule_->commit_candidate(); }

  void discard_candidate() override { rule_->discard_candidate(); }

  const admittance_controller::FaultDetail & last_fault_detail() const override
  {
    return transform_fault_.reason != admittance_controller::StopReason::None
      ? transform_fault_
      : rule_->last_fault_detail();
  }

private:
  std::shared_ptr<admittance_controller::ParamListener> parameter_handler_;
  std::unique_ptr<admittance_controller::AdmittanceRule> rule_;
  std::string prefix_;
  rclcpp::Subscription<geometry_msgs::msg::TransformStamped>::SharedPtr
    base_transform_subscription_;
  ExternalTransformBuffer base_transform_buffer_;
  admittance_controller::FaultDetail transform_fault_;
  AdmittanceWrenchSample wrench_sample_;
  AdmittanceTransformSample transform_sample_;
  double base_transform_timeout_s_ = 0.5;
  bool requires_external_transform_ = false;
  bool base_transform_error_logged_ = false;
};
}  // namespace

std::unique_ptr<AdmittanceInput> make_admittance_rule_input(
  const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node,
  const std::string & prefix,
  const std::vector<std::string> & joints,
  const std::vector<std::string> & command_interfaces,
  const std::vector<std::string> & state_interfaces,
  std::string & error)
{
  error.clear();
  if (!node)
  {
    error = "admittance: node is null";
    return nullptr;
  }
  try
  {
    // 导纳参数块与控制器自己的参数共用同一个节点，因此使用前缀隔离。
    // joints/command_interfaces/state_interfaces 是 AdmittanceRule 参数模型
    // 的必填项；用本控制器已经解析出的值预置，避免重复配置。
    const std::string joints_name = prefix + "joints";
    if (!node->has_parameter(joints_name))
    {
      node->declare_parameter<std::vector<std::string>>(joints_name, joints);
    }
    if (!node->has_parameter(prefix + "command_interfaces"))
    {
      node->declare_parameter<std::vector<std::string>>(
        prefix + "command_interfaces", command_interfaces);
    }
    if (!node->has_parameter(prefix + "state_interfaces"))
    {
      node->declare_parameter<std::vector<std::string>>(
        prefix + "state_interfaces", state_interfaces);
    }

    // 关节顺序必须与控制器一致；否则导纳修正会叠加到错误的关节。
    const auto resolved_joints = node->get_parameter(joints_name).as_string_array();
    if (resolved_joints != joints)
    {
      error = "admittance: " + joints_name + " must match the controller joint order";
      return nullptr;
    }

    auto parameter_handler =
      std::make_shared<admittance_controller::ParamListener>(node, prefix);
    auto input = std::make_unique<AdmittanceRuleInput>(parameter_handler, prefix);
    if (input->ft_sensor_name().empty())
    {
      error = "admittance: ft_sensor.name must not be empty";
      return nullptr;
    }
    return input;
  }
  catch (const std::exception & exception)
  {
    error = std::string("admittance parameters: ") + exception.what();
    return nullptr;
  }
}

}  // namespace moon_jtac_controller
