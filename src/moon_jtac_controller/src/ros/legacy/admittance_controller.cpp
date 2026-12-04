// Copyright (c) 2022, PickNik, Inc.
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

#include "admittance_controller/admittance_controller.hpp"

#include <tinyxml2.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "admittance_controller/admittance_rule_impl.hpp"
#include "admittance_controller/command_history_ros.hpp"
#include "geometry_msgs/msg/wrench.hpp"
#include "rcutils/logging_macros.h"
#include "tf2_ros/buffer.h"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

namespace admittance_controller
{
namespace
{
// 非连续关节的位置上下界必须留出至少这一点可用区间。
// 上下界相等或过窄等于没有可用的运动范围，不能被当作“有位置限制”。
constexpr double kMinimumJointLimitSpan = 1e-6;

// 这些来源表示停止所需的前提已经不可信（反馈/历史/周期/命令接口/停止本身），
// 继续生成停止命令会制造“已经停止”的假象，必须升级为 Fault。
bool must_escalate_origin(StopOrigin origin)
{
  switch (origin)
  {
    case StopOrigin::FeedbackInvalid:
    case StopOrigin::HistoryInvalid:
    case StopOrigin::PeriodInvalid:
    case StopOrigin::CommandInterfaceUnavailable:
    case StopOrigin::StopInfeasible:
    case StopOrigin::StopWriteFailure:
    case StopOrigin::StopTimeout:
    case StopOrigin::Unknown:
      return true;
    default:
      return false;
  }
}
}  // namespace

controller_interface::CallbackReturn AdmittanceController::on_init()
{
  // initialize controller config
  try
  {
    parameter_handler_ = std::make_shared<admittance_controller::ParamListener>(get_node());
    admittance_ = std::make_unique<admittance_controller::AdmittanceRule>(parameter_handler_);
  }
  catch (const std::exception & e)
  {
    RCLCPP_ERROR(
      get_node()->get_logger(), "Exception thrown during init stage with message: %s \n", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  // 外部世界变换（B2）。为空时保持原有 KDL fixed_world_frame 行为。
  // controller_manager 可能已从参数文件自动声明这些参数，先检查再声明。
  if (!get_node()->has_parameter("base_transform_topic"))
  {
    base_transform_topic_ =
      get_node()->declare_parameter<std::string>("base_transform_topic", "");
  }
  else
  {
    base_transform_topic_ = get_node()->get_parameter("base_transform_topic").as_string();
  }
  if (!get_node()->has_parameter("base_transform_timeout_s"))
  {
    base_transform_timeout_s_ =
      get_node()->declare_parameter<double>("base_transform_timeout_s", 0.5);
  }
  else
  {
    base_transform_timeout_s_ =
      get_node()->get_parameter("base_transform_timeout_s").as_double();
  }
  use_external_world_transform_ = !base_transform_topic_.empty();
  if (use_external_world_transform_)
  {
    RCLCPP_INFO(
      get_node()->get_logger(), "使用外部基座变换话题：%s", base_transform_topic_.c_str());
  }

  // number of joints in controllers is fixed after initialization
  num_joints_ = admittance_->parameters().joints.size();

  // allocate dynamic memory
  last_reference_.positions.assign(num_joints_, 0.0);
  last_reference_.velocities.assign(num_joints_, 0.0);
  last_reference_.accelerations.assign(num_joints_, 0.0);
  last_commanded_ = last_reference_;
  reference_ = last_reference_;
  reference_admittance_ = last_reference_;
  command_to_write_ = last_reference_;
  joint_state_ = last_reference_;

  // 原始快照与有效性数组同样在配置阶段分配；控制周期内只写元素，不做 resize。
  raw_joint_state_ = last_reference_;
  input_validity_.joint_position_valid.assign(num_joints_, 0);
  input_validity_.joint_velocity_valid.assign(num_joints_, 0);
  input_validity_.joint_acceleration_valid.assign(num_joints_, 0);
  input_validity_.reference_position_valid.assign(num_joints_, 0);
  input_validity_.reference_velocity_valid.assign(num_joints_, 0);
  input_validity_.reference_position_hard_invalid.assign(num_joints_, 0);
  input_validity_.reference_velocity_hard_invalid.assign(num_joints_, 0);
  input_validity_.reference_acceleration_valid.assign(num_joints_, 0);
  cycle_selected_velocity_.assign(num_joints_, 0.0);
  cycle_selected_acceleration_.assign(num_joints_, 0.0);
  raw_reference_ = last_reference_;
  // 命令历史与两块候选缓冲区在配置阶段按关节数分配；控制周期内只写元素。
  ensure_command_history_storage(command_history_);
  ensure_command_history_storage(candidate_command_history_);
  ensure_command_history_storage(hold_command_history_);
  ensure_command_history_storage(stop_command_history_);
  hold_command_ = last_reference_;
  stop_candidate_.command = last_reference_;
  stop_target_position_.assign(num_joints_, 0.0);
  stop_endpoint_position_.assign(num_joints_, 0.0);
  hold_target_position_.assign(num_joints_, 0.0);
  stop_deceleration_.assign(num_joints_, 0.0);
  stop_velocity_tolerance_.assign(num_joints_, 0.0);
  stop_position_tolerance_.assign(num_joints_, 0.0);
  stop_following_error_.assign(num_joints_, 0.0);
  stop_position_margin_.assign(num_joints_, 0.0);
  stop_acceleration_limit_.assign(num_joints_, 0.0);
  stop_velocity_step_limit_.assign(num_joints_, 0.0);
  stop_lower_.assign(num_joints_, 0.0);
  stop_upper_.assign(num_joints_, 0.0);
  if (!stop_generator_.configure(num_joints_))
  {
    RCLCPP_ERROR(get_node()->get_logger(), "停止生成器缓冲区分配失败");
    return controller_interface::CallbackReturn::ERROR;
  }
  execution_state_machine_.reset();
  clear_stop_cause_records();
  reset_stop_runtime();
  // 关节状态接口只提供数值，没有时间戳或序列号。除非集成层显式提供证据，
  // 反馈新鲜度保持 UNKNOWN；有限数值不能单独证明反馈仍在更新。
  input_validity_.feedback_freshness = feedback_freshness_;
  input_validity_.feedback_freshness_source = feedback_freshness_source_;

  // robot_description passed as a parameter by the controller manager
  std::string robot_description;
  if (!get_node()->get_parameter("robot_description", robot_description))
  {
    RCLCPP_ERROR(get_node()->get_logger(), "'robot_description' parameter not set.");
    return controller_interface::CallbackReturn::ERROR;
  }

  if (robot_description.empty())
  {
    RCLCPP_ERROR(get_node()->get_logger(), "'robot_description' parameter is empty.");
    return controller_interface::CallbackReturn::ERROR;
  }

  if (
    parse_joint_limits_from_urdf(robot_description) !=
    controller_interface::CallbackReturn::SUCCESS)
  {
    return controller_interface::CallbackReturn::ERROR;
  }

  // 用同一份参数快照展开每个关节的有效限值；失败时整个控制器配置失败。
  if (resolve_joint_limits() != controller_interface::CallbackReturn::SUCCESS)
  {
    return controller_interface::CallbackReturn::ERROR;
  }
  if (resolve_stop_parameters() != controller_interface::CallbackReturn::SUCCESS)
  {
    return controller_interface::CallbackReturn::ERROR;
  }

  // 配置成功时逐关节列出实际采用的限值、启用状态和来源。
  log_joint_limits();

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn AdmittanceController::parse_joint_limits_from_urdf(
  const std::string & robot_description)
{
  // 解析关节位置/速度限制，供外层候选可执行性检查使用。
  // 每个受控关节必须在 URDF 中恰好匹配到一个受支持的活动关节：
  // 连续关节没有位置边界；其余活动关节必须具有有限且仍有可用区间的位置上下界。
  // 未匹配、重复定义或类型不支持都直接拒绝配置，不能静默退化为“无位置限制”。
  tinyxml2::XMLDocument doc;
  if (doc.Parse(robot_description.c_str()) != tinyxml2::XML_SUCCESS || doc.Error())
  {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "Failed to parse robot description XML from parameter 'robot_description': %s",
      doc.ErrorStr());
    return controller_interface::CallbackReturn::ERROR;
  }

  const auto & controlled_joints = admittance_->parameters().joints;
  joint_limits_.assign(num_joints_, JointCommandLimit{});

  // 受控关节自身不能重复，否则无法为每个关节给出唯一的限值来源。
  for (auto it = controlled_joints.begin(); it != controlled_joints.end(); ++it)
  {
    if (std::find(it + 1, controlled_joints.end(), *it) != controlled_joints.end())
    {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "受控关节 '%s' 在 'joints' 参数中重复出现，控制器配置失败", it->c_str());
      return controller_interface::CallbackReturn::ERROR;
    }
  }

  const tinyxml2::XMLElement * robot_element = doc.FirstChildElement("robot");
  if (robot_element == nullptr)
  {
    RCLCPP_ERROR(
      get_node()->get_logger(), "robot_description 缺少 <robot> 根节点，控制器配置失败");
    return controller_interface::CallbackReturn::ERROR;
  }

  std::set<std::string> model_joint_names;
  for (const tinyxml2::XMLElement * joint_element = robot_element->FirstChildElement("joint");
       joint_element != nullptr; joint_element = joint_element->NextSiblingElement("joint"))
  {
    const char * joint_name = joint_element->Attribute("name");
    if (joint_name == nullptr || joint_name[0] == '\0')
    {
      RCLCPP_ERROR(
        get_node()->get_logger(), "robot_description 中存在缺少 name 属性的 <joint>，"
        "控制器配置失败");
      return controller_interface::CallbackReturn::ERROR;
    }
    // 模型内同名关节必须唯一，否则无法确定限值来源。
    if (!model_joint_names.emplace(joint_name).second)
    {
      RCLCPP_ERROR(
        get_node()->get_logger(), "robot_description 中关节 '%s' 重复定义，控制器配置失败",
        joint_name);
      return controller_interface::CallbackReturn::ERROR;
    }

    const auto controlled_it = std::find(controlled_joints.begin(), controlled_joints.end(),
                                         joint_name);
    if (controlled_it == controlled_joints.end())
    {
      continue;
    }
    const size_t index = static_cast<size_t>(std::distance(controlled_joints.begin(),
                                                           controlled_it));
    JointCommandLimit & joint_limit = joint_limits_[index];
    joint_limit.name = joint_name;

    const char * joint_type = joint_element->Attribute("type");
    if (joint_type == nullptr)
    {
      RCLCPP_ERROR(
        get_node()->get_logger(), "受控关节 '%s' 缺少 type 属性，控制器配置失败", joint_name);
      return controller_interface::CallbackReturn::ERROR;
    }
    joint_limit.matched = true;
    joint_limit.type = joint_type;
    joint_limit.continuous = (joint_limit.type == "continuous");

    if (!joint_limit.continuous && joint_limit.type != "revolute" &&
        joint_limit.type != "prismatic")
    {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "受控关节 '%s' 的类型 '%s' 不是可控制的活动关节（continuous/revolute/prismatic），"
        "控制器配置失败", joint_name, joint_limit.type.c_str());
      return controller_interface::CallbackReturn::ERROR;
    }

    const tinyxml2::XMLElement * limit_element = joint_element->FirstChildElement("limit");

    // 速度上限是可选的模型来源；缺失或 0 表示模型没有给出有效上限。
    // 负值或非有限值属于无效配置，不能静默忽略。
    double model_velocity = 0.0;
    if (
      limit_element != nullptr &&
      limit_element->QueryDoubleAttribute("velocity", &model_velocity) == tinyxml2::XML_SUCCESS)
    {
      if (!std::isfinite(model_velocity) || model_velocity < 0.0)
      {
        RCLCPP_ERROR(
          get_node()->get_logger(),
          "关节 '%s' 的速度限制非有限或为负（velocity=%g），控制器配置失败", joint_name,
          model_velocity);
        return controller_interface::CallbackReturn::ERROR;
      }
      if (model_velocity > 0.0)
      {
        joint_limit.model_velocity_limited = true;
        joint_limit.model_velocity = model_velocity;
      }
    }

    if (joint_limit.continuous)
    {
      // 只有确实匹配到 continuous 类型的关节，才允许没有位置上下界。
      joint_limit.position_limited = false;
      continue;
    }

    // 非连续关节必须有可用的位置上下界；缺失、非有限、颠倒或区间过窄都视为配置失败。
    double lower = 0.0;
    double upper = 0.0;
    const bool parsed =
      limit_element != nullptr &&
      limit_element->QueryDoubleAttribute("lower", &lower) == tinyxml2::XML_SUCCESS &&
      limit_element->QueryDoubleAttribute("upper", &upper) == tinyxml2::XML_SUCCESS;
    if (!parsed || !std::isfinite(lower) || !std::isfinite(upper) ||
        !(upper - lower > kMinimumJointLimitSpan))
    {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "关节 '%s' 的位置限制缺失、非有限或没有可用区间（lower=%g, upper=%g），"
        "控制器配置失败", joint_name, lower, upper);
      return controller_interface::CallbackReturn::ERROR;
    }
    joint_limit.position_limited = true;
    joint_limit.lower = lower;
    joint_limit.upper = upper;
  }

  // 遍历结束后，任何受控关节没有匹配项都必须拒绝配置。
  for (size_t i = 0; i < controlled_joints.size(); ++i)
  {
    if (!joint_limits_[i].matched)
    {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "受控关节 '%s' 在 robot_description 中未找到对应关节，控制器配置失败",
        controlled_joints[i].c_str());
      return controller_interface::CallbackReturn::ERROR;
    }
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn AdmittanceController::resolve_joint_limits()
{
  const auto & admittance_parameters = admittance_->parameters().admittance;
  const size_t num_joints = num_joints_;

  // 数组长度必须与 joints 一致；非空数组中的每个上限必须是有限正数。
  // 0 不再表示“禁用”，禁用统一由 enable_* 参数表达。
  const auto validate_positive_array =
    [&](const std::vector<double> & values, const char * parameter_name) -> bool {
    if (values.empty())
    {
      return true;
    }
    if (values.size() != num_joints)
    {
      RCLCPP_ERROR(
        get_node()->get_logger(), "参数 '%s' 长度为 %zu，但受控关节数为 %zu，控制器配置失败",
        parameter_name, values.size(), num_joints);
      return false;
    }
    for (size_t i = 0; i < values.size(); ++i)
    {
      if (!std::isfinite(values[i]) || values[i] <= 0.0)
      {
        RCLCPP_ERROR(
          get_node()->get_logger(), "参数 '%s' 第 %zu 项必须为有限正数（当前 %g），"
          "控制器配置失败", parameter_name, i, values[i]);
        return false;
      }
    }
    return true;
  };

  if (
    !validate_positive_array(
      admittance_parameters.max_joint_position_offset_array,
      "admittance.max_joint_position_offset_array") ||
    !validate_positive_array(
      admittance_parameters.max_joint_velocity_offset_array,
      "admittance.max_joint_velocity_offset_array") ||
    !validate_positive_array(
      admittance_parameters.max_joint_acceleration_offset_array,
      "admittance.max_joint_acceleration_offset_array") ||
    !validate_positive_array(
      admittance_parameters.max_joint_position_step_array,
      "admittance.max_joint_position_step_array") ||
    !validate_positive_array(
      admittance_parameters.max_joint_velocity_step_array,
      "admittance.max_joint_velocity_step_array") ||
    !validate_positive_array(
      admittance_parameters.max_joint_velocity, "admittance.max_joint_velocity") ||
    !validate_positive_array(
      admittance_parameters.max_joint_acceleration, "admittance.max_joint_acceleration"))
  {
    return controller_interface::CallbackReturn::ERROR;
  }

  // 位置余量允许为 0，但不允许负值或非有限值。
  const auto & margins = admittance_parameters.joint_position_margin;
  if (!margins.empty())
  {
    if (margins.size() != num_joints)
    {
      RCLCPP_ERROR(
        get_node()->get_logger(), "参数 'admittance.joint_position_margin' 长度为 %zu，"
        "但受控关节数为 %zu，控制器配置失败", margins.size(), num_joints);
      return controller_interface::CallbackReturn::ERROR;
    }
    for (size_t i = 0; i < margins.size(); ++i)
    {
      if (!std::isfinite(margins[i]) || margins[i] < 0.0)
      {
        RCLCPP_ERROR(
          get_node()->get_logger(), "参数 'admittance.joint_position_margin' 第 %zu 项"
          "必须为有限非负数（当前 %g），控制器配置失败", i, margins[i]);
        return controller_interface::CallbackReturn::ERROR;
      }
    }
  }

  const bool position_check_enabled = admittance_parameters.enable_joint_position_limit;
  const bool velocity_check_enabled = admittance_parameters.enable_joint_velocity_limit;
  const bool acceleration_check_enabled =
    admittance_parameters.enable_joint_acceleration_limit;
  const bool step_check_enabled = admittance_parameters.enable_joint_position_step_limit;
  const bool position_offset_check_enabled =
    admittance_parameters.enable_joint_position_offset_limit;
  const bool velocity_offset_check_enabled =
    admittance_parameters.enable_joint_velocity_offset_limit;
  const bool acceleration_offset_check_enabled =
    admittance_parameters.enable_joint_acceleration_offset_limit;
  const bool velocity_step_check_enabled =
    admittance_parameters.enable_joint_velocity_step_limit;

  const bool position_offset_from_array =
    !admittance_parameters.max_joint_position_offset_array.empty();
  const bool velocity_offset_from_array =
    !admittance_parameters.max_joint_velocity_offset_array.empty();
  const bool acceleration_offset_from_array =
    !admittance_parameters.max_joint_acceleration_offset_array.empty();
  step_limit_from_array_ = !admittance_parameters.max_joint_position_step_array.empty();
  velocity_step_limit_from_array_ =
    !admittance_parameters.max_joint_velocity_step_array.empty();
  const bool velocity_from_array = !admittance_parameters.max_joint_velocity.empty();

  if (
    acceleration_check_enabled &&
    admittance_parameters.max_joint_acceleration.size() != num_joints)
  {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "启用加速度限制时必须为每个关节显式提供 'admittance.max_joint_acceleration'，"
      "控制器配置失败");
    return controller_interface::CallbackReturn::ERROR;
  }

  for (size_t i = 0; i < num_joints; ++i)
  {
    JointCommandLimit & limit = joint_limits_[i];

    // 最终命令位置：来自已校验的 URDF，向内收缩余量后得到运行边界。
    const double margin = margins.empty() ? 0.0 : margins[i];
    limit.margin = margin;
    limit.position_check_enabled = position_check_enabled;
    if (!position_check_enabled)
    {
      limit.position_source = "disabled";
    }
    else if (limit.continuous)
    {
      limit.position_limited = false;
      limit.position_source = "continuous";
    }
    else
    {
      limit.runtime_lower = limit.lower + margin;
      limit.runtime_upper = limit.upper - margin;
      if (!(limit.runtime_lower < limit.runtime_upper))
      {
        RCLCPP_ERROR(
          get_node()->get_logger(),
          "关节 '%s' 加入位置余量 %g 后没有可用区间（运行范围 [%g, %g]），控制器配置失败",
          limit.name.c_str(), margin, limit.runtime_lower, limit.runtime_upper);
        return controller_interface::CallbackReturn::ERROR;
      }
      limit.position_limited = true;
      limit.position_source = margin > 0.0 ? "urdf+margin" : "urdf";
    }

    // 最终命令速度：取模型上限与控制器上限中的更严格值。
    limit.velocity_check_enabled = velocity_check_enabled;
    if (!velocity_check_enabled)
    {
      limit.velocity_limited = false;
      limit.velocity_source = "disabled";
    }
    else
    {
      limit.velocity_limited = false;
      limit.max_velocity = 0.0;
      if (limit.model_velocity_limited)
      {
        limit.velocity_limited = true;
        limit.max_velocity = limit.model_velocity;
        limit.velocity_source = "model";
      }
      if (velocity_from_array)
      {
        const double controller_velocity = admittance_parameters.max_joint_velocity[i];
        if (limit.velocity_limited)
        {
          limit.max_velocity = std::min(limit.max_velocity, controller_velocity);
          limit.velocity_source = "model+controller";
        }
        else
        {
          limit.max_velocity = controller_velocity;
          limit.velocity_source = "controller";
        }
        limit.velocity_limited = true;
      }
      if (!limit.velocity_limited)
      {
        RCLCPP_ERROR(
          get_node()->get_logger(),
          "关节 '%s' 启用了最终速度限制，但 URDF 未给出 velocity 且未配置 "
          "'admittance.max_joint_velocity'，控制器配置失败", limit.name.c_str());
        return controller_interface::CallbackReturn::ERROR;
      }
    }

    // 最终命令加速度：只来自显式配置，不从 URDF 或其他文件推断。
    limit.acceleration_check_enabled = acceleration_check_enabled;
    limit.acceleration_limited = acceleration_check_enabled;
    if (acceleration_check_enabled)
    {
      limit.max_acceleration = admittance_parameters.max_joint_acceleration[i];
      limit.acceleration_source = "controller";
    }
    else
    {
      limit.max_acceleration = 0.0;
      limit.acceleration_source = "disabled";
    }

    // 单周期位置变化：数组优先；数组为空时保留旧标量的兼容路径。
    limit.step_check_enabled = step_check_enabled;
    if (!step_check_enabled)
    {
      limit.step_limited = false;
      limit.step_source = "disabled";
    }
    else if (step_limit_from_array_)
    {
      limit.step_limited = true;
      limit.max_position_step = admittance_parameters.max_joint_position_step_array[i];
      limit.step_source = "array";
    }
    else if (admittance_parameters.max_joint_position_step > 0.0)
    {
      limit.step_limited = true;
      limit.max_position_step = admittance_parameters.max_joint_position_step;
      limit.step_source = "legacy-scalar";
    }
    else
    {
      limit.step_limited = false;
      limit.max_position_step = 0.0;
      limit.step_source = "disabled";
    }

    // 单周期速度变化：同样的数组优先、旧标量兼容规则。
    limit.velocity_step_check_enabled = velocity_step_check_enabled;
    if (!velocity_step_check_enabled)
    {
      limit.velocity_step_limited = false;
      limit.velocity_step_source = "disabled";
    }
    else if (velocity_step_limit_from_array_)
    {
      limit.velocity_step_limited = true;
      limit.max_velocity_step = admittance_parameters.max_joint_velocity_step_array[i];
      limit.velocity_step_source = "array";
    }
    else if (admittance_parameters.max_joint_velocity_step > 0.0)
    {
      limit.velocity_step_limited = true;
      limit.max_velocity_step = admittance_parameters.max_joint_velocity_step;
      limit.velocity_step_source = "legacy-scalar";
    }
    else
    {
      limit.velocity_step_limited = false;
      limit.max_velocity_step = 0.0;
      limit.velocity_step_source = "disabled";
    }

    // 导纳位置/速度/加速度修正：与规则层使用同一套数组优先、标量兼容规则。
    if (!position_offset_check_enabled)
    {
      limit.position_offset_limited = false;
      limit.position_offset_source = "disabled";
    }
    else if (position_offset_from_array)
    {
      limit.position_offset_limited = true;
      limit.max_position_offset = admittance_parameters.max_joint_position_offset_array[i];
      limit.position_offset_source = "array";
    }
    else if (admittance_parameters.max_joint_position_offset > 0.0)
    {
      limit.position_offset_limited = true;
      limit.max_position_offset = admittance_parameters.max_joint_position_offset;
      limit.position_offset_source = "legacy-scalar";
    }
    else
    {
      limit.position_offset_limited = false;
      limit.position_offset_source = "disabled";
    }

    if (!velocity_offset_check_enabled)
    {
      limit.velocity_offset_limited = false;
      limit.velocity_offset_source = "disabled";
    }
    else if (velocity_offset_from_array)
    {
      limit.velocity_offset_limited = true;
      limit.max_velocity_offset = admittance_parameters.max_joint_velocity_offset_array[i];
      limit.velocity_offset_source = "array";
    }
    else if (admittance_parameters.max_joint_velocity_offset > 0.0)
    {
      limit.velocity_offset_limited = true;
      limit.max_velocity_offset = admittance_parameters.max_joint_velocity_offset;
      limit.velocity_offset_source = "legacy-scalar";
    }
    else
    {
      limit.velocity_offset_limited = false;
      limit.velocity_offset_source = "disabled";
    }

    if (!acceleration_offset_check_enabled)
    {
      limit.acceleration_offset_limited = false;
      limit.acceleration_offset_source = "disabled";
    }
    else if (acceleration_offset_from_array)
    {
      limit.acceleration_offset_limited = true;
      limit.max_acceleration_offset =
        admittance_parameters.max_joint_acceleration_offset_array[i];
      limit.acceleration_offset_source = "array";
    }
    else if (admittance_parameters.max_joint_acceleration_offset > 0.0)
    {
      limit.acceleration_offset_limited = true;
      limit.max_acceleration_offset = admittance_parameters.max_joint_acceleration_offset;
      limit.acceleration_offset_source = "legacy-scalar";
    }
    else
    {
      limit.acceleration_offset_limited = false;
      limit.acceleration_offset_source = "disabled";
    }
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn AdmittanceController::resolve_stop_parameters()
{
  const auto & stop = admittance_->parameters().stop;
  const auto & admittance_parameters = admittance_->parameters().admittance;
  const auto & control_period = admittance_->parameters().control_period;

  // 任何显式提供的逐关节数组都必须与 joints 等长，即使停止尚未启用。
  const auto validate_array_length = [&](
    const std::vector<double> & values, const char * parameter_name) -> bool {
    if (values.empty())
    {
      return true;
    }
    if (values.size() != num_joints_)
    {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "参数 '%s' 长度为 %zu，但受控关节数为 %zu，控制器配置失败",
        parameter_name, values.size(), num_joints_);
      return false;
    }
    return true;
  };

  if (
    !validate_array_length(stop.stop_deceleration, "stop.stop_deceleration") ||
    !validate_array_length(
      stop.stopped_velocity_tolerance, "stop.stopped_velocity_tolerance") ||
    !validate_array_length(stop.stop_position_tolerance, "stop.stop_position_tolerance") ||
    !validate_array_length(stop.stop_following_error, "stop.stop_following_error") ||
    !validate_array_length(stop.stop_position_margin, "stop.stop_position_margin"))
  {
    return controller_interface::CallbackReturn::ERROR;
  }

  // 时间参数始终按各自语义校验，避免停止触发后才发现配置不可用。
  stop_settle_duration_ = stop.stop_settle_duration;
  stop_timeout_ = stop.stop_timeout;
  stop_recovery_tolerance_ = stop.recover_position_tolerance;
  if (!std::isfinite(stop_settle_duration_) || stop_settle_duration_ < 0.0)
  {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "参数 'stop.stop_settle_duration' 必须为有限非负数（当前 %g），控制器配置失败",
      stop_settle_duration_);
    return controller_interface::CallbackReturn::ERROR;
  }
  if (!std::isfinite(stop_timeout_) || stop_timeout_ <= 0.0)
  {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "参数 'stop.stop_timeout' 必须为有限正数（当前 %g），控制器配置失败", stop_timeout_);
    return controller_interface::CallbackReturn::ERROR;
  }
  if (!std::isfinite(stop_recovery_tolerance_) || stop_recovery_tolerance_ < 0.0)
  {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "参数 'stop.recover_position_tolerance' 必须为有限非负数（当前 %g），控制器配置失败",
      stop_recovery_tolerance_);
    return controller_interface::CallbackReturn::ERROR;
  }

  stop_acceleration_limit_enabled_ = false;
  stop_velocity_step_limit_enabled_ = false;
  std::fill(stop_acceleration_limit_.begin(), stop_acceleration_limit_.end(), 0.0);
  std::fill(stop_velocity_step_limit_.begin(), stop_velocity_step_limit_.end(), 0.0);

  stop_configured_ = !stop.stop_deceleration.empty();
  if (!stop_configured_)
  {
    // 未配置减速度表示不具备软件停止能力；清空有效值，避免残留上次配置。
    std::fill(stop_deceleration_.begin(), stop_deceleration_.end(), 0.0);
    // 恢复判断仍需要一个静止速度阈值；停止未启用时使用默认容差，但不生成停止轨迹。
    std::fill(stop_velocity_tolerance_.begin(), stop_velocity_tolerance_.end(), 1.0e-3);
    std::fill(stop_position_tolerance_.begin(), stop_position_tolerance_.end(), 1.0e-3);
    std::fill(stop_following_error_.begin(), stop_following_error_.end(), 0.1);
    std::fill(stop_position_margin_.begin(), stop_position_margin_.end(), 0.0);
    RCLCPP_INFO(
      get_node()->get_logger(),
      "软件停止未启用（stop.stop_deceleration 为空）；停止请求将进入 Fault");
    return controller_interface::CallbackReturn::SUCCESS;
  }

  for (size_t i = 0; i < num_joints_; ++i)
  {
    const double deceleration = stop.stop_deceleration[i];
    if (!std::isfinite(deceleration) || deceleration <= 0.0)
    {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "参数 'stop.stop_deceleration' 第 %zu 项必须为有限正数（当前 %g），"
        "控制器配置失败",
        i, deceleration);
      return controller_interface::CallbackReturn::ERROR;
    }
    stop_deceleration_[i] = deceleration;
  }

  // 未显式给出的逐关节容差使用示例默认值；一旦给出就必须已经通过长度校验。
  const auto resolve_array = [&](const std::vector<double> & source, std::vector<double> & target,
    double default_value) {
    for (size_t i = 0; i < num_joints_; ++i)
    {
      target[i] = source.empty() ? default_value : source[i];
    }
  };
  resolve_array(stop.stopped_velocity_tolerance, stop_velocity_tolerance_, 1.0e-3);
  resolve_array(stop.stop_position_tolerance, stop_position_tolerance_, 1.0e-3);
  resolve_array(stop.stop_following_error, stop_following_error_, 0.1);
  resolve_array(stop.stop_position_margin, stop_position_margin_, 0.0);

  for (size_t i = 0; i < num_joints_; ++i)
  {
    if (
      !std::isfinite(stop_velocity_tolerance_[i]) || stop_velocity_tolerance_[i] < 0.0 ||
      !std::isfinite(stop_position_tolerance_[i]) || stop_position_tolerance_[i] < 0.0 ||
      !std::isfinite(stop_following_error_[i]) || stop_following_error_[i] < 0.0 ||
      !std::isfinite(stop_position_margin_[i]) || stop_position_margin_[i] < 0.0)
    {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "停止逐关节容差/余量第 %zu 项必须为有限非负数，控制器配置失败", i);
      return controller_interface::CallbackReturn::ERROR;
    }
  }

  // 停止减速度不得超过已配置的最终加速度上限；上限未启用时，停止生成器自身仍以
  // 本减速度约束输出加速度，不会把“普通检查关闭”解释为无限加速。
  const bool acceleration_limit_enabled =
    admittance_parameters.enable_joint_acceleration_limit;
  if (acceleration_limit_enabled)
  {
    if (admittance_parameters.max_joint_acceleration.size() != num_joints_)
    {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "启用加速度限制时 'admittance.max_joint_acceleration' 必须为每个关节配置，"
        "不能启用受控停止，控制器配置失败");
      return controller_interface::CallbackReturn::ERROR;
    }
    for (size_t i = 0; i < num_joints_; ++i)
    {
      if (stop_deceleration_[i] > admittance_parameters.max_joint_acceleration[i])
      {
        RCLCPP_ERROR(
          get_node()->get_logger(),
          "停止减速度第 %zu 项 %g 超过最终加速度上限 %g，控制器配置失败",
          i, stop_deceleration_[i], admittance_parameters.max_joint_acceleration[i]);
        return controller_interface::CallbackReturn::ERROR;
      }
    }
  }

  // 启用单周期速度变化限制时，用允许的最大控制周期校验最坏情况的停止速度变化。
  const bool velocity_step_limit_enabled =
    admittance_parameters.enable_joint_velocity_step_limit;
  if (velocity_step_limit_enabled)
  {
    const double worst_case_dt = control_period.max;
    for (size_t i = 0; i < num_joints_; ++i)
    {
      const double velocity_step_limit =
        !admittance_parameters.max_joint_velocity_step_array.empty()
          ? admittance_parameters.max_joint_velocity_step_array[i]
          : admittance_parameters.max_joint_velocity_step;
      if (velocity_step_limit <= 0.0)
      {
        continue;
      }
      if (worst_case_dt <= 0.0)
      {
        RCLCPP_ERROR(
          get_node()->get_logger(),
          "启用单周期速度变化限制时，必须同时配置 'control_period.max' 才能校验"
          "停止减速度，控制器配置失败");
        return controller_interface::CallbackReturn::ERROR;
      }
      const double worst_case_velocity_step = stop_deceleration_[i] * worst_case_dt;
      if (worst_case_velocity_step > velocity_step_limit)
      {
        RCLCPP_ERROR(
          get_node()->get_logger(),
          "停止减速度第 %zu 项在最大周期 %g 内产生速度变化 %g，超过单周期上限 %g，"
          "控制器配置失败",
          i, worst_case_dt, worst_case_velocity_step, velocity_step_limit);
        return controller_interface::CallbackReturn::ERROR;
      }
    }
  }

  stop_acceleration_limit_enabled_ = acceleration_limit_enabled;
  stop_velocity_step_limit_enabled_ = velocity_step_limit_enabled;
  for (size_t i = 0; i < num_joints_; ++i)
  {
    stop_acceleration_limit_[i] =
      acceleration_limit_enabled ? admittance_parameters.max_joint_acceleration[i] : 0.0;
    const double velocity_step_limit =
      !admittance_parameters.max_joint_velocity_step_array.empty()
        ? admittance_parameters.max_joint_velocity_step_array[i]
        : admittance_parameters.max_joint_velocity_step;
    stop_velocity_step_limit_[i] = velocity_step_limit > 0.0 ? velocity_step_limit : 0.0;
  }

  for (size_t i = 0; i < num_joints_; ++i)
  {
    const auto & limit = joint_limits_[i];
    stop_lower_[i] =
      limit.position_limited ? limit.runtime_lower : -std::numeric_limits<double>::max();
    stop_upper_[i] =
      limit.position_limited ? limit.runtime_upper : std::numeric_limits<double>::max();

    // 停止减速度始终来自显式数组；同时打印其受哪一类上限约束，便于现场核对。
    RCLCPP_INFO(
      get_node()->get_logger(),
      "停止减速度 '%s': %g (来源=stop.stop_deceleration; 加速度上限=%s; "
      "单周期速度变化上限=%s; 位置余量=%g)",
      admittance_->parameters().joints[i].c_str(), stop_deceleration_[i],
      acceleration_limit_enabled
        ? std::to_string(admittance_parameters.max_joint_acceleration[i]).c_str()
        : "disabled（停止减速度仍限制输出加速度）",
      velocity_step_limit_enabled
        ? std::to_string(
            !admittance_parameters.max_joint_velocity_step_array.empty()
              ? admittance_parameters.max_joint_velocity_step_array[i]
              : admittance_parameters.max_joint_velocity_step).c_str()
        : "disabled",
      stop_position_margin_[i]);
  }

  RCLCPP_INFO(
    get_node()->get_logger(),
    "软件停止配置：已启用；稳定时间=%g timeout=%g 恢复容差=%g；"
    "速度容差/位置容差/跟随误差/位置余量已按关节展开",
    stop_settle_duration_, stop_timeout_, stop_recovery_tolerance_);
  return controller_interface::CallbackReturn::SUCCESS;
}

void AdmittanceController::log_joint_limits() const
{
  for (const auto & limit : joint_limits_)
  {
    const std::string position_range =
      limit.position_limited
        ? "[" + std::to_string(limit.runtime_lower) + ", " + std::to_string(limit.runtime_upper) +
            "]"
        : "n/a";
    RCLCPP_INFO(
      get_node()->get_logger(),
      "关节限值 '%s' type=%s 位置检查=%s 运行范围=%s"
      "（URDF=[%g, %g], margin=%g, 来源=%s） "
      "速度检查=%s 上限=%g 来源=%s 加速度检查=%s 上限=%g 来源=%s "
      "步长检查=%s 上限=%g 来源=%s 速度步长检查=%s 上限=%g 来源=%s "
      "导纳位置修正=%s 上限=%g 来源=%s "
      "导纳速度修正=%s 上限=%g 来源=%s 导纳加速度修正=%s 上限=%g 来源=%s",
      limit.name.c_str(), limit.type.c_str(),
      limit.position_check_enabled ? "on" : "off", position_range.c_str(), limit.lower,
      limit.upper, limit.margin, limit.position_source.c_str(),
      limit.velocity_check_enabled ? "on" : "off", limit.max_velocity,
      limit.velocity_source.c_str(), limit.acceleration_check_enabled ? "on" : "off",
      limit.max_acceleration, limit.acceleration_source.c_str(),
      limit.step_check_enabled ? "on" : "off", limit.max_position_step,
      limit.step_source.c_str(), limit.velocity_step_check_enabled ? "on" : "off",
      limit.max_velocity_step, limit.velocity_step_source.c_str(),
      limit.position_offset_limited ? "on" : "off", limit.max_position_offset,
      limit.position_offset_source.c_str(), limit.velocity_offset_limited ? "on" : "off",
      limit.max_velocity_offset, limit.velocity_offset_source.c_str(),
      limit.acceleration_offset_limited ? "on" : "off", limit.max_acceleration_offset,
      limit.acceleration_offset_source.c_str());
  }
}

controller_interface::InterfaceConfiguration AdmittanceController::command_interface_configuration()
  const
{
  std::vector<std::string> command_interfaces_config_names;
  for (const auto & interface : admittance_->parameters().command_interfaces)
  {
    for (const auto & joint : command_joint_names_)
    {
      auto full_name = joint + "/" + interface;
      command_interfaces_config_names.push_back(full_name);
    }
  }

  return {
    controller_interface::interface_configuration_type::INDIVIDUAL,
    command_interfaces_config_names};
}

controller_interface::InterfaceConfiguration AdmittanceController::state_interface_configuration()
  const
{
  std::vector<std::string> state_interfaces_config_names;
  for (size_t i = 0; i < admittance_->parameters().state_interfaces.size(); ++i)
  {
    const auto & interface = admittance_->parameters().state_interfaces[i];
    for (const auto & joint : admittance_->parameters().joints)
    {
      auto full_name = joint + "/" + interface;
      state_interfaces_config_names.push_back(full_name);
    }
  }

  auto ft_interfaces = force_torque_sensor_->get_state_interface_names();
  state_interfaces_config_names.insert(
    state_interfaces_config_names.end(), ft_interfaces.begin(), ft_interfaces.end());

  return {
    controller_interface::interface_configuration_type::INDIVIDUAL, state_interfaces_config_names};
}

std::vector<hardware_interface::CommandInterface>
AdmittanceController::on_export_reference_interfaces()
{
  // create CommandInterface interfaces that other controllers will be able to chain with
  if (!admittance_)
  {
    return {};
  }

  std::vector<hardware_interface::CommandInterface> chainable_command_interfaces;
  const auto num_chainable_interfaces =
    admittance_->parameters().chainable_command_interfaces.size() *
    admittance_->parameters().joints.size();

  // allocate dynamic memory
  chainable_command_interfaces.reserve(num_chainable_interfaces);
  reference_interfaces_.resize(num_chainable_interfaces, std::numeric_limits<double>::quiet_NaN());
  position_reference_ = {};
  velocity_reference_ = {};
  acceleration_reference_ = {};

  // assign reference interfaces
  auto index = 0ul;
  for (const auto & interface : admittance_->parameters().chainable_command_interfaces)
  {
    for (const auto & joint : admittance_->parameters().joints)
    {
      if (hardware_interface::HW_IF_POSITION == interface)
        position_reference_.emplace_back(reference_interfaces_[index]);
      else if (hardware_interface::HW_IF_VELOCITY == interface)
      {
        velocity_reference_.emplace_back(reference_interfaces_[index]);
      }
      else if (hardware_interface::HW_IF_ACCELERATION == interface)
      {
        acceleration_reference_.emplace_back(reference_interfaces_[index]);
      }
      const auto full_name = joint + "/" + interface;
      chainable_command_interfaces.emplace_back(
        hardware_interface::CommandInterface(
          std::string(get_node()->get_name()), full_name, reference_interfaces_.data() + index));

      index++;
    }
  }

  return chainable_command_interfaces;
}

controller_interface::CallbackReturn AdmittanceController::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // 重新配置时清除命令基准有效性与候选；必须在激活阶段重新取得。
  command_initialized_ = false;
  invalidate_command_history();
  reference_position_initialized_ = false;
  reference_velocity_initialized_ = false;
  execution_state_machine_.reset();
  clear_stop_cause_records();
  reset_stop_runtime();
  published_execution_state_.store(static_cast<int32_t>(ExecutionState::Uninitialized));
  pending_execution_requests_.store(0);
  admittance_->discard_candidate();
  clear_fault_latch();

  command_joint_names_ = admittance_->parameters().command_joints;
  if (command_joint_names_.empty())
  {
    command_joint_names_ = admittance_->parameters().joints;
    RCLCPP_INFO(
      get_node()->get_logger(),
      "No specific joint names are used for command interfaces. Using 'joints' parameter.");
  }
  else if (command_joint_names_.size() != num_joints_)
  {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "'command_joints' parameter has to have the same size as 'joints' parameter.");
    return CallbackReturn::FAILURE;
  }

  // print and validate interface types
  for (const auto & tmp : admittance_->parameters().state_interfaces)
  {
    RCLCPP_INFO(get_node()->get_logger(), "%s", ("state int types are: " + tmp + "\n").c_str());
  }
  for (const auto & tmp : admittance_->parameters().command_interfaces)
  {
    RCLCPP_INFO(get_node()->get_logger(), "%s", ("command int types are: " + tmp + "\n").c_str());
  }

  // validate exported interfaces
  for (const auto & tmp : admittance_->parameters().chainable_command_interfaces)
  {
    if (
      tmp == hardware_interface::HW_IF_POSITION || tmp == hardware_interface::HW_IF_VELOCITY ||
      tmp == hardware_interface::HW_IF_ACCELERATION)
    {
      RCLCPP_INFO(
        get_node()->get_logger(), "%s", ("chainable int types are: " + tmp + "\n").c_str());
    }
    else
    {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "chainable interface type %s is not supported. Supported types are %s, %s and %s",
        tmp.c_str(), hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY,
        hardware_interface::HW_IF_ACCELERATION);
      return controller_interface::CallbackReturn::ERROR;
    }
  }

  // Check if only allowed interface types are used and initialize storage to avoid memory
  // allocation during activation
  auto contains_interface_type =
    [](const std::vector<std::string> & interface_type_list, const std::string & interface_type)
  {
    return std::find(interface_type_list.begin(), interface_type_list.end(), interface_type) !=
           interface_type_list.end();
  };

  joint_command_interface_.resize(allowed_interface_types_.size());
  for (const auto & interface : admittance_->parameters().command_interfaces)
  {
    auto it =
      std::find(allowed_interface_types_.begin(), allowed_interface_types_.end(), interface);
    if (it == allowed_interface_types_.end())
    {
      RCLCPP_ERROR(
        get_node()->get_logger(), "Command interface type '%s' not allowed!", interface.c_str());
      return CallbackReturn::FAILURE;
    }
  }

  has_position_command_interface_ = contains_interface_type(
    admittance_->parameters().command_interfaces, hardware_interface::HW_IF_POSITION);
  has_velocity_command_interface_ = contains_interface_type(
    admittance_->parameters().command_interfaces, hardware_interface::HW_IF_VELOCITY);
  has_acceleration_command_interface_ = contains_interface_type(
    admittance_->parameters().command_interfaces, hardware_interface::HW_IF_ACCELERATION);
  has_effort_command_interface_ = contains_interface_type(
    admittance_->parameters().command_interfaces, hardware_interface::HW_IF_EFFORT);

  // Check if only allowed interface types are used and initialize storage to avoid memory
  // allocation during activation
  joint_state_interface_.resize(allowed_interface_types_.size());
  for (const auto & interface : admittance_->parameters().state_interfaces)
  {
    auto it =
      std::find(allowed_interface_types_.begin(), allowed_interface_types_.end(), interface);
    if (it == allowed_interface_types_.end())
    {
      RCLCPP_ERROR(
        get_node()->get_logger(), "State interface type '%s' not allowed!", interface.c_str());
      return CallbackReturn::FAILURE;
    }
  }

  has_position_state_interface_ = contains_interface_type(
    admittance_->parameters().state_interfaces, hardware_interface::HW_IF_POSITION);
  has_velocity_state_interface_ = contains_interface_type(
    admittance_->parameters().state_interfaces, hardware_interface::HW_IF_VELOCITY);
  has_acceleration_state_interface_ = contains_interface_type(
    admittance_->parameters().state_interfaces, hardware_interface::HW_IF_ACCELERATION);

  if (!has_position_state_interface_)
  {
    RCLCPP_ERROR(get_node()->get_logger(), "Position state interface is required.");
    return CallbackReturn::FAILURE;
  }

  auto get_interface_list = [](const std::vector<std::string> & interface_types)
  {
    std::stringstream ss_command_interfaces;
    for (size_t index = 0; index < interface_types.size(); ++index)
    {
      if (index != 0)
      {
        ss_command_interfaces << " ";
      }
      ss_command_interfaces << interface_types[index];
    }
    return ss_command_interfaces.str();
  };
  RCLCPP_INFO(
    get_node()->get_logger(), "Command interfaces are [%s] and and state interfaces are [%s].",
    get_interface_list(admittance_->parameters().command_interfaces).c_str(),
    get_interface_list(admittance_->parameters().state_interfaces).c_str());

  // 外部基座变换订阅；回调在非实时线程写入 RealtimeBuffer。
  if (use_external_world_transform_)
  {
    base_transform_subscriber_ =
      get_node()->create_subscription<geometry_msgs::msg::TransformStamped>(
        base_transform_topic_, rclcpp::SystemDefaultsQoS(),
        [this](const geometry_msgs::msg::TransformStamped::SharedPtr msg)
        { base_transform_buffer_.writeFromNonRT(msg); });
  }

  // setup subscribers and publishers
  auto joint_command_callback =
    [this](const std::shared_ptr<trajectory_msgs::msg::JointTrajectoryPoint> msg)
  { input_joint_command_.writeFromNonRT(msg); };
  input_joint_command_subscriber_ =
    get_node()->create_subscription<trajectory_msgs::msg::JointTrajectoryPoint>(
      "~/joint_references", rclcpp::SystemDefaultsQoS(), joint_command_callback);
  s_publisher_ = get_node()->create_publisher<control_msgs::msg::AdmittanceControllerState>(
    "~/status", rclcpp::SystemDefaultsQoS());
  state_publisher_ =
    std::make_unique<realtime_tools::RealtimePublisher<ControllerStateMsg>>(s_publisher_);

  // 滤波前六维力（base 系）。与 ~/status 同源、同时间戳，便于逐帧对比。
  wrench_base_raw_publisher_ = std::make_unique<realtime_tools::RealtimePublisher<
    geometry_msgs::msg::WrenchStamped>>(
    get_node()->create_publisher<geometry_msgs::msg::WrenchStamped>(
      "~/wrench_base_raw", rclcpp::SensorDataQoS()));
  wrench_base_raw_publisher_->msg_.header.frame_id = admittance_->parameters().kinematics.base;

  // Initialize state message
  state_publisher_->lock();
  state_publisher_->msg_ = admittance_->get_controller_state();
  state_publisher_->unlock();

  joint_log_publisher_ = std::make_unique<realtime_tools::RealtimePublisher<
    control_msgs::msg::JointTrajectoryControllerState>>(
    get_node()->create_publisher<control_msgs::msg::JointTrajectoryControllerState>(
      "~/joint_log", rclcpp::SensorDataQoS()));
  auto & log = joint_log_publisher_->msg_;
  log.joint_names = admittance_->parameters().joints;
  log.reference.positions.resize(num_joints_);
  log.reference.velocities.resize(num_joints_);
  if (has_position_command_interface_) log.output.positions.resize(num_joints_);
  if (has_velocity_command_interface_) log.output.velocities.resize(num_joints_);
  if (has_position_state_interface_) log.feedback.positions.resize(num_joints_);
  if (has_velocity_state_interface_) log.feedback.velocities.resize(num_joints_);

  // 独立诊断话题：计算输入与候选命令，保持 ~/joint_log 的列语义不变。
  joint_internal_publisher_ = std::make_unique<realtime_tools::RealtimePublisher<
    control_msgs::msg::JointTrajectoryControllerState>>(
    get_node()->create_publisher<control_msgs::msg::JointTrajectoryControllerState>(
      "~/joint_log_internal", rclcpp::SensorDataQoS()));
  auto & internal_log = joint_internal_publisher_->msg_;
  internal_log.joint_names = admittance_->parameters().joints;
  internal_log.reference.positions.resize(num_joints_);
  internal_log.reference.velocities.resize(num_joints_);
  internal_log.output.positions.resize(num_joints_);
  internal_log.output.velocities.resize(num_joints_);
  internal_log.output.accelerations.resize(num_joints_);

  // 输入有效性：layout.dim 描述 data 分块，控制周期内只写元素、不 resize。
  // 分块顺序：关节位置有效 / 关节速度有效 / 关节加速度有效 / 六维力各分量有效 /
  // 标量标志 / 反馈新鲜度 / 故障原因 / 故障关节 / 故障分量 /
  // 候选有效 / 候选接受 / 候选周期 / 命令来源 / 锁存故障原因 /
  // 锁存故障关节 / 锁存故障分量。
  // 标量标志顺序见 update_and_write_commands()。
  input_validity_publisher_ = std::make_unique<
    realtime_tools::RealtimePublisher<std_msgs::msg::Int32MultiArray>>(
    get_node()->create_publisher<std_msgs::msg::Int32MultiArray>(
      "~/input_validity", rclcpp::SensorDataQoS()));
  auto & validity_msg = input_validity_publisher_->msg_;
  validity_msg.layout.dim.resize(40);
  size_t validity_offset = 0;
  auto set_validity_dim = [&](size_t index, const char * label, size_t size)
  {
    auto & dim = validity_msg.layout.dim[index];
    dim.label = label;
    dim.size = static_cast<uint32_t>(size);
    dim.stride = static_cast<uint32_t>(size);
    validity_offset += size;
  };
  set_validity_dim(0, "joint_position_valid", num_joints_);
  set_validity_dim(1, "joint_velocity_valid", num_joints_);
  set_validity_dim(2, "joint_acceleration_valid", num_joints_);
  set_validity_dim(3, "ft_valid", 6);
  set_validity_dim(4, "input_flags", 7);
  set_validity_dim(5, "feedback_freshness", 1);
  set_validity_dim(6, "fault_reason", 1);
  set_validity_dim(7, "fault_joint", 1);
  set_validity_dim(8, "fault_component", 1);
  set_validity_dim(9, "candidate_valid", 1);
  set_validity_dim(10, "candidate_accepted", 1);
  set_validity_dim(11, "candidate_cycle", 1);
  set_validity_dim(12, "command_source", 1);
  set_validity_dim(13, "latched_fault_reason", 1);
  set_validity_dim(14, "latched_fault_joint", 1);
  set_validity_dim(15, "latched_fault_component", 1);
  set_validity_dim(16, "acceleration_fields_finite", 1);
  set_validity_dim(17, "reference_acceleration_available", 1);
  set_validity_dim(18, "acceleration_limit_checked", 1);
  set_validity_dim(19, "command_history_valid", 1);
  set_validity_dim(20, "candidate_reject_reason", 1);
  set_validity_dim(21, "candidate_reject_joint", 1);
  set_validity_dim(22, "candidate_reject_component", 1);
  set_validity_dim(23, "output_fault_reason", 1);
  set_validity_dim(24, "output_fault_joint", 1);
  set_validity_dim(25, "output_fault_component", 1);
  set_validity_dim(26, "command_written", 1);
  set_validity_dim(27, "fault_status", 1);
  set_validity_dim(28, "fault_constraint", 1);
  set_validity_dim(29, "candidate_reject_status", 1);
  set_validity_dim(30, "candidate_reject_constraint", 1);
  set_validity_dim(31, "output_fault_status", 1);
  set_validity_dim(32, "output_fault_constraint", 1);
  set_validity_dim(33, "parameter_version", 1);
  set_validity_dim(34, "integration_commit_cycle", 1);
  set_validity_dim(35, "filter_success_cycle", 1);
  set_validity_dim(36, "consecutive_reject_count", 1);
  set_validity_dim(37, "selected_history_valid", 1);
  set_validity_dim(38, "selected_velocity_valid", 1);
  set_validity_dim(39, "selected_acceleration_valid", 1);
  validity_msg.data.assign(validity_offset, 0);

  // 浮点检查结果：约束实际值、允许范围、差分速度/加速度与连续拒绝时长。
  check_result_publisher_ =
    std::make_unique<realtime_tools::RealtimePublisher<std_msgs::msg::Float64MultiArray>>(
      get_node()->create_publisher<std_msgs::msg::Float64MultiArray>(
        "~/check_result", rclcpp::SensorDataQoS()));
  auto & check_msg = check_result_publisher_->msg_;
  check_msg.layout.dim.resize(6);
  size_t check_offset = 0;
  auto set_check_dim = [&](size_t index, const char * label, size_t size)
  {
    auto & dim = check_msg.layout.dim[index];
    dim.label = label;
    dim.size = static_cast<uint32_t>(size);
    dim.stride = static_cast<uint32_t>(size);
    check_offset += size;
  };
  set_check_dim(0, "scalar", 14);
  set_check_dim(1, "command_velocity", num_joints_);
  set_check_dim(2, "command_acceleration", num_joints_);
  set_check_dim(3, "raw_reference_position", num_joints_);
  set_check_dim(4, "raw_reference_velocity", num_joints_);
  set_check_dim(5, "brake_feasibility", 2);
  check_msg.data.assign(check_offset, 0.0);

  // 执行状态诊断：固定 46 个标量字段，全部为枚举/计数/标志，不在实时循环内格式化字符串。
  execution_state_publisher_ =
    std::make_unique<realtime_tools::RealtimePublisher<std_msgs::msg::Int32MultiArray>>(
      get_node()->create_publisher<std_msgs::msg::Int32MultiArray>(
        "~/execution_state", rclcpp::SensorDataQoS()));
  auto & execution_msg = execution_state_publisher_->msg_;
  const std::array<const char *, 46> execution_labels = {
    "state", "stop_phase", "event", "reason_event", "event_accepted",
    "reset_stop_profile", "previous_state", "next_state", "previous_phase", "next_phase",
    "stop_configured", "stop_command_complete", "stop_confirmed", "stop_confirm_count",
    "stop_request_cycle", "stop_command_cycle", "stop_confirm_cycle", "driver_fault_handoff",
    "latched_fault_reason", "transition_sequence", "primary_stop_origin",
    "primary_stop_reason", "secondary_fault_origin", "secondary_fault_reason",
    "command_interfaces_available", "stop_feedback_settled", "stop_physical_stop_verified",
    "feedback_freshness", "feedback_freshness_source", "stop_settle_reset_count",
    "stop_settle_elapsed", "stop_timed_out", "driver_hold_confirmed",
    "execution_generation", "upstream_handoff_generation", "upstream_reference_gate",
    "deactivation_outcome", "deactivation_stop_confirmed", "deactivation_fault_reason",
    "software_control_available", "stop_id", "stop_elapsed_time_us",
    "upstream_handoff_satisfied", "command_source", "command_written",
    "pending_handoff_generation"};
  execution_msg.layout.dim.resize(execution_labels.size());
  for (size_t i = 0; i < execution_labels.size(); ++i)
  {
    auto & dim = execution_msg.layout.dim[i];
    dim.label = execution_labels[i];
    dim.size = 1;
    dim.stride = 1;
  }
  execution_msg.data.assign(execution_labels.size(), 0);

  // 上游协调通道：实时线程只锁存请求；非实时定时器负责发送、重试，直到上游回显代次。
  if (!upstream_cancel_publisher_)
  {
    upstream_cancel_publisher_ = get_node()->create_publisher<std_msgs::msg::Int32MultiArray>(
      "~/upstream_cancel_request", rclcpp::SystemDefaultsQoS());
    upstream_cancel_msg_.layout.dim.resize(3);
    const std::array<const char *, 3> cancel_labels = {
      "execution_generation", "stop_id", "stop_reason"};
    for (size_t i = 0; i < cancel_labels.size(); ++i)
    {
      upstream_cancel_msg_.layout.dim[i].label = cancel_labels[i];
      upstream_cancel_msg_.layout.dim[i].size = 1;
      upstream_cancel_msg_.layout.dim[i].stride = 1;
    }
    upstream_cancel_msg_.data.assign(cancel_labels.size(), 0);
  }
  if (!upstream_cancel_timer_)
  {
    upstream_cancel_timer_ = get_node()->create_wall_timer(
      std::chrono::milliseconds(50), [this]() { service_upstream_cancel_retry(); });
  }
  if (!upstream_handoff_subscriber_)
  {
    upstream_handoff_subscriber_ =
      get_node()->create_subscription<std_msgs::msg::Int32MultiArray>(
        "~/upstream_handoff", rclcpp::SystemDefaultsQoS(),
        [this](const std_msgs::msg::Int32MultiArray::SharedPtr msg)
        {
          if (!msg->data.empty() && msg->data[0] >= 0)
          {
            accept_upstream_handoff(static_cast<uint64_t>(msg->data[0]));
          }
        });
  }

  // 非实时请求入口：只做状态前置拒绝并写入请求位，最终由控制周期状态机决定。
  if (!stop_service_)
  {
    stop_service_ = get_node()->create_service<std_srvs::srv::Trigger>(
      "~/stop",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response)
      {
        const auto state = static_cast<ExecutionState>(published_execution_state_.load());
        if (
          state == ExecutionState::Running || state == ExecutionState::Stopping ||
          state == ExecutionState::Hold)
        {
          pending_execution_requests_.fetch_or(kStopRequestBit);
          response->success = true;
          response->message = "stop request queued";
        }
        else
        {
          response->success = false;
          response->message = "stop request rejected in current state";
        }
      });
  }
  if (!cancel_service_)
  {
    cancel_service_ = get_node()->create_service<std_srvs::srv::Trigger>(
      "~/cancel",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response)
      {
        const auto state = static_cast<ExecutionState>(published_execution_state_.load());
        if (
          state == ExecutionState::Running || state == ExecutionState::Stopping ||
          state == ExecutionState::Hold)
        {
          pending_execution_requests_.fetch_or(kCancelRequestBit);
          response->success = true;
          response->message = "cancel request queued";
        }
        else
        {
          response->success = false;
          response->message = "cancel request rejected in current state";
        }
      });
  }
  if (!recover_service_)
  {
    recover_service_ = get_node()->create_service<std_srvs::srv::Trigger>(
      "~/recover",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response)
      {
        const auto state = static_cast<ExecutionState>(published_execution_state_.load());
        if (state == ExecutionState::Hold || state == ExecutionState::Fault)
        {
          pending_execution_requests_.fetch_or(kRecoverRequestBit);
          response->success = true;
          response->message = "recover request queued";
        }
        else
        {
          response->success = false;
          response->message = "recover request rejected in current state";
        }
      });
  }
  if (!start_service_)
  {
    start_service_ = get_node()->create_service<std_srvs::srv::Trigger>(
      "~/start",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
        std_srvs::srv::Trigger::Response::SharedPtr response)
      {
        const auto state = static_cast<ExecutionState>(published_execution_state_.load());
        if (state == ExecutionState::Hold)
        {
          pending_execution_requests_.fetch_or(kStartRequestBit);
          response->success = true;
          response->message = "start request queued";
        }
        else
        {
          response->success = false;
          response->message = "start request rejected: not in Hold";
        }
      });
  }

  // Initialize FTS semantic semantic_component
  force_torque_sensor_ = std::make_unique<semantic_components::ForceTorqueSensor>(
    admittance_->parameters().ft_sensor.name);

  // configure admittance rule
  if (admittance_->configure(get_node(), num_joints_) == controller_interface::return_type::ERROR)
  {
    return controller_interface::CallbackReturn::ERROR;
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn AdmittanceController::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // on_activate is called when the lifecycle node activates.
  if (!admittance_)
  {
    return controller_interface::CallbackReturn::ERROR;
  }

  base_transform_error_logged_ = false;
  no_qualified_command_logged_ = false;
  // 每次激活都从“未初始化”开始，不继承上一次的有效性标记。
  applied_reference_message_.reset();
  joint_command_msg_.reset();
  driver_hold_confirmed_ = false;
  recovery_required_ = false;
  baseline_warning_logged_ = false;
  // 新激活建立新的执行代次与上游协调状态；旧交接确认不能沿用。
  execution_generation_ = 0;
  pending_handoff_generation_.store(0, std::memory_order_release);
  upstream_handoff_generation_.store(0, std::memory_order_release);
  // 只有取得有效位置基准后才具备软件控制能力；否则保持 false，直到基准建立。
  software_control_available_ = false;
  command_initialized_ = false;
  invalidate_command_history();
  reference_position_initialized_ = false;
  reference_velocity_initialized_ = false;
  execution_state_machine_.reset();
  clear_stop_cause_records();
  reset_stop_runtime();
  published_execution_state_.store(static_cast<int32_t>(ExecutionState::Uninitialized));
  pending_execution_requests_.store(0);
  admittance_->discard_candidate();
  clear_fault_latch();

  // 反馈新鲜度限制必须对外可见：没有驱动读周期状态、通信看门狗或采样序号时，
  // 停止确认只能证明软件条件满足，不能作为物理停止证据。
  const bool freshness_source_trusted =
    feedback_freshness_source_ == InputValidity::FeedbackTrustSource::DriverSequence ||
    feedback_freshness_source_ == InputValidity::FeedbackTrustSource::ExternalWatchdog;
  if (
    feedback_freshness_ != InputValidity::FeedbackFreshness::FRESH ||
    !freshness_source_trusted)
  {
    RCLCPP_WARN(
      get_node()->get_logger(),
      "关节反馈新鲜度为 %s（来源 %d）：数值有限不能证明反馈仍在更新；"
      "停止确认不会宣称已验证物理停止",
      feedback_freshness_ == InputValidity::FeedbackFreshness::STALE ? "STALE" : "UNKNOWN",
      static_cast<int>(feedback_freshness_source_));
  }

  // order all joints in the storage
  for (const auto & interface : admittance_->parameters().state_interfaces)
  {
    auto it =
      std::find(allowed_interface_types_.begin(), allowed_interface_types_.end(), interface);
    auto index = static_cast<size_t>(std::distance(allowed_interface_types_.begin(), it));
    if (!controller_interface::get_ordered_interfaces(
          state_interfaces_, admittance_->parameters().joints, interface,
          joint_state_interface_[index]))
    {
      RCLCPP_ERROR(
        get_node()->get_logger(), "Expected %zu '%s' state interfaces, got %zu.", num_joints_,
        interface.c_str(), joint_state_interface_[index].size());
      return CallbackReturn::ERROR;
    }
  }
  for (const auto & interface : admittance_->parameters().command_interfaces)
  {
    auto it =
      std::find(allowed_interface_types_.begin(), allowed_interface_types_.end(), interface);
    auto index = static_cast<size_t>(std::distance(allowed_interface_types_.begin(), it));
    if (!controller_interface::get_ordered_interfaces(
          command_interfaces_, command_joint_names_, interface, joint_command_interface_[index]))
    {
      RCLCPP_ERROR(
        get_node()->get_logger(), "Expected %zu '%s' command interfaces, got %zu.", num_joints_,
        interface.c_str(), joint_command_interface_[index].size());
      return CallbackReturn::ERROR;
    }
  }

  // update parameters if any have changed
  admittance_->apply_parameters_update();

  // initialize interface of the FTS semantic component
  force_torque_sensor_->assign_loaned_state_interfaces(state_interfaces_);

  // initialize states
  read_state_from_hardware(joint_state_, ft_values_);
  for (auto val : joint_state_.positions)
  {
    if (std::isnan(val))
    {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to read joint positions from the hardware.\n");
      return controller_interface::CallbackReturn::ERROR;
    }
  }

  // 有效命令基准要求：位置接口存在、每关节原始读数有限，且没有使用回退值。
  // 默认零值或失效反馈的回填都不能算作有效基准。
  bool baseline_valid = has_position_state_interface_ && !input_validity_.position_fallback_used;
  for (const auto valid : input_validity_.joint_position_valid)
  {
    baseline_valid = baseline_valid && (valid != 0);
  }
  command_initialized_ = baseline_valid;
  software_control_available_ = baseline_valid;
  // 激活后从 Uninitialized 开始；第一次更新在确认静止基准后进入 Hold，
  // 之后必须显式 StartRequested 才允许正常跟踪。
  execution_state_machine_.reset();
  clear_stop_cause_records();
  reset_stop_runtime();
  published_execution_state_.store(static_cast<int32_t>(ExecutionState::Uninitialized));
  if (!command_initialized_)
  {
    RCLCPP_WARN(
      get_node()->get_logger(),
      "未取得有效命令基准（位置反馈无效或经回退），command_initialized_ 保持 false");
  }

  // Use current joint_state as a default reference
  last_reference_ = joint_state_;
  last_commanded_ = joint_state_;
  reference_ = joint_state_;
  reference_admittance_ = joint_state_;
  command_to_write_ = joint_state_;
  establish_command_history_baseline();

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type AdmittanceController::update_reference_from_subscribers()
{
  // update input reference from ros subscriber message
  if (!admittance_)
  {
    return controller_interface::return_type::ERROR;
  }

  // 只在收到新消息时应用参考。旧实现每周期重复读取实时缓冲中的最后一条消息，
  // 恢复后会把停止前的旧轨迹重新写回参考；这里按消息实例只消费一次。
  // readFromRT() 在缓冲被并发写入时可能返回旧实例，此时不标记已应用，下一周期重试。
  auto latest_command = *input_joint_command_.readFromRT();
  if (!latest_command || latest_command == applied_reference_message_)
  {
    return controller_interface::return_type::OK;
  }

  // 停止和保持期间不接受上游继续推进的目标作为正常运动参考；
  // 停止代次的上游交接完成前，新消息同样丢弃（第一版要求停止后重新提交）。
  const auto state = execution_state_machine_.state();
  const bool reference_allowed =
    state == ExecutionState::Uninitialized || state == ExecutionState::Running ||
    (state == ExecutionState::Hold && upstream_handoff_satisfied());
  if (!reference_allowed)
  {
    applied_reference_message_ = latest_command;
    return controller_interface::return_type::OK;
  }

  joint_command_msg_ = latest_command;

  // if message exists, load values into references
  if (joint_command_msg_.get())
  {
    applied_reference_message_ = latest_command;
    for (const auto & interface : admittance_->parameters().chainable_command_interfaces)
    {
      if (interface == hardware_interface::HW_IF_POSITION)
      {
        for (size_t i = 0; i < joint_command_msg_->positions.size(); ++i)
        {
          position_reference_[i].get() = joint_command_msg_->positions[i];
        }
      }
      else if (interface == hardware_interface::HW_IF_VELOCITY)
      {
        for (size_t i = 0; i < joint_command_msg_->velocities.size(); ++i)
        {
          velocity_reference_[i].get() = joint_command_msg_->velocities[i];
        }
      }
    }
  }

  return controller_interface::return_type::OK;
}

void AdmittanceController::handle_pending_execution_requests(double dt)
{
  const uint32_t requests = pending_execution_requests_.exchange(0);
  if ((requests & kStopRequestBit) != 0)
  {
    // 正常停止不是故障：primary_reason 保持 None，不写 cycle_fault_reason_。
    request_stop(StopOrigin::UserStop, StopReason::None, FaultDetail{}, dt);
  }
  if ((requests & kCancelRequestBit) != 0)
  {
    // 取消同样进入受控停止，但来源/事件与故障退出明确分开。
    request_stop(StopOrigin::UserCancel, StopReason::Cancel, FaultDetail{}, dt);
  }
  if ((requests & kRecoverRequestBit) != 0)
  {
    FaultDetail detail;
    const auto state = execution_state_machine_.state();
    const bool recovered =
      (state == ExecutionState::Hold || state == ExecutionState::Fault) && try_recover(detail);
    dispatch_execution_event(ExecutionEvent::RecoverRequested, false, recovered);
    if (!recovered && detail.reason != StopReason::None)
    {
      cycle_fault_reason_ = detail.reason;
      cycle_fault_detail_ = detail;
    }
  }
  if ((requests & kStartRequestBit) != 0)
  {
    // 停止/Fault 后的 Hold 必须先显式 recover，不能直接跳过恢复重新运行。
    dispatch_execution_event(
      ExecutionEvent::StartRequested, reference_synced() && !recovery_required_, false);
  }
}

ExecutionTransition AdmittanceController::dispatch_execution_event(
  ExecutionEvent event, bool reference_synced_ok, bool recovery_ready, bool stop_capable)
{
  TransitionConditions conditions;
  conditions.baseline_ready = command_initialized_ && command_history_.valid;
  conditions.reference_synced = reference_synced_ok;
  conditions.blocking_fault =
    latched_fault_reason_ != StopReason::None || driver_fault_handoff_;
  // 停止前提由 can_start_controlled_stop() 计算；状态机不再自行推断。
  conditions.stop_capable = stop_capable;
  conditions.stop_confirmed = stop_context_.stop_confirmed;
  conditions.recovery_ready = recovery_ready;

  const ExecutionTransition transition = execution_state_machine_.handle(event, conditions);
  apply_transition(transition);
  return transition;
}

void AdmittanceController::request_stop(
  StopOrigin origin, StopReason reason, const FaultDetail & detail, double dt)
{
  // 第一次请求记录原始退出原因；二次故障不得覆盖它。
  if (primary_stop_origin_ == StopOrigin::None)
  {
    primary_stop_origin_ = origin;
    primary_stop_reason_ = reason;
    primary_stop_detail_ = detail;
  }

  const ExecutionState state = execution_state_machine_.state();
  const ExecutionEvent event =
    origin == StopOrigin::UserCancel ? ExecutionEvent::CancelRequested
                                     : ExecutionEvent::StopRequested;

  if (state == ExecutionState::Stopping)
  {
    if (!must_escalate_origin(origin))
    {
      // 重复停止/取消不重置停止轨迹，也不覆盖当前阶段。
      dispatch_execution_event(event);
      return;
    }
    // 停止过程中发生更严重故障：单独记录二次故障，再升级到 Fault。
    secondary_fault_origin_ = origin;
    secondary_fault_reason_ = reason;
    secondary_fault_detail_ = detail;
    if (cycle_fault_reason_ == StopReason::None)
    {
      cycle_fault_reason_ = reason;
      cycle_fault_detail_ = detail;
    }
    dispatch_execution_event(ExecutionEvent::StopFailed);
    return;
  }

  if (state == ExecutionState::Hold)
  {
    if (must_escalate_origin(origin))
    {
      secondary_fault_origin_ = origin;
      secondary_fault_reason_ = reason;
      secondary_fault_detail_ = detail;
      if (cycle_fault_reason_ == StopReason::None)
      {
        cycle_fault_reason_ = reason;
        cycle_fault_detail_ = detail;
      }
      dispatch_execution_event(ExecutionEvent::StopFailed);
      return;
    }
    // 已处于非运动状态，停止/取消只记录为重复请求。
    dispatch_execution_event(event);
    return;
  }

  if (state != ExecutionState::Running)
  {
    // Uninitialized/Fault：没有可用的停止基准，交给状态机记录拒绝或进入 Fault。
    dispatch_execution_event(event);
    return;
  }

  FaultDetail capability_detail;
  const bool stop_capable = can_start_controlled_stop(origin, dt, capability_detail);
  if (!stop_capable && cycle_fault_reason_ == StopReason::None)
  {
    // 正常停止请求失败也要把“为什么不能停”记录为本周期故障，而不是静默忽略。
    cycle_fault_reason_ = capability_detail.reason;
    cycle_fault_detail_ = capability_detail;
  }
  dispatch_execution_event(event, false, false, stop_capable);
}

void AdmittanceController::apply_transition(const ExecutionTransition & transition)
{
  transition_log_[transition_log_head_] = transition;
  transition_log_head_ = (transition_log_head_ + 1) % kTransitionLogSize;
  if (transition_log_size_ < kTransitionLogSize)
  {
    ++transition_log_size_;
  }
  published_execution_state_.store(static_cast<int32_t>(execution_state_machine_.state()));

  switch (transition.next_state)
  {
    case ExecutionState::Uninitialized:
      reset_stop_runtime();
      clear_stop_cause_records();
      hold_target_valid_ = false;
      driver_fault_handoff_ = false;
      break;

    case ExecutionState::Running:
      driver_fault_handoff_ = false;
      if (transition.previous_state == ExecutionState::Hold)
      {
        // 显式恢复到 Hold 并启动后，上一轮停止/故障原因不再属于当前执行段。
        clear_stop_cause_records();
        if (transition.accepted)
        {
          // 每次重新启动建立新的执行代次，不能复用上一段的请求/确认序号。
          ++execution_generation_;
        }
      }
      break;

    case ExecutionState::Stopping:
      if (transition.reset_stop_profile)
      {
        // 进入停止即丢弃正常导纳候选。停止期间不调用 prepare_candidate()，
        // 因此积分状态不会推进；力滤波也保持停止前的最后成功值（冻结策略）。
        // 恢复时由 reset_runtime_state_for_hold() 显式清零滤波记忆。
        admittance_->discard_candidate();
        reset_stop_runtime();
        stop_request_cycle_ = control_cycle_;
        // 停止编号、执行代次、触发原因和限值版本在进入 Stopping 时立即记录，
        // 不等待命令写入；本地停止不等待上游取消响应。
        recovery_required_ = true;
        stop_context_.stop_id = ++stop_sequence_;
        stop_context_.generation = ++execution_generation_;
        stop_context_.origin = primary_stop_origin_;
        stop_context_.reason = primary_stop_reason_;
        stop_context_.limit_version = admittance_->parameter_version();
        stop_context_.timeout = stop_timeout_;
        // 先清除旧确认，再锁存新的取消请求；旧确认立即失效。
        upstream_handoff_generation_.store(0, std::memory_order_release);
        latch_upstream_cancel_request(
          stop_context_.generation, stop_context_.stop_id, stop_context_.reason);
        driver_fault_handoff_ = false;
      }
      if (transition.next_phase == StopPhase::Generated)
      {
        stop_command_cycle_ = control_cycle_;
      }
      else if (
        transition.next_phase == StopPhase::Confirming &&
        transition.previous_phase != StopPhase::Confirming)
      {
        // 命令轨迹完成只表示可以开始等待反馈稳定；不置位 stop_confirmed。
        stop_context_.confirm_count = 0;
        stop_context_.settle_elapsed = 0.0;
      }
      break;

    case ExecutionState::Hold:
      if (transition.previous_state == ExecutionState::Uninitialized)
      {
        hold_target_position_ = last_commanded_.positions;
        stop_context_.stop_confirmed = false;
        recovery_required_ = false;
        // 基准建立并进入 Hold 后，控制器才重新具备软件控制能力。
        software_control_available_ = true;
      }
      else if (transition.previous_state == ExecutionState::Stopping)
      {
        // 保持最后实际写入的停止命令位置；预测目标只用于诊断，不能替代已写命令。
        hold_target_position_ = command_history_.position;
        // stop_confirmed / stop_physical_stop_verified 已由 confirm_stop() 在本周期
        // 写入成功前判定；这里不重复推导，避免命令侧覆盖反馈侧结论。
        stop_context_.stop_confirmed = true;
        stop_confirm_cycle_ = control_cycle_;
      }
      else if (
        transition.event == ExecutionEvent::RecoverRequested && transition.accepted)
      {
        // 显式恢复已由 try_recover() 重建保持目标；这里只清除上一执行段的确认状态。
        stop_context_.stop_confirmed = false;
        stop_context_.stop_physical_stop_verified = false;
        driver_fault_handoff_ = false;
        recovery_required_ = false;
        // 恢复开启新的执行代次，旧停止/故障的交接确认随之失效。
        ++execution_generation_;
        pending_handoff_generation_.store(0, std::memory_order_release);
        upstream_handoff_generation_.store(0, std::memory_order_release);
      }
      // 其他 Hold 内部转换（重复停止、被拒绝的启动/恢复、参数或周期更新）不是新的
      // 执行段，不得改变保持目标，也不得清除停止确认证据。
      hold_target_valid_ = true;
      std::copy(
        hold_target_position_.begin(), hold_target_position_.end(),
        hold_command_.positions.begin());
      std::fill(hold_command_.velocities.begin(), hold_command_.velocities.end(), 0.0);
      std::fill(hold_command_.accelerations.begin(), hold_command_.accelerations.end(), 0.0);
      break;

    case ExecutionState::Fault:
      driver_fault_handoff_ = true;
      recovery_required_ = true;
      stop_generator_.reset();
      stop_candidate_.ready = false;
      stop_context_.stop_command_complete = false;
      stop_context_.stop_feedback_settled = false;
      stop_context_.stop_confirmed = false;
      stop_context_.stop_physical_stop_verified = false;
      hold_target_valid_ = false;
      if (cycle_fault_reason_ == StopReason::None)
      {
        if (
          transition.reason == ExecutionReason::StopFailed ||
          transition.reason == ExecutionReason::StopEscalated)
        {
          // 二次故障原因优先；没有任何更具体原因时才回退到通用停止失败。
          cycle_fault_reason_ = secondary_fault_reason_ != StopReason::None
                                  ? secondary_fault_reason_
                                  : StopReason::StopCommandRejected;
          cycle_fault_detail_ = secondary_fault_reason_ != StopReason::None
                                  ? secondary_fault_detail_
                                  : FaultDetail{cycle_fault_reason_};
        }
        else
        {
          cycle_fault_reason_ = StopReason::StopNotAvailable;
          cycle_fault_detail_ = FaultDetail{cycle_fault_reason_};
        }
        cycle_fault_detail_.status = check_status_for_reason(cycle_fault_reason_);
      }
      // Fault 同样通知上游取消旧目标；本地是否还能停止不依赖上游响应。
      // 只在首次进入 Fault 时发送，Fault 内部被拒绝的请求不重复推进代次。
      if (transition.previous_state != ExecutionState::Fault)
      {
        ++execution_generation_;
        // 直接 Fault 与 Stopping→Fault 都建立独立的待交接代次，
        // 发布、确认和恢复门控使用同一个 generation。
        upstream_handoff_generation_.store(0, std::memory_order_release);
        latch_upstream_cancel_request(
          execution_generation_, stop_context_.stop_id,
          cycle_fault_reason_ != StopReason::None ? cycle_fault_reason_ : latched_fault_reason_);
      }
      break;
  }
}

void AdmittanceController::reset_stop_runtime()
{
  stop_generator_.reset();
  stop_context_ = StopContext{};
  stop_state_ = StopState{};
  // 保留候选命令的预分配缓冲，只清除其语义状态。
  stop_candidate_.stop_id = 0;
  stop_candidate_.next_state = StopState{};
  stop_candidate_.command_complete = false;
  stop_candidate_.remaining_time = 0.0;
  stop_candidate_.ready = false;
  stop_command_cycle_ = 0;
  stop_confirm_cycle_ = 0;
  std::fill(stop_target_position_.begin(), stop_target_position_.end(), 0.0);
  stop_endpoint_valid_ = false;
  if (stop_endpoint_position_.size() == num_joints_)
  {
    std::fill(stop_endpoint_position_.begin(), stop_endpoint_position_.end(), 0.0);
  }
}

void AdmittanceController::clear_stop_cause_records()
{
  primary_stop_origin_ = StopOrigin::None;
  primary_stop_reason_ = StopReason::None;
  primary_stop_detail_ = FaultDetail{};
  secondary_fault_origin_ = StopOrigin::None;
  secondary_fault_reason_ = StopReason::None;
  secondary_fault_detail_ = FaultDetail{};
}

void AdmittanceController::refresh_cycle_snapshot(double dt)
{
  cycle_snapshot_ = CycleSnapshot{};
  cycle_snapshot_.dt = dt;
  cycle_snapshot_.period_valid = control_period_valid(dt, cycle_snapshot_.period_detail);
  cycle_snapshot_.stop_limits_valid =
    stop_lower_.size() == num_joints_ && stop_upper_.size() == num_joints_ &&
    stop_deceleration_.size() == num_joints_ &&
    stop_velocity_tolerance_.size() == num_joints_ &&
    stop_position_tolerance_.size() == num_joints_ &&
    stop_following_error_.size() == num_joints_ &&
    stop_position_margin_.size() == num_joints_ &&
    stop_acceleration_limit_.size() == num_joints_ &&
    stop_velocity_step_limit_.size() == num_joints_;
  if (cycle_snapshot_.stop_limits_valid)
  {
    for (size_t i = 0; i < num_joints_; ++i)
    {
      const auto & limit = joint_limits_[i];
      stop_lower_[i] =
        limit.position_limited ? limit.runtime_lower : -std::numeric_limits<double>::max();
      stop_upper_[i] =
        limit.position_limited ? limit.runtime_upper : std::numeric_limits<double>::max();
    }
  }
}

bool AdmittanceController::control_period_valid(double dt, FaultDetail & detail) const
{
  detail = FaultDetail{};
  const double min_period = admittance_->parameters().control_period.min;
  const double max_period = admittance_->parameters().control_period.max;
  double limit = 0.0;
  if (!std::isfinite(dt) || dt <= 0.0)
  {
    detail = {StopReason::PeriodAnomaly, -1, -1, dt, 0.0};
    detail.status = CheckStatus::InputError;
    return false;
  }
  if (min_period > 0.0 && dt < min_period)
  {
    limit = min_period;
  }
  else if (max_period > 0.0 && dt > max_period)
  {
    limit = max_period;
  }
  if (limit > 0.0)
  {
    detail = {StopReason::PeriodAnomaly, -1, -1, dt, limit};
    detail.status = CheckStatus::InputError;
    return false;
  }
  return true;
}

bool AdmittanceController::command_interfaces_available() const
{
  // 与 write_state_to_hardware() 使用同一布局：位置从 0 开始，速度/加速度按已配置类型顺延。
  const size_t pos_ind = 0;
  const size_t vel_ind =
    has_position_command_interface_ ? pos_ind + has_velocity_command_interface_ : pos_ind;
  const size_t acc_ind = vel_ind + has_acceleration_command_interface_;
  const size_t required_interfaces = std::max(
    {has_position_command_interface_ ? (pos_ind + 1) * num_joints_ : 0,
     has_velocity_command_interface_ ? (vel_ind + 1) * num_joints_ : 0,
     has_acceleration_command_interface_ ? (acc_ind + 1) * num_joints_ : 0});
  return command_interfaces_.size() >= required_interfaces;
}

StopOrigin AdmittanceController::classify_stop_origin(
  StopReason reason, const FaultDetail & detail, bool input_stage) const
{
  switch (reason)
  {
    case StopReason::AdmittanceLimit:
    case StopReason::JointLimit:
    case StopReason::StepLimit:
    case StopReason::VelocityLimit:
    case StopReason::AccelerationLimit:
    case StopReason::VelocityStepLimit:
    case StopReason::BrakeInfeasible:
    case StopReason::ForceLimit:
      return StopOrigin::MotionConstraint;

    case StopReason::KinematicsFailure:
    case StopReason::KinematicsInvalidOutput:
      return StopOrigin::KinematicsError;

    case StopReason::PeriodAnomaly:
      return StopOrigin::PeriodInvalid;

    case StopReason::CommandHistoryInvalid:
      return StopOrigin::HistoryInvalid;

    case StopReason::Cancel:
      return StopOrigin::UserCancel;

    case StopReason::InvalidInput:
      // 外部基座变换失效发生在输入阶段，停止本身不依赖该变换。
      if (input_stage)
      {
        return StopOrigin::KinematicsError;
      }
      // 相同的 InvalidInput 必须继续看本周期输入有效性：
      // 关节位置反馈无效 -> 不能假定停止初始条件；力数据无效 -> 仍可停止。
      if (!has_position_state_interface_ || input_validity_.position_fallback_used)
      {
        return StopOrigin::FeedbackInvalid;
      }
      for (size_t i = 0; i < num_joints_; ++i)
      {
        if (input_validity_.joint_position_valid.size() <= i ||
            input_validity_.joint_position_valid[i] == 0)
        {
          return StopOrigin::FeedbackInvalid;
        }
      }
      if (
        input_validity_.ft_fallback_used ||
        (detail.component >= 0 && detail.component < 6 && detail.joint < 0))
      {
        return StopOrigin::ForceInputInvalid;
      }
      for (size_t component = 0; component < input_validity_.ft_valid.size(); ++component)
      {
        if (input_validity_.ft_valid[component] == 0)
        {
          return StopOrigin::ForceInputInvalid;
        }
      }
      if (input_validity_.reference_position_hard_invalid.size() >= num_joints_)
      {
        for (size_t i = 0; i < num_joints_; ++i)
        {
          if (input_validity_.reference_position_hard_invalid[i] != 0)
          {
            return StopOrigin::ReferenceInvalid;
          }
        }
      }
      if (input_validity_.reference_velocity_hard_invalid.size() >= num_joints_)
      {
        for (size_t i = 0; i < num_joints_; ++i)
        {
          if (input_validity_.reference_velocity_hard_invalid[i] != 0)
          {
            return StopOrigin::ReferenceInvalid;
          }
        }
      }
      // 输入本身都有效时，InvalidInput 来自参数/数值组合；停止不依赖导纳计算，可以尝试停止。
      return StopOrigin::ComputationFailure;

    case StopReason::NumericalFailure:
      return StopOrigin::ComputationFailure;

    case StopReason::WriteFailure:
      return StopOrigin::StopWriteFailure;

    case StopReason::StopCommandRejected:
    case StopReason::StopNotAvailable:
    case StopReason::HoldCommandRejected:
      return StopOrigin::StopInfeasible;

    case StopReason::StopConfirmationTimeout:
      return StopOrigin::StopTimeout;

    case StopReason::FeedbackStale:
      // 已知过期反馈不能作为停止或恢复前提，按反馈无效升级 Fault。
      return StopOrigin::FeedbackInvalid;

    default:
      return StopOrigin::Unknown;
  }
}

bool AdmittanceController::can_start_controlled_stop(
  StopOrigin origin, double dt, FaultDetail & detail) const
{
  detail = FaultDetail{};

  // 前提已经不可信的来源直接拒绝，不尝试生成停止命令。
  if (must_escalate_origin(origin))
  {
    detail.reason = StopReason::StopNotAvailable;
    detail.status = CheckStatus::NotReady;
    return false;
  }

  if (!stop_configured_ || stop_deceleration_.size() != num_joints_)
  {
    detail.reason = StopReason::StopNotAvailable;
    detail.status = CheckStatus::NotReady;
    return false;
  }
  if (stop_generator_.size() != num_joints_)
  {
    detail.reason = StopReason::StopNotAvailable;
    detail.status = CheckStatus::NotReady;
    return false;
  }
  if (
    !command_initialized_ || !command_history_.valid || !command_history_.velocity_valid ||
    command_history_.position.size() != num_joints_ ||
    command_history_.velocity.size() != num_joints_)
  {
    detail.reason = StopReason::StopNotAvailable;
    detail.status = CheckStatus::NotReady;
    return false;
  }
  // 只接受本周期快照中的 dt；过期的周期结果不能用于生成停止命令。
  if (!cycle_snapshot_.period_valid || cycle_snapshot_.dt != dt)
  {
    detail = cycle_snapshot_.period_detail;
    if (detail.reason == StopReason::None)
    {
      detail.reason = StopReason::PeriodAnomaly;
      detail.status = CheckStatus::InputError;
    }
    return false;
  }
  if (!cycle_snapshot_.stop_limits_valid)
  {
    detail.reason = StopReason::StopNotAvailable;
    detail.status = CheckStatus::NotReady;
    return false;
  }
  if (!command_interfaces_available())
  {
    detail.reason = StopReason::StopNotAvailable;
    detail.status = CheckStatus::NotReady;
    return false;
  }
  if (!has_position_state_interface_ || !has_velocity_state_interface_)
  {
    // 没有位置/速度反馈就无法确认停止，不能宣称具备软件停止能力。
    detail.reason = StopReason::StopNotAvailable;
    detail.status = CheckStatus::NotReady;
    return false;
  }
  // STALE 反馈不阻止生成停止命令（停止不依赖反馈新鲜度），但停止确认会保持失败，
  // 最终由 stop_timeout 升级 Fault。恢复和启动则直接拒绝 STALE。
  for (size_t i = 0; i < num_joints_; ++i)
  {
    if (
      input_validity_.joint_position_valid.size() <= i ||
      input_validity_.joint_position_valid[i] == 0 ||
      !std::isfinite(joint_state_.positions[i]))
    {
      detail.reason = StopReason::InvalidInput;
      detail.status = CheckStatus::InputError;
      return false;
    }
  }
  for (size_t i = 0; i < num_joints_; ++i)
  {
    if (
      input_validity_.joint_velocity_valid.size() <= i ||
      input_validity_.joint_velocity_valid[i] == 0 ||
      !std::isfinite(joint_state_.velocities[i]))
    {
      detail.reason = StopReason::InvalidInput;
      detail.status = CheckStatus::InputError;
      return false;
    }
  }
  // 进入停止前先确认反馈仍能可靠跟踪最后已写命令；这里比较的是命令历史位置，
  // 不是被拒绝的候选或名义参考。连续关节按最短角差比较。
  constexpr double kTwoPi = 6.283185307179586476925286766559;
  for (size_t i = 0; i < num_joints_; ++i)
  {
    double delta = joint_state_.positions[i] - command_history_.position[i];
    if (i < joint_limits_.size() && joint_limits_[i].continuous)
    {
      delta = std::remainder(delta, kTwoPi);
    }
    const double following_error = std::abs(delta);
    if (following_error > stop_following_error_[i])
    {
      detail = {
        StopReason::StopFollowingError, static_cast<int>(i), -1, following_error,
        stop_following_error_[i]};
      detail.status = CheckStatus::ConstraintViolation;
      return false;
    }
  }
  // 开始在位置边界附近停止前，先确认预计制动距离/时间仍可行。
  if (!check_brake_feasibility(
        command_history_.position, command_history_.velocity, dt, detail))
  {
    return false;
  }
  return true;
}

bool AdmittanceController::stop_runtime_conditions_valid(
  double dt, StopOrigin & origin, FaultDetail & detail) const
{
  origin = StopOrigin::None;
  detail = FaultDetail{};

  if (!cycle_snapshot_.period_valid || cycle_snapshot_.dt != dt)
  {
    detail = cycle_snapshot_.period_detail;
    if (detail.reason == StopReason::None)
    {
      detail.reason = StopReason::PeriodAnomaly;
      detail.status = CheckStatus::InputError;
    }
    origin = StopOrigin::PeriodInvalid;
    return false;
  }
  if (!cycle_snapshot_.stop_limits_valid)
  {
    detail.reason = StopReason::StopNotAvailable;
    detail.status = CheckStatus::NotReady;
    origin = StopOrigin::StopInfeasible;
    return false;
  }
  if (!command_interfaces_available())
  {
    detail.reason = StopReason::StopNotAvailable;
    detail.status = CheckStatus::NotReady;
    origin = StopOrigin::CommandInterfaceUnavailable;
    return false;
  }
  if (!has_position_state_interface_ || !has_velocity_state_interface_)
  {
    detail.reason = StopReason::InvalidInput;
    detail.status = CheckStatus::InputError;
    origin = StopOrigin::FeedbackInvalid;
    return false;
  }
  // 停止过程中出现 STALE 时不立即中断停止输出：停止命令不依赖反馈，
  // 但确认条件会保持不满足，最终由 stop_timeout 升级 Fault。
  // 恢复和启动则要求当前反馈非 STALE。
  for (size_t i = 0; i < num_joints_; ++i)
  {
    if (
      input_validity_.joint_position_valid.size() <= i ||
      input_validity_.joint_position_valid[i] == 0 ||
      !std::isfinite(joint_state_.positions[i]))
    {
      detail = {StopReason::InvalidInput, static_cast<int>(i), -1, joint_state_.positions[i], 0.0};
      detail.status = CheckStatus::InputError;
      origin = StopOrigin::FeedbackInvalid;
      return false;
    }
  }
  for (size_t i = 0; i < num_joints_; ++i)
  {
    if (
      input_validity_.joint_velocity_valid.size() <= i ||
      input_validity_.joint_velocity_valid[i] == 0 ||
      !std::isfinite(joint_state_.velocities[i]))
    {
      detail = {
        StopReason::InvalidInput, static_cast<int>(i), -1, joint_state_.velocities[i], 0.0};
      detail.status = CheckStatus::InputError;
      origin = StopOrigin::FeedbackInvalid;
      return false;
    }
  }
  if (!command_history_.valid || !command_history_.velocity_valid)
  {
    detail.reason = StopReason::CommandHistoryInvalid;
    detail.status = CheckStatus::NotReady;
    origin = StopOrigin::HistoryInvalid;
    return false;
  }
  if (!stop_configured_ || stop_generator_.size() != num_joints_)
  {
    detail.reason = StopReason::StopNotAvailable;
    detail.status = CheckStatus::NotReady;
    origin = StopOrigin::StopInfeasible;
    return false;
  }
  return true;
}

bool AdmittanceController::establish_baseline_if_possible()
{
  if (!command_initialized_)
  {
    bool valid = has_position_state_interface_ && !input_validity_.position_fallback_used;
    for (size_t i = 0; i < num_joints_; ++i)
    {
      valid = valid && input_validity_.joint_position_valid[i] != 0 &&
              std::isfinite(joint_state_.positions[i]);
    }
    if (!valid)
    {
      return false;
    }
    command_initialized_ = true;
    last_commanded_ = joint_state_;
    last_reference_ = joint_state_;
    reference_ = joint_state_;
    reference_admittance_ = joint_state_;
    command_to_write_ = joint_state_;
  }

  if (!command_history_.valid)
  {
    establish_command_history_baseline();
  }
  return command_initialized_ && command_history_.valid;
}

bool AdmittanceController::prepare_hold_candidate(
  double dt, CommandHistory ** selected_history, FaultDetail & detail)
{
  if (!hold_target_valid_ || hold_target_position_.size() != num_joints_)
  {
    detail = FaultDetail{StopReason::HoldCommandRejected};
    detail.status = CheckStatus::NotReady;
    return false;
  }

  for (size_t i = 0; i < num_joints_; ++i)
  {
    command_to_write_.positions[i] = hold_command_.positions[i];
    command_to_write_.velocities[i] = 0.0;
    command_to_write_.accelerations[i] = 0.0;
  }
  detail = evaluate_candidate_command(
    mutable_view(command_to_write_), hold_command_history_, dt, false, true);
  if (detail.reason != StopReason::None)
  {
    return false;
  }
  *selected_history = &hold_command_history_;
  return true;
}

bool AdmittanceController::stop_capability_available(FaultDetail & detail) const
{
  detail = FaultDetail{};
  if (!stop_configured_ || stop_deceleration_.size() != num_joints_)
  {
    detail.reason = StopReason::StopNotAvailable;
    detail.status = CheckStatus::NotReady;
    return false;
  }
  if (
    !command_initialized_ || !command_history_.valid || !command_history_.velocity_valid ||
    command_history_.position.size() != num_joints_ ||
    command_history_.velocity.size() != num_joints_)
  {
    detail.reason = StopReason::StopNotAvailable;
    detail.status = CheckStatus::NotReady;
    return false;
  }
  if (stop_generator_.size() != num_joints_ || !cycle_snapshot_.stop_limits_valid)
  {
    detail.reason = StopReason::StopNotAvailable;
    detail.status = CheckStatus::NotReady;
    return false;
  }
  return true;
}

bool AdmittanceController::check_brake_feasibility(
  const std::vector<double> & position, const std::vector<double> & velocity,
  double dt, FaultDetail & detail) const
{
  detail = FaultDetail{};
  if (!stop_configured_)
  {
    // 没有软件停止配置时不存在可评估的停止策略，正常候选路径保持原行为。
    return true;
  }
  BrakeFeasibilityInput input;
  input.num_joints = num_joints_;
  input.position = &position;
  input.velocity = &velocity;
  input.lower = &stop_lower_;
  input.upper = &stop_upper_;
  input.deceleration = &stop_deceleration_;
  input.position_margin = &stop_position_margin_;
  input.following_error = &stop_following_error_;
  input.acceleration_limit = &stop_acceleration_limit_;
  input.velocity_step_limit = &stop_velocity_step_limit_;
  input.acceleration_limit_enabled = stop_acceleration_limit_enabled_;
  input.velocity_step_limit_enabled = stop_velocity_step_limit_enabled_;
  input.settle_duration = stop_settle_duration_;
  input.timeout = stop_timeout_;
  input.dt = dt;
  return admittance_controller::check_brake_feasibility(input, detail);
}

StopCandidateResult AdmittanceController::prepare_stop_candidate(
  double dt, CommandHistory ** selected_history, FaultDetail & detail)
{
  detail = FaultDetail{};
  if (stop_candidate_.command.positions.size() != num_joints_)
  {
    detail.reason = StopReason::StopNotAvailable;
    detail.status = CheckStatus::NotReady;
    return StopCandidateResult::InvalidBaseline;
  }

  // 停止只能从正式命令历史衔接：位置取最后一次成功写入的命令位置，
  // 速度取该位置序列的差分速度，不使用 last_commanded_ 中可能不一致的速度字段。
  StopGeneratorInput input;
  input.num_joints = num_joints_;
  input.position = command_history_.position.data();
  input.velocity = command_history_.velocity.data();
  input.lower = stop_lower_.data();
  input.upper = stop_upper_.data();
  input.deceleration = stop_deceleration_.data();
  input.position_margin = stop_position_margin_.data();
  input.acceleration_limit =
    stop_acceleration_limit_enabled_ ? stop_acceleration_limit_.data() : nullptr;
  input.velocity_step_limit =
    stop_velocity_step_limit_enabled_ ? stop_velocity_step_limit_.data() : nullptr;
  input.history_valid = command_history_.valid;
  input.velocity_valid = command_history_.velocity_valid;

  const StopPhase phase = execution_state_machine_.phase();
  StopState step_state;
  if (phase == StopPhase::Requested)
  {
    // 第一次停止只建立停止计划；尚未写入，因此不设置正式 stop_state_。
    if (!stop_capability_available(detail))
    {
      return StopCandidateResult::InvalidBaseline;
    }
    const StopGeneratorResult started = stop_generator_.start(input);
    if (started != StopGeneratorResult::Ok)
    {
      detail = FaultDetail{StopReason::StopNotAvailable};
      detail.status = CheckStatus::NotReady;
      detail.value = static_cast<double>(started);
      switch (started)
      {
        case StopGeneratorResult::HistoryUnavailable:
        case StopGeneratorResult::NotConfigured:
          return StopCandidateResult::InvalidBaseline;
        case StopGeneratorResult::InvalidInput:
          return StopCandidateResult::NumericalFailure;
        case StopGeneratorResult::TargetOutOfBounds:
          return StopCandidateResult::Infeasible;
        case StopGeneratorResult::Ok:
          break;
      }
    }
    step_state = stop_generator_.initial_state(stop_context_.stop_id);
  }
  else
  {
    // 后续候选必须从“最近一次成功写入”的状态出发。
    if (!stop_state_.active || stop_state_.stop_id != stop_context_.stop_id)
    {
      detail.reason = StopReason::StopNotAvailable;
      detail.status = CheckStatus::NotReady;
      return StopCandidateResult::InvalidBaseline;
    }
    step_state = stop_state_;
  }

  StopGeneratorOutput output;
  output.position = stop_candidate_.command.positions.data();
  output.velocity = stop_candidate_.command.velocities.data();
  output.acceleration = stop_candidate_.command.accelerations.data();
  output.target_position = stop_target_position_.data();
  const StopGeneratorResult stepped = stop_generator_.step(step_state, input, dt, output);
  if (stepped != StopGeneratorResult::Ok)
  {
    detail = FaultDetail{StopReason::StopNotAvailable};
    detail.status = CheckStatus::NotReady;
    detail.value = static_cast<double>(stepped);
    if (stepped == StopGeneratorResult::InvalidInput && (!std::isfinite(dt) || dt <= 0.0))
    {
      detail.reason = StopReason::PeriodAnomaly;
      detail.status = CheckStatus::InputError;
      return StopCandidateResult::InvalidPeriod;
    }
    return stepped == StopGeneratorResult::NotConfigured
             ? StopCandidateResult::InvalidBaseline
             : StopCandidateResult::NumericalFailure;
  }

  stop_candidate_.stop_id = stop_context_.stop_id;
  stop_candidate_.next_state = output.next_state;
  stop_candidate_.command_complete = output.profile_complete;
  stop_candidate_.remaining_time = output.remaining_time;
  stop_candidate_.ready = false;

  // 命令完成后必须持续输出锁存的停止终点保持命令；速度必须为零，位置不得再漂移。
  // 这条检查只约束命令侧，不能替代反馈确认。
  if (stop_context_.stop_command_complete)
  {
    if (!stop_endpoint_valid_ || stop_endpoint_position_.size() != num_joints_)
    {
      detail = FaultDetail{StopReason::StopNotAvailable};
      detail.status = CheckStatus::NotReady;
      return StopCandidateResult::InvalidBaseline;
    }
    for (size_t i = 0; i < num_joints_; ++i)
    {
      if (
        !std::isfinite(stop_candidate_.command.positions[i]) ||
        !std::isfinite(stop_candidate_.command.velocities[i]) ||
        std::abs(stop_candidate_.command.positions[i] - stop_endpoint_position_[i]) > 1e-12 ||
        stop_candidate_.command.velocities[i] != 0.0)
      {
        detail = FaultDetail{StopReason::NumericalFailure};
        detail.status = CheckStatus::ExecutionError;
        detail.joint = static_cast<int>(i);
        detail.value = stop_candidate_.command.positions[i];
        detail.limit = stop_endpoint_position_[i];
        return StopCandidateResult::NumericalFailure;
      }
    }
  }

  detail = evaluate_candidate_command(
    mutable_view(stop_candidate_.command), stop_command_history_, dt, false, true);
  if (detail.reason != StopReason::None)
  {
    return detail.reason == StopReason::InvalidInput ||
               detail.reason == StopReason::NumericalFailure
             ? StopCandidateResult::NumericalFailure
             : StopCandidateResult::Infeasible;
  }

  // 只有检查通过后才把候选复制到正式写入缓冲；此时仍未提交 StopState。
  command_to_write_ = stop_candidate_.command;
  *selected_history = &stop_command_history_;
  stop_candidate_.ready = true;
  return StopCandidateResult::CandidateReady;
}

bool AdmittanceController::commit_stop_candidate()
{
  if (
    !stop_candidate_.ready || stop_candidate_.stop_id != stop_context_.stop_id ||
    stop_candidate_.next_state.stop_id != stop_context_.stop_id)
  {
    return false;
  }
  if (
    stop_candidate_.command_complete && !stop_context_.stop_command_complete &&
    stop_endpoint_position_.size() != num_joints_)
  {
    return false;
  }
  stop_state_ = stop_candidate_.next_state;
  // 只有候选已经成功写入并通过提交检查，命令侧完成标志才推进。
  if (stop_candidate_.command_complete && !stop_context_.stop_command_complete)
  {
    stop_context_.stop_command_complete = true;
    // 终点取本次实际写入的停止命令位置，而不是预测目标或后续保持命令。
    std::copy(
      stop_candidate_.command.positions.begin(), stop_candidate_.command.positions.end(),
      stop_endpoint_position_.begin());
    stop_endpoint_valid_ = true;
    stop_context_.confirm_count = 0;
    stop_context_.settle_elapsed = 0.0;
  }
  stop_candidate_.ready = false;
  return true;
}

bool AdmittanceController::evaluate_stop_feedback(FaultDetail & detail) const
{
  detail = FaultDetail{};

  // 没有位置/速度反馈就没有停止证据。零填充值不能替代缺失的速度接口。
  if (
    !has_position_state_interface_ || !has_velocity_state_interface_ ||
    !input_validity_.feedback_position_available ||
    !input_validity_.feedback_velocity_available ||
    input_validity_.position_fallback_used || input_validity_.velocity_fallback_used)
  {
    detail.reason = StopReason::InvalidInput;
    detail.status = CheckStatus::InputError;
    return false;
  }
  if (!stop_endpoint_valid_ || stop_endpoint_position_.size() != num_joints_)
  {
    detail.reason = StopReason::StopNotAvailable;
    detail.status = CheckStatus::NotReady;
    return false;
  }
  // 已知过期（例如驱动看门狗报告冻结）时，数值即使有限也不能作为停止证据。
  // 这是“条件失效”，只重置连续稳定计时；是否超时由 StopContext 统一判断。
  // UNKNOWN 仍允许软件层确认，但诊断中会标记为未验证物理停止。
  if (input_validity_.feedback_freshness == InputValidity::FeedbackFreshness::STALE)
  {
    return false;
  }

  for (size_t i = 0; i < num_joints_; ++i)
  {
    if (
      input_validity_.joint_position_valid[i] == 0 ||
      input_validity_.joint_velocity_valid[i] == 0 ||
      !std::isfinite(joint_state_.positions[i]) || !std::isfinite(joint_state_.velocities[i]) ||
      !std::isfinite(stop_endpoint_position_[i]) ||
      std::abs(joint_state_.velocities[i]) > stop_velocity_tolerance_[i] ||
      std::abs(joint_state_.positions[i] - stop_endpoint_position_[i]) >
        stop_position_tolerance_[i])
    {
      return false;
    }
  }
  return true;
}

bool AdmittanceController::confirm_stop(double dt, FaultDetail & detail)
{
  detail = FaultDetail{};
  // 命令侧“完成”只是反馈确认的前置条件，绝不能直接令 stop_confirmed=true。
  if (!stop_context_.stop_command_complete)
  {
    stop_context_.stop_feedback_settled = false;
    return false;
  }

  const bool satisfied = evaluate_stop_feedback(detail);
  stop_context_.stop_feedback_settled = satisfied;

  // 三个条件必须连续满足 stop_settle_duration；任一条件重新失效就重新计时。
  if (satisfied)
  {
    ++stop_context_.confirm_count;
    stop_context_.settle_elapsed += dt;
  }
  else
  {
    if (stop_context_.settle_elapsed > 0.0 || stop_context_.confirm_count > 0)
    {
      ++stop_context_.settle_reset_count;
    }
    stop_context_.confirm_count = 0;
    stop_context_.settle_elapsed = 0.0;
  }

  if (satisfied && stop_context_.settle_elapsed + 1e-12 >= stop_settle_duration_)
  {
    stop_context_.stop_confirmed = true;
    // 只有带有明确来源的新鲜反馈才能支撑“物理停止已验证”的结论。
    stop_context_.stop_physical_stop_verified =
      input_validity_.feedback_freshness == InputValidity::FeedbackFreshness::FRESH &&
      input_validity_.feedback_freshness_source != InputValidity::FeedbackTrustSource::None;
    stop_confirm_cycle_ = control_cycle_;
    detail = FaultDetail{};
    return true;
  }
  return false;
}

bool AdmittanceController::check_stop_following_error(FaultDetail & detail) const
{
  detail = FaultDetail{};
  constexpr double kTwoPi = 6.283185307179586476925286766559;
  if (
    stop_following_error_.size() != num_joints_ ||
    command_history_.position.size() != num_joints_)
  {
    detail.reason = StopReason::StopNotAvailable;
    detail.status = CheckStatus::NotReady;
    return false;
  }
  if (!command_history_.valid)
  {
    detail.reason = StopReason::CommandHistoryInvalid;
    detail.status = CheckStatus::NotReady;
    return false;
  }
  // 口径：当前反馈对上一条“已写入”的停止命令，而不是本周期尚未下发的新候选。
  // 硬件还没有机会执行新候选，不能要求它提前到达。
  for (size_t i = 0; i < num_joints_; ++i)
  {
    if (
      input_validity_.joint_position_valid[i] == 0 ||
      !std::isfinite(joint_state_.positions[i]) ||
      !std::isfinite(command_history_.position[i]))
    {
      detail.reason = StopReason::InvalidInput;
      detail.status = CheckStatus::InputError;
      return false;
    }
    double delta = joint_state_.positions[i] - command_history_.position[i];
    if (i < joint_limits_.size() && joint_limits_[i].continuous)
    {
      delta = std::remainder(delta, kTwoPi);
    }
    const double error = std::abs(delta);
    if (error > stop_following_error_[i])
    {
      detail = {
        StopReason::StopFollowingError, static_cast<int>(i), -1, error,
        stop_following_error_[i]};
      detail.status = CheckStatus::ConstraintViolation;
      return false;
    }
  }
  return true;
}

bool AdmittanceController::reference_synced() const
{
  if (!command_initialized_ || !reference_position_initialized_ || num_joints_ == 0)
  {
    return false;
  }
  // 启动只接受当前有效反馈；历史上的停止确认不能替代当前反馈有效性。
  if (input_validity_.feedback_freshness == InputValidity::FeedbackFreshness::STALE)
  {
    return false;
  }
  const auto & target =
    hold_target_valid_ ? hold_target_position_ : joint_state_.positions;
  if (target.size() != num_joints_)
  {
    return false;
  }
  for (size_t i = 0; i < num_joints_; ++i)
  {
    if (
      input_validity_.reference_position_valid[i] == 0 ||
      !std::isfinite(reference_.positions[i]) || !std::isfinite(reference_.velocities[i]) ||
      std::abs(reference_.positions[i] - target[i]) > stop_recovery_tolerance_)
    {
      return false;
    }
  }
  return true;
}

bool AdmittanceController::upstream_handoff_satisfied() const
{
  const uint64_t pending = pending_handoff_generation_.load(std::memory_order_acquire);
  if (pending == 0)
  {
    // 没有待交接的旧目标：正常启动或已恢复后的新执行段。
    return true;
  }
  return upstream_handoff_generation_.load(std::memory_order_acquire) == pending;
}

void AdmittanceController::accept_upstream_handoff(uint64_t generation)
{
  // 只接受当前待交接代次；旧代次或未来代次的确认都直接丢弃。
  // 新交接建立后 pending 会更新，旧确认立即失效。
  const uint64_t pending = pending_handoff_generation_.load(std::memory_order_acquire);
  if (pending == 0 || generation != pending)
  {
    return;
  }
  upstream_handoff_generation_.store(generation, std::memory_order_release);
}

void AdmittanceController::latch_upstream_cancel_request(
  uint64_t generation, uint64_t stop_id, StopReason reason)
{
  // 实时线程只写锁存字段；release 保证非实时重试线程能看到完整的请求内容。
  cancel_stop_id_.store(stop_id, std::memory_order_relaxed);
  cancel_reason_.store(static_cast<int32_t>(reason), std::memory_order_relaxed);
  pending_handoff_generation_.store(generation, std::memory_order_release);
}

void AdmittanceController::service_upstream_cancel_retry()
{
  if (!upstream_cancel_publisher_)
  {
    return;
  }
  const uint64_t pending = pending_handoff_generation_.load(std::memory_order_acquire);
  if (pending == 0)
  {
    return;
  }
  // 已收到匹配代次的上游交接：停止重试，旧请求不能影响新的停止。
  if (upstream_handoff_generation_.load(std::memory_order_acquire) == pending)
  {
    return;
  }
  upstream_cancel_msg_.data[0] = static_cast<int32_t>(pending);
  upstream_cancel_msg_.data[1] = static_cast<int32_t>(
    cancel_stop_id_.load(std::memory_order_relaxed));
  upstream_cancel_msg_.data[2] = cancel_reason_.load(std::memory_order_relaxed);
  upstream_cancel_publisher_->publish(upstream_cancel_msg_);
  last_cancel_published_generation_.store(pending, std::memory_order_release);
  upstream_cancel_publish_count_.fetch_add(1, std::memory_order_relaxed);
}

void AdmittanceController::archive_lifecycle_record(
  ExecutionState state, DeactivationOutcome outcome)
{
  lifecycle_record_.valid = true;
  lifecycle_record_.deactivation_outcome = outcome;
  lifecycle_record_.stop_was_confirmed = stop_context_.stop_confirmed;
  lifecycle_record_.stop_attempted =
    state == ExecutionState::Running || state == ExecutionState::Stopping ||
    stop_context_.stop_id != 0 || primary_stop_origin_ != StopOrigin::None;
  // 明确的驱动处置：停止已确认时只需释放接口；否则驱动必须自行安全停止。
  if (outcome == DeactivationOutcome::StoppedConfirmed)
  {
    lifecycle_record_.requires_driver_safe_stop = false;
    lifecycle_record_.driver_action = LifecycleDriverAction::ReleaseInterfaces;
  }
  else if (state == ExecutionState::Uninitialized)
  {
    lifecycle_record_.requires_driver_safe_stop = false;
    lifecycle_record_.driver_action = LifecycleDriverAction::None;
  }
  else
  {
    lifecycle_record_.requires_driver_safe_stop = true;
    lifecycle_record_.driver_action = LifecycleDriverAction::SafeStopRequired;
  }
  lifecycle_record_.state_at_transition = state;
  lifecycle_record_.latched_fault_reason = latched_fault_reason_;
  lifecycle_record_.latched_fault_detail = latched_fault_detail_;
  lifecycle_record_.stop_origin = primary_stop_origin_;
  lifecycle_record_.stop_reason = primary_stop_reason_;
  lifecycle_record_.execution_generation = execution_generation_;
}

const std::vector<double> & AdmittanceController::recovery_hold_reference() const
{
  if (hold_target_valid_ && hold_target_position_.size() == num_joints_)
  {
    return hold_target_position_;
  }
  if (command_history_.position.size() == num_joints_)
  {
    return command_history_.position;
  }
  return joint_state_.positions;
}

bool AdmittanceController::resync_reference_to_hold(
  const std::vector<double> & hold_reference)
{
  if (hold_reference.size() != num_joints_ || reference_.positions.size() != num_joints_ ||
      reference_.velocities.size() != num_joints_ ||
      reference_.accelerations.size() != num_joints_ ||
      reference_admittance_.positions.size() != num_joints_ ||
      last_reference_.positions.size() != num_joints_)
  {
    return false;
  }
  for (size_t i = 0; i < num_joints_; ++i)
  {
    if (!std::isfinite(hold_reference[i]))
    {
      return false;
    }
  }

  // 导出参考接口是下一周期 read_state_reference_interfaces() 的来源，必须同步写入；
  // 只改本地 reference_ 会在下一周期被旧导出值覆盖，最终命令仍会跳回旧轨迹。
  if (position_reference_.size() != num_joints_)
  {
    return false;
  }
  for (size_t i = 0; i < num_joints_; ++i)
  {
    position_reference_[i].get() = hold_reference[i];
    reference_.positions[i] = hold_reference[i];
    reference_.velocities[i] = 0.0;
    reference_.accelerations[i] = 0.0;
    reference_admittance_.positions[i] = hold_reference[i];
    reference_admittance_.velocities[i] = 0.0;
    reference_admittance_.accelerations[i] = 0.0;
    last_reference_.positions[i] = hold_reference[i];
    last_reference_.velocities[i] = 0.0;
    last_reference_.accelerations[i] = 0.0;
  }
  if (velocity_reference_.size() == num_joints_)
  {
    for (size_t i = 0; i < num_joints_; ++i)
    {
      velocity_reference_[i].get() = 0.0;
    }
  }
  if (acceleration_reference_.size() == num_joints_)
  {
    for (size_t i = 0; i < num_joints_; ++i)
    {
      acceleration_reference_[i].get() = 0.0;
    }
  }
  reference_position_initialized_ = true;
  reference_velocity_initialized_ = true;
  return true;
}

bool AdmittanceController::try_recover(FaultDetail & detail)
{
  const auto reject = [&detail]() {
      detail = FaultDetail{StopReason::RecoveryRejected};
      detail.status = CheckStatus::NotReady;
      return false;
    };

  detail = FaultDetail{};
  const auto state = execution_state_machine_.state();
  if (state != ExecutionState::Hold && state != ExecutionState::Fault)
  {
    return reject();
  }
  // 恢复必须基于当前反馈；已知 STALE 时，即使历史 stop_confirmed=true 也拒绝。
  if (input_validity_.feedback_freshness == InputValidity::FeedbackFreshness::STALE)
  {
    detail = FaultDetail{StopReason::FeedbackStale};
    detail.status = CheckStatus::InputError;
    return false;
  }
  // 上游必须先确认旧目标已终结，且回显的是当前停止代次；旧确认不能用于新停止。
  if (!upstream_handoff_satisfied())
  {
    return reject();
  }
  // 原故障条件必须在当前周期消失：反馈/周期/接口类条件在下面逐项复检；
  // 运动约束类（位置/速度/步长/导纳偏移等）在 Hold 不产生运动命令，由 start 后的
  // 第一份正常候选按完整约束重新检查。恢复不能使用旧周期的检查结果。
  if (!cycle_snapshot_.period_valid)
  {
    detail = cycle_snapshot_.period_detail;
    if (detail.reason == StopReason::None)
    {
      detail = FaultDetail{StopReason::RecoveryRejected};
    }
    detail.status = CheckStatus::NotReady;
    return false;
  }
  if (!command_interfaces_available())
  {
    return reject();
  }
  if (!has_velocity_state_interface_ || !has_position_state_interface_)
  {
    return reject();
  }
  for (size_t i = 0; i < num_joints_; ++i)
  {
    if (
      input_validity_.joint_position_valid[i] == 0 ||
      input_validity_.joint_velocity_valid[i] == 0 ||
      !std::isfinite(joint_state_.positions[i]) || !std::isfinite(joint_state_.velocities[i]) ||
      std::abs(joint_state_.velocities[i]) > stop_velocity_tolerance_[i])
    {
      return reject();
    }
  }

  // 保持终点优先取停止锁存终点；Fault 尚未确认时退到最后已写命令。
  const std::vector<double> & hold_reference = recovery_hold_reference();
  if (hold_reference.size() != num_joints_)
  {
    return reject();
  }
  for (size_t i = 0; i < num_joints_; ++i)
  {
    if (
      !std::isfinite(hold_reference[i]) ||
      std::abs(joint_state_.positions[i] - hold_reference[i]) > stop_recovery_tolerance_)
    {
      return reject();
    }
  }

  // 停止确认或驱动确认必须至少有一个；初始 Hold 基准本身已是可接管静止状态。
  const bool baseline_hold = stop_context_.stop_id == 0 && hold_target_valid_;
  if (
    !stop_context_.stop_confirmed && !driver_hold_confirmed_ && !baseline_hold)
  {
    return reject();
  }

  // 上游旧轨迹处理：把实时缓冲中当前的消息实例标记为已消费，之后的旧缓冲不会再被应用；
  // 新参考只能来自恢复之后到达的消息，并由 start 的起点连续性检查把关。
  applied_reference_message_ = *input_joint_command_.readFromRT();
  joint_command_msg_ = applied_reference_message_;

  // 正常路径包含消息初始化、容器调整和滤波复位，不能放进实时恢复路径。
  // 这里改用预分配运行状态重置，并把名义参考直接设为保持位置；不创建临时动态向量。
  if (!admittance_->reset_runtime_state_for_hold(hold_reference))
  {
    return reject();
  }
  if (!resync_reference_to_hold(hold_reference))
  {
    return reject();
  }

  // 命令基准也回到保持位置：停止后不允许旧名义轨迹或旧积分通过候选重新出现。
  for (size_t i = 0; i < num_joints_; ++i)
  {
    last_commanded_.positions[i] = hold_reference[i];
    last_commanded_.velocities[i] = 0.0;
    last_commanded_.accelerations[i] = 0.0;
    command_to_write_.positions[i] = hold_reference[i];
    command_to_write_.velocities[i] = 0.0;
    command_to_write_.accelerations[i] = 0.0;
  }
  hold_target_position_ = hold_reference;
  hold_target_valid_ = true;
  std::copy(
    hold_target_position_.begin(), hold_target_position_.end(),
    hold_command_.positions.begin());
  std::fill(hold_command_.velocities.begin(), hold_command_.velocities.end(), 0.0);
  std::fill(hold_command_.accelerations.begin(), hold_command_.accelerations.end(), 0.0);

  reset_stop_runtime();
  driver_fault_handoff_ = false;
  driver_hold_confirmed_ = false;
  clear_fault_latch();
  clear_stop_cause_records();
  establish_command_history_baseline();
  if (!command_history_.valid)
  {
    return reject();
  }
  return true;
}

void AdmittanceController::publish_execution_state(const rclcpp::Time & time)
{
  if (!execution_state_publisher_ || !execution_state_publisher_->trylock())
  {
    return;
  }
  auto & msg = execution_state_publisher_->msg_;
  (void)time;
  const auto & transition = execution_state_machine_.last_transition();
  msg.data[0] = static_cast<int32_t>(execution_state_machine_.state());
  msg.data[1] = static_cast<int32_t>(execution_state_machine_.phase());
  msg.data[2] = static_cast<int32_t>(transition.event);
  msg.data[3] = static_cast<int32_t>(transition.reason);
  msg.data[4] = static_cast<int32_t>(transition.accepted);
  msg.data[5] = static_cast<int32_t>(transition.reset_stop_profile);
  msg.data[6] = static_cast<int32_t>(transition.previous_state);
  msg.data[7] = static_cast<int32_t>(transition.next_state);
  msg.data[8] = static_cast<int32_t>(transition.previous_phase);
  msg.data[9] = static_cast<int32_t>(transition.next_phase);
  msg.data[10] = static_cast<int32_t>(stop_configured_);
  msg.data[11] = static_cast<int32_t>(stop_context_.stop_command_complete);
  msg.data[12] = static_cast<int32_t>(stop_context_.stop_confirmed);
  msg.data[13] = static_cast<int32_t>(stop_context_.confirm_count);
  msg.data[14] = static_cast<int32_t>(stop_request_cycle_);
  msg.data[15] = static_cast<int32_t>(stop_command_cycle_);
  msg.data[16] = static_cast<int32_t>(stop_confirm_cycle_);
  msg.data[17] = static_cast<int32_t>(driver_fault_handoff_);
  msg.data[18] = static_cast<int32_t>(latched_fault_reason_);
  msg.data[19] = static_cast<int32_t>(execution_state_machine_.sequence());
  msg.data[20] = static_cast<int32_t>(primary_stop_origin_);
  msg.data[21] = static_cast<int32_t>(primary_stop_reason_);
  msg.data[22] = static_cast<int32_t>(secondary_fault_origin_);
  msg.data[23] = static_cast<int32_t>(secondary_fault_reason_);
  msg.data[24] = static_cast<int32_t>(command_interfaces_available());
  // 三个完成标志分开上报：命令完成不等于反馈稳定，反馈稳定也不等于已确认。
  msg.data[25] = static_cast<int32_t>(stop_context_.stop_feedback_settled);
  // 新鲜度为 UNKNOWN 时，即使已确认也只能是软件停止条件满足，不能宣称物理停止已验证。
  msg.data[26] = static_cast<int32_t>(stop_context_.stop_physical_stop_verified);
  msg.data[27] = static_cast<int32_t>(input_validity_.feedback_freshness);
  msg.data[28] = static_cast<int32_t>(input_validity_.feedback_freshness_source);
  msg.data[29] = static_cast<int32_t>(stop_context_.settle_reset_count);
  // 稳定时间按微秒上报，避免实时路径格式化字符串。
  msg.data[30] = static_cast<int32_t>(stop_context_.settle_elapsed * 1e6);
  msg.data[31] = static_cast<int32_t>(stop_context_.timed_out);
  msg.data[32] = static_cast<int32_t>(driver_hold_confirmed_);
  msg.data[33] = static_cast<int32_t>(execution_generation_);
  msg.data[34] = static_cast<int32_t>(
    upstream_handoff_generation_.load(std::memory_order_acquire));
  const auto state = execution_state_machine_.state();
  msg.data[35] = static_cast<int32_t>(
    state == ExecutionState::Uninitialized || state == ExecutionState::Running ||
    (state == ExecutionState::Hold && upstream_handoff_satisfied()));
  msg.data[36] = static_cast<int32_t>(lifecycle_record_.deactivation_outcome);
  msg.data[37] = static_cast<int32_t>(lifecycle_record_.stop_was_confirmed);
  msg.data[38] = static_cast<int32_t>(lifecycle_record_.latched_fault_reason);
  msg.data[39] = static_cast<int32_t>(software_control_available_);
  msg.data[40] = static_cast<int32_t>(stop_context_.stop_id);
  msg.data[41] = static_cast<int32_t>(stop_context_.elapsed_time * 1e6);
  msg.data[42] = static_cast<int32_t>(upstream_handoff_satisfied());
  // 实际输出源与本周期写入结果，用于对照停止/保持/正常命令与提交状态。
  msg.data[43] = static_cast<int32_t>(command_source_);
  msg.data[44] = static_cast<int32_t>(cycle_command_written_);
  msg.data[45] = static_cast<int32_t>(
    pending_handoff_generation_.load(std::memory_order_acquire));
  execution_state_publisher_->unlockAndPublish();
}

controller_interface::return_type AdmittanceController::update_and_write_commands(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  // Realtime constraints are required in this function
  if (!admittance_)
  {
    return controller_interface::return_type::ERROR;
  }

  // 本周期流水线：
  //   读取输入与请求 → 参数/周期/基础条件快照 → 处理停止/恢复/启动事件
  //   → 按执行状态生成唯一候选 → 统一候选历史与最终检查 → 写入
  //   → 提交运动状态/命令历史 → 停止完成监测、诊断与发布。
  //
  // 返回值语义：OK 表示本周期控制更新正常完成（命令写入成功、保持/停止输出成功，
  // 或 Uninitialized 本周期无需输出）；不表示任务成功，也不表示没有故障锁存。
  // ERROR 只用于 Fault 或无法继续履行控制职责的不可恢复执行失败。

  // 1) 读取输入并记录有效性：失败周期也记录，回退值不能作为有效依据。
  cycle_fault_reason_ = StopReason::None;
  cycle_fault_detail_ = FaultDetail{};
  command_source_ = CommandSource::None;
  cycle_candidate_valid_ = false;
  cycle_candidate_accepted_ = false;
  cycle_candidate_cycle_ = 0;
  cycle_candidate_reject_reason_ = StopReason::None;
  cycle_candidate_reject_detail_ = FaultDetail{};
  cycle_output_fault_reason_ = StopReason::None;
  cycle_output_fault_detail_ = FaultDetail{};
  cycle_command_written_ = false;

  // 候选命令缓冲先置为 NaN：失败周期不得把上一周期候选显示成本周期结果。
  for (size_t i = 0; i < num_joints_; ++i)
  {
    reference_admittance_.positions[i] = std::numeric_limits<double>::quiet_NaN();
    reference_admittance_.velocities[i] = std::numeric_limits<double>::quiet_NaN();
    reference_admittance_.accelerations[i] = std::numeric_limits<double>::quiet_NaN();
  }

  read_state_from_hardware(joint_state_, ft_values_);

  // 记录外部基座变换的检查结果（方向 + 超时）；不启用外部变换时 checked=false，表示不适用。
  input_validity_.base_transform_checked = use_external_world_transform_;
  input_validity_.base_transform_valid = false;

  StopReason check_status = StopReason::None;
  FaultDetail check_detail;

  // 2a) 外部世界变换缺失/过期/方向错误：记录统一故障，不提前返回。
  if (use_external_world_transform_)
  {
    auto msg_ptr = base_transform_buffer_.readFromRT();
    if (msg_ptr == nullptr || !(*msg_ptr))
    {
      check_status = StopReason::InvalidInput;
      check_detail = FaultDetail{check_status};
      if (!base_transform_error_logged_)
      {
        RCLCPP_ERROR(
          get_node()->get_logger(),
          "未收到外部基座变换（%s），导纳控制器拒绝本周期正常命令（不等于机械臂停止）",
          base_transform_topic_.c_str());
        base_transform_error_logged_ = true;
      }
    }
    else
    {
      const auto & msg = **msg_ptr;
      if (
        msg.header.frame_id != admittance_->parameters().fixed_world_frame.frame.id ||
        msg.child_frame_id != admittance_->parameters().kinematics.base)
      {
        check_status = StopReason::InvalidInput;
        check_detail = FaultDetail{check_status};
        if (!base_transform_error_logged_)
        {
          RCLCPP_ERROR(
            get_node()->get_logger(),
            "基座变换方向错误：期望 %s ← %s，收到 %s ← %s",
            admittance_->parameters().fixed_world_frame.frame.id.c_str(),
            admittance_->parameters().kinematics.base.c_str(), msg.header.frame_id.c_str(),
            msg.child_frame_id.c_str());
          base_transform_error_logged_ = true;
        }
      }
      else if (base_transform_timeout_s_ > 0.0)
      {
        const double age = (time - rclcpp::Time(msg.header.stamp)).seconds();
        if (age > base_transform_timeout_s_)
        {
          check_status = StopReason::InvalidInput;
          check_detail =
            FaultDetail{check_status, -1, -1, age, base_transform_timeout_s_};
          if (!base_transform_error_logged_)
          {
            RCLCPP_ERROR(
              get_node()->get_logger(),
              "外部基座变换已过期 %.3fs（阈值 %.3fs），拒绝本周期正常命令"
              "（不等于机械臂停止）",
              age, base_transform_timeout_s_);
            base_transform_error_logged_ = true;
          }
        }
      }

      if (check_status == StopReason::None)
      {
        base_transform_error_logged_ = false;
        input_validity_.base_transform_valid = true;
        admittance_->set_external_world_transform(tf2::transformToEigen(msg));
      }
    }
  }

  // 参考输入始终读取，供异常策略的保持命令使用。
  read_state_reference_interfaces(reference_);
  // 参数刷新从候选准备中解耦：每周期只在这里刷新一次，正常/停止/恢复共用同一快照。
  if (admittance_->parameters().enable_parameter_update_without_reactivation)
  {
    admittance_->apply_parameters_update();
  }

  // 统一快照在状态分支之前生成：参数已刷新，dt 与停止边界只在此处计算一次。
  refresh_cycle_snapshot(period.seconds());
  const double dt = cycle_snapshot_.dt;

  // 输入阶段的基座变换故障只在 Running -> 停止时使用；停止/保持本身不依赖该变换。
  const StopReason input_fault_reason = check_status;
  const FaultDetail input_fault_detail = check_detail;

  handle_pending_execution_requests(dt);

  bool selected_command = false;
  CommandHistory * selected_history = nullptr;
  ExecutionState state = execution_state_machine_.state();

  // 周期检查不依赖 prepare_candidate()：Stopping/Hold 同样必须先通过实际 dt。
  // 无效周期不允许用默认值继续，直接记录来源并升级 Fault。
  if (!cycle_snapshot_.period_valid && state != ExecutionState::Fault)
  {
    cycle_fault_reason_ = cycle_snapshot_.period_detail.reason;
    cycle_fault_detail_ = cycle_snapshot_.period_detail;
    request_stop(
      StopOrigin::PeriodInvalid, cycle_snapshot_.period_detail.reason,
      cycle_snapshot_.period_detail, dt);
    state = execution_state_machine_.state();
  }

  // Uninitialized: 只有确认静止后才建立基准并进入 Hold；不跟踪参考、不写命令。
  if (state == ExecutionState::Uninitialized)
  {
    if (establish_baseline_if_possible())
    {
      dispatch_execution_event(ExecutionEvent::BaselineEstablished);
      state = execution_state_machine_.state();
    }
  }

  if (state == ExecutionState::Running)
  {
    StopReason check_status_normal = StopReason::None;
    FaultDetail check_detail_normal;

    if (input_fault_reason != StopReason::None)
    {
      cycle_fault_reason_ = input_fault_reason;
      cycle_fault_detail_ = input_fault_detail;
      const StopOrigin origin = classify_stop_origin(
        input_fault_reason, input_fault_detail, /*input_stage=*/true);
      request_stop(origin, input_fault_reason, input_fault_detail, dt);
      state = execution_state_machine_.state();
    }
    else
    {
      check_status_normal = check_normal_inputs(check_detail_normal);
      if (check_status_normal != StopReason::None)
      {
        cycle_fault_reason_ = check_status_normal;
        cycle_fault_detail_ = check_detail_normal;
        const StopOrigin origin = classify_stop_origin(check_status_normal, check_detail_normal);
        request_stop(origin, check_status_normal, check_detail_normal, dt);
        state = execution_state_machine_.state();
      }
      else
      {
        // 3) 准备候选；失败候选立即丢弃，正式积分保持不变。
        check_status_normal = admittance_->prepare_candidate(
          joint_state_, ft_values_, reference_, period, reference_admittance_);
        check_detail_normal = admittance_->last_fault_detail();
        if (check_status_normal == StopReason::None)
        {
          cycle_candidate_valid_ = admittance_->candidate_valid();
          cycle_candidate_cycle_ = admittance_->candidate_cycle();
        }
        else
        {
          admittance_->discard_candidate();
        }

        if (check_status_normal != StopReason::None)
        {
          cycle_candidate_reject_reason_ = check_status_normal;
          cycle_candidate_reject_detail_ = check_detail_normal;
          cycle_fault_reason_ = check_status_normal;
          cycle_fault_detail_ = check_detail_normal;
          const StopOrigin origin = classify_stop_origin(check_status_normal, check_detail_normal);
          request_stop(origin, check_status_normal, check_detail_normal, dt);
          state = execution_state_machine_.state();
        }
        else
        {
          // 4) 统一候选历史与最终命令检查。
          const CommandHistory & candidate_history = candidate_command_history_;
          const FaultDetail candidate_detail = evaluate_candidate_command(
            mutable_view(reference_admittance_), candidate_command_history_, dt, true, false);
          FaultDetail brake_detail;
          const bool brake_feasible =
            candidate_detail.reason != StopReason::None ||
            check_brake_feasibility(
              candidate_history.position, candidate_history.velocity, dt, brake_detail);
          if (
            candidate_detail.reason == StopReason::None && admittance_->candidate_ready() &&
            brake_feasible)
          {
            command_source_ = CommandSource::Admittance;
            for (size_t i = 0; i < num_joints_; ++i)
            {
              command_to_write_.positions[i] = reference_admittance_.positions[i];
              command_to_write_.velocities[i] = reference_admittance_.velocities[i];
              command_to_write_.accelerations[i] = reference_admittance_.accelerations[i];
            }
            selected_history = &candidate_command_history_;
            selected_command = true;
          }
          else
          {
            admittance_->discard_candidate();
            if (!brake_feasible)
            {
              // 从该候选继续停止已不可行：丢弃候选，从最后已写命令尝试停止。
              check_status_normal = StopReason::BrakeInfeasible;
              check_detail_normal = brake_detail;
            }
            else if (candidate_detail.reason == StopReason::None)
            {
              check_status_normal = StopReason::InvalidInput;
              check_detail_normal = FaultDetail{check_status_normal};
              check_detail_normal.status = CheckStatus::InputError;
            }
            else
            {
              check_status_normal = candidate_detail.reason;
              check_detail_normal = candidate_detail;
            }
            cycle_candidate_reject_reason_ = check_status_normal;
            cycle_candidate_reject_detail_ = check_detail_normal;
            cycle_fault_reason_ = check_status_normal;
            cycle_fault_detail_ = check_detail_normal;
            const StopOrigin origin =
              classify_stop_origin(check_status_normal, check_detail_normal);
            request_stop(origin, check_status_normal, check_detail_normal, dt);
            state = execution_state_machine_.state();
          }
        }
      }
    }
  }

  // 5) 状态分支：Stopping 只输出停止候选；Hold 只输出保持目标；Fault 不输出。
  // Stopping 不调用正常导纳候选，也不提交导纳积分；有效力仍只被读取用于诊断，
  // 不推进滤波记忆，无效测量更不会进入滤波。持续受力或撤力都不会取消停止。
  if (state == ExecutionState::Stopping)
  {
    // 停止过程中每周期复检前提：周期/反馈/历史/命令接口任一失效都升级为 Fault，
    // 不能继续输出“看起来在停止”的命令。
    FaultDetail runtime_detail;
    StopOrigin runtime_origin = StopOrigin::None;
    FaultDetail stop_detail;
    // 超时监测属于 StopContext，与候选是否提交无关，必须每周期累计。
    stop_context_.elapsed_time += dt;
    if (stop_context_.elapsed_time > stop_context_.timeout)
    {
      // 整个停止过程超时；不再输出停止命令，交由驱动/外层处理。
      stop_context_.timed_out = true;
      stop_detail = FaultDetail{StopReason::StopConfirmationTimeout};
      stop_detail.status = CheckStatus::NotReady;
      stop_detail.value = stop_context_.elapsed_time;
      stop_detail.limit = stop_context_.timeout;
      cycle_output_fault_reason_ = stop_detail.reason;
      cycle_output_fault_detail_ = stop_detail;
      request_stop(StopOrigin::StopTimeout, stop_detail.reason, stop_detail, dt);
      state = execution_state_machine_.state();
    }
    else if (!stop_runtime_conditions_valid(dt, runtime_origin, runtime_detail))
    {
      cycle_output_fault_reason_ = runtime_detail.reason;
      cycle_output_fault_detail_ = runtime_detail;
      request_stop(runtime_origin, runtime_detail.reason, runtime_detail, dt);
      state = execution_state_machine_.state();
    }
    else
    {
      const StopCandidateResult candidate_result =
        prepare_stop_candidate(dt, &selected_history, stop_detail);
      if (candidate_result != StopCandidateResult::CandidateReady)
      {
        cycle_output_fault_reason_ =
          stop_detail.reason != StopReason::None ? stop_detail.reason
                                                  : StopReason::StopNotAvailable;
        cycle_output_fault_detail_ = stop_detail;
        const StopOrigin origin =
          candidate_result == StopCandidateResult::InvalidPeriod
            ? StopOrigin::PeriodInvalid
            : StopOrigin::StopInfeasible;
        request_stop(origin, cycle_output_fault_reason_, stop_detail, dt);
        state = execution_state_machine_.state();
      }
      else if (!check_stop_following_error(stop_detail))
      {
        cycle_output_fault_reason_ = stop_detail.reason;
        cycle_output_fault_detail_ = stop_detail;
        request_stop(StopOrigin::StopInfeasible, stop_detail.reason, stop_detail, dt);
        state = execution_state_machine_.state();
      }
      else
      {
        command_source_ = CommandSource::ControlledStop;
        selected_command = true;
      }
    }
  }
  else if (state == ExecutionState::Hold)
  {
    FaultDetail hold_detail;
    if (!prepare_hold_candidate(dt, &selected_history, hold_detail))
    {
      cycle_output_fault_reason_ = hold_detail.reason;
      cycle_output_fault_detail_ = hold_detail;
      cycle_fault_reason_ = hold_detail.reason;
      cycle_fault_detail_ = hold_detail;
      request_stop(StopOrigin::StopInfeasible, hold_detail.reason, hold_detail, dt);
      state = execution_state_machine_.state();
    }
    else
    {
      command_source_ = CommandSource::Hold;
      selected_command = true;
    }
  }
  else if (state == ExecutionState::Fault)
  {
    command_source_ = CommandSource::None;
    driver_fault_handoff_ = true;
    invalidate_command_history();
  }
  else if (state == ExecutionState::Uninitialized)
  {
    command_source_ = CommandSource::None;
    invalidate_command_history();
  }

  // 所有失败路径都带结果分类。
  if (cycle_fault_reason_ != StopReason::None && cycle_fault_detail_.status == CheckStatus::Pass)
  {
    cycle_fault_detail_.status = check_status_for_reason(cycle_fault_reason_);
  }

  cycle_candidate_accepted_ = false;
  cycle_parameter_version_ = admittance_->parameter_version();

  if (latched_fault_reason_ == StopReason::None)
  {
    if (cycle_candidate_reject_reason_ != StopReason::None)
    {
      latched_fault_reason_ = cycle_candidate_reject_reason_;
      latched_fault_detail_ = cycle_candidate_reject_detail_;
    }
    else if (cycle_fault_reason_ != StopReason::None)
    {
      latched_fault_reason_ = cycle_fault_reason_;
      latched_fault_detail_ = cycle_fault_detail_;
    }
  }

  // 6) 统一写入；7) 写入成功后才提交对应状态与命令快照。
  if (selected_command)
  {
    const WriteResult write_result = write_state_to_hardware(command_to_write_);
    if (write_result != WriteResult::Ok)
    {
      admittance_->discard_candidate();
      command_source_ = CommandSource::None;
      cycle_candidate_accepted_ = false;
      cycle_fault_reason_ = StopReason::WriteFailure;
      cycle_fault_detail_ = FaultDetail{};
      cycle_fault_detail_.reason = StopReason::WriteFailure;
      cycle_fault_detail_.status = CheckStatus::ExecutionError;
      cycle_output_fault_reason_ = StopReason::WriteFailure;
      cycle_output_fault_detail_ = cycle_fault_detail_;
      if (!no_qualified_command_logged_)
      {
        RCLCPP_ERROR(
          get_node()->get_logger(),
          "本地命令接口写入失败，本周期没有完成软件命令提交"
          "（不写接口不等于机械臂已经停止）");
        no_qualified_command_logged_ = true;
      }
      if (latched_fault_reason_ == StopReason::None)
      {
        latched_fault_reason_ = cycle_fault_reason_;
        latched_fault_detail_ = cycle_fault_detail_;
      }
      selected_command = false;
      selected_history = nullptr;
      request_stop(StopOrigin::StopWriteFailure, StopReason::WriteFailure, cycle_fault_detail_, dt);
      state = execution_state_machine_.state();
      invalidate_command_history();
    }
    else
    {
      cycle_command_written_ = true;
      no_qualified_command_logged_ = false;
      if (command_source_ == CommandSource::Admittance)
      {
        const bool committed = admittance_->commit_candidate();
        cycle_candidate_accepted_ = committed;
      }
      // 停止运动状态只有在命令成功写入后才能前进一步。
      bool stop_commit_ok = true;
      if (command_source_ == CommandSource::ControlledStop)
      {
        stop_commit_ok = commit_stop_candidate();
      }
      last_commanded_ = command_to_write_;
      if (selected_history != nullptr)
      {
        copy_command_history(*selected_history);
      }
      else
      {
        invalidate_command_history();
      }

      // 停止阶段事件只能在写入成功后推进，避免“命令生成”与“实际写入”脱节。
      if (command_source_ == CommandSource::ControlledStop && !stop_commit_ok)
      {
        cycle_fault_reason_ = StopReason::StopNotAvailable;
        cycle_fault_detail_ = FaultDetail{cycle_fault_reason_};
        cycle_fault_detail_.status = CheckStatus::NotReady;
        cycle_output_fault_reason_ = cycle_fault_reason_;
        cycle_output_fault_detail_ = cycle_fault_detail_;
        request_stop(StopOrigin::StopInfeasible, cycle_fault_reason_, cycle_fault_detail_, dt);
        state = execution_state_machine_.state();
      }
      else if (command_source_ == CommandSource::ControlledStop)
      {
        if (execution_state_machine_.phase() == StopPhase::Requested)
        {
          dispatch_execution_event(ExecutionEvent::StopCommandReady);
        }
        if (
          stop_context_.stop_command_complete &&
          execution_state_machine_.phase() == StopPhase::Generated)
        {
          dispatch_execution_event(ExecutionEvent::StopProfileComplete);
        }
        if (execution_state_machine_.phase() == StopPhase::Confirming)
        {
          FaultDetail confirm_detail;
          if (confirm_stop(dt, confirm_detail))
          {
            dispatch_execution_event(ExecutionEvent::StopConfirmed, false, false);
          }
          else if (confirm_detail.reason != StopReason::None)
          {
            cycle_output_fault_reason_ = confirm_detail.reason;
            cycle_output_fault_detail_ = confirm_detail;
            cycle_fault_reason_ = confirm_detail.reason;
            cycle_fault_detail_ = confirm_detail;
            request_stop(
              StopOrigin::StopTimeout, confirm_detail.reason, confirm_detail, dt);
          }
          state = execution_state_machine_.state();
        }
      }
    }
  }
  else
  {
    if (state == ExecutionState::Fault)
    {
      invalidate_command_history();
    }
    else if (state != ExecutionState::Hold && state != ExecutionState::Stopping)
    {
      invalidate_command_history();
    }
  }

  const bool has_selected_history =
    command_source_ != CommandSource::None && selected_history != nullptr;
  cycle_selected_history_valid_ = has_selected_history && selected_history->valid;
  cycle_selected_velocity_valid_ = has_selected_history && selected_history->velocity_valid;
  cycle_selected_acceleration_valid_ =
    has_selected_history && selected_history->acceleration_valid;
  for (size_t i = 0; i < num_joints_; ++i)
  {
    cycle_selected_velocity_[i] =
      has_selected_history ? selected_history->velocity[i] : 0.0;
    cycle_selected_acceleration_[i] =
      has_selected_history ? selected_history->acceleration[i] : 0.0;
  }

  if (cycle_candidate_reject_detail_.status == CheckStatus::ConstraintViolation)
  {
    ++consecutive_constraint_reject_count_;
    if (std::isfinite(dt) && dt > 0.0)
    {
      consecutive_constraint_reject_duration_ += dt;
    }
  }
  else
  {
    consecutive_constraint_reject_count_ = 0;
    consecutive_constraint_reject_duration_ = 0.0;
  }

  cycle_acceleration_fields_finite_ = false;
  cycle_acceleration_limit_checked_ = false;
  cycle_command_history_valid_ = has_selected_history && selected_history->valid;
  if (command_source_ != CommandSource::None)
  {
    bool fields_finite = true;
    for (size_t i = 0; i < num_joints_; ++i)
    {
      if (!std::isfinite(command_to_write_.accelerations[i]))
      {
        fields_finite = false;
        break;
      }
    }
    cycle_acceleration_fields_finite_ = fields_finite;
    bool acceleration_limit_enabled = false;
    for (const auto & limit : joint_limits_)
    {
      if (limit.acceleration_check_enabled && limit.acceleration_limited)
      {
        acceleration_limit_enabled = true;
        break;
      }
    }
    if (acceleration_limit_enabled)
    {
      const bool field_check_applicable =
        input_validity_.reference_acceleration_available ||
        command_source_ == CommandSource::ControlledStop ||
        command_source_ == CommandSource::Hold;
      const bool history_check_applicable =
        has_selected_history && selected_history->acceleration_valid;
      cycle_acceleration_limit_checked_ =
        field_check_applicable || history_check_applicable;
    }
  }

  if (joint_log_publisher_->trylock())
  {
    auto & log = joint_log_publisher_->msg_;
    log.header.stamp = time;
    for (size_t i = 0; i < num_joints_; ++i)
    {
      log.reference.positions[i] = reference_.positions[i];
      log.reference.velocities[i] = reference_.velocities[i];
      if (has_position_command_interface_)
        log.output.positions[i] = joint_command_interface_[0][i].get().get_value();
      if (has_velocity_command_interface_)
        log.output.velocities[i] = joint_command_interface_[1][i].get().get_value();
      // 不使用 read_state_from_hardware 的 NaN 回退值冒充传感器反馈。
      if (has_position_state_interface_)
        log.feedback.positions[i] = joint_state_interface_[0][i].get().get_value();
      if (has_velocity_state_interface_)
        log.feedback.velocities[i] = joint_state_interface_[1][i].get().get_value();
    }
    joint_log_publisher_->unlockAndPublish();
  }

  // 计算输入与候选命令：与 ~/joint_log 分开，避免改变已有 CSV 列的含义。
  if (joint_internal_publisher_->trylock())
  {
    auto & internal = joint_internal_publisher_->msg_;
    internal.header.stamp = time;
    for (size_t i = 0; i < num_joints_; ++i)
    {
      internal.reference.positions[i] = joint_state_.positions[i];
      internal.reference.velocities[i] = joint_state_.velocities[i];
      internal.output.positions[i] = reference_admittance_.positions[i];
      internal.output.velocities[i] = reference_admittance_.velocities[i];
      internal.output.accelerations[i] = reference_admittance_.accelerations[i];
    }
    joint_internal_publisher_->unlockAndPublish();
  }

  // 输入有效性诊断：data 分块与 layout.dim 一一对应。
  if (input_validity_publisher_->trylock())
  {
    auto & data = input_validity_publisher_->msg_.data;
    const size_t n = num_joints_;
    for (size_t i = 0; i < n; ++i)
    {
      data[i] = input_validity_.joint_position_valid[i];
      data[n + i] = input_validity_.joint_velocity_valid[i];
      data[2 * n + i] = input_validity_.joint_acceleration_valid[i];
    }
    for (size_t k = 0; k < 6; ++k)
    {
      data[3 * n + k] = input_validity_.ft_valid[k];
    }
    const size_t flags = 3 * n + 6;
    // 标量标志顺序：0 加速度接口存在；1-4 位置/速度/加速度/力是否使用回退值；
    // 5 基座变换已检查；6 基座变换有效。
    data[flags + 0] = static_cast<int32_t>(input_validity_.joint_acceleration_available);
    data[flags + 1] = static_cast<int32_t>(input_validity_.position_fallback_used);
    data[flags + 2] = static_cast<int32_t>(input_validity_.velocity_fallback_used);
    data[flags + 3] = static_cast<int32_t>(input_validity_.acceleration_fallback_used);
    data[flags + 4] = static_cast<int32_t>(input_validity_.ft_fallback_used);
    data[flags + 5] = static_cast<int32_t>(input_validity_.base_transform_checked);
    data[flags + 6] = static_cast<int32_t>(input_validity_.base_transform_valid);
    data[flags + 7] = static_cast<int32_t>(input_validity_.feedback_freshness);
    // 本周期故障/拒绝原因；None=0。注意它只表示本周期没有推进正常命令，
    // 不代表机械臂已经停止。后两项给出具体关节/六维分量，-1 表示不适用。
    data[flags + 8] = static_cast<int32_t>(cycle_fault_reason_);
    data[flags + 9] = static_cast<int32_t>(cycle_fault_detail_.joint);
    data[flags + 10] = static_cast<int32_t>(cycle_fault_detail_.component);
    // 候选诊断与命令来源：失败周期可据此区分“有候选但被拒绝”和“没有候选”。
    data[flags + 11] = static_cast<int32_t>(cycle_candidate_valid_);
    data[flags + 12] = static_cast<int32_t>(cycle_candidate_accepted_);
    data[flags + 13] = static_cast<int32_t>(cycle_candidate_cycle_);
    data[flags + 14] = static_cast<int32_t>(command_source_);
    data[flags + 15] = static_cast<int32_t>(latched_fault_reason_);
    data[flags + 16] = static_cast<int32_t>(latched_fault_detail_.joint);
    data[flags + 17] = static_cast<int32_t>(latched_fault_detail_.component);
    // 加速度字段有限性与“参考加速度可信/加速度上限已检查”分开记录。
    data[flags + 18] = static_cast<int32_t>(cycle_acceleration_fields_finite_);
    data[flags + 19] = static_cast<int32_t>(input_validity_.reference_acceleration_available);
    data[flags + 20] = static_cast<int32_t>(cycle_acceleration_limit_checked_);
    data[flags + 21] = static_cast<int32_t>(cycle_command_history_valid_);
    // 原始候选拒绝原因与回退输出自身失败原因分开记录；command_written 明确本周期是否写入。
    data[flags + 22] = static_cast<int32_t>(cycle_candidate_reject_reason_);
    data[flags + 23] = static_cast<int32_t>(cycle_candidate_reject_detail_.joint);
    data[flags + 24] = static_cast<int32_t>(cycle_candidate_reject_detail_.component);
    data[flags + 25] = static_cast<int32_t>(cycle_output_fault_reason_);
    data[flags + 26] = static_cast<int32_t>(cycle_output_fault_detail_.joint);
    data[flags + 27] = static_cast<int32_t>(cycle_output_fault_detail_.component);
    data[flags + 28] = static_cast<int32_t>(cycle_command_written_);
    data[flags + 29] = static_cast<int32_t>(cycle_fault_detail_.status);
    data[flags + 30] = static_cast<int32_t>(cycle_fault_detail_.constraint);
    data[flags + 31] = static_cast<int32_t>(cycle_candidate_reject_detail_.status);
    data[flags + 32] = static_cast<int32_t>(cycle_candidate_reject_detail_.constraint);
    data[flags + 33] = static_cast<int32_t>(cycle_output_fault_detail_.status);
    data[flags + 34] = static_cast<int32_t>(cycle_output_fault_detail_.constraint);
    data[flags + 35] = static_cast<int32_t>(cycle_parameter_version_);
    data[flags + 36] = static_cast<int32_t>(admittance_->integration_commit_cycle());
    data[flags + 37] = static_cast<int32_t>(admittance_->filter_success_cycle());
    data[flags + 38] = static_cast<int32_t>(consecutive_constraint_reject_count_);
    data[flags + 39] = static_cast<int32_t>(cycle_selected_history_valid_);
    data[flags + 40] = static_cast<int32_t>(cycle_selected_velocity_valid_);
    data[flags + 41] = static_cast<int32_t>(cycle_selected_acceleration_valid_);
    input_validity_publisher_->unlockAndPublish();

    if (check_result_publisher_->trylock())
    {
      auto & check_data = check_result_publisher_->msg_.data;
      check_data[0] = cycle_fault_detail_.value;
      check_data[1] = cycle_fault_detail_.allowed_lower;
      check_data[2] = cycle_fault_detail_.allowed_upper;
      check_data[3] = cycle_candidate_reject_detail_.value;
      check_data[4] = cycle_candidate_reject_detail_.allowed_lower;
      check_data[5] = cycle_candidate_reject_detail_.allowed_upper;
      check_data[6] = cycle_output_fault_detail_.value;
      check_data[7] = cycle_output_fault_detail_.allowed_lower;
      check_data[8] = cycle_output_fault_detail_.allowed_upper;
      check_data[9] = consecutive_constraint_reject_duration_;
      check_data[10] = static_cast<double>(cycle_parameter_version_);
      check_data[11] = static_cast<double>(admittance_->integration_commit_cycle());
      check_data[12] = static_cast<double>(admittance_->filter_success_cycle());
      check_data[13] = static_cast<double>(cycle_candidate_cycle_);
      const size_t check_flags = 14;
      const size_t raw_position_offset = check_flags + 2 * num_joints_;
      const size_t raw_velocity_offset = raw_position_offset + num_joints_;
      const size_t brake_offset = raw_velocity_offset + num_joints_;
      for (size_t i = 0; i < num_joints_; ++i)
      {
        check_data[check_flags + i] = cycle_selected_velocity_[i];
        check_data[check_flags + num_joints_ + i] = cycle_selected_acceleration_[i];
        check_data[raw_position_offset + i] = raw_reference_.positions[i];
        check_data[raw_velocity_offset + i] = raw_reference_.velocities[i];
      }
      check_data[brake_offset] = cycle_fault_detail_.required_space;
      check_data[brake_offset + 1] = cycle_fault_detail_.remaining_space;
      check_result_publisher_->unlockAndPublish();
    }
  }

  publish_execution_state(time);

  // Publish controller state。发布线程忙时跳过本次诊断，不能在实时线程阻塞等待。
  cycle_status_published_ = false;
  if (state_publisher_->trylock())
  {
    cycle_status_published_ = true;
    state_publisher_->msg_ = admittance_->get_controller_state();
    state_publisher_->msg_.joint_state.header.stamp = time;
    state_publisher_->unlockAndPublish();
  }

  // 滤波前六维力，base 系，与 ~/status 使用同一时间戳，方便按 stamp 配对。
  if (wrench_base_raw_publisher_->trylock())
  {
    const auto & raw = admittance_->get_wrench_base_raw();
    auto & msg = wrench_base_raw_publisher_->msg_;
    msg.header.stamp = time;
    msg.wrench.force.x = raw[0];
    msg.wrench.force.y = raw[1];
    msg.wrench.force.z = raw[2];
    msg.wrench.torque.x = raw[3];
    msg.wrench.torque.y = raw[4];
    msg.wrench.torque.z = raw[5];
    wrench_base_raw_publisher_->unlockAndPublish();
  }

  // OK：正常/停止/保持输出完成，或无命令可写的初始状态；ERROR：Fault 或不可恢复失败。
  return execution_state_machine_.state() == ExecutionState::Fault
           ? controller_interface::return_type::ERROR
           : controller_interface::return_type::OK;
}

controller_interface::CallbackReturn AdmittanceController::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!admittance_)
  {
    return controller_interface::CallbackReturn::ERROR;
  }

  // 停用不在回调内等待停止，也不执行减速循环或休眠：正常流程必须先请求停止并等待确认。
  // 直接停用只记录结果；释放接口后控制器不再具备软件控制能力。
  const auto deactivation_state = execution_state_machine_.state();
  const bool stopped =
    deactivation_state == ExecutionState::Hold &&
    (stop_context_.stop_confirmed || stop_context_.stop_id == 0);
  archive_lifecycle_record(
    deactivation_state,
    stopped ? DeactivationOutcome::StoppedConfirmed : DeactivationOutcome::StopUnconfirmed);
  if (!stopped && deactivation_state != ExecutionState::Uninitialized)
  {
    RCLCPP_WARN(
      get_node()->get_logger(),
      "停用时停止未确认（state=%d, stop_confirmed=%d）：释放接口后不再声称软件可控制机械臂，"
      "驱动必须自行完成安全停止",
      static_cast<int>(deactivation_state), static_cast<int>(stop_context_.stop_confirmed));
  }
  software_control_available_ = false;

  // release force torque sensor interface
  force_torque_sensor_->release_interfaces();

  // reset to prevent stale references
  for (size_t i = 0; i < num_joints_; i++)
  {
    for (const auto & interface : admittance_->parameters().chainable_command_interfaces)
    {
      if (interface == hardware_interface::HW_IF_POSITION)
        position_reference_[i].get() = std::numeric_limits<double>::quiet_NaN();
      else if (interface == hardware_interface::HW_IF_VELOCITY)
        velocity_reference_[i].get() = std::numeric_limits<double>::quiet_NaN();
      else if (interface == hardware_interface::HW_IF_ACCELERATION)
        acceleration_reference_[i].get() = std::numeric_limits<double>::quiet_NaN();
    }
  }

  for (size_t index = 0; index < allowed_interface_types_.size(); ++index)
  {
    joint_command_interface_[index].clear();
    joint_state_interface_[index].clear();
  }
  release_interfaces();
  admittance_->reset(num_joints_);

  // 停用后命令基准失效，重新激活时必须重新取得。
  command_initialized_ = false;
  invalidate_command_history();
  reference_position_initialized_ = false;
  reference_velocity_initialized_ = false;
  execution_state_machine_.reset();
  clear_stop_cause_records();
  reset_stop_runtime();
  published_execution_state_.store(static_cast<int32_t>(ExecutionState::Uninitialized));
  pending_execution_requests_.store(0);
  clear_fault_latch();
  applied_reference_message_.reset();
  joint_command_msg_.reset();
  recovery_required_ = false;
  pending_handoff_generation_.store(0, std::memory_order_release);

  return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn AdmittanceController::on_cleanup(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  const auto cleanup_state = execution_state_machine_.state();
  if (cleanup_state != ExecutionState::Uninitialized || latched_fault_reason_ != StopReason::None)
  {
    archive_lifecycle_record(cleanup_state, DeactivationOutcome::StopUnconfirmed);
  }
  software_control_available_ = false;
  // 清理后不再持有有效命令基准；候选与正式状态一并复位。
  command_initialized_ = false;
  invalidate_command_history();
  reference_position_initialized_ = false;
  reference_velocity_initialized_ = false;
  execution_state_machine_.reset();
  clear_stop_cause_records();
  reset_stop_runtime();
  published_execution_state_.store(static_cast<int32_t>(ExecutionState::Uninitialized));
  pending_execution_requests_.store(0);
  recovery_required_ = false;
  pending_handoff_generation_.store(0, std::memory_order_release);
  if (admittance_)
  {
    admittance_->reset(num_joints_);
  }
  clear_fault_latch();
  // 清理外部变换订阅与上游协调定时器，避免重新配置后残留旧数据。
  upstream_cancel_timer_.reset();
  upstream_cancel_publisher_.reset();
  base_transform_subscriber_.reset();
  base_transform_buffer_.writeFromNonRT(
    std::shared_ptr<geometry_msgs::msg::TransformStamped>{});
  base_transform_error_logged_ = false;
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn AdmittanceController::on_error(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!admittance_)
  {
    return controller_interface::CallbackReturn::ERROR;
  }
  archive_lifecycle_record(
    execution_state_machine_.state(), DeactivationOutcome::StopUnconfirmed);
  software_control_available_ = false;
  admittance_->reset(num_joints_);
  // 进入错误处理即视为没有有效命令基准。
  command_initialized_ = false;
  invalidate_command_history();
  reference_position_initialized_ = false;
  reference_velocity_initialized_ = false;
  execution_state_machine_.reset();
  clear_stop_cause_records();
  reset_stop_runtime();
  published_execution_state_.store(static_cast<int32_t>(ExecutionState::Uninitialized));
  pending_execution_requests_.store(0);
  recovery_required_ = false;
  pending_handoff_generation_.store(0, std::memory_order_release);
  clear_fault_latch();
  return controller_interface::CallbackReturn::SUCCESS;
}

void AdmittanceController::read_state_from_hardware(
  trajectory_msgs::msg::JointTrajectoryPoint & state_current,
  geometry_msgs::msg::Wrench & ft_values)
{
  const size_t pos_ind = 0;
  const size_t vel_ind = pos_ind + has_velocity_state_interface_;
  const size_t acc_ind = vel_ind + has_acceleration_state_interface_;

  // 1) 读取原始接口值并保存快照。快照只写这里，之后的回退/置零不会覆盖它；
  //    未配置的接口不写，对应快照保持配置阶段的零值。
  for (size_t joint_ind = 0; joint_ind < num_joints_; ++joint_ind)
  {
    if (has_position_state_interface_)
    {
      raw_joint_state_.positions[joint_ind] =
        state_interfaces_[pos_ind * num_joints_ + joint_ind].get_value();
    }
    if (has_velocity_state_interface_)
    {
      raw_joint_state_.velocities[joint_ind] =
        state_interfaces_[vel_ind * num_joints_ + joint_ind].get_value();
    }
    if (has_acceleration_state_interface_)
    {
      raw_joint_state_.accelerations[joint_ind] =
        state_interfaces_[acc_ind * num_joints_ + joint_ind].get_value();
    }
  }
  force_torque_sensor_->get_values_as_message(raw_ft_values_);

  // 2) 记录有效性：以有限性为准，NaN 和 Inf 都标记为无效。这里只记录，不改数据。
  input_validity_.joint_acceleration_available = has_acceleration_state_interface_;
  for (size_t joint_ind = 0; joint_ind < num_joints_; ++joint_ind)
  {
    input_validity_.joint_position_valid[joint_ind] = static_cast<uint8_t>(
      has_position_state_interface_ && std::isfinite(raw_joint_state_.positions[joint_ind]));
    input_validity_.joint_velocity_valid[joint_ind] = static_cast<uint8_t>(
      has_velocity_state_interface_ && std::isfinite(raw_joint_state_.velocities[joint_ind]));
    input_validity_.joint_acceleration_valid[joint_ind] = static_cast<uint8_t>(
      has_acceleration_state_interface_ &&
      std::isfinite(raw_joint_state_.accelerations[joint_ind]));
  }
  input_validity_.ft_valid = {
    static_cast<uint8_t>(std::isfinite(raw_ft_values_.force.x)),
    static_cast<uint8_t>(std::isfinite(raw_ft_values_.force.y)),
    static_cast<uint8_t>(std::isfinite(raw_ft_values_.force.z)),
    static_cast<uint8_t>(std::isfinite(raw_ft_values_.torque.x)),
    static_cast<uint8_t>(std::isfinite(raw_ft_values_.torque.y)),
    static_cast<uint8_t>(std::isfinite(raw_ft_values_.torque.z))};

  // 3) 生成兼容现有逻辑的计算输入。注意：这是沿用的旧回退行为，仅由 NaN 触发且整组替换；
  //    Inf 仍会进入后续计算（只是上面已标记为无效）。新增的有效性记录不代表已经完成异常处理。
  bool nan_position = false;
  bool nan_velocity = false;
  bool nan_acceleration = false;
  for (size_t joint_ind = 0; joint_ind < num_joints_; ++joint_ind)
  {
    if (has_position_state_interface_)
    {
      state_current.positions[joint_ind] = raw_joint_state_.positions[joint_ind];
      nan_position |= std::isnan(state_current.positions[joint_ind]);
    }
    if (has_velocity_state_interface_)
    {
      state_current.velocities[joint_ind] = raw_joint_state_.velocities[joint_ind];
      nan_velocity |= std::isnan(state_current.velocities[joint_ind]);
    }
    if (has_acceleration_state_interface_)
    {
      state_current.accelerations[joint_ind] = raw_joint_state_.accelerations[joint_ind];
      nan_acceleration |= std::isnan(state_current.accelerations[joint_ind]);
    }
  }

  input_validity_.position_fallback_used = nan_position;
  input_validity_.velocity_fallback_used = nan_velocity;
  input_validity_.acceleration_fallback_used = nan_acceleration;

  // 停止确认可用的反馈证据：接口存在、本周期数值有限、且没有使用回退/零填充。
  input_validity_.feedback_position_available =
    has_position_state_interface_ && !nan_position;
  input_validity_.feedback_velocity_available =
    has_velocity_state_interface_ && !nan_velocity;

  // 新鲜度只能来自集成层显式证据；没有来源的 FRESH 声明不被采信。
  input_validity_.feedback_freshness = feedback_freshness_;
  input_validity_.feedback_freshness_source = feedback_freshness_source_;
  // 只有驱动采样序号/时间戳或外部看门狗能证明反馈仍在更新；
  // “控制器本周期读了接口”只证明缓冲被读取，不能把 FRESH 视为已验证。
  const bool freshness_source_trusted =
    input_validity_.feedback_freshness_source ==
      InputValidity::FeedbackTrustSource::DriverSequence ||
    input_validity_.feedback_freshness_source ==
      InputValidity::FeedbackTrustSource::ExternalWatchdog;
  if (
    input_validity_.feedback_freshness == InputValidity::FeedbackFreshness::FRESH &&
    !freshness_source_trusted)
  {
    input_validity_.feedback_freshness = InputValidity::FeedbackFreshness::UNKNOWN;
  }

  // 未配置加速度状态接口时 accelerations 不会被赋值，保持调用方初值（启动后即为零），
  // 零不代表实测关节加速度。
  if (nan_position)
  {
    state_current.positions = last_commanded_.positions;
  }
  if (nan_velocity)
  {
    state_current.velocities = last_commanded_.velocities;
  }
  if (nan_acceleration)
  {
    state_current.accelerations = last_commanded_.accelerations;
  }

  // 力：从原始快照复制，任一分量为 NaN 时整个六维置零（旧行为保留）。
  ft_values = raw_ft_values_;
  const bool nan_ft = std::isnan(ft_values.force.x) || std::isnan(ft_values.force.y) ||
                      std::isnan(ft_values.force.z) || std::isnan(ft_values.torque.x) ||
                      std::isnan(ft_values.torque.y) || std::isnan(ft_values.torque.z);
  input_validity_.ft_fallback_used = nan_ft;
  if (nan_ft)
  {
    ft_values = geometry_msgs::msg::Wrench();
  }
}

AdmittanceController::WriteResult AdmittanceController::write_state_to_hardware(
  const trajectory_msgs::msg::JointTrajectoryPoint & state_commanded)
{
  // 只写已选定命令，不做任何限幅、替换或参考回退。
  // 写入前先确认接口数量足够，避免越界或部分接口写入后才发现问题。
  // 当前机器人配置只认领位置命令接口，因此 state_commanded 中的速度/加速度不会下发，
  // 只保留在控制器内部状态与日志中，不代表硬件收到了对应指令。
  size_t pos_ind = 0;
  size_t vel_ind =
    (has_position_command_interface_) ? pos_ind + has_velocity_command_interface_ : pos_ind;
  size_t acc_ind = vel_ind + has_acceleration_command_interface_;
  if (!command_interfaces_available())
  {
    // 具体失败原因由调用方汇总记录，避免实时循环内逐周期打印。
    return WriteResult::DetectedFailure;
  }

  for (size_t joint_ind = 0; joint_ind < num_joints_; ++joint_ind)
  {
    if (has_position_command_interface_)
    {
      command_interfaces_[pos_ind * num_joints_ + joint_ind].set_value(
        state_commanded.positions[joint_ind]);
    }
    if (has_velocity_command_interface_)
    {
      command_interfaces_[vel_ind * num_joints_ + joint_ind].set_value(
        state_commanded.velocities[joint_ind]);
    }
    if (has_acceleration_command_interface_)
    {
      command_interfaces_[acc_ind * num_joints_ + joint_ind].set_value(
        state_commanded.accelerations[joint_ind]);
    }
  }
  // Humble 的 CommandInterface::set_value() 返回 void，单次写入后的驱动失败不可检测。
  // last_commanded_ 与命令历史由调用方在写入返回后统一更新。
  return WriteResult::Ok;
}

StopReason AdmittanceController::check_normal_inputs(FaultDetail & detail) const
{
  detail = FaultDetail{};

  // UNKNOWN 只表示没有新鲜度证据，仍按软件条件执行但保留验证限制；
  // STALE 表示已经知道反馈过期，不能再作为正常运动或恢复/启动依据。
  if (input_validity_.feedback_freshness == InputValidity::FeedbackFreshness::STALE)
  {
    detail.reason = StopReason::FeedbackStale;
    return detail.reason;
  }

  // 仅用于 Running 正常导纳输出。停止/Hold 使用 stop_runtime_conditions_valid()，
  // 不检查 FT、参考或运动学相关条件。
  // 核心实际需要位置反馈；速度/加速度状态接口是可选配置，未配置不算故障。
  if (!has_position_state_interface_)
  {
    detail.reason = StopReason::InvalidInput;
    return detail.reason;
  }
  if (input_validity_.joint_position_valid.size() < num_joints_)
  {
    detail.reason = StopReason::InvalidInput;
    return detail.reason;
  }
  for (size_t i = 0; i < num_joints_; ++i)
  {
    if (input_validity_.joint_position_valid[i] == 0)
    {
      // 记录原始读数（可能是 NaN/Inf），而不是回退后的有限值。
      detail = {StopReason::InvalidInput, static_cast<int>(i), -1,
                raw_joint_state_.positions[i], 0.0};
      return detail.reason;
    }
  }
  if (input_validity_.position_fallback_used)
  {
    detail.reason = StopReason::InvalidInput;
    return detail.reason;
  }

  // 原始 FT 六维量必须有效；不能因为后续零力替换后的值有限就判定输入有效。
  const double raw_ft[6] = {
    raw_ft_values_.force.x, raw_ft_values_.force.y, raw_ft_values_.force.z,
    raw_ft_values_.torque.x, raw_ft_values_.torque.y, raw_ft_values_.torque.z};
  for (size_t component = 0; component < 6; ++component)
  {
    if (input_validity_.ft_valid[component] == 0)
    {
      detail = {StopReason::InvalidInput, -1, static_cast<int>(component),
                raw_ft[component], 0.0};
      return detail.reason;
    }
  }
  if (input_validity_.ft_fallback_used)
  {
    detail.reason = StopReason::InvalidInput;
    return detail.reason;
  }

  // 参考量：启动阶段允许 NaN 回退；初始化后的 NaN、以及任何 Inf 都是硬故障。
  if (position_reference_.size() == num_joints_)
  {
    for (size_t i = 0; i < num_joints_; ++i)
    {
      if (input_validity_.reference_position_hard_invalid[i] != 0)
      {
        detail = {StopReason::InvalidInput, static_cast<int>(i), -1,
                  raw_reference_.positions[i], 0.0};
        return detail.reason;
      }
    }
  }
  if (velocity_reference_.size() == num_joints_)
  {
    for (size_t i = 0; i < num_joints_; ++i)
    {
      if (input_validity_.reference_velocity_hard_invalid[i] != 0)
      {
        detail = {StopReason::InvalidInput, static_cast<int>(i), -1,
                  raw_reference_.velocities[i], 0.0};
        return detail.reason;
      }
    }
  }

  return StopReason::None;
}

FinalCommandCheckContext AdmittanceController::make_final_command_check_context(
  double dt, const CommandHistory * candidate_history, bool require_normal_tracking) const
{
  FinalCommandCheckContext context;
  context.num_joints = num_joints_;
  context.dt = dt;
  context.limits = &joint_limits_;
  context.last_commanded = view(last_commanded_);
  context.history = &command_history_;
  context.candidate_history = candidate_history;
  context.command_baseline_valid = command_initialized_;
  context.normal_tracking_allowed =
    command_initialized_ && execution_state_machine_.state() == ExecutionState::Running;
  context.require_normal_tracking = require_normal_tracking;
  context.reference_acceleration_available =
    acceleration_reference_.size() == num_joints_;
  context.position_step_from_array = step_limit_from_array_;
  context.legacy_max_position_step =
    admittance_->parameters().admittance.max_joint_position_step;
  context.velocity_step_from_array = velocity_step_limit_from_array_;
  context.legacy_max_velocity_step =
    admittance_->parameters().admittance.max_joint_velocity_step;
  return context;
}

FaultDetail AdmittanceController::evaluate_candidate_command(
  MutableJointCommandView command, CommandHistory & candidate_history,
  double dt, bool require_normal_tracking, bool acceleration_trustworthy) const
{
  compute_candidate_command_history(command, command_history_, dt, candidate_history);
  auto context = make_final_command_check_context(dt, &candidate_history, require_normal_tracking);
  context.command_acceleration_trustworthy = acceleration_trustworthy;
  return check_final_command(view(command), context);
}

void AdmittanceController::ensure_command_history_storage(CommandHistory & history) const
{
  admittance_controller::ensure_command_history_storage(history, num_joints_);
}

void AdmittanceController::compute_candidate_command_history(
  MutableJointCommandView command, const CommandHistory & history,
  double dt, CommandHistory & candidate) const
{
  admittance_controller::compute_candidate_command_history(
    command, history, joint_limits_, num_joints_, dt, candidate);
}

void AdmittanceController::establish_command_history_baseline()
{
  admittance_controller::establish_command_history_baseline(
    command_history_, last_commanded_.positions, num_joints_, command_initialized_);

  // 只在确认静止时建立零速度基准。有速度状态接口时要求反馈有限且接近零；
  // 没有速度接口的位置链无法测量接管速度，这里按静止激活处理并记录该假设。
  bool stationary = command_initialized_;
  constexpr double kActivationStationaryVelocity = 1e-3;
  if (has_velocity_state_interface_)
  {
    stationary = stationary && !input_validity_.velocity_fallback_used;
    for (size_t i = 0; i < num_joints_; ++i)
    {
      if (
        input_validity_.joint_velocity_valid[i] == 0 ||
        !std::isfinite(joint_state_.velocities[i]) ||
        std::abs(joint_state_.velocities[i]) > kActivationStationaryVelocity)
      {
        stationary = false;
        break;
      }
    }
  }
  command_history_.valid = stationary;
  command_history_.velocity_valid = stationary;
  command_history_.acceleration_valid = stationary;
  if (!has_velocity_state_interface_ && !baseline_warning_logged_)
  {
    RCLCPP_WARN(
      get_node()->get_logger(),
      "未配置速度状态接口，按静止激活建立零速度命令基准；运动中接管的基准另行设计");
    baseline_warning_logged_ = true;
  }
  if (!stationary && !baseline_warning_logged_)
  {
    RCLCPP_WARN(
      get_node()->get_logger(),
      "激活时无法确认静止，命令历史标记为无效；正常运动命令需重新建立执行基准");
    baseline_warning_logged_ = true;
    std::fill(
      command_history_.velocity.begin(), command_history_.velocity.end(),
      std::numeric_limits<double>::quiet_NaN());
    std::fill(
      command_history_.acceleration.begin(), command_history_.acceleration.end(),
      std::numeric_limits<double>::quiet_NaN());
  }
}

void AdmittanceController::invalidate_command_history()
{
  admittance_controller::invalidate_command_history(command_history_);
}

void AdmittanceController::copy_command_history(const CommandHistory & source)
{
  admittance_controller::copy_command_history(command_history_, source, num_joints_);
}

FaultDetail AdmittanceController::check_final_command(
  JointCommandView command, const FinalCommandCheckContext & context) const
{
  return admittance_controller::check_final_command(command, context);
}

void AdmittanceController::clear_fault_latch()
{
  latched_fault_reason_ = StopReason::None;
  latched_fault_detail_ = FaultDetail{};
}

void AdmittanceController::set_feedback_freshness(
  InputValidity::FeedbackFreshness freshness, InputValidity::FeedbackTrustSource source)
{
  feedback_freshness_ = freshness;
  feedback_freshness_source_ = source;
  input_validity_.feedback_freshness = freshness;
  input_validity_.feedback_freshness_source = source;
  const bool source_trusted =
    source == InputValidity::FeedbackTrustSource::DriverSequence ||
    source == InputValidity::FeedbackTrustSource::ExternalWatchdog;
  if (freshness == InputValidity::FeedbackFreshness::FRESH && !source_trusted)
  {
    // 没有可证明反馈仍在更新的来源时，“新鲜”声明不能作为停止确认依据。
    input_validity_.feedback_freshness = InputValidity::FeedbackFreshness::UNKNOWN;
  }
}

void AdmittanceController::set_driver_hold_confirmed(bool confirmed)
{
  driver_hold_confirmed_ = confirmed;
}

void AdmittanceController::read_state_reference_interfaces(
  trajectory_msgs::msg::JointTrajectoryPoint & state_reference)
{
  // 位置/速度参考接口可能存在，也可能未配置。
  // 启动阶段尚未收到参考时的 NaN 允许回退到 last_reference_；一旦收到过完整有效参考，
  // 后续 NaN 与任何 Inf 都记录为硬故障，不再回退。
  const bool position_available = position_reference_.size() == num_joints_;
  const bool velocity_available = velocity_reference_.size() == num_joints_;
  const bool acceleration_available = acceleration_reference_.size() == num_joints_;
  input_validity_.reference_acceleration_available = acceleration_available;

  input_validity_.reference_position_fallback_used = false;
  input_validity_.reference_velocity_fallback_used = false;

  if (position_available)
  {
    bool all_finite = true;
    for (size_t i = 0; i < num_joints_; ++i)
    {
      const double raw = position_reference_[i];
      raw_reference_.positions[i] = raw;
      const bool finite = std::isfinite(raw);
      input_validity_.reference_position_valid[i] = static_cast<uint8_t>(finite);
      const bool startup_nan = std::isnan(raw) && !reference_position_initialized_;
      input_validity_.reference_position_hard_invalid[i] =
        static_cast<uint8_t>(!finite && !startup_nan);
      if (startup_nan)
      {
        position_reference_[i].get() = last_reference_.positions[i];
        input_validity_.reference_position_fallback_used = true;
      }
      state_reference.positions[i] = position_reference_[i];
      all_finite = all_finite && finite;
    }
    if (all_finite)
    {
      reference_position_initialized_ = true;
    }
  }

  if (velocity_available)
  {
    bool all_finite = true;
    for (size_t i = 0; i < num_joints_; ++i)
    {
      const double raw = velocity_reference_[i];
      raw_reference_.velocities[i] = raw;
      const bool finite = std::isfinite(raw);
      input_validity_.reference_velocity_valid[i] = static_cast<uint8_t>(finite);
      const bool startup_nan = std::isnan(raw) && !reference_velocity_initialized_;
      input_validity_.reference_velocity_hard_invalid[i] =
        static_cast<uint8_t>(!finite && !startup_nan);
      if (startup_nan)
      {
        velocity_reference_[i].get() = last_reference_.velocities[i];
        input_validity_.reference_velocity_fallback_used = true;
      }
      state_reference.velocities[i] = velocity_reference_[i];
      all_finite = all_finite && finite;
    }
    if (all_finite)
    {
      reference_velocity_initialized_ = true;
    }
  }

  if (acceleration_available)
  {
    // 只有接口确实存在时才读取；未配置时 accelerations 保持零值但标记为不可信。
    for (size_t i = 0; i < num_joints_; ++i)
    {
      const double raw = acceleration_reference_[i];
      raw_reference_.accelerations[i] = raw;
      input_validity_.reference_acceleration_valid[i] =
        static_cast<uint8_t>(std::isfinite(raw));
      state_reference.accelerations[i] = raw;
    }
  }

  // 只保存有限值，避免无效参考污染后续启动回退。
  if (position_available)
  {
    for (size_t i = 0; i < num_joints_; ++i)
    {
      if (std::isfinite(state_reference.positions[i]))
      {
        last_reference_.positions[i] = state_reference.positions[i];
      }
    }
  }
  if (velocity_available)
  {
    for (size_t i = 0; i < num_joints_; ++i)
    {
      if (std::isfinite(state_reference.velocities[i]))
      {
        last_reference_.velocities[i] = state_reference.velocities[i];
      }
    }
  }
}

}  // namespace admittance_controller

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  admittance_controller::AdmittanceController, controller_interface::ChainableControllerInterface)
