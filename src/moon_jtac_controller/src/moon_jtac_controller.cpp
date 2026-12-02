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

#include "moon_jtac_controller/moon_jtac_controller.hpp"

#include "moon_jtac_controller/admittance_input_ros.hpp"
#include "moon_jtac_controller/goal_management.hpp"
#include "moon_jtac_controller/result_mapping.hpp"
#include "moon_jtac_controller/ros_conversions.hpp"

#include "admittance_controller/brake_feasibility.hpp"
#include "admittance_controller/command_history_ros.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>

#include "controller_interface/helpers.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/logging.hpp"

namespace moon_jtac_controller
{
namespace
{
bool limit_array_valid(const std::vector<double> & values, size_t joint_count)
{
  return values.empty() || values.size() == joint_count;
}

/// 定长快照中的 frame 名称：截断并保证 NUL 结尾，不分配内存。
template <size_t N>
void copy_frame_name(std::array<char, N> & destination, const std::string & source)
{
  const size_t length = std::min(source.size(), N - 1);
  std::copy_n(source.begin(), length, destination.begin());
  destination[length] = '\0';
}

bool all_finite(const std::vector<double> & values)
{
  return std::all_of(
    values.begin(), values.end(), [](double value) { return std::isfinite(value); });
}

bool finite_nonnegative(double value)
{
  return std::isfinite(value) && value >= 0.0;
}

bool optional_joint_array_valid(
  const std::vector<double> & values, size_t joint_count)
{
  if (!values.empty() && values.size() != joint_count)
  {
    return false;
  }
  return std::all_of(values.begin(), values.end(), finite_nonnegative);
}

bool tolerance_parameters_valid(const Params & params, size_t joint_count)
{
  return finite_nonnegative(params.default_path_position_tolerance) &&
         finite_nonnegative(params.default_goal_position_tolerance) &&
         finite_nonnegative(params.default_goal_velocity_tolerance) &&
         finite_nonnegative(params.following_position_tolerance) &&
         finite_nonnegative(params.completion_position_tolerance) &&
         finite_nonnegative(params.completion_velocity_tolerance) &&
         optional_joint_array_valid(
           params.default_path_position_tolerance_per_joint, joint_count) &&
         optional_joint_array_valid(
           params.default_goal_position_tolerance_per_joint, joint_count) &&
         optional_joint_array_valid(
           params.default_goal_velocity_tolerance_per_joint, joint_count) &&
         optional_joint_array_valid(
           params.following_position_tolerance_per_joint, joint_count) &&
         optional_joint_array_valid(
           params.completion_position_tolerance_per_joint, joint_count) &&
         optional_joint_array_valid(
           params.completion_velocity_tolerance_per_joint, joint_count);
}

void assign_stop_generator_failure(
  admittance_controller::StopGeneratorResult result,
  admittance_controller::FaultDetail & detail)
{
  detail = admittance_controller::FaultDetail{};
  switch (result)
  {
    case admittance_controller::StopGeneratorResult::NotConfigured:
    case admittance_controller::StopGeneratorResult::HistoryUnavailable:
      detail.reason = admittance_controller::StopReason::StopNotAvailable;
      detail.status = admittance_controller::CheckStatus::NotReady;
      break;
    case admittance_controller::StopGeneratorResult::TargetOutOfBounds:
      detail.reason = admittance_controller::StopReason::BrakeInfeasible;
      detail.status = admittance_controller::CheckStatus::ConstraintViolation;
      detail.constraint = admittance_controller::ConstraintType::CommandPosition;
      break;
    case admittance_controller::StopGeneratorResult::InvalidInput:
      detail.reason = admittance_controller::StopReason::NumericalFailure;
      detail.status = admittance_controller::CheckStatus::InputError;
      break;
    case admittance_controller::StopGeneratorResult::Ok:
    default:
      detail.reason = admittance_controller::StopReason::None;
      detail.status = admittance_controller::CheckStatus::Pass;
      break;
  }
}

bool timing_parameters_valid(const Params & params)
{
  // 周期边界与超时都按“0 表示不启用”处理，但数值本身必须有限且非负。
  return finite_nonnegative(params.start_position_tolerance) &&
         finite_nonnegative(params.start_velocity_tolerance) &&
         finite_nonnegative(params.goal_start_lateness_tolerance) &&
         finite_nonnegative(params.endpoint_velocity_tolerance) &&
         finite_nonnegative(params.control_period.min) &&
         finite_nonnegative(params.control_period.max) &&
         finite_nonnegative(params.goal_completion_timeout) &&
         finite_nonnegative(params.feedback_rate_hz) &&
         finite_nonnegative(params.diagnostic_rate_hz) &&
         !(params.control_period.min > 0.0 && params.control_period.max > 0.0 &&
           params.control_period.min > params.control_period.max);
}

std::string json_escape_text(const std::string & value)
{
  std::string result;
  result.reserve(value.size());
  for (const char character : value)
  {
    switch (character)
    {
      case '"':
        result += "\\\"";
        break;
      case '\\':
        result += "\\\\";
        break;
      case '\n':
        result += "\\n";
        break;
      case '\r':
        result += "\\r";
        break;
      case '\t':
        result += "\\t";
        break;
      default:
        if (static_cast<unsigned char>(character) < 0x20)
        {
          result += '?';
        }
        else
        {
          result.push_back(character);
        }
        break;
    }
  }
  return result;
}

std::string canonical_array(const std::vector<double> & values)
{
  std::ostringstream stream;
  stream << '[';
  for (size_t index = 0; index < values.size(); ++index)
  {
    if (index != 0)
    {
      stream << ',';
    }
    stream << canonical_configuration_double(values[index]);
  }
  stream << ']';
  return stream.str();
}

std::string canonical_array(const std::vector<std::string> & values)
{
  std::ostringstream stream;
  stream << '[';
  for (size_t index = 0; index < values.size(); ++index)
  {
    if (index != 0)
    {
      stream << ',';
    }
    stream << values[index];
  }
  stream << ']';
  return stream.str();
}

/// 参数值的规范化文本：类型前缀避免 1 与 "1" 或 true 混淆。
std::string canonical_parameter(const rclcpp::Parameter & parameter)
{
  using rclcpp::ParameterType;
  switch (parameter.get_type())
  {
    case ParameterType::PARAMETER_BOOL:
      return parameter.as_bool() ? "bool:true" : "bool:false";
    case ParameterType::PARAMETER_INTEGER:
      return "int:" + std::to_string(parameter.as_int());
    case ParameterType::PARAMETER_DOUBLE:
      return "double:" + canonical_configuration_double(parameter.as_double());
    case ParameterType::PARAMETER_STRING:
      return "string:" + parameter.as_string();
    case ParameterType::PARAMETER_BYTE_ARRAY:
    {
      std::ostringstream stream;
      stream << "bytes:[";
      const auto & values = parameter.as_byte_array();
      for (size_t index = 0; index < values.size(); ++index)
      {
        if (index != 0)
        {
          stream << ',';
        }
        stream << static_cast<int>(values[index]);
      }
      stream << ']';
      return stream.str();
    }
    case ParameterType::PARAMETER_BOOL_ARRAY:
    {
      std::ostringstream stream;
      stream << "bools:[";
      const auto & values = parameter.as_bool_array();
      for (size_t index = 0; index < values.size(); ++index)
      {
        if (index != 0)
        {
          stream << ',';
        }
        stream << (values[index] ? "true" : "false");
      }
      stream << ']';
      return stream.str();
    }
    case ParameterType::PARAMETER_INTEGER_ARRAY:
    {
      std::ostringstream stream;
      stream << "ints:[";
      const auto & values = parameter.as_integer_array();
      for (size_t index = 0; index < values.size(); ++index)
      {
        if (index != 0)
        {
          stream << ',';
        }
        stream << values[index];
      }
      stream << ']';
      return stream.str();
    }
    case ParameterType::PARAMETER_DOUBLE_ARRAY:
    {
      std::ostringstream stream;
      stream << "doubles:[";
      const auto & values = parameter.as_double_array();
      for (size_t index = 0; index < values.size(); ++index)
      {
        if (index != 0)
        {
          stream << ',';
        }
        stream << canonical_configuration_double(values[index]);
      }
      stream << ']';
      return stream.str();
    }
    case ParameterType::PARAMETER_STRING_ARRAY:
    {
      std::ostringstream stream;
      stream << "strings:[";
      const auto & values = parameter.as_string_array();
      for (size_t index = 0; index < values.size(); ++index)
      {
        if (index != 0)
        {
          stream << ',';
        }
        stream << values[index];
      }
      stream << ']';
      return stream.str();
    }
    case ParameterType::PARAMETER_NOT_SET:
    default:
      return "unset";
  }
}
}  // namespace

controller_interface::CallbackReturn MoonJtacController::on_init()
{
  try
  {
    // 本回调必须先于 generated ParamListener 注册：结构参数在这里直接拒绝，
    // 运动/停止参数在这里记录为延后或拒绝，ParamListener 只做数值校验。
    parameter_callback_ = get_node()->add_on_set_parameters_callback(
      std::bind(
        &MoonJtacController::on_parameter_set, this, std::placeholders::_1));
    parameter_handler_ = std::make_shared<ParamListener>(get_node());
    params_ = parameter_handler_->get_params();
    fixed_configuration_ = params_.fixed_configuration;
  }
  catch (const std::exception & exception)
  {
    RCLCPP_ERROR(get_node()->get_logger(), "参数初始化失败: %s", exception.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  try
  {
    // 锁存状态话题：参数管理脚本据此区分 applied / deferred / rejected。
    // 参数修改本身通过 set_parameters_atomically 的事务结果判断是否被接受。
    parameter_status_publisher_ = get_node()->create_publisher<std_msgs::msg::String>(
      "~/parameter_update_status", rclcpp::QoS(1).transient_local().reliable());
    // 独立诊断与标准 Action feedback 分开：包含导纳偏移、最终命令、执行状态、
    // 停止阶段和目标编号。锁存最后一条，便于晚加入的客户端读取。
    diagnostic_status_publisher_ = get_node()->create_publisher<std_msgs::msg::String>(
      "~/jtac_status", rclcpp::QoS(1).transient_local().reliable());
    // 配置身份独立于目标快照：Hold 阶段也允许客户端读取本次固定配置。
    configuration_status_publisher_ = get_node()->create_publisher<std_msgs::msg::String>(
      "~/configuration_status", rclcpp::QoS(1).transient_local().reliable());
    exit_status_publisher_ = get_node()->create_publisher<std_msgs::msg::String>(
      "~/exit_status", rclcpp::QoS(1).transient_local().reliable());
    stop_and_exit_service_ = get_node()->create_service<std_srvs::srv::Trigger>(
      "~/request_stop_and_exit",
      [this](
        const std_srvs::srv::Trigger::Request::SharedPtr request,
        std_srvs::srv::Trigger::Response::SharedPtr response) {
        handle_stop_and_exit_request(request, response);
      });
  }
  catch (const std::exception & exception)
  {
    RCLCPP_ERROR(
      get_node()->get_logger(), "参数状态话题创建失败: %s", exception.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  trace_logging_enabled_.store(params_.trace_logging_enabled);

  joint_names_ = params_.joints;
  if (joint_names_.empty())
  {
    RCLCPP_ERROR(get_node()->get_logger(), "参数 'joints' 不能为空");
    return controller_interface::CallbackReturn::ERROR;
  }
  for (const auto & joint : joint_names_)
  {
    if (joint.empty())
    {
      RCLCPP_ERROR(get_node()->get_logger(), "关节名不能为空");
      return controller_interface::CallbackReturn::ERROR;
    }
  }

  command_interface_types_ = params_.command_interfaces;
  state_interface_types_ = params_.state_interfaces;
  if (std::find(
        command_interface_types_.begin(), command_interface_types_.end(),
        hardware_interface::HW_IF_POSITION) == command_interface_types_.end())
  {
    RCLCPP_ERROR(get_node()->get_logger(), "第一版只支持 position 命令接口");
    return controller_interface::CallbackReturn::ERROR;
  }
  if (std::find(
        state_interface_types_.begin(), state_interface_types_.end(),
        hardware_interface::HW_IF_POSITION) == state_interface_types_.end())
  {
    RCLCPP_ERROR(get_node()->get_logger(), "第一版要求 position 状态接口");
    return controller_interface::CallbackReturn::ERROR;
  }

  const size_t joint_count = joint_names_.size();
  limits_.min_position = params_.position_min;
  limits_.max_position = params_.position_max;
  limits_.max_velocity = params_.max_velocity;
  limits_.max_acceleration = params_.max_acceleration;
  if (
    !limit_array_valid(limits_.min_position, joint_count) ||
    !limit_array_valid(limits_.max_position, joint_count) ||
    !limit_array_valid(limits_.max_velocity, joint_count) ||
    !limit_array_valid(limits_.max_acceleration, joint_count))
  {
    RCLCPP_ERROR(get_node()->get_logger(), "关节限值数组长度必须为空或等于关节数");
    return controller_interface::CallbackReturn::ERROR;
  }
  if (
    params_.max_trajectory_points <= 0 ||
    !std::isfinite(params_.max_trajectory_duration) ||
    params_.max_trajectory_duration <= 0.0)
  {
    RCLCPP_ERROR(get_node()->get_logger(), "轨迹点数和时长上限必须为正");
    return controller_interface::CallbackReturn::ERROR;
  }
  if (!timing_parameters_valid(params_))
  {
    RCLCPP_ERROR(get_node()->get_logger(), "起点容差、控制周期或等待超时参数非法");
    return controller_interface::CallbackReturn::ERROR;
  }
  if (!tolerance_parameters_valid(params_, joint_names_.size()))
  {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "路径/目标/跟随/收尾容差参数非法或逐关节数组长度不匹配");
    return controller_interface::CallbackReturn::ERROR;
  }
  limits_.max_points = static_cast<size_t>(params_.max_trajectory_points);
  limits_.max_duration = params_.max_trajectory_duration;
  limits_.endpoint_velocity_tolerance = params_.endpoint_velocity_tolerance;
  start_position_tolerance_ = params_.start_position_tolerance;
  start_velocity_tolerance_ = params_.start_velocity_tolerance;
  goal_start_lateness_tolerance_ = params_.goal_start_lateness_tolerance;
  control_period_min_ = params_.control_period.min;
  control_period_max_ = params_.control_period.max;
  goal_completion_timeout_ = params_.goal_completion_timeout;
  update_tolerance_defaults();
  update_command_limits();
  if (!resolve_stop_parameters() || !stop_generator_.configure(joint_names_.size()))
  {
    RCLCPP_ERROR(get_node()->get_logger(), "停止参数非法或停止生成器配置失败");
    return controller_interface::CallbackReturn::ERROR;
  }
  if (!stop_configured_)
  {
    RCLCPP_WARN(
      get_node()->get_logger(),
      "未配置 stop.stop_deceleration：不具备软件受控停止能力，"
      "取消/超限/计算失败将进入 Fault");
  }

  // 导纳可选：关闭时不声明任何 admittance_controller.* 参数，也不认领 FT 接口。
  admittance_enabled_ = params_.enable_admittance;
  {
    std::string ft_error;
    if (!resolve_ft_input_parameters(ft_error))
    {
      RCLCPP_ERROR(get_node()->get_logger(), "FT 输入/退出参数非法: %s", ft_error.c_str());
      return controller_interface::CallbackReturn::ERROR;
    }
  }
  if (admittance_enabled_)
  {
    admittance_input_ = create_admittance_input();
    if (admittance_input_ == nullptr)
    {
      RCLCPP_ERROR(get_node()->get_logger(), "导纳已启用，但导纳规则/参数创建失败");
      return controller_interface::CallbackReturn::ERROR;
    }
    const auto & ft_name = admittance_input_->ft_sensor_name();
    ft_sensor_name_ = ft_name;
    if (force_exit_enabled_ && ft_name.empty())
    {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "force_exit 需要真实 FT 输入；当前导纳实现没有 ft_sensor.name");
      return controller_interface::CallbackReturn::ERROR;
    }
    if (!ft_name.empty())
    {
      force_torque_sensor_ =
        std::make_unique<semantic_components::ForceTorqueSensor>(ft_name);
    }
    // 真实规则的工厂已拒绝空 ft_sensor.name；空名称仅用于测试注入的假实现。
    std::string robot_description;
    if (
      !ft_name.empty() &&
      (!get_node()->get_parameter("robot_description", robot_description) ||
       robot_description.empty()))
    {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "导纳已启用，但控制器节点没有可用的 'robot_description' 参数");
      return controller_interface::CallbackReturn::ERROR;
    }
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

bool MoonJtacController::resolve_ft_input_parameters(std::string & error)
{
  error.clear();
  ft_freshness_max_age_ = params_.ft_freshness_max_age;
  if (!std::isfinite(ft_freshness_max_age_) || ft_freshness_max_age_ <= 0.0)
  {
    error = "ft_freshness_max_age 必须是有限正数";
    return false;
  }

  const auto read_thresholds = [&error](
    const std::vector<double> & values, std::array<double, 3> & thresholds,
    const char * name) {
    thresholds.fill(0.0);
    if (values.empty())
    {
      return true;
    }
    if (values.size() != thresholds.size())
    {
      error = std::string(name) + " 必须为空或恰好 3 项（x,y,z）";
      return false;
    }
    for (size_t index = 0; index < values.size(); ++index)
    {
      if (!std::isfinite(values[index]) || values[index] < 0.0)
      {
        error = std::string(name) + " 每项必须是有限非负数";
        return false;
      }
      thresholds[index] = values[index];
    }
    return true;
  };
  if (
    !read_thresholds(
      params_.force_exit.max_force, force_exit_max_force_,
      "force_exit.max_force") ||
    !read_thresholds(
      params_.force_exit.max_torque, force_exit_max_torque_,
      "force_exit.max_torque"))
  {
    return false;
  }
  force_exit_enabled_ = params_.force_exit.enabled;
  if (force_exit_enabled_ && !admittance_enabled_)
  {
    error = "force_exit.enabled 需要 enable_admittance=true 和有效 FT 输入";
    return false;
  }
  if (force_exit_enabled_)
  {
    const bool any_force = std::any_of(
      force_exit_max_force_.begin(), force_exit_max_force_.end(),
      [](double value) { return value > 0.0; });
    const bool any_torque = std::any_of(
      force_exit_max_torque_.begin(), force_exit_max_torque_.end(),
      [](double value) { return value > 0.0; });
    if (!any_force && !any_torque)
    {
      error = "force_exit.enabled 但所有力/力矩阈值均为 0，不能形成退出条件";
      return false;
    }
  }
  return true;
}

bool MoonJtacController::assign_ft_interfaces(std::string & error)
{
  error.clear();
  if (force_torque_sensor_ == nullptr)
  {
    return true;
  }
  if (!force_torque_sensor_->assign_loaned_state_interfaces(state_interfaces_))
  {
    error = "无法认领导纳所需的 FT 状态接口";
    return false;
  }
  const auto find_interface = [this](
    const std::string & name) -> std::optional<
    std::reference_wrapper<hardware_interface::LoanedStateInterface>> {
    for (auto & state_interface : state_interfaces_)
    {
      if (state_interface.get_name() == name)
      {
        return std::ref(state_interface);
      }
    }
    return std::nullopt;
  };
  ft_valid_state_ = find_interface(ft_sensor_name_ + "/valid");
  ft_age_state_ = find_interface(ft_sensor_name_ + "/age");
  ft_sequence_state_ = find_interface(ft_sensor_name_ + "/sequence");
  if (!ft_valid_state_ || !ft_age_state_ || !ft_sequence_state_)
  {
    error =
      "FT 有效性接口缺失：需要 " + ft_sensor_name_ +
      "/valid、/age、/sequence；未知新鲜度不能按有效输入处理";
    return false;
  }
  RCLCPP_INFO(
    get_node()->get_logger(),
    "JTAC FT 有效性接口: %s/valid, /age (上限 %.3f s), /sequence",
    ft_sensor_name_.c_str(), ft_freshness_max_age_);
  return true;
}

bool MoonJtacController::read_ft_freshness(
  admittance_controller::FaultDetail & detail)
{
  detail = admittance_controller::FaultDetail{};
  ft_freshness_fresh_ = true;
  ft_freshness_valid_ = false;
  ft_valid_value_ = 0.0;
  ft_age_value_ = -1.0;
  ft_sequence_value_ = -1.0;
  if (!ft_valid_state_ || !ft_age_state_ || !ft_sequence_state_)
  {
    detail.reason = admittance_controller::StopReason::FtInputInvalid;
    detail.status = admittance_controller::CheckStatus::NotReady;
    detail.value = 0.0;
    detail.limit = ft_freshness_max_age_;
    return false;
  }
  ft_valid_value_ = ft_valid_state_->get().get_value();
  ft_age_value_ = ft_age_state_->get().get_value();
  ft_sequence_value_ = ft_sequence_state_->get().get_value();
  if (
    !std::isfinite(ft_valid_value_) || !std::isfinite(ft_age_value_) ||
    !std::isfinite(ft_sequence_value_))
  {
    detail.reason = admittance_controller::StopReason::FtInputInvalid;
    detail.status = admittance_controller::CheckStatus::NotReady;
    detail.value = ft_valid_value_;
    detail.limit = ft_freshness_max_age_;
    return false;
  }
  // valid 非 1 明确表示硬件已判定无效；未知年龄(-1) 也不能当作已验证有效。
  if (ft_valid_value_ < 0.5)
  {
    detail.reason = admittance_controller::StopReason::FtInputInvalid;
    detail.status = admittance_controller::CheckStatus::NotReady;
    detail.value = ft_valid_value_;
    detail.limit = 1.0;
    return false;
  }
  if (ft_age_value_ < 0.0)
  {
    detail.reason = admittance_controller::StopReason::FtInputInvalid;
    detail.status = admittance_controller::CheckStatus::NotReady;
    detail.value = ft_age_value_;
    detail.limit = ft_freshness_max_age_;
    return false;
  }
  if (ft_age_value_ > ft_freshness_max_age_)
  {
    detail.reason = admittance_controller::StopReason::FtInputInvalid;
    detail.status = admittance_controller::CheckStatus::NotReady;
    detail.value = ft_age_value_;
    detail.limit = ft_freshness_max_age_;
    return false;
  }
  if (ft_sequence_value_ < 0.0)
  {
    detail.reason = admittance_controller::StopReason::FtInputInvalid;
    detail.status = admittance_controller::CheckStatus::NotReady;
    detail.value = ft_sequence_value_;
    detail.limit = 0.0;
    return false;
  }
  ft_freshness_valid_ = true;
  return true;
}

bool MoonJtacController::check_force_exit(
  const AdmittanceWrenchSample & sample,
  admittance_controller::FaultDetail & detail) const
{
  detail = admittance_controller::FaultDetail{};
  if (!force_exit_enabled_)
  {
    return true;
  }
  // 只比较重力补偿、指数滤波后的 base 系控制输入；没有有效补偿值时不
  // 把原始读数当作控制输入，也不跳过退出条件。
  if (!sample.compensated_valid)
  {
    detail.reason = admittance_controller::StopReason::FtInputInvalid;
    detail.status = admittance_controller::CheckStatus::NotReady;
    detail.value = 0.0;
    detail.limit = 0.0;
    return false;
  }
  for (size_t axis = 0; axis < 3; ++axis)
  {
    const double limit = force_exit_max_force_[axis];
    const double value = std::abs(sample.compensated[axis]);
    if (limit > 0.0 && value > limit)
    {
      detail.reason = admittance_controller::StopReason::ForceLimit;
      detail.status = admittance_controller::CheckStatus::ConstraintViolation;
      detail.component = static_cast<int>(axis);
      detail.value = value;
      detail.limit = limit;
      return false;
    }
  }
  for (size_t axis = 0; axis < 3; ++axis)
  {
    const double limit = force_exit_max_torque_[axis];
    const double value = std::abs(sample.compensated[3 + axis]);
    if (limit > 0.0 && value > limit)
    {
      detail.reason = admittance_controller::StopReason::ForceLimit;
      detail.status = admittance_controller::CheckStatus::ConstraintViolation;
      detail.component = static_cast<int>(3 + axis);
      detail.value = value;
      detail.limit = limit;
      return false;
    }
  }
  return true;
}

std::unique_ptr<AdmittanceInput> MoonJtacController::create_admittance_input()
{
  std::string error;
  auto input = make_admittance_rule_input(
    get_node(), "admittance_controller.", joint_names_, command_interface_types_,
    state_interface_types_, error);
  if (input == nullptr)
  {
    RCLCPP_ERROR(get_node()->get_logger(), "%s", error.c_str());
  }
  return input;
}

void MoonJtacController::update_command_limits()
{
  // 公共最终检查的限值快照。加速度上限在目标接收阶段由 TrajectoryValidator 检查；
  // 这里只把位置与速度上限交给共享最终命令检查，避免把插值产生的离散加速度误判为超限。
  const size_t joint_count = joint_names_.size();
  command_limits_.assign(joint_count, admittance_controller::JointCommandLimit{});
  for (size_t i = 0; i < joint_count; ++i)
  {
    auto & limit = command_limits_[i];
    limit.name = joint_names_[i];
    if (!params_.position_min.empty())
    {
      limit.position_check_enabled = true;
      limit.position_limited = true;
      limit.runtime_lower = params_.position_min[i];
      limit.runtime_upper = params_.position_max[i];
    }
    if (!params_.max_velocity.empty())
    {
      limit.velocity_check_enabled = true;
      limit.velocity_limited = true;
      limit.max_velocity = params_.max_velocity[i];
    }
    if (!params_.max_acceleration.empty())
    {
      // 最终命令的加速度字段和命令历史差分加速度都必须受限；不能只依靠
      // 名义轨迹插值的加速度检查。上一周期非零速度直接保持位置时，
      // 差分加速度可能远大于名义参考加速度。
      limit.acceleration_check_enabled = true;
      limit.acceleration_limited = true;
      limit.max_acceleration = params_.max_acceleration[i];
    }
  }
}

void MoonJtacController::update_tolerance_defaults()
{
  tolerance_defaults_.path_position = params_.default_path_position_tolerance;
  tolerance_defaults_.path_position_per_joint =
    params_.default_path_position_tolerance_per_joint;
  tolerance_defaults_.goal_position = params_.default_goal_position_tolerance;
  tolerance_defaults_.goal_position_per_joint =
    params_.default_goal_position_tolerance_per_joint;
  tolerance_defaults_.goal_velocity = params_.default_goal_velocity_tolerance;
  tolerance_defaults_.goal_velocity_per_joint =
    params_.default_goal_velocity_tolerance_per_joint;
  tolerance_defaults_.following_position = params_.following_position_tolerance;
  tolerance_defaults_.following_position_per_joint =
    params_.following_position_tolerance_per_joint;
  tolerance_defaults_.completion_position = params_.completion_position_tolerance;
  tolerance_defaults_.completion_position_per_joint =
    params_.completion_position_tolerance_per_joint;
  tolerance_defaults_.completion_velocity = params_.completion_velocity_tolerance;
  tolerance_defaults_.completion_velocity_per_joint =
    params_.completion_velocity_tolerance_per_joint;
  tolerance_defaults_.completion_timeout = goal_completion_timeout_;

  // 第一版没有独立的连续关节清单：未配置位置边界时按连续关节处理，
  // 配置了边界时所有关节保持原始角差，不做归一化。
  const bool continuous =
    params_.position_min.empty() || params_.position_max.empty();
  continuous_joints_.assign(joint_names_.size(), continuous);
}

std::vector<std::pair<std::string, std::string>>
MoonJtacController::effective_configuration_entries() const
{
  std::vector<std::pair<std::string, std::string>> entries;
  const auto add = [&entries](const std::string & key, const std::string & value) {
      entries.emplace_back(key, value);
    };
  const auto add_double = [&add](const std::string & key, double value) {
      add(key, canonical_configuration_double(value));
    };
  const auto add_bool = [&add](const std::string & key, bool value) {
      add(key, value ? "true" : "false");
    };
  const auto add_int = [&add](const std::string & key, int64_t value) {
      add(key, std::to_string(value));
    };

  add("joints", canonical_array(params_.joints));
  add("command_interfaces", canonical_array(params_.command_interfaces));
  add("state_interfaces", canonical_array(params_.state_interfaces));
  add("action_name", params_.action_name);
  add_bool("enable_admittance", params_.enable_admittance);
  add_bool("fixed_configuration", params_.fixed_configuration);
  add_double("alpha", params_.alpha);
  add("position_min", canonical_array(params_.position_min));
  add("position_max", canonical_array(params_.position_max));
  add("max_velocity", canonical_array(params_.max_velocity));
  add("max_acceleration", canonical_array(params_.max_acceleration));
  add_int(
    "max_trajectory_points",
    static_cast<int64_t>(params_.max_trajectory_points));
  add_double("max_trajectory_duration", params_.max_trajectory_duration);
  add_double("start_position_tolerance", params_.start_position_tolerance);
  add_double("start_velocity_tolerance", params_.start_velocity_tolerance);
  add_double("goal_start_lateness_tolerance", params_.goal_start_lateness_tolerance);
  add_double("endpoint_velocity_tolerance", params_.endpoint_velocity_tolerance);

  add_double("default_path_position_tolerance",
    params_.default_path_position_tolerance);
  add("default_path_position_tolerance_per_joint",
    canonical_array(params_.default_path_position_tolerance_per_joint));
  add_double("default_goal_position_tolerance",
    params_.default_goal_position_tolerance);
  add("default_goal_position_tolerance_per_joint",
    canonical_array(params_.default_goal_position_tolerance_per_joint));
  add_double("default_goal_velocity_tolerance",
    params_.default_goal_velocity_tolerance);
  add("default_goal_velocity_tolerance_per_joint",
    canonical_array(params_.default_goal_velocity_tolerance_per_joint));
  add_double("following_position_tolerance",
    params_.following_position_tolerance);
  add("following_position_tolerance_per_joint",
    canonical_array(params_.following_position_tolerance_per_joint));
  add_double("completion_position_tolerance",
    params_.completion_position_tolerance);
  add("completion_position_tolerance_per_joint",
    canonical_array(params_.completion_position_tolerance_per_joint));
  add_double("completion_velocity_tolerance",
    params_.completion_velocity_tolerance);
  add("completion_velocity_tolerance_per_joint",
    canonical_array(params_.completion_velocity_tolerance_per_joint));
  add_double("control_period.min", params_.control_period.min);
  add_double("control_period.max", params_.control_period.max);
  add_double("goal_completion_timeout", params_.goal_completion_timeout);

  add("stop.stop_deceleration", canonical_array(params_.stop.stop_deceleration));
  add("stop.stopped_velocity_tolerance",
    canonical_array(params_.stop.stopped_velocity_tolerance));
  add("stop.stop_position_tolerance",
    canonical_array(params_.stop.stop_position_tolerance));
  add("stop.stop_following_error", canonical_array(params_.stop.stop_following_error));
  add("stop.stop_position_margin", canonical_array(params_.stop.stop_position_margin));
  add_double("stop.stop_settle_duration", params_.stop.stop_settle_duration);
  add_double("stop.stop_timeout", params_.stop.stop_timeout);

  add_double("ft_freshness_max_age", params_.ft_freshness_max_age);
  add_bool("force_exit.enabled", params_.force_exit.enabled);
  add("force_exit.max_force", canonical_array(params_.force_exit.max_force));
  add("force_exit.max_torque", canonical_array(params_.force_exit.max_torque));

  // 模型本身很长，只把摘要和长度写入运行记录；摘要仍参与配置摘要。
  std::string robot_description;
  if (get_node()->get_parameter("robot_description", robot_description))
  {
    add_int("robot_description.size", static_cast<int64_t>(robot_description.size()));
    add("robot_description.digest",
      configuration_digest({{"robot_description", robot_description}}));
  }

  // 导纳块的实际参数来自参数服务器，而不是脚本内保存的副本：
  // 读取前缀可覆盖运动学、FT、重力补偿、导纳增益和导纳 stop.*。
  std::map<std::string, rclcpp::Parameter> nested;
  if (
    get_node()->get_node_parameters_interface()->get_parameters_by_prefix(
      "admittance_controller", nested))
  {
    for (const auto & entry : nested)
    {
      if (entry.first == "robot_description")
      {
        add_int(
          "admittance_controller.robot_description.size",
          static_cast<int64_t>(entry.second.as_string().size()));
        add(
          "admittance_controller.robot_description.digest",
          configuration_digest({{"robot_description", entry.second.as_string()}}));
        continue;
      }
      add(
        "admittance_controller." + entry.first,
        canonical_parameter(entry.second));
    }
  }
  std::sort(
    entries.begin(), entries.end(),
    [](const auto & left, const auto & right) { return left.first < right.first; });
  return entries;
}

std::vector<std::pair<std::string, std::string>>
MoonJtacController::default_tolerance_entries() const
{
  std::vector<std::pair<std::string, std::string>> entries;
  const auto add = [&entries](const std::string & key, const std::string & value) {
      entries.emplace_back(key, value);
    };
  const auto add_double = [&add](const std::string & key, double value) {
      add(key, canonical_configuration_double(value));
    };
  add_double("path.default_position", tolerance_defaults_.path_position);
  add("path.per_joint", canonical_array(tolerance_defaults_.path_position_per_joint));
  add_double("goal.default_position", tolerance_defaults_.goal_position);
  add("goal.position_per_joint",
    canonical_array(tolerance_defaults_.goal_position_per_joint));
  add_double("goal.default_velocity", tolerance_defaults_.goal_velocity);
  add("goal.velocity_per_joint",
    canonical_array(tolerance_defaults_.goal_velocity_per_joint));
  add_double("following.position", tolerance_defaults_.following_position);
  add("following.per_joint",
    canonical_array(tolerance_defaults_.following_position_per_joint));
  add_double("completion.position", tolerance_defaults_.completion_position);
  add("completion.position_per_joint",
    canonical_array(tolerance_defaults_.completion_position_per_joint));
  add_double("completion.velocity", tolerance_defaults_.completion_velocity);
  add("completion.velocity_per_joint",
    canonical_array(tolerance_defaults_.completion_velocity_per_joint));
  add_double("completion.endpoint_velocity", params_.endpoint_velocity_tolerance);
  add_double("completion.goal_completion_timeout",
    tolerance_defaults_.completion_timeout);
  add_double("start.position", params_.start_position_tolerance);
  add_double("start.velocity", params_.start_velocity_tolerance);
  add_double("start.lateness", params_.goal_start_lateness_tolerance);
  return entries;
}

void MoonJtacController::build_configuration_record()
{
  configuration_code_version_ = configuration_code_version();
  configuration_session_id_ =
    new_configuration_session_id(get_node()->get_name());
  configuration_name_ = params_.configuration_name.empty()
    ? "未命名配置" : params_.configuration_name;
  configuration_source_ = params_.configuration_source.empty()
    ? "(未提供配置来源)" : params_.configuration_source;
  configuration_source_digest_ = params_.configuration_source_digest;
  configuration_record_dir_ = params_.configuration_record_dir;
  configuration_parameter_digest_ =
    configuration_digest(effective_configuration_entries());
  configuration_default_tolerances_ = default_tolerance_entries();

  if (params_.configuration_name.empty())
  {
    RCLCPP_WARN(
      get_node()->get_logger(),
      "[配置记录] configuration_name 为空，本次运行使用占位名称；"
      "正式入口必须提供配置名称");
  }

  ConfigurationRecord record;
  record.name = configuration_name_;
  record.source = configuration_source_;
  record.source_digest = configuration_source_digest_;
  record.session_id = configuration_session_id_;
  record.controller = get_node()->get_name();
  record.code_version = configuration_code_version_;
  record.parameter_digest = configuration_parameter_digest_;
  record.fixed_configuration = fixed_configuration_;
  record.admittance_enabled = admittance_enabled_;
  record.force_exit_enabled = force_exit_enabled_;
  record.ft_sensor = ft_sensor_name_;
  record.action_name = params_.action_name;
  record.joints = joint_names_;
  record.raw_wrench_frame = raw_wrench_frame_;
  record.compensated_wrench_frame = compensated_wrench_frame_;
  record.joint_count = joint_names_.size();
  record.motion_version = parameter_version_.load(std::memory_order_acquire);
  record.admittance_version =
    admittance_parameter_version_.load(std::memory_order_acquire);
  record.stop_version = stop_parameter_version_.load(std::memory_order_acquire);
  record.parameters = effective_configuration_entries();
  record.default_tolerances = configuration_default_tolerances_;

  RCLCPP_INFO(
    get_node()->get_logger(),
    "[配置记录] 名称=\"%s\" 控制器=%s 会话=%s 参数摘要=%s 代码版本=%s",
    configuration_name_.c_str(), record.controller.c_str(),
    configuration_session_id_.c_str(), configuration_parameter_digest_.c_str(),
    configuration_code_version_.c_str());
  RCLCPP_INFO(
    get_node()->get_logger(),
    "[配置记录] 来源=\"%s\" 生成快照摘要=\"%s\" 固定配置=%s "
    "参数版本(motion=%llu, admittance=%llu, stop=%llu)",
    configuration_source_.c_str(),
    configuration_source_digest_.empty()
      ? "(未提供)" : configuration_source_digest_.c_str(),
    fixed_configuration_ ? "true" : "false",
    static_cast<unsigned long long>(record.motion_version),
    static_cast<unsigned long long>(record.admittance_version),
    static_cast<unsigned long long>(record.stop_version));
  for (const auto & entry : configuration_default_tolerances_)
  {
    RCLCPP_INFO(
      get_node()->get_logger(), "[配置记录] 默认容差 %s=%s",
      entry.first.c_str(), entry.second.c_str());
  }

  configuration_record_path_.clear();
  const std::string path = write_configuration_record(record);
  if (!path.empty())
  {
    configuration_record_path_ = path;
    record.record_path = path;
    RCLCPP_INFO(
      get_node()->get_logger(),
      "[配置记录] 本次实际加载参数已保存: %s", path.c_str());
  }
  else if (configuration_record_dir_.empty())
  {
    RCLCPP_INFO(
      get_node()->get_logger(),
      "[配置记录] 未设置 configuration_record_dir，本次不落盘；"
      "日志中的参数摘要仍对应当前加载值");
  }
  // 先落盘再发布身份：identity JSON 中的 record_path 必须指向本次已写出的
  // 完整参数记录，日志器才能仅凭日志目录重建参数快照。
  publish_configuration_status(record);
}

std::string MoonJtacController::write_configuration_record(
  const ConfigurationRecord & record) const
{
  if (configuration_record_dir_.empty())
  {
    return {};
  }
  std::error_code error;
  const std::filesystem::path directory(configuration_record_dir_);
  std::filesystem::create_directories(directory, error);
  if (error)
  {
    RCLCPP_WARN(
      get_node()->get_logger(),
      "[配置记录] 无法创建记录目录 %s: %s",
      directory.string().c_str(), error.message().c_str());
    return {};
  }
  const std::filesystem::path path =
    directory / configuration_record_filename(record);
  std::ofstream stream(path, std::ios::out | std::ios::trunc);
  if (!stream)
  {
    RCLCPP_WARN(
      get_node()->get_logger(),
      "[配置记录] 无法写入运行记录 %s", path.string().c_str());
    return {};
  }
  stream << configuration_record_json(record) << '\n';
  if (!stream)
  {
    RCLCPP_WARN(
      get_node()->get_logger(),
      "[配置记录] 写入运行记录失败 %s", path.string().c_str());
    return {};
  }
  return path.string();
}

ConfigurationRecord MoonJtacController::current_configuration_record() const
{
  ConfigurationRecord record;
  record.name = configuration_name_;
  record.source = configuration_source_;
  record.source_digest = configuration_source_digest_;
  record.session_id = configuration_session_id_;
  record.controller = get_node()->get_name();
  record.code_version = configuration_code_version_;
  record.parameter_digest = configuration_parameter_digest_;
  record.fixed_configuration = fixed_configuration_;
  record.admittance_enabled = admittance_enabled_;
  record.force_exit_enabled = force_exit_enabled_;
  record.ft_sensor = ft_sensor_name_;
  record.action_name = params_.action_name;
  record.joints = joint_names_;
  record.raw_wrench_frame = raw_wrench_frame_;
  record.compensated_wrench_frame = compensated_wrench_frame_;
  record.record_path = configuration_record_path_;
  record.joint_count = joint_names_.size();
  record.motion_version = parameter_version_.load(std::memory_order_acquire);
  record.admittance_version =
    admittance_parameter_version_.load(std::memory_order_acquire);
  record.stop_version = stop_parameter_version_.load(std::memory_order_acquire);
  return record;
}

void MoonJtacController::publish_configuration_status(
  const ConfigurationRecord & record)
{
  if (configuration_status_publisher_ == nullptr)
  {
    return;
  }
  std_msgs::msg::String message;
  message.data = configuration_identity_json(
    record, get_node()->now().nanoseconds());
  configuration_status_publisher_->publish(message);
}

void MoonJtacController::handle_stop_and_exit_request(
  const std_srvs::srv::Trigger::Request::SharedPtr /*request*/,
  std_srvs::srv::Trigger::Response::SharedPtr response)
{
  response->success = true;
  if (!configured_ || !active_.load())
  {
    exit_phase_.store(static_cast<uint8_t>(ExitPhase::NotActive));
    exit_stop_confirmed_.store(false, std::memory_order_release);
    {
      std::lock_guard<std::mutex> lock(non_realtime_mutex_);
      exit_detail_ = "controller not active; no motion is owned by this instance";
      publish_exit_status_locked();
    }
    response->message =
      "controller not active; no motion request accepted; "
      "safe to unload this inactive instance";
    return;
  }

  {
    std::lock_guard<std::mutex> lock(non_realtime_mutex_);
    if (exit_requested_.load(std::memory_order_acquire))
    {
      publish_exit_status_locked();
      response->message =
        "stop-and-exit already requested; wait for ~/exit_status phase=stopped "
        "with stop_confirmed=true before deactivate/unload";
      return;
    }
    exit_requested_.store(true, std::memory_order_release);
    exit_requested_at_ = std::chrono::steady_clock::now();
    exit_stop_confirmed_.store(false, std::memory_order_release);

    if (state_machine_.state() == admittance_controller::ExecutionState::Fault)
    {
      exit_phase_.store(static_cast<uint8_t>(ExitPhase::Fault));
      exit_detail_ = "controller is already Fault; no automatic mode fallback";
      publish_exit_status_locked();
      response->message =
        "controller already Fault; no automatic fallback. "
        "Inspect ~/jtac_status and use the explicit abnormal exit path";
      return;
    }

    exit_phase_.store(static_cast<uint8_t>(ExitPhase::Stopping));
    const size_t slot = goal_ledger_.active_slot();
    const auto * context =
      slot == GoalLedger::kInvalidSlot ? nullptr : goal_ledger_.context(slot);
    if (context != nullptr && goal_ledger_.is_active(slot))
    {
      exit_goal_id_.store(context->goal_id, std::memory_order_release);
      PendingCancel cancel;
      cancel.slot = slot;
      cancel.goal_id = context->goal_id;
      cancel.execution_generation = context->execution_generation;
      cancel.request_sequence = next_cancel_sequence_++;
      pending_cancel_.writeFromNonRT(cancel);
      exit_detail_ =
        "cancel requested for active goal; waiting for controlled stop confirmation";
      response->message =
        "stop requested for this controller only (goal_id=" +
        std::to_string(context->goal_id) +
        "); wait for ~/exit_status phase=stopped with stop_confirmed=true "
        "before deactivate/unload";
    }
    else
    {
      exit_goal_id_.store(0, std::memory_order_release);
      exit_detail_ =
        "no active goal; waiting for Hold feedback stationary confirmation";
      response->message =
        "no active goal; waiting for stationary Hold confirmation before "
        "deactivate/unload";
    }
    publish_exit_status_locked();
  }
}

void MoonJtacController::update_exit_state_locked()
{
  if (!exit_requested_.load(std::memory_order_acquire))
  {
    return;
  }
  const auto phase = static_cast<ExitPhase>(
    exit_phase_.load(std::memory_order_acquire));
  if (
    phase != ExitPhase::Stopping &&
    phase != ExitPhase::Stopped && phase != ExitPhase::Fault)
  {
    return;
  }
  if (phase == ExitPhase::Stopped)
  {
    exit_detail_ =
      "stop confirmed by feedback and target terminal decided; "
      "safe to deactivate/unload";
  }
  else if (phase == ExitPhase::Stopping)
  {
    if (state_machine_.state() == admittance_controller::ExecutionState::Fault)
    {
      exit_phase_.store(static_cast<uint8_t>(ExitPhase::Fault));
      exit_stop_confirmed_.store(false, std::memory_order_release);
      exit_detail_ =
        "controller entered Fault while stopping; stop is not confirmed";
    }
    else if (!goal_ledger_.has_active_goal())
    {
      if (
        state_machine_.state() == admittance_controller::ExecutionState::Hold &&
        takeover_stationary_verified_.load(std::memory_order_acquire))
      {
        exit_phase_.store(static_cast<uint8_t>(ExitPhase::Stopped));
        exit_stop_confirmed_.store(true, std::memory_order_release);
        exit_detail_ =
          "Hold feedback is stationary; stop confirmed; safe to deactivate/unload";
      }
      else
      {
        const double timeout = std::max(2.0, stop_timeout_ + 1.0);
        if (
          exit_requested_at_ != std::chrono::steady_clock::time_point{} &&
          std::chrono::steady_clock::now() - exit_requested_at_ >
          std::chrono::duration<double>(timeout))
        {
          exit_phase_.store(static_cast<uint8_t>(ExitPhase::Fault));
          exit_stop_confirmed_.store(false, std::memory_order_release);
          exit_detail_ =
            "no active goal but Hold feedback did not confirm stationary before "
            "exit timeout; stop not confirmed";
        }
      }
    }
  }
  publish_exit_status_locked();
}

void MoonJtacController::publish_exit_status_locked()
{
  if (exit_status_publisher_ == nullptr)
  {
    return;
  }
  const uint8_t phase = exit_phase_.load(std::memory_order_acquire);
  const bool confirmed = exit_stop_confirmed_.load(std::memory_order_acquire);
  if (
    phase == last_exit_phase_published_ &&
    confirmed == last_exit_confirmed_published_ &&
    exit_detail_ == last_exit_detail_published_)
  {
    return;
  }
  last_exit_phase_published_ = phase;
  last_exit_confirmed_published_ = confirmed;
  last_exit_detail_published_ = exit_detail_;
  const char * phase_name = "idle";
  switch (static_cast<ExitPhase>(phase))
  {
    case ExitPhase::Stopping:
      phase_name = "stopping";
      break;
    case ExitPhase::Stopped:
      phase_name = "stopped";
      break;
    case ExitPhase::Fault:
      phase_name = "fault";
      break;
    case ExitPhase::NotActive:
      phase_name = "not_active";
      break;
    case ExitPhase::Idle:
    default:
      break;
  }
  std_msgs::msg::String message;
  message.data =
    std::string("{\"phase\":\"") + phase_name +
    "\",\"stop_confirmed\":" + (confirmed ? "true" : "false") +
    ",\"stop_unconfirmed\":" + (confirmed ? "false" : "true") +
    ",\"goal_id\":" +
    std::to_string(exit_goal_id_.load(std::memory_order_acquire)) +
    ",\"detail\":\"" + json_escape_text(exit_detail_) + "\"}";
  exit_status_publisher_->publish(message);
}

bool MoonJtacController::resolve_stop_parameters()
{
  const size_t joint_count = joint_names_.size();
  if (joint_count == 0)
  {
    return false;
  }
  const auto & stop = params_.stop;
  // 空数组使用保守默认值；显式数组必须与关节数一致且全部有限。
  const auto resolve_array = [joint_count](
    const std::vector<double> & source, std::vector<double> & target,
    double fallback, bool strictly_positive) -> bool {
      if (source.empty())
      {
        target.assign(joint_count, fallback);
        return true;
      }
      if (source.size() != joint_count)
      {
        return false;
      }
      target = source;
      return std::all_of(
        target.begin(), target.end(),
        [strictly_positive](double value) {
          return std::isfinite(value) &&
                 (strictly_positive ? value > 0.0 : value >= 0.0);
        });
    };

  if (
    !resolve_array(stop.stop_deceleration, stop_deceleration_, 0.0, true) ||
    !resolve_array(
      stop.stopped_velocity_tolerance, stop_velocity_tolerance_, 1e-3, false) ||
    !resolve_array(
      stop.stop_position_tolerance, stop_position_tolerance_, 1e-3, false) ||
    !resolve_array(stop.stop_following_error, stop_following_error_, 0.1, false) ||
    !resolve_array(stop.stop_position_margin, stop_position_margin_, 0.0, false))
  {
    return false;
  }
  if (
    !std::isfinite(stop.stop_settle_duration) ||
    stop.stop_settle_duration < 0.0 ||
    !std::isfinite(stop.stop_timeout) || stop.stop_timeout <= 0.0)
  {
    return false;
  }
  stop_settle_duration_ = stop.stop_settle_duration;
  stop_timeout_ = stop.stop_timeout;
  // 空减速度是唯一表示“没有软件停止能力”的配置；其它数组仍解析为安全默认值，
  // 这样参数面板可以在不启用停止的情况下检查和调整它们。
  stop_configured_ = !stop.stop_deceleration.empty();

  // 停止目标边界与最终命令边界使用同一组位置上下限；未配置时给有限宽范围，
  // 让生成器仍能检测非有限目标，而不是把无穷大带入加减速计算。
  stop_lower_.assign(joint_count, -1e12);
  stop_upper_.assign(joint_count, 1e12);
  if (
    !params_.position_min.empty() && params_.position_max.size() == joint_count &&
    params_.position_min.size() == joint_count)
  {
    for (size_t joint = 0; joint < joint_count; ++joint)
    {
      if (
        !std::isfinite(params_.position_min[joint]) ||
        !std::isfinite(params_.position_max[joint]) ||
        params_.position_min[joint] > params_.position_max[joint])
      {
        return false;
      }
      stop_lower_[joint] = params_.position_min[joint];
      stop_upper_[joint] = params_.position_max[joint];
    }
  }
  return true;
}

namespace
{
bool ends_with(const std::string & value, const char * suffix)
{
  const size_t suffix_length = std::strlen(suffix);
  return value.size() >= suffix_length &&
         value.compare(value.size() - suffix_length, suffix_length, suffix) == 0;
}

bool is_runtime_update_flag(const std::string & name)
{
  return ends_with(name, "enable_parameter_update_without_reactivation");
}

bool is_trace_flag(const std::string & name)
{
  return ends_with(name, "trace_logging_enabled");
}
}  // namespace

rcl_interfaces::msg::SetParametersResult MoonJtacController::on_parameter_set(
  const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  if (!configured_)
  {
    // 初始化阶段 generated ParamListener 会写入声明默认值；这些不是运行时修改，
    // 由 on_configure 统一读取和校验。此时也不发布参数生效状态。
    return result;
  }

  std::vector<std::string> changed_names;
  changed_names.reserve(parameters.size());
  bool has_motion = false;
  bool has_stop = false;
  bool has_immutable = false;
  bool has_runtime_flag = false;
  bool runtime_update_enabled = false;
  bool has_trace_flag = false;
  bool trace_enabled = false;
  bool has_feedback_rate = false;
  bool has_diagnostic_rate = false;
  double feedback_rate = 0.0;
  double diagnostic_rate = 0.0;

  for (const auto & parameter : parameters)
  {
    const std::string & name = parameter.get_name();
    changed_names.push_back(name);
    if (is_runtime_update_flag(name))
    {
      has_runtime_flag = true;
      runtime_update_enabled =
        parameter.get_type() == rclcpp::ParameterType::PARAMETER_BOOL &&
        parameter.as_bool();
      continue;
    }
    if (is_trace_flag(name))
    {
      has_trace_flag = true;
      trace_enabled =
        parameter.get_type() == rclcpp::ParameterType::PARAMETER_BOOL &&
        parameter.as_bool();
    }
    const bool feedback_rate_parameter =
      ends_with(name, "feedback_rate_hz");
    const bool diagnostic_rate_parameter =
      ends_with(name, "diagnostic_rate_hz");
    if (feedback_rate_parameter || diagnostic_rate_parameter)
    {
      const bool valid =
        parameter.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE &&
        std::isfinite(parameter.as_double()) && parameter.as_double() >= 0.0;
      if (!valid)
      {
        result.successful = false;
        result.reason = "反馈/诊断频率必须是非负有限数";
        publish_parameter_status(
          ParameterClass::Diagnostic, ParameterDecision::Rejected,
          changed_names, "feedback_rate_hz and diagnostic_rate_hz must be "
          "finite and non-negative");
        return result;
      }
      if (feedback_rate_parameter)
      {
        has_feedback_rate = true;
        feedback_rate = parameter.as_double();
      }
      else
      {
        has_diagnostic_rate = true;
        diagnostic_rate = parameter.as_double();
      }
    }
    switch (classify_parameter(name))
    {
      case ParameterClass::Immutable:
        // generated ParamListener 在构造时会写入结构参数的默认值；配置前允许，
        // 真正生效仍要等 on_configure。配置完成后结构参数一律拒绝。
        if (configured_)
        {
          has_immutable = true;
        }
        break;
      case ParameterClass::Motion:
        has_motion = true;
        break;
      case ParameterClass::Stop:
        has_stop = true;
        break;
      case ParameterClass::Diagnostic:
      default:
        break;
    }
  }

  // 未在同一事务内给出开关时，读取当前生效值。
  if (!has_runtime_flag)
  {
    const std::string flag =
      "admittance_controller.enable_parameter_update_without_reactivation";
    runtime_update_enabled =
      !get_node()->has_parameter(flag) || get_node()->get_parameter(flag).as_bool();
  }

  if (has_immutable)
  {
    result.successful = false;
    result.reason =
      "结构性参数不能在运行时修改（需要重新配置控制器）: " +
      changed_names.front();
    publish_parameter_status(
      ParameterClass::Immutable, ParameterDecision::Rejected, changed_names,
      "immutable parameter requires reconfigure");
    return result;
  }
  // 第一版固定配置：运动/导纳/停止参数在配置期确定，运行时直接拒绝整次
  // 事务，不进入“接受后延期”的路径。混入诊断项的原子请求也整次失败。
  if (
    fixed_configuration_ &&
    (has_motion || has_stop || has_runtime_flag))
  {
    result.successful = false;
    result.reason =
      "第一版使用固定配置，请停止并重新加载控制器后再修改运动/导纳/停止参数";
    publish_parameter_status(
      has_motion
        ? ParameterClass::Motion
        : (has_stop ? ParameterClass::Stop : ParameterClass::Diagnostic),
      ParameterDecision::Rejected, changed_names,
      "fixed configuration; stop and reload the controller to change motion parameters");
    return result;
  }
  if ((has_motion || has_stop) && !runtime_update_enabled)
  {
    result.successful = false;
    result.reason =
      "导纳运行时参数更新已关闭（enable_parameter_update_without_reactivation=false）";
    publish_parameter_status(
      ParameterClass::Motion, ParameterDecision::Rejected, changed_names,
      "runtime admittance update disabled");
    return result;
  }

  const ParameterClass status_class = has_motion
    ? ParameterClass::Motion
    : (has_stop ? ParameterClass::Stop : ParameterClass::Diagnostic);
  // 参数设置回调运行时，rclcpp 尚未把新值提交到参数服务器；此时调用
  // apply_parameters_update() 会读到旧值。因此运动/停止参数一律先记录：
  // 空闲时由下一个非实时定时周期应用，有活动目标时由下一个目标接收应用。
  ParameterDecision decision = ParameterDecision::Applied;
  std::string detail;
  if (has_motion || has_stop)
  {
    std::lock_guard<std::mutex> lock(non_realtime_mutex_);
    const bool motion_owned =
      goal_active_.load(std::memory_order_acquire) || !configured_;
    decision = ParameterDecision::Deferred;
    pending_motion_parameter_update_.store(has_motion, std::memory_order_release);
    pending_stop_parameter_update_.store(has_stop, std::memory_order_release);
    deferred_parameter_names_ = changed_names;
    detail = motion_owned
      ? "accepted; applies at the next goal acceptance"
      : "accepted; applies on the next non-realtime cycle";
  }
  else
  {
    detail = "diagnostic parameter applied immediately";
  }

  if (has_trace_flag)
  {
    // 诊断开关不影响运动，只控制非实时侧是否消费轨迹记录。
    trace_logging_enabled_.store(trace_enabled, std::memory_order_release);
  }
  if (has_feedback_rate)
  {
    feedback_rate_hz_ = feedback_rate;
  }
  if (has_diagnostic_rate)
  {
    diagnostic_rate_hz_ = diagnostic_rate;
  }

  publish_parameter_status(status_class, decision, changed_names, detail);
  return result;
}

bool MoonJtacController::apply_admittance_parameters_locked()
{
  stop_parameter_apply_rejected_ = false;
  if (fixed_configuration_)
  {
    // 固定配置模式不应产生待应用请求；保留旧代码路径但绝不触发应用。
    pending_motion_parameter_update_.store(false, std::memory_order_release);
    pending_stop_parameter_update_.store(false, std::memory_order_release);
    deferred_parameter_names_.clear();
    return false;
  }
  if (
    !pending_motion_parameter_update_.load(std::memory_order_acquire) &&
    !pending_stop_parameter_update_.load(std::memory_order_acquire))
  {
    return false;
  }
  const bool motion_pending =
    pending_motion_parameter_update_.exchange(false, std::memory_order_acq_rel);
  const bool stop_pending =
    pending_stop_parameter_update_.exchange(false, std::memory_order_acq_rel);
  bool changed = false;

  // 导纳参数只能由导纳规则应用；导纳关闭时没有可应用的运动参数，
  // 但停止参数仍然独立生效，不能因为 admittance_input_ 为空而一起丢弃。
  if (motion_pending && admittance_input_ != nullptr)
  {
    const uint64_t before = admittance_input_->parameter_version();
    try
    {
      admittance_input_->update_parameters();
    }
    catch (const std::exception & exception)
    {
      // 参数刷新失败时保持旧版本，不把半更新后的配置固化进任何目标。
      RCLCPP_ERROR(
        get_node()->get_logger(), "导纳参数应用失败（保持旧版本）: %s",
        exception.what());
    }
    const uint64_t after = admittance_input_->parameter_version();
    if (after != before)
    {
      admittance_parameter_version_.store(after, std::memory_order_release);
      parameter_version_.fetch_add(1, std::memory_order_acq_rel);
      changed = true;
    }
  }

  if (stop_pending)
  {
    // 停止参数是顶层 stop.* 参数：只在非实时侧刷新并解析成定长快照。
    // 解析失败时保留旧快照与旧版本，不能把半新半旧的停止边界交给实时周期。
    try
    {
      params_ = parameter_handler_->get_params();
    }
    catch (const std::exception & exception)
    {
      RCLCPP_ERROR(
        get_node()->get_logger(), "停止参数读取失败（保持旧版本）: %s",
        exception.what());
      return changed;
    }
    if (resolve_stop_parameters())
    {
      stop_generator_.configure(joint_names_.size());
      stop_parameter_version_.fetch_add(1, std::memory_order_acq_rel);
      changed = true;
    }
    else
    {
      stop_parameter_apply_rejected_ = true;
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "停止参数非法（保持旧版本）：数组长度必须为空或等于关节数，"
        "减速度必须为正");
    }
  }
  return changed;
}

void MoonJtacController::apply_parameters_if_idle_locked()
{
  if (fixed_configuration_)
  {
    pending_motion_parameter_update_.store(false, std::memory_order_release);
    pending_stop_parameter_update_.store(false, std::memory_order_release);
    deferred_parameter_names_.clear();
    return;
  }
  if (
    !pending_motion_parameter_update_.load(std::memory_order_acquire) &&
    !pending_stop_parameter_update_.load(std::memory_order_acquire))
  {
    // 上一次应用失败或已由 handle_accepted 消费：不保留陈旧名称。
    deferred_parameter_names_.clear();
    return;
  }
  // 参数值在 set 事务完成后才可从参数服务器读取；这里已经是下一个非实时周期。
  // 有活动目标时保持延迟，由 handle_accepted 在新目标启动前统一应用。
  if (goal_active_.load(std::memory_order_acquire) || !configured_)
  {
    return;
  }
  const bool version_changed = apply_admittance_parameters_locked();
  if (deferred_parameter_names_.empty())
  {
    return;
  }
  bool has_stop = false;
  bool has_motion = false;
  for (const auto & name : deferred_parameter_names_)
  {
    const auto parameter_class = classify_parameter(name);
    has_stop = has_stop || parameter_class == ParameterClass::Stop;
    has_motion = has_motion || parameter_class == ParameterClass::Motion;
  }
  if (stop_parameter_apply_rejected_)
  {
    publish_parameter_status(
      ParameterClass::Stop, ParameterDecision::Rejected,
      deferred_parameter_names_,
      "invalid stop values; previous values retained");
  }
  else
  {
    publish_parameter_status(
      has_motion ? ParameterClass::Motion : ParameterClass::Stop,
      ParameterDecision::Applied, deferred_parameter_names_,
      version_changed ? "applied while idle"
                      : "values applied; no configuration delta");
  }
  deferred_parameter_names_.clear();
}

void MoonJtacController::capture_parameter_versions(GoalContext & context) const
{
  context.parameter_version =
    parameter_version_.load(std::memory_order_acquire);
  context.admittance_parameter_version =
    admittance_parameter_version_.load(std::memory_order_acquire);
  context.stop_parameter_version =
    stop_parameter_version_.load(std::memory_order_acquire);
}

ParameterVersions MoonJtacController::current_parameter_versions() const
{
  return ParameterVersions{
    parameter_version_.load(std::memory_order_acquire),
    admittance_parameter_version_.load(std::memory_order_acquire),
    stop_parameter_version_.load(std::memory_order_acquire)};
}

void MoonJtacController::publish_parameter_status(
  ParameterClass parameter_class, ParameterDecision decision,
  const std::vector<std::string> & names, const std::string & detail)
{
  if (parameter_status_publisher_ == nullptr)
  {
    return;
  }
  ParameterUpdateStatus status;
  status.sequence =
    parameter_status_sequence_.fetch_add(1, std::memory_order_acq_rel) + 1;
  status.parameter_class = parameter_class;
  status.decision = decision;
  status.names = names;
  status.versions = current_parameter_versions();
  status.detail = detail;
  status.session_id = configuration_session_id_;
  status.published_ns = get_node()->now().nanoseconds();

  std_msgs::msg::String message;
  message.data = parameter_status_json(status);
  parameter_status_publisher_->publish(message);

  if (decision == ParameterDecision::Deferred)
  {
    RCLCPP_INFO(
      get_node()->get_logger(),
      "参数修改已接受并延后（下一个目标接收时生效）: %s",
      message.data.c_str());
  }
  else if (decision == ParameterDecision::Rejected)
  {
    RCLCPP_WARN(
      get_node()->get_logger(), "参数修改被拒绝（保持原值）: %s",
      message.data.c_str());
  }
}

bool MoonJtacController::control_period_valid(double dt) const
{
  // dt 是唯一用于导纳积分、命令差分和超时推进的时间；ROS 时间戳不参与积分。
  // 非有限或非正周期直接拒绝，绝不允许负时间进入轨迹时钟。
  if (!std::isfinite(dt) || dt <= 0.0)
  {
    return false;
  }
  if (control_period_min_ > 0.0 && dt < control_period_min_)
  {
    return false;
  }
  if (control_period_max_ > 0.0 && dt > control_period_max_)
  {
    return false;
  }
  return true;
}

uint64_t MoonJtacController::command_hash(
  const trajectory_msgs::msg::JointTrajectoryPoint & command)
{
  // FNV-1a 摘要只用于日志中区分“写入了哪一份命令”，不参与控制计算。
  uint64_t hash = 1469598103934665603ULL;
  const auto mix = [&hash](double value) {
      uint64_t bits = 0;
      static_assert(sizeof(bits) == sizeof(value), "double must be 64-bit");
      std::memcpy(&bits, &value, sizeof(bits));
      hash ^= bits;
      hash *= 1099511628211ULL;
    };
  for (const double value : command.positions)
  {
    mix(value);
  }
  for (const double value : command.velocities)
  {
    mix(value);
  }
  for (const double value : command.accelerations)
  {
    mix(value);
  }
  return hash;
}

bool MoonJtacController::make_start_state(TrajectoryStartState & start)
{
  const size_t joint_count = joint_names_.size();
  if (hold_positions_.size() != joint_count)
  {
    return false;
  }
  TakeoverStateSnapshot takeover;
  if (!read_takeover_state(takeover))
  {
    // 还没有任何完整反馈快照：不能把“未知”当作零速度静止起点。
    RCLCPP_WARN(
      get_node()->get_logger(), "拒绝目标：尚无有效接管状态快照");
    return false;
  }
  if (
    takeover.joint_count != joint_count || !takeover.position_valid ||
    !takeover.velocity_valid)
  {
    // 速度不可用或快照不完整：不能建立静止命令基准。
    RCLCPP_WARN(
      get_node()->get_logger(),
      "拒绝目标：接管速度/位置反馈不完整（velocity_valid=%d）",
      static_cast<int>(takeover.velocity_valid));
    return false;
  }
  for (size_t joint = 0; joint < joint_count; ++joint)
  {
    if (
      !std::isfinite(takeover.position[joint]) ||
      !std::isfinite(takeover.velocity[joint]))
    {
      RCLCPP_WARN(get_node()->get_logger(), "拒绝目标：接管状态包含非有限值");
      return false;
    }
    if (std::abs(takeover.velocity[joint]) > start_velocity_tolerance_)
    {
      RCLCPP_WARN(
        get_node()->get_logger(),
        "拒绝目标：关节 %s 实际速度 %.6f 超过接管容差 %.6f",
        joint_names_[joint].c_str(), takeover.velocity[joint],
        start_velocity_tolerance_);
      return false;
    }
    if (
      std::abs(takeover.position[joint] - hold_positions_[joint]) >
      start_position_tolerance_)
    {
      RCLCPP_WARN(
        get_node()->get_logger(),
        "拒绝目标：关节 %s 实际位置偏离保持点 %.6f 超过容差 %.6f",
        joint_names_[joint].c_str(),
        takeover.position[joint] - hold_positions_[joint],
        start_position_tolerance_);
      return false;
    }
  }
  // 起点位置使用控制器保持点；实际反馈已在上面的容差内复核。
  // 起点速度使用实际速度，validator 会继续检查轨迹首点速度与该速度一致。
  start.position = hold_positions_;
  start.velocity.assign(
    takeover.velocity.begin(), takeover.velocity.begin() +
      static_cast<std::ptrdiff_t>(joint_count));
  start.acceleration.assign(joint_count, 0.0);
  start.position_tolerance = start_position_tolerance_;
  start.velocity_tolerance = start_velocity_tolerance_;
  return true;
}

admittance_controller::StopReason MoonJtacController::start_snapshot_matches(
  const GoalContext & context) const
{
  const size_t joint_count = joint_names_.size();
  if (
    context.start_position.size() != joint_count || feedback_.size() != joint_count ||
    hold_positions_.size() != joint_count)
  {
    return admittance_controller::StopReason::StartRejected;
  }
  if (
    context.prepared_execution_state !=
    static_cast<int32_t>(admittance_controller::ExecutionState::Hold))
  {
    return admittance_controller::StopReason::ExecutionNotReady;
  }
  // 三个版本必须与接收目标时一致。任何一项变化都说明“准备时使用的限值/参数”
  // 与“现在要执行的配置”不是同一份，不能静默继续。
  const ParameterVersions goal_versions{
    context.parameter_version, context.admittance_parameter_version,
    context.stop_parameter_version};
  if (!parameter_versions_match(goal_versions, current_parameter_versions()))
  {
    return admittance_controller::StopReason::ParameterChanged;
  }
  // 接管速度必须来自实际反馈；速度不可用或与准备时快照不一致时，
  // 不能按静止起点启动。start_velocity 为空表示旧的零速度快照。
  if (
    velocity_source_ == VelocitySource::Unavailable ||
    actual_velocities_.size() != joint_count)
  {
    return admittance_controller::StopReason::StartRejected;
  }
  const bool has_start_velocity =
    context.start_velocity.size() == joint_count;
  for (size_t joint = 0; joint < joint_count; ++joint)
  {
    const double expected_velocity =
      has_start_velocity ? context.start_velocity[joint] : 0.0;
    if (
      !std::isfinite(actual_velocities_[joint]) ||
      std::abs(actual_velocities_[joint] - expected_velocity) >
      start_velocity_tolerance_ ||
      std::abs(feedback_[joint] - context.start_position[joint]) >
      start_position_tolerance_ ||
      std::abs(hold_positions_[joint] - context.start_position[joint]) >
      start_position_tolerance_)
    {
      return admittance_controller::StopReason::StartRejected;
    }
  }
  return admittance_controller::StopReason::None;
}

controller_interface::InterfaceConfiguration
MoonJtacController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration configuration;
  configuration.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & interface : command_interface_types_)
  {
    for (const auto & joint : joint_names_)
    {
      configuration.names.push_back(joint + "/" + interface);
    }
  }
  return configuration;
}

controller_interface::InterfaceConfiguration
MoonJtacController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration configuration;
  configuration.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & interface : state_interface_types_)
  {
    for (const auto & joint : joint_names_)
    {
      configuration.names.push_back(joint + "/" + interface);
    }
  }
  // 导纳开启时追加 FT 状态接口；关闭时不改变原有接口集合。
  // 有效性/年龄/序列是显式输入，JTAC 不通过“力数值是否变化”猜测新鲜度。
  if (force_torque_sensor_ != nullptr)
  {
    const auto ft_interfaces = force_torque_sensor_->get_state_interface_names();
    configuration.names.insert(
      configuration.names.end(), ft_interfaces.begin(), ft_interfaces.end());
    configuration.names.push_back(ft_sensor_name_ + "/valid");
    configuration.names.push_back(ft_sensor_name_ + "/age");
    configuration.names.push_back(ft_sensor_name_ + "/sequence");
  }
  return configuration;
}

controller_interface::CallbackReturn MoonJtacController::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  try
  {
    params_ = parameter_handler_->get_params();
    fixed_configuration_ = params_.fixed_configuration;
    limits_.min_position = params_.position_min;
    limits_.max_position = params_.position_max;
    limits_.max_velocity = params_.max_velocity;
    limits_.max_acceleration = params_.max_acceleration;
  }
  catch (const std::exception & exception)
  {
    RCLCPP_ERROR(get_node()->get_logger(), "参数刷新失败: %s", exception.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  if (
    !limit_array_valid(limits_.min_position, joint_names_.size()) ||
    !limit_array_valid(limits_.max_position, joint_names_.size()) ||
    !limit_array_valid(limits_.max_velocity, joint_names_.size()) ||
    !limit_array_valid(limits_.max_acceleration, joint_names_.size()))
  {
    RCLCPP_ERROR(get_node()->get_logger(), "关节限值数组长度必须为空或等于关节数");
    return controller_interface::CallbackReturn::ERROR;
  }
  if (
    params_.max_trajectory_points <= 0 ||
    !std::isfinite(params_.max_trajectory_duration) ||
    params_.max_trajectory_duration <= 0.0)
  {
    RCLCPP_ERROR(get_node()->get_logger(), "轨迹点数和时长上限必须为正");
    return controller_interface::CallbackReturn::ERROR;
  }
  if (!timing_parameters_valid(params_))
  {
    RCLCPP_ERROR(get_node()->get_logger(), "起点容差、控制周期或等待超时参数非法");
    return controller_interface::CallbackReturn::ERROR;
  }
  if (!tolerance_parameters_valid(params_, joint_names_.size()))
  {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "路径/目标/跟随/收尾容差参数非法或逐关节数组长度不匹配");
    return controller_interface::CallbackReturn::ERROR;
  }
  limits_.max_points = static_cast<size_t>(params_.max_trajectory_points);
  limits_.max_duration = params_.max_trajectory_duration;
  limits_.endpoint_velocity_tolerance = params_.endpoint_velocity_tolerance;
  start_position_tolerance_ = params_.start_position_tolerance;
  start_velocity_tolerance_ = params_.start_velocity_tolerance;
  goal_start_lateness_tolerance_ = params_.goal_start_lateness_tolerance;
  control_period_min_ = params_.control_period.min;
  control_period_max_ = params_.control_period.max;
  goal_completion_timeout_ = params_.goal_completion_timeout;
  update_tolerance_defaults();
  update_command_limits();
  if (!resolve_stop_parameters() || !stop_generator_.configure(joint_names_.size()))
  {
    RCLCPP_ERROR(get_node()->get_logger(), "停止参数非法或停止生成器配置失败");
    return controller_interface::CallbackReturn::ERROR;
  }
  if (!stop_configured_)
  {
    RCLCPP_WARN(
      get_node()->get_logger(),
      "未配置 stop.stop_deceleration：不具备软件受控停止能力，"
      "取消/超限/计算失败将进入 Fault");
  }

  {
    // 与参数回调串行化：配置期整体替换参数时，不允许回调同时应用半新半旧的规则。
    std::lock_guard<std::mutex> lock(non_realtime_mutex_);
    if (admittance_input_ != nullptr)
    {
      // 运动学插件与导纳数值参数只在配置期加载/刷新，实时周期只做计算。
      if (!admittance_input_->configure(joint_names_.size()))
      {
        RCLCPP_ERROR(get_node()->get_logger(), "导纳规则配置失败（运动学插件或参数）");
        return controller_interface::CallbackReturn::ERROR;
      }
      admittance_input_->update_parameters();
      // 纯周期输入/候选缓冲只在配置期分配，实时周期只写元素。
      const auto admittance_joints = static_cast<Eigen::Index>(joint_names_.size());
      admittance_cycle_input_.current_joint_positions =
        Eigen::VectorXd::Zero(admittance_joints);
      admittance_cycle_input_.reference_joint_positions =
        Eigen::VectorXd::Zero(admittance_joints);
      admittance_cycle_input_.reference_joint_velocities =
        Eigen::VectorXd::Zero(admittance_joints);
      admittance_cycle_input_.reference_joint_accelerations =
        Eigen::VectorXd::Zero(admittance_joints);
      admittance_candidate_command_.positions =
        Eigen::VectorXd::Zero(admittance_joints);
      admittance_candidate_command_.velocities =
        Eigen::VectorXd::Zero(admittance_joints);
      admittance_candidate_command_.accelerations =
        Eigen::VectorXd::Zero(admittance_joints);
      // 坐标系名称属于结构配置：只在非实时配置路径复制，实时快照只做定长拷贝。
      raw_wrench_frame_ = admittance_input_->raw_wrench_frame();
      compensated_wrench_frame_ = admittance_input_->compensated_wrench_frame();
      RCLCPP_INFO(
        get_node()->get_logger(),
        "JTAC 力输入: 原始 %s -> 补偿后控制输入 %s",
        raw_wrench_frame_.c_str(), compensated_wrench_frame_.c_str());
    }
    else
    {
      raw_wrench_frame_.clear();
      compensated_wrench_frame_.clear();
    }

    // 配置期是唯一允许整体替换运动参数的时刻：冻结当前版本前先清空延迟记录，
    // 并把导纳规则的实际版本写回，后续目标接收只使用新的三元版本。
    pending_motion_parameter_update_.store(false, std::memory_order_release);
    pending_stop_parameter_update_.store(false, std::memory_order_release);
    deferred_parameter_names_.clear();
    exit_requested_.store(false, std::memory_order_release);
    exit_phase_.store(static_cast<uint8_t>(ExitPhase::Idle), std::memory_order_release);
    exit_stop_confirmed_.store(false, std::memory_order_release);
    exit_goal_id_.store(0, std::memory_order_release);
    exit_detail_.clear();
    last_exit_phase_published_ = 255;
    last_exit_confirmed_published_ = false;
    last_exit_detail_published_.clear();
    admittance_parameter_version_.store(
      admittance_input_ != nullptr ? admittance_input_->parameter_version() : 0,
      std::memory_order_release);
    parameter_version_.fetch_add(1, std::memory_order_release);
    stop_parameter_version_.fetch_add(1, std::memory_order_release);
    trace_logging_enabled_.store(
      params_.trace_logging_enabled, std::memory_order_release);
    feedback_rate_hz_ = params_.feedback_rate_hz;
    diagnostic_rate_hz_ = params_.diagnostic_rate_hz;
    last_feedback_publish_ = std::chrono::steady_clock::time_point{};
    last_diagnostic_publish_ = std::chrono::steady_clock::time_point{};
    last_diagnostic_sequence_ = 0;
  }

  // 记录本次配置实际加载的参数与运行身份。该调用只发生在配置期；
  // 实时周期只读取预先复制的摘要/会话字段，不做参数查找或文件写入。
  build_configuration_record();

  // Action 接口：目标校验/接收在非实时回调；update() 只在周期边界消费已准备目标。
  action_server_ = rclcpp_action::create_server<FollowJointTrajectory>(
    get_node(), params_.action_name,
    std::bind(&MoonJtacController::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
    std::bind(&MoonJtacController::handle_cancel, this, std::placeholders::_1),
    std::bind(&MoonJtacController::handle_accepted, this, std::placeholders::_1));
  if (!action_server_)
  {
    RCLCPP_ERROR(get_node()->get_logger(), "无法创建 FollowJointTrajectory Action 服务");
    return controller_interface::CallbackReturn::ERROR;
  }

  // 结果发送独立于执行状态：定时器按目标槽位遍历待发送结果。
  // 反馈快照也由非实时侧发布，实时线程只写快照。
  completion_timer_ = get_node()->create_wall_timer(
    std::chrono::milliseconds(20), [this]() {
      // 反馈、结果发送和诊断消费共用一把非实时锁；非实时线程暂忙时，
      // 已决定的结果保留在账本 ResultReady 状态，等待下一次回调。
      std::lock_guard<std::mutex> lock(non_realtime_mutex_);
      // 空闲时应用上一个非实时周期接受的导纳参数；有活动目标时保持延迟。
      apply_parameters_if_idle_locked();
      publish_feedback_locked();
      publish_diagnostic_status_locked();
      // 终态结果发送与反馈/诊断限频无关：即使两者关闭，结果仍在这里发送。
      // 退出状态必须在目标终态发送之后发布，入口不会在结果之前卸载。
      deliver_goal_results_locked();
      update_exit_state_locked();
      publish_traces_locked();
    });
  pending_goal_.writeFromNonRT(PendingGoal{});
  pending_cancel_.writeFromNonRT(PendingCancel{});
  last_consumed_cancel_ = 0;
  next_cancel_sequence_ = 1;
  reserved_goal_slot_ = GoalLedger::kInvalidSlot;
  reset_feedback_channels();
  for (auto & handle : goal_handles_)
  {
    handle.reset();
  }
  goal_ledger_.reset();
  current_goal_slot_ = GoalLedger::kInvalidSlot;
  current_trajectory_slot_ = 0;
  last_consumed_request_ = 0;
  goal_active_.store(false);
  state_machine_.reset();
  trace_buffer_.reset();
  cycle_sequence_ = 0;
  reset_cycle_timing();
  last_reported_trace_drops_ = 0;
  next_command_sequence_ = 1;
  written_command_sequence_ = 0;
  written_command_hash_ = 0;
  written_command_position0_ = 0.0;
  configured_ = true;
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn MoonJtacController::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!configured_)
  {
    return controller_interface::CallbackReturn::ERROR;
  }
  RCLCPP_INFO(
    get_node()->get_logger(),
    "[配置记录] 激活 名称=\"%s\" 会话=%s 参数摘要=%s 来源=\"%s\" 代码版本=%s",
    configuration_name_.c_str(), configuration_session_id_.c_str(),
    configuration_parameter_digest_.c_str(), configuration_source_.c_str(),
    configuration_code_version_.c_str());
  // 激活时再发布一次，确保晚启动的手动客户端也能从锁存话题读取身份。
  publish_configuration_status(current_configuration_record());
  position_state_.clear();
  velocity_state_.clear();
  position_command_.clear();
  if (
    !controller_interface::get_ordered_interfaces(
      state_interfaces_, joint_names_, hardware_interface::HW_IF_POSITION, position_state_) ||
    !controller_interface::get_ordered_interfaces(
      command_interfaces_, joint_names_, hardware_interface::HW_IF_POSITION, position_command_))
  {
    RCLCPP_ERROR(get_node()->get_logger(), "位置状态/命令接口数量与关节数不一致");
    return controller_interface::CallbackReturn::ERROR;
  }
  // 速度状态接口可选：声明了就必须能按关节顺序认领；否则容差检查改用差分估计。
  const bool velocity_configured =
    std::find(
      state_interface_types_.begin(), state_interface_types_.end(),
      hardware_interface::HW_IF_VELOCITY) != state_interface_types_.end();
  if (
    velocity_configured &&
    !controller_interface::get_ordered_interfaces(
      state_interfaces_, joint_names_, hardware_interface::HW_IF_VELOCITY, velocity_state_))
  {
    RCLCPP_ERROR(get_node()->get_logger(), "速度状态接口数量与关节数不一致");
    return controller_interface::CallbackReturn::ERROR;
  }
  // FT 接口在激活时认领；停用会释放，下一次激活重新认领六维与有效性接口。
  if (force_torque_sensor_ != nullptr)
  {
    std::string ft_error;
    if (!assign_ft_interfaces(ft_error))
    {
      RCLCPP_ERROR(get_node()->get_logger(), "%s", ft_error.c_str());
      return controller_interface::CallbackReturn::ERROR;
    }
  }

  initial_positions_.assign(joint_names_.size(), 0.0);
  initial_velocities_.assign(joint_names_.size(), 0.0);
  feedback_.assign(joint_names_.size(), 0.0);
  if (!read_joint_positions(initial_positions_))
  {
    RCLCPP_ERROR(get_node()->get_logger(), "激活时无法读取有效位置反馈");
    return controller_interface::CallbackReturn::ERROR;
  }
  // 激活时不能无条件假设机械臂静止：速度接口可用且实际速度在
  // start_velocity_tolerance 内，才发布可接管的静止状态。速度不可用或
  // 非有限时保持“未验证”，目标接收会拒绝，直到后续周期确认静止。
  const bool initial_velocity_valid =
    velocity_configured && read_joint_velocities(initial_velocities_);
  hold_positions_ = initial_positions_;
  command_positions_ = initial_positions_;
  command_velocities_.assign(joint_names_.size(), 0.0);
  command_accelerations_.assign(joint_names_.size(), 0.0);
  zero_velocity_.assign(joint_names_.size(), 0.0);
  zero_acceleration_.assign(joint_names_.size(), 0.0);
  last_written_positions_ = initial_positions_;
  endpoint_positions_ = initial_positions_;
  endpoint_velocities_.assign(joint_names_.size(), 0.0);
  previous_feedback_ = initial_positions_;
  feedback_velocity_estimate_.assign(joint_names_.size(), 0.0);
  feedback_velocity_valid_ = false;
  feedback_ = initial_positions_;
  if (initial_velocity_valid)
  {
    actual_velocities_ = initial_velocities_;
    velocity_source_ = VelocitySource::Hardware;
  }
  else
  {
    actual_velocities_.assign(joint_names_.size(), 0.0);
    velocity_source_ = VelocitySource::Unavailable;
  }
  position_error_buffer_.assign(joint_names_.size(), 0.0);
  velocity_error_buffer_.assign(joint_names_.size(), 0.0);

  // 参考与候选缓冲在激活时一次性分配；实时周期只写元素。
  reference_positions_ = initial_positions_;
  reference_velocities_.assign(joint_names_.size(), 0.0);
  reference_accelerations_.assign(joint_names_.size(), 0.0);
  reference_point_.positions = initial_positions_;
  reference_point_.velocities.assign(joint_names_.size(), 0.0);
  reference_point_.accelerations.assign(joint_names_.size(), 0.0);
  candidate_point_.positions = initial_positions_;
  candidate_point_.velocities.assign(joint_names_.size(), 0.0);
  candidate_point_.accelerations.assign(joint_names_.size(), 0.0);
  current_state_point_.positions = initial_positions_;
  measured_wrench_ = geometry_msgs::msg::Wrench{};
  reference_acceleration_source_ = ReferenceAccelerationSource::None;
  reference_acceleration_valid_ = false;
  admittance_candidate_prepared_ = false;

  // 本实例自己的命令历史与输出缓冲；不与其它控制器实例共享。
  output_command_.positions = initial_positions_;
  output_command_.velocities = zero_velocity_;
  output_command_.accelerations = zero_acceleration_;
  last_commanded_ = output_command_;
  admittance_controller::ensure_command_history_storage(
    command_history_, joint_names_.size());
  admittance_controller::ensure_command_history_storage(
    candidate_history_, joint_names_.size());
  // 命令历史描述控制器自己的保持命令（位置=激活位置、速度=0）。
  // 实际机械臂是否静止由速度反馈单独验证；命令基准不能替代接管检查。
  admittance_controller::establish_command_history_baseline(
    command_history_, initial_positions_, joint_names_.size(), true);
  command_baseline_ready_ = true;

  // 停止闭环缓冲在激活时一次性分配；实时周期只写元素。
  stop_target_position_.assign(joint_names_.size(), 0.0);
  stop_endpoint_position_.assign(joint_names_.size(), 0.0);
  stop_positions_ = initial_positions_;
  stop_velocities_.assign(joint_names_.size(), 0.0);
  stop_accelerations_.assign(joint_names_.size(), 0.0);
  reset_stop_runtime();

  current_goal_slot_ = GoalLedger::kInvalidSlot;
  current_trajectory_slot_ = 0;
  reserved_goal_slot_ = GoalLedger::kInvalidSlot;
  last_consumed_request_ = 0;
  next_cancel_sequence_ = 1;
  last_consumed_cancel_ = 0;
  pending_goal_.writeFromNonRT(PendingGoal{});
  pending_cancel_.writeFromNonRT(PendingCancel{});
  next_feedback_sequence_ = 1;
  reset_feedback_channels();
  goal_active_.store(false);
  last_feedback_publish_ = std::chrono::steady_clock::time_point{};
  last_diagnostic_publish_ = std::chrono::steady_clock::time_point{};
  last_diagnostic_sequence_ = 0;

  trace_buffer_.reset();
  cycle_sequence_ = 0;
  reset_cycle_timing();
  last_reported_trace_drops_ = 0;
  next_command_sequence_ = 1;
  written_command_sequence_ = 0;
  written_command_hash_ = 0;
  written_command_position0_ = 0.0;

  state_machine_.reset();
  admittance_controller::TransitionConditions conditions;
  conditions.baseline_ready = true;
  state_machine_.handle(admittance_controller::ExecutionEvent::BaselineEstablished, conditions);
  if (state_machine_.state() != admittance_controller::ExecutionState::Hold)
  {
    return controller_interface::CallbackReturn::ERROR;
  }
  // 发布激活时刻的完整接管状态；速度不可用时该快照明确标记 invalid。
  publish_takeover_state();
  active_.store(true);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn MoonJtacController::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  active_.store(false);
  {
    // 生命周期切换与非实时结果发送串行化：先发送已决定的结果并确认发送，
    // 再清理槽位；不留下“已发送但资源已回收”的窗口。
    std::lock_guard<std::mutex> lock(non_realtime_mutex_);
    abort_active_goal();
    deliver_goal_results_locked();
    // 停用前把最后几个周期的轨迹记录刷出，避免诊断信息随槽位一起清空。
    publish_traces_locked();
    on_deactivate_cleanup();
  }
  configured_ = true;
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn MoonJtacController::on_cleanup(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  {
    std::lock_guard<std::mutex> lock(non_realtime_mutex_);
    abort_active_goal();
    deliver_goal_results_locked();
    publish_traces_locked();
    on_deactivate_cleanup();
  }
  if (completion_timer_)
  {
    completion_timer_->cancel();
  }
  completion_timer_.reset();
  action_server_.reset();
  configured_ = false;
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn MoonJtacController::on_error(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  {
    std::lock_guard<std::mutex> lock(non_realtime_mutex_);
    abort_active_goal();
    deliver_goal_results_locked();
    publish_traces_locked();
    on_deactivate_cleanup();
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

void MoonJtacController::abort_active_goal()
{
  const size_t slot = goal_ledger_.active_slot();
  if (slot == GoalLedger::kInvalidSlot)
  {
    return;
  }
  goal_ledger_.mark_waiting_stop_result(slot);
  // 停用/切错不能确认硬件已经停止：终态 Aborted，停止失败单独保存。
  goal_ledger_.finish_with_stop_failure(
    slot, admittance_controller::StopReason::None,
    admittance_controller::StopReason::Deactivated);
  if (current_goal_slot_ == slot)
  {
    current_goal_slot_ = GoalLedger::kInvalidSlot;
  }
  goal_active_.store(false);
}

void MoonJtacController::on_deactivate_cleanup()
{
  if (force_torque_sensor_ != nullptr)
  {
    force_torque_sensor_->release_interfaces();
  }
  ft_valid_state_.reset();
  ft_age_state_.reset();
  ft_sequence_state_.reset();
  ft_freshness_valid_ = false;
  admittance_candidate_prepared_ = false;
  feedback_velocity_valid_ = false;
  active_.store(false);
  pending_goal_.writeFromNonRT(PendingGoal{});
  pending_cancel_.writeFromNonRT(PendingCancel{});
  current_goal_slot_ = GoalLedger::kInvalidSlot;
  current_trajectory_slot_ = 0;
  reserved_goal_slot_ = GoalLedger::kInvalidSlot;
  last_consumed_request_ = 0;
  next_cancel_sequence_ = 1;
  last_consumed_cancel_ = 0;
  next_feedback_sequence_ = 1;
  reset_feedback_channels();
  goal_active_.store(false);
  last_feedback_publish_ = std::chrono::steady_clock::time_point{};
  last_diagnostic_publish_ = std::chrono::steady_clock::time_point{};
  last_diagnostic_sequence_ = 0;
  goal_ledger_.reset();
  for (auto & handle : goal_handles_)
  {
    handle.reset();
  }
  trace_buffer_.reset();
  cycle_sequence_ = 0;
  reset_cycle_timing();
  last_reported_trace_drops_ = 0;
  next_command_sequence_ = 1;
  written_command_sequence_ = 0;
  written_command_hash_ = 0;
  written_command_position0_ = 0.0;
  state_machine_.reset();
  command_baseline_ready_ = false;
  endpoint_positions_.clear();
  endpoint_velocities_.clear();
  previous_feedback_.clear();
  feedback_velocity_estimate_.clear();
  feedback_velocity_valid_ = false;
  actual_velocities_.clear();
  position_error_buffer_.clear();
  velocity_error_buffer_.clear();
  velocity_source_ = VelocitySource::Unavailable;
  velocity_state_.clear();
  reset_stop_runtime();
  stop_target_position_.clear();
  stop_endpoint_position_.clear();
  stop_positions_.clear();
  stop_velocities_.clear();
  stop_accelerations_.clear();
  command_history_ = admittance_controller::CommandHistory{};
  candidate_history_ = admittance_controller::CommandHistory{};
  output_command_ = trajectory_msgs::msg::JointTrajectoryPoint{};
  last_commanded_ = trajectory_msgs::msg::JointTrajectoryPoint{};
  position_state_.clear();
  position_command_.clear();
}

bool MoonJtacController::read_joint_positions(std::vector<double> & positions) const
{
  if (positions.size() != joint_names_.size() || position_state_.size() != joint_names_.size())
  {
    return false;
  }
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    positions[i] = position_state_[i].get().get_value();
    if (!std::isfinite(positions[i]))
    {
      return false;
    }
  }
  return true;
}

bool MoonJtacController::read_joint_velocities(std::vector<double> & velocities) const
{
  if (
    velocities.size() != joint_names_.size() ||
    velocity_state_.size() != joint_names_.size())
  {
    return false;
  }
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    velocities[i] = velocity_state_[i].get().get_value();
    if (!std::isfinite(velocities[i]))
    {
      return false;
    }
  }
  return true;
}

bool MoonJtacController::write_joint_positions(const std::vector<double> & positions)
{
  if (positions.size() != joint_names_.size() || position_command_.size() != joint_names_.size())
  {
    return false;
  }
  // 先整体校验，再写接口：非有限值或尺寸错误不能造成部分关节已更新。
  for (const double position : positions)
  {
    if (!std::isfinite(position))
    {
      return false;
    }
  }
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    position_command_[i].get().set_value(positions[i]);
  }
  last_written_positions_ = positions;
  return true;
}

bool MoonJtacController::sample_reference(
  const PreparedTrajectory & trajectory, double time,
  std::vector<double> & position, std::vector<double> & velocity,
  std::vector<double> & acceleration, size_t & segment_index,
  bool & at_trajectory_end, ReferenceAccelerationSource * acceleration_source)
{
  return sampler_.sample_into(
    trajectory, time, position, velocity, acceleration, segment_index,
    at_trajectory_end, acceleration_source);
}

bool MoonJtacController::write_checked_command(
  const std::vector<double> & positions, const std::vector<double> & velocities,
  const std::vector<double> & accelerations, double dt, bool require_normal_tracking,
  admittance_controller::FaultDetail & detail)
{
  detail = admittance_controller::FaultDetail{};
  const size_t joint_count = joint_names_.size();
  if (
    positions.size() != joint_count || velocities.size() != joint_count ||
    accelerations.size() != joint_count)
  {
    detail.reason = admittance_controller::StopReason::InvalidInput;
    detail.status = admittance_controller::CheckStatus::InputError;
    return false;
  }

  // 输出缓冲在激活时预分配，周期内只复制元素。
  std::copy(positions.begin(), positions.end(), output_command_.positions.begin());
  std::copy(velocities.begin(), velocities.end(), output_command_.velocities.begin());
  std::copy(
    accelerations.begin(), accelerations.end(), output_command_.accelerations.begin());

  // 使用公共库的同一份命令历史与最终检查实现。
  admittance_controller::compute_candidate_command_history(
    admittance_controller::mutable_view(output_command_), command_history_,
    command_limits_, joint_count, dt, candidate_history_);

  // 正常跟踪候选还必须满足“从该候选状态出发仍能在停止边界前停住”。
  // 这是对接下来一段运动的可行性约束，不能等到越界后再停止。
  // 停止/保持候选不重复做该检查：它们本身就是停止策略的输出。
  if (require_normal_tracking && stop_configured_)
  {
    admittance_controller::BrakeFeasibilityInput brake_input;
    brake_input.num_joints = joint_count;
    brake_input.position = &candidate_history_.position;
    brake_input.velocity = &candidate_history_.velocity;
    brake_input.lower = &stop_lower_;
    brake_input.upper = &stop_upper_;
    brake_input.deceleration = &stop_deceleration_;
    brake_input.position_margin = &stop_position_margin_;
    brake_input.following_error = &stop_following_error_;
    brake_input.acceleration_limit = &limits_.max_acceleration;
    brake_input.acceleration_limit_enabled =
      limits_.max_acceleration.size() == joint_count;
    brake_input.velocity_step_limit = nullptr;
    brake_input.velocity_step_limit_enabled = false;
    brake_input.settle_duration = stop_settle_duration_;
    brake_input.timeout = stop_timeout_;
    brake_input.dt = dt;
    if (!admittance_controller::check_brake_feasibility(brake_input, detail))
    {
      return false;
    }
  }

  admittance_controller::FinalCommandCheckContext context;
  context.num_joints = joint_count;
  context.dt = dt;
  context.limits = &command_limits_;
  context.last_commanded = admittance_controller::view(last_commanded_);
  context.history = &command_history_;
  context.candidate_history = &candidate_history_;
  context.command_baseline_valid = command_baseline_ready_;
  context.normal_tracking_allowed =
    state_machine_.state() == admittance_controller::ExecutionState::Running;
  context.require_normal_tracking = require_normal_tracking;
  context.reference_acceleration_available = true;
  context.command_acceleration_trustworthy = true;
  detail = admittance_controller::check_final_command(
    admittance_controller::view(output_command_), context);
  if (detail.reason != admittance_controller::StopReason::None)
  {
    return false;
  }

  if (!write_joint_positions(output_command_.positions))
  {
    detail.reason = admittance_controller::StopReason::WriteFailure;
    detail.status = admittance_controller::CheckStatus::ExecutionError;
    return false;
  }
  // 写入成功后才提交候选历史与最后命令快照。
  admittance_controller::copy_command_history(
    command_history_, candidate_history_, joint_count);
  // 记录“实际写入”的命令身份，供非实时诊断日志对照；不参与控制。
  written_command_sequence_ = next_command_sequence_++;
  written_command_hash_ = command_hash(output_command_);
  written_command_position0_ =
    output_command_.positions.empty() ? 0.0 : output_command_.positions.front();
  // 只复制数值向量，避免在实时线程复制消息头中的字符串。
  std::copy(
    output_command_.positions.begin(), output_command_.positions.end(),
    last_commanded_.positions.begin());
  std::copy(
    output_command_.velocities.begin(), output_command_.velocities.end(),
    last_commanded_.velocities.begin());
  std::copy(
    output_command_.accelerations.begin(), output_command_.accelerations.end(),
    last_commanded_.accelerations.begin());
  return true;
}


bool MoonJtacController::prepare_normal_candidate(
  const rclcpp::Duration & period, ExecutionTrace & trace,
  admittance_controller::FaultDetail & detail)
{
  detail = admittance_controller::FaultDetail{};
  admittance_candidate_prepared_ = false;
  const size_t joint_count = joint_names_.size();
  trace.admittance_enabled = admittance_enabled_;
  trace.admittance_candidate_prepared = false;
  trace.reference_acceleration_valid = reference_acceleration_valid_;
  trace.reference_acceleration_source =
    static_cast<uint8_t>(reference_acceleration_source_);

  if (
    reference_positions_.size() != joint_count ||
    reference_velocities_.size() != joint_count ||
    reference_accelerations_.size() != joint_count ||
    reference_point_.positions.size() != joint_count ||
    reference_point_.velocities.size() != joint_count ||
    reference_point_.accelerations.size() != joint_count ||
    command_positions_.size() != joint_count ||
    command_velocities_.size() != joint_count ||
    command_accelerations_.size() != joint_count)
  {
    detail.reason = admittance_controller::StopReason::InvalidInput;
    detail.status = admittance_controller::CheckStatus::InputError;
    return false;
  }
  trace.reference_position0 = reference_positions_[0];
  trace.reference_velocity0 = reference_velocities_[0];
  trace.reference_acceleration0 = reference_accelerations_[0];

  // 参考点与本周期的 q/v/a 完全同源；摘要用于与最终命令逐周期对照。
  std::copy(
    reference_positions_.begin(), reference_positions_.end(),
    reference_point_.positions.begin());
  std::copy(
    reference_velocities_.begin(), reference_velocities_.end(),
    reference_point_.velocities.begin());
  std::copy(
    reference_accelerations_.begin(), reference_accelerations_.end(),
    reference_point_.accelerations.begin());
  trace.reference_hash = command_hash(reference_point_);

  if (!admittance_enabled_ || admittance_input_ == nullptr)
  {
    // 导纳关闭：正常候选直接由名义轨迹生成，后面仍走全部最终检查。
    std::copy(
      reference_positions_.begin(), reference_positions_.end(),
      command_positions_.begin());
    std::copy(
      reference_velocities_.begin(), reference_velocities_.end(),
      command_velocities_.begin());
    std::copy(
      reference_accelerations_.begin(), reference_accelerations_.end(),
      command_accelerations_.begin());
    trace.correction_position0 = 0.0;
    trace.correction_velocity0 = 0.0;
    trace.correction_acceleration0 = 0.0;
    return true;
  }

  // FT 有效性是独立输入：必须在读取六维力之前判断。冻结通信但保留有限
  // 旧值时，valid/age 会明确失效；不通过“数值是否变化”猜测。
  // 空 ft_sensor.name 只用于单元测试注入的假实现，此时没有硬件 FT 输入。
  if (force_torque_sensor_ != nullptr && !read_ft_freshness(detail))
  {
    trace.check_joint = -1;
    trace.check_component = detail.component;
    trace.check_value = detail.value;
    trace.check_limit = detail.limit;
    trace.reason = static_cast<int32_t>(detail.reason);
    return false;
  }

  if (
    !reference_acceleration_valid_ ||
    reference_point_.positions.size() != joint_count ||
    reference_point_.velocities.size() != joint_count ||
    reference_point_.accelerations.size() != joint_count ||
    candidate_point_.positions.size() != joint_count ||
    candidate_point_.velocities.size() != joint_count ||
    candidate_point_.accelerations.size() != joint_count ||
    current_state_point_.positions.size() != joint_count ||
    feedback_.size() != joint_count)
  {
    detail.reason = admittance_controller::StopReason::InvalidInput;
    detail.status = admittance_controller::CheckStatus::InputError;
    trace.check_joint = -1;
    trace.check_component = -1;
    trace.check_value = 0.0;
    trace.check_limit = 0.0;
    admittance_input_->discard_candidate();
    return false;
  }

  std::copy(
    feedback_.begin(), feedback_.end(), current_state_point_.positions.begin());

  if (force_torque_sensor_ != nullptr)
  {
    force_torque_sensor_->get_values_as_message(measured_wrench_);
  }
  else
  {
    // 测试注入路径：显式传入零力，而不是读取未认领的接口。
    measured_wrench_ = geometry_msgs::msg::Wrench{};
  }

  // ROS 消息 -> 纯周期输入；配置期已按关节数预分配，这里只写元素。
  const auto admittance_joints = static_cast<Eigen::Index>(joint_count);
  admittance_cycle_input_.current_joint_positions = Eigen::Map<const Eigen::VectorXd>(
    current_state_point_.positions.data(), admittance_joints);
  admittance_cycle_input_.reference_joint_positions = Eigen::Map<const Eigen::VectorXd>(
    reference_point_.positions.data(), admittance_joints);
  admittance_cycle_input_.reference_joint_velocities = Eigen::Map<const Eigen::VectorXd>(
    reference_point_.velocities.data(), admittance_joints);
  admittance_cycle_input_.reference_joint_accelerations = Eigen::Map<const Eigen::VectorXd>(
    reference_point_.accelerations.data(), admittance_joints);
  admittance_cycle_input_.measured_wrench <<
    measured_wrench_.force.x, measured_wrench_.force.y, measured_wrench_.force.z,
    measured_wrench_.torque.x, measured_wrench_.torque.y, measured_wrench_.torque.z;

  auto reason = admittance_input_->prepare(
    admittance_cycle_input_, period.seconds(), admittance_candidate_command_);
  if (reason == admittance_controller::StopReason::None)
  {
    const auto & command = admittance_candidate_command_;
    if (
      command.positions.size() != admittance_joints ||
      command.velocities.size() != admittance_joints ||
      command.accelerations.size() != admittance_joints)
    {
      admittance_input_->discard_candidate();
      reason = admittance_controller::StopReason::InvalidInput;
    }
    else
    {
      for (size_t i = 0; i < joint_count; ++i)
      {
        const auto idx = static_cast<Eigen::Index>(i);
        candidate_point_.positions[i] = command.positions[idx];
        candidate_point_.velocities[i] = command.velocities[idx];
        candidate_point_.accelerations[i] = command.accelerations[idx];
      }
    }
  }
  // 本周期确实调用了真实导纳规则：保存原始/补偿后输入和变换状态。
  admittance_input_->last_wrench_sample(wrench_sample_);
  admittance_input_->last_transform(transform_sample_);
  wrench_sample_fresh_ = true;
  if (reason == admittance_controller::StopReason::None &&
    !check_force_exit(wrench_sample_, detail))
  {
    trace.check_joint = detail.joint;
    trace.check_component = detail.component;
    trace.check_value = detail.value;
    trace.check_limit = detail.limit;
    trace.reason = static_cast<int32_t>(detail.reason);
    admittance_input_->discard_candidate();
    return false;
  }
  if (reason != admittance_controller::StopReason::None)
  {
    detail = admittance_input_->last_fault_detail();
    if (detail.reason == admittance_controller::StopReason::None)
    {
      detail.reason = reason;
      detail.status = admittance_controller::check_status_for_reason(reason);
    }
    // 把导纳规则的故障位置带入非实时诊断 trace：否则只剩一个 InvalidInput，
    // 无法区分是参数、变换、力输入还是核心数值失败。
    trace.check_joint = detail.joint;
    trace.check_component = detail.component;
    trace.check_value = detail.value;
    trace.check_limit = detail.limit;
    admittance_input_->discard_candidate();
    return false;
  }

  std::copy(
    candidate_point_.positions.begin(), candidate_point_.positions.end(),
    command_positions_.begin());
  std::copy(
    candidate_point_.velocities.begin(), candidate_point_.velocities.end(),
    command_velocities_.begin());
  std::copy(
    candidate_point_.accelerations.begin(), candidate_point_.accelerations.end(),
    command_accelerations_.begin());

  trace.correction_position0 = command_positions_[0] - reference_positions_[0];
  trace.correction_velocity0 = command_velocities_[0] - reference_velocities_[0];
  trace.correction_acceleration0 =
    command_accelerations_[0] - reference_accelerations_[0];
  admittance_candidate_prepared_ = true;
  trace.admittance_candidate_prepared = true;
  return true;
}

bool MoonJtacController::prepare_endpoint_candidate(
  const rclcpp::Duration & period, ExecutionTrace & trace,
  admittance_controller::FaultDetail & detail)
{
  detail = admittance_controller::FaultDetail{};
  admittance_candidate_prepared_ = false;
  const size_t joint_count = joint_names_.size();
  if (
    endpoint_positions_.size() != joint_count ||
    reference_positions_.size() != joint_count ||
    reference_velocities_.size() != joint_count ||
    reference_accelerations_.size() != joint_count ||
    !all_finite(endpoint_positions_))
  {
    detail.reason = admittance_controller::StopReason::InvalidInput;
    detail.status = admittance_controller::CheckStatus::InputError;
    return false;
  }

  // 不调用 TrajectorySampler：tau 已到 T，名义终点固定，绝不外推。
  // 速度/加速度显式为零并标明来源，避免把“没有采样”伪装成参考导数为零。
  std::copy(
    endpoint_positions_.begin(), endpoint_positions_.end(),
    reference_positions_.begin());
  std::fill(reference_velocities_.begin(), reference_velocities_.end(), 0.0);
  std::fill(reference_accelerations_.begin(), reference_accelerations_.end(), 0.0);
  reference_acceleration_source_ = ReferenceAccelerationSource::HoldConstant;
  reference_acceleration_valid_ = true;
  trace.sampled = false;
  trace.admittance_enabled = admittance_enabled_;
  return prepare_normal_candidate(period, trace, detail);
}

void MoonJtacController::update_feedback_velocity_estimate(double dt)
{
  const size_t joint_count = joint_names_.size();
  const bool have_history = feedback_velocity_valid_;
  difference_velocity_current_valid_ = false;
  if (
    feedback_.size() != joint_count || previous_feedback_.size() != joint_count ||
    feedback_velocity_estimate_.size() != joint_count || dt <= 0.0)
  {
    feedback_velocity_valid_ = false;
    return;
  }
  if (have_history)
  {
    for (size_t joint = 0; joint < joint_count; ++joint)
    {
      feedback_velocity_estimate_[joint] =
        (feedback_[joint] - previous_feedback_[joint]) / dt;
    }
    difference_velocity_current_valid_ = true;
  }
  else
  {
    // 首个周期没有上一帧，不能把补零值当作“已测得速度”。
    std::fill(feedback_velocity_estimate_.begin(), feedback_velocity_estimate_.end(), 0.0);
  }
  std::copy(feedback_.begin(), feedback_.end(), previous_feedback_.begin());
  feedback_velocity_valid_ = true;
}

void MoonJtacController::update_actual_velocity()
{
  const size_t joint_count = joint_names_.size();
  velocity_source_ = VelocitySource::Unavailable;
  if (actual_velocities_.size() != joint_count)
  {
    return;
  }
  // 硬件速度优先；不可用或非有限时退回有效的差分估计。
  if (
    velocity_state_.size() == joint_count &&
    read_joint_velocities(actual_velocities_))
  {
    velocity_source_ = VelocitySource::Hardware;
    return;
  }
  if (
    difference_velocity_current_valid_ &&
    feedback_velocity_estimate_.size() == joint_count)
  {
    std::copy(
      feedback_velocity_estimate_.begin(), feedback_velocity_estimate_.end(),
      actual_velocities_.begin());
    velocity_source_ = VelocitySource::Difference;
    return;
  }
  // 保持 Unavailable；不把零填充写成有效速度。
}

namespace
{
int check_status_code(admittance_controller::CheckStatus status)
{
  switch (status)
  {
    case admittance_controller::CheckStatus::Pass:
      return 1;
    case admittance_controller::CheckStatus::ConstraintViolation:
      return 2;
    default:
      return 3;
  }
}

admittance_controller::StopReason status_reason(
  admittance_controller::CheckStatus status,
  admittance_controller::StopReason violation_reason)
{
  if (status == admittance_controller::CheckStatus::InputError)
  {
    return admittance_controller::StopReason::InvalidInput;
  }
  if (status == admittance_controller::CheckStatus::NotReady)
  {
    return admittance_controller::StopReason::ToleranceUnavailable;
  }
  return violation_reason;
}

void apply_check_result(
  const ToleranceCheckResult & result,
  admittance_controller::StopReason reason,
  admittance_controller::FaultDetail & detail)
{
  detail = admittance_controller::FaultDetail{};
  detail.reason = status_reason(result.status, reason);
  detail.status = result.status;
  detail.joint = result.joint;
  detail.value = result.error;
  detail.limit = result.limit;
  detail.constraint = result.component;
}

void fill_trace_check(const ToleranceCheckResult & result, ExecutionTrace & trace)
{
  trace.check_joint = result.joint;
  trace.check_component = static_cast<int32_t>(result.component);
  trace.check_value = result.error;
  trace.check_limit = result.limit;
}
}  // namespace

bool MoonJtacController::check_path_tolerance(
  const GoalContext & context, const std::vector<double> & reference_position,
  const std::vector<double> & reference_velocity, ExecutionTrace & trace,
  admittance_controller::FaultDetail & detail)
{
  detail = admittance_controller::FaultDetail{};
  const size_t joint_count = joint_names_.size();
  if (
    context.tolerances.path.size() != joint_count ||
    reference_position.size() != joint_count ||
    reference_velocity.size() != joint_count || feedback_.size() != joint_count ||
    position_error_buffer_.size() != joint_count ||
    velocity_error_buffer_.size() != joint_count)
  {
    detail.reason = admittance_controller::StopReason::InvalidInput;
    detail.status = admittance_controller::CheckStatus::InputError;
    trace.path_check = 3;
    return false;
  }
  if (!any_tolerance_enabled(context.tolerances.path))
  {
    trace.path_check = 0;
    return true;
  }
  for (size_t joint = 0; joint < joint_count; ++joint)
  {
    position_error_buffer_[joint] = joint_error(
      feedback_[joint] - reference_position[joint],
      context.tolerances.path[joint].continuous);
    velocity_error_buffer_[joint] =
      actual_velocities_.size() == joint_count
        ? actual_velocities_[joint] - reference_velocity[joint]
        : 0.0;
  }
  trace.path_error0 = position_error_buffer_[0];
  const bool velocity_available =
    velocity_source_ != VelocitySource::Unavailable &&
    actual_velocities_.size() == joint_count;
  const auto result = check_tolerances(
    context.tolerances.path, position_error_buffer_,
    velocity_available ? &velocity_error_buffer_ : nullptr,
    admittance_controller::ConstraintType::PathPosition,
    admittance_controller::ConstraintType::PathVelocity);
  trace.path_check = check_status_code(result.status);
  if (result.status == admittance_controller::CheckStatus::Pass)
  {
    return true;
  }
  apply_check_result(
    result, admittance_controller::StopReason::PathToleranceViolation, detail);
  fill_trace_check(result, trace);
  return false;
}

bool MoonJtacController::check_following_protection(
  const GoalContext & context, ExecutionTrace & trace,
  admittance_controller::FaultDetail & detail)
{
  detail = admittance_controller::FaultDetail{};
  const size_t joint_count = joint_names_.size();
  if (
    context.tolerances.following.size() != joint_count ||
    last_written_positions_.size() != joint_count || feedback_.size() != joint_count ||
    position_error_buffer_.size() != joint_count)
  {
    detail.reason = admittance_controller::StopReason::InvalidInput;
    detail.status = admittance_controller::CheckStatus::InputError;
    trace.following_check = 3;
    return false;
  }
  if (!any_tolerance_enabled(context.tolerances.following))
  {
    trace.following_check = 0;
    return true;
  }
  for (size_t joint = 0; joint < joint_count; ++joint)
  {
    // 与反馈时间对应的命令是上一周期已经写入的命令，不是本周期候选。
    position_error_buffer_[joint] = joint_error(
      feedback_[joint] - last_written_positions_[joint],
      context.tolerances.following[joint].continuous);
  }
  trace.following_error0 = position_error_buffer_[0];
  const auto result = check_tolerances(
    context.tolerances.following, position_error_buffer_, nullptr,
    admittance_controller::ConstraintType::FollowingPosition,
    admittance_controller::ConstraintType::None);
  trace.following_check = check_status_code(result.status);
  if (result.status == admittance_controller::CheckStatus::Pass)
  {
    return true;
  }
  apply_check_result(
    result, admittance_controller::StopReason::FollowingError, detail);
  fill_trace_check(result, trace);
  return false;
}

bool MoonJtacController::standard_goal_satisfied(
  const GoalContext & context, ExecutionTrace & trace,
  admittance_controller::FaultDetail & detail)
{
  detail = admittance_controller::FaultDetail{};
  const size_t joint_count = joint_names_.size();
  if (
    context.tolerances.goal.size() != joint_count ||
    endpoint_positions_.size() != joint_count ||
    endpoint_velocities_.size() != joint_count || feedback_.size() != joint_count ||
    position_error_buffer_.size() != joint_count ||
    velocity_error_buffer_.size() != joint_count)
  {
    detail.reason = admittance_controller::StopReason::InvalidInput;
    detail.status = admittance_controller::CheckStatus::InputError;
    trace.goal_check = 3;
    return false;
  }
  if (!any_tolerance_enabled(context.tolerances.goal))
  {
    trace.goal_check = 0;
    return true;
  }
  for (size_t joint = 0; joint < joint_count; ++joint)
  {
    position_error_buffer_[joint] = joint_error(
      feedback_[joint] - endpoint_positions_[joint],
      context.tolerances.goal[joint].continuous);
    velocity_error_buffer_[joint] =
      actual_velocities_.size() == joint_count
        ? actual_velocities_[joint] - endpoint_velocities_[joint]
        : 0.0;
  }
  trace.goal_position_error = 0.0;
  trace.goal_velocity_error = 0.0;
  for (size_t joint = 0; joint < joint_count; ++joint)
  {
    trace.goal_position_error =
      std::max(trace.goal_position_error, std::abs(position_error_buffer_[joint]));
    trace.goal_velocity_error = std::max(
      trace.goal_velocity_error,
      actual_velocities_.size() == joint_count
        ? std::abs(velocity_error_buffer_[joint])
        : 0.0);
  }
  const bool velocity_available =
    velocity_source_ != VelocitySource::Unavailable &&
    actual_velocities_.size() == joint_count;
  const auto result = check_tolerances(
    context.tolerances.goal, position_error_buffer_,
    velocity_available ? &velocity_error_buffer_ : nullptr,
    admittance_controller::ConstraintType::GoalPosition,
    admittance_controller::ConstraintType::GoalVelocity);
  trace.goal_check = check_status_code(result.status);
  if (result.status == admittance_controller::CheckStatus::Pass)
  {
    return true;
  }
  apply_check_result(
    result, admittance_controller::StopReason::GoalToleranceViolation, detail);
  fill_trace_check(result, trace);
  trace.goal_worst_joint = result.joint;
  return false;
}

bool MoonJtacController::completion_conditions_satisfied(
  const GoalContext & context, ExecutionTrace & trace,
  admittance_controller::FaultDetail & detail)
{
  detail = admittance_controller::FaultDetail{};
  const size_t joint_count = joint_names_.size();
  if (
    context.tolerances.completion.size() != joint_count ||
    endpoint_positions_.size() != joint_count ||
    last_written_positions_.size() != joint_count ||
    position_error_buffer_.size() != joint_count ||
    velocity_error_buffer_.size() != joint_count)
  {
    detail.reason = admittance_controller::StopReason::InvalidInput;
    detail.status = admittance_controller::CheckStatus::InputError;
    trace.completion_check = 3;
    return false;
  }
  if (!any_tolerance_enabled(context.tolerances.completion))
  {
    trace.completion_check = 0;
    return true;
  }
  for (size_t joint = 0; joint < joint_count; ++joint)
  {
    // 项目附加条件：停止点（最后已写命令）必须落在名义终点附近；
    // 实际速度必须足够低，不能因为“目标位置满足”就视为已经停止。
    position_error_buffer_[joint] = joint_error(
      last_written_positions_[joint] - endpoint_positions_[joint],
      context.tolerances.completion[joint].continuous);
    velocity_error_buffer_[joint] =
      actual_velocities_.size() == joint_count ? actual_velocities_[joint] : 0.0;
  }
  const bool velocity_available =
    velocity_source_ != VelocitySource::Unavailable &&
    actual_velocities_.size() == joint_count;
  const auto result = check_tolerances(
    context.tolerances.completion, position_error_buffer_,
    velocity_available ? &velocity_error_buffer_ : nullptr,
    admittance_controller::ConstraintType::CompletionCommandPosition,
    admittance_controller::ConstraintType::CompletionVelocity);
  trace.completion_check = check_status_code(result.status);
  if (result.status == admittance_controller::CheckStatus::Pass)
  {
    return true;
  }
  apply_check_result(
    result, admittance_controller::StopReason::CompletionConditionNotSatisfied,
    detail);
  fill_trace_check(result, trace);
  return false;
}

MoonJtacController::EndpointWaitLimit MoonJtacController::endpoint_wait_limit(
  const GoalContext & context) const
{
  EndpointWaitLimit limit;
  const double action_limit = context.tolerances.action_goal_time_tolerance;
  const double completion_limit = context.tolerances.completion_timeout;
  if (action_limit > 0.0 && (completion_limit <= 0.0 || action_limit <= completion_limit))
  {
    limit.seconds = action_limit;
    limit.reason = admittance_controller::StopReason::GoalTimeToleranceViolation;
  }
  else if (completion_limit > 0.0)
  {
    limit.seconds = completion_limit;
    limit.reason = admittance_controller::StopReason::GoalCompletionTimeout;
  }
  return limit;
}

bool MoonJtacController::establish_hold_baseline()
{
  const size_t joint_count = joint_names_.size();
  if (hold_positions_.size() != joint_count || last_written_positions_.size() != joint_count)
  {
    return false;
  }
  // 保持基准取最后实际写入的命令，而不是未提交的候选或理想终点。
  std::copy(
    last_written_positions_.begin(), last_written_positions_.end(),
    hold_positions_.begin());
  if (admittance_input_ != nullptr && !admittance_input_->reset_for_hold(hold_positions_))
  {
    return false;
  }
  return true;
}

void MoonJtacController::finish_goal(
  GoalOutcome outcome, admittance_controller::StopReason reason,
  const admittance_controller::FaultDetail * detail)
{
  if (current_goal_slot_ == GoalLedger::kInvalidSlot)
  {
    return;
  }
  // finish 把槽位从 Active 变为 ResultReady：运动输出权立即释放，旧结果
  // 继续占用自己的槽位等待非实时发送。新目标不必等网络结果即可入账。
  auto * context = goal_ledger_.context(current_goal_slot_);
  if (context != nullptr && detail != nullptr)
  {
    context->result_detail = *detail;
  }
  goal_ledger_.finish(current_goal_slot_, outcome, reason);
  current_goal_slot_ = GoalLedger::kInvalidSlot;
  goal_active_.store(false);
}

void MoonJtacController::finish_goal_with_stop_failure(
  admittance_controller::StopReason task_reason,
  admittance_controller::StopReason stop_reason,
  const admittance_controller::FaultDetail & stop_detail)
{
  if (current_goal_slot_ == GoalLedger::kInvalidSlot)
  {
    return;
  }
  auto * context = goal_ledger_.context(current_goal_slot_);
  if (context != nullptr)
  {
    context->stop_failure_detail = stop_detail;
  }
  goal_ledger_.finish_with_stop_failure(
    current_goal_slot_, task_reason, stop_reason);
  current_goal_slot_ = GoalLedger::kInvalidSlot;
  goal_active_.store(false);
  if (exit_requested_.load(std::memory_order_acquire))
  {
    exit_phase_.store(static_cast<uint8_t>(ExitPhase::Fault));
    exit_stop_confirmed_.store(false, std::memory_order_release);
  }
}

void MoonJtacController::return_to_hold()
{
  admittance_controller::TransitionConditions conditions;
  conditions.stop_capable = true;
  conditions.reference_synced = true;
  conditions.blocking_fault = false;
  state_machine_.handle(admittance_controller::ExecutionEvent::StopRequested, conditions);
  state_machine_.handle(admittance_controller::ExecutionEvent::StopCommandReady, conditions);
  state_machine_.handle(admittance_controller::ExecutionEvent::StopProfileComplete, conditions);
  conditions.stop_confirmed = true;
  state_machine_.handle(admittance_controller::ExecutionEvent::StopConfirmed, conditions);
  if (exit_requested_.load(std::memory_order_acquire))
  {
    // 这里的 confirmed 来自多周期停止反馈确认，不是 final/Hold 标签。
    exit_phase_.store(static_cast<uint8_t>(ExitPhase::Stopped));
    exit_stop_confirmed_.store(true, std::memory_order_release);
  }
}

void MoonJtacController::reset_stop_runtime()
{
  stop_runtime_ = StopRuntime{};
  stop_candidate_ready_ = false;
  stop_candidate_complete_ = false;
  stop_candidate_state_ = admittance_controller::StopState{};
  stop_state_ = admittance_controller::StopState{};
  stop_generator_.reset();
}

bool MoonJtacController::stop_capability_available(
  admittance_controller::FaultDetail & detail) const
{
  detail = admittance_controller::FaultDetail{};
  const size_t joint_count = joint_names_.size();
  if (
    !stop_configured_ || stop_deceleration_.size() != joint_count ||
    stop_position_margin_.size() != joint_count ||
    stop_lower_.size() != joint_count || stop_upper_.size() != joint_count ||
    stop_velocity_tolerance_.size() != joint_count ||
    stop_position_tolerance_.size() != joint_count ||
    stop_following_error_.size() != joint_count)
  {
    detail.reason = admittance_controller::StopReason::StopNotAvailable;
    detail.status = admittance_controller::CheckStatus::NotReady;
    return false;
  }
  // 停止只能从“最近一次成功写入”的命令历史衔接；速度历史必须由位置差分得到，
  // 不能用 last_commanded_ 中可能不一致的字段替代。
  if (
    !command_baseline_ready_ || !command_history_.valid ||
    !command_history_.velocity_valid ||
    command_history_.position.size() != joint_count ||
    command_history_.velocity.size() != joint_count)
  {
    detail.reason = admittance_controller::StopReason::StopNotAvailable;
    detail.status = admittance_controller::CheckStatus::NotReady;
    return false;
  }
  if (stop_generator_.size() != joint_count)
  {
    detail.reason = admittance_controller::StopReason::StopNotAvailable;
    detail.status = admittance_controller::CheckStatus::NotReady;
    return false;
  }
  return true;
}

bool MoonJtacController::start_controlled_stop(
  GoalOutcome outcome, admittance_controller::StopReason task_reason,
  const admittance_controller::FaultDetail * task_detail,
  admittance_controller::FaultDetail & failure_detail)
{
  failure_detail = admittance_controller::FaultDetail{};
  if (state_machine_.state() != admittance_controller::ExecutionState::Running)
  {
    failure_detail.reason = admittance_controller::StopReason::ExecutionNotReady;
    failure_detail.status = admittance_controller::CheckStatus::NotReady;
    return false;
  }

  admittance_controller::FaultDetail capability_detail;
  const bool capable = stop_capability_available(capability_detail);
  admittance_controller::TransitionConditions conditions;
  conditions.stop_capable = capable;
  conditions.reference_synced = true;
  conditions.blocking_fault = false;
  const auto transition = state_machine_.handle(
    admittance_controller::ExecutionEvent::StopRequested, conditions);
  if (!capable || transition.next_state != admittance_controller::ExecutionState::Stopping)
  {
    // 不能把“没有停止能力”伪装成正常取消：状态机进入 Fault，由调用方结案。
    failure_detail = capability_detail;
    if (failure_detail.reason == admittance_controller::StopReason::None)
    {
      failure_detail.reason = admittance_controller::StopReason::StopNotAvailable;
      failure_detail.status = admittance_controller::CheckStatus::NotReady;
    }
    return false;
  }

  // 本次停止的正式状态从零开始；停止原因只由首次请求决定，后续取消不覆盖。
  reset_stop_runtime();
  stop_runtime_.active = true;
  stop_runtime_.stop_id = next_stop_id_++;
  stop_runtime_.outcome = outcome;
  stop_runtime_.task_reason = task_reason;
  if (task_detail != nullptr)
  {
    stop_runtime_.task_detail = *task_detail;
    stop_runtime_.task_detail_valid = true;
  }
  if (auto * context = goal_ledger_.context(current_goal_slot_); context != nullptr)
  {
    context->freeze_trajectory();
    context->mark_waiting_stop_result();
  }
  return true;
}

bool MoonJtacController::start_stop_profile(
  admittance_controller::FaultDetail & detail)
{
  detail = admittance_controller::FaultDetail{};
  if (!stop_capability_available(detail))
  {
    return false;
  }
  const size_t joint_count = joint_names_.size();
  admittance_controller::StopGeneratorInput input;
  input.num_joints = joint_count;
  input.position = command_history_.position.data();
  input.velocity = command_history_.velocity.data();
  input.lower = stop_lower_.data();
  input.upper = stop_upper_.data();
  input.deceleration = stop_deceleration_.data();
  input.position_margin = stop_position_margin_.data();
  input.acceleration_limit =
    limits_.max_acceleration.size() == joint_count
    ? limits_.max_acceleration.data()
    : nullptr;
  input.history_valid = command_history_.valid;
  input.velocity_valid = command_history_.velocity_valid;

  const auto result = stop_generator_.start(input);
  if (result != admittance_controller::StopGeneratorResult::Ok)
  {
    assign_stop_generator_failure(result, detail);
    return false;
  }
  stop_state_ = stop_generator_.initial_state(stop_runtime_.stop_id);
  stop_runtime_.command_complete = stop_state_.complete;
  stop_runtime_.endpoint_valid = false;
  stop_runtime_.feedback_settled = false;
  stop_runtime_.confirm_count = 0;
  stop_runtime_.settle_elapsed = 0.0;
  // 初始速度为零时停止曲线已经在起点完成：终点就是最后一条已写命令。
  if (stop_state_.complete)
  {
    stop_runtime_.endpoint_valid = true;
    stop_runtime_.command_complete = true;
    std::copy(
      command_history_.position.begin(), command_history_.position.end(),
      stop_endpoint_position_.begin());
  }
  return true;
}

bool MoonJtacController::prepare_stop_candidate(
  double dt, admittance_controller::FaultDetail & detail)
{
  detail = admittance_controller::FaultDetail{};
  stop_candidate_ready_ = false;
  stop_candidate_complete_ = false;
  if (!stop_runtime_.active)
  {
    detail.reason = admittance_controller::StopReason::StopNotAvailable;
    detail.status = admittance_controller::CheckStatus::NotReady;
    return false;
  }
  const size_t joint_count = joint_names_.size();
  if (
    stop_positions_.size() != joint_count ||
    stop_velocities_.size() != joint_count ||
    stop_accelerations_.size() != joint_count ||
    stop_target_position_.size() != joint_count)
  {
    detail.reason = admittance_controller::StopReason::StopNotAvailable;
    detail.status = admittance_controller::CheckStatus::NotReady;
    return false;
  }

  admittance_controller::StopState step_state;
  if (state_machine_.phase() == admittance_controller::StopPhase::Requested)
  {
    // 第一次停止只建立停止计划并推进一个周期；尚未写入，不提交正式状态。
    if (!start_stop_profile(detail))
    {
      return false;
    }
    step_state = stop_state_;
  }
  else
  {
    if (
      !stop_state_.active || stop_state_.stop_id != stop_runtime_.stop_id)
    {
      detail.reason = admittance_controller::StopReason::StopNotAvailable;
      detail.status = admittance_controller::CheckStatus::NotReady;
      return false;
    }
    step_state = stop_state_;
  }

  admittance_controller::StopGeneratorInput input;
  input.num_joints = joint_count;
  input.position = command_history_.position.data();
  input.velocity = command_history_.velocity.data();
  input.lower = stop_lower_.data();
  input.upper = stop_upper_.data();
  input.deceleration = stop_deceleration_.data();
  input.position_margin = stop_position_margin_.data();
  input.acceleration_limit =
    limits_.max_acceleration.size() == joint_count
    ? limits_.max_acceleration.data()
    : nullptr;
  input.history_valid = command_history_.valid;
  input.velocity_valid = command_history_.velocity_valid;

  admittance_controller::StopGeneratorOutput output;
  output.position = stop_positions_.data();
  output.velocity = stop_velocities_.data();
  output.acceleration = stop_accelerations_.data();
  output.target_position = stop_target_position_.data();
  const auto result = stop_generator_.step(step_state, input, dt, output);
  if (result != admittance_controller::StopGeneratorResult::Ok)
  {
    assign_stop_generator_failure(result, detail);
    return false;
  }
  stop_candidate_state_ = output.next_state;
  stop_candidate_complete_ = output.profile_complete;
  stop_candidate_ready_ = true;
  return true;
}

bool MoonJtacController::commit_stop_candidate()
{
  if (!stop_candidate_ready_)
  {
    return false;
  }
  stop_state_ = stop_candidate_state_;
  if (stop_candidate_complete_ && !stop_runtime_.command_complete)
  {
    // 只有停止曲线最后一条命令已经成功写入，才锁存终点并开始反馈确认。
    stop_runtime_.command_complete = true;
    stop_runtime_.endpoint_valid = true;
    std::copy(
      last_written_positions_.begin(), last_written_positions_.end(),
      stop_endpoint_position_.begin());
    stop_runtime_.feedback_settled = false;
    stop_runtime_.confirm_count = 0;
    stop_runtime_.settle_elapsed = 0.0;
  }
  stop_candidate_ready_ = false;
  return true;
}

bool MoonJtacController::confirm_stop_feedback(
  double dt, admittance_controller::FaultDetail & detail)
{
  detail = admittance_controller::FaultDetail{};
  const size_t joint_count = joint_names_.size();
  const auto reset_settle = [this]() {
      if (
        stop_runtime_.settle_elapsed > 0.0 ||
        stop_runtime_.confirm_count > 0)
      {
        ++stop_runtime_.settle_reset_count;
      }
      stop_runtime_.confirm_count = 0;
      stop_runtime_.settle_elapsed = 0.0;
    };

  // 命令侧完成只是反馈确认的前置条件，绝不能直接令停止确认成立。
  if (!stop_runtime_.command_complete || !stop_runtime_.endpoint_valid)
  {
    stop_runtime_.feedback_settled = false;
    reset_settle();
    return false;
  }
  if (
    feedback_.size() != joint_count ||
    actual_velocities_.size() != joint_count ||
    last_written_positions_.size() != joint_count ||
    stop_endpoint_position_.size() != joint_count ||
    velocity_source_ == VelocitySource::Unavailable)
  {
    // 没有可用的速度/位置反馈就没有停止证据；缺速度时不能用零替代。
    stop_runtime_.feedback_settled = false;
    reset_settle();
    detail.reason = admittance_controller::StopReason::InvalidInput;
    detail.status = admittance_controller::CheckStatus::InputError;
    return false;
  }

  bool satisfied = true;
  for (size_t joint = 0; joint < joint_count; ++joint)
  {
    if (
      !std::isfinite(feedback_[joint]) ||
      !std::isfinite(actual_velocities_[joint]) ||
      !std::isfinite(stop_endpoint_position_[joint]) ||
      !std::isfinite(last_written_positions_[joint]))
    {
      detail.reason = admittance_controller::StopReason::InvalidInput;
      detail.status = admittance_controller::CheckStatus::InputError;
      detail.joint = static_cast<int>(joint);
      satisfied = false;
      break;
    }
    const double speed = std::abs(actual_velocities_[joint]);
    const double endpoint_error =
      std::abs(feedback_[joint] - stop_endpoint_position_[joint]);
    const double following_error =
      std::abs(feedback_[joint] - last_written_positions_[joint]);
    if (speed > stop_velocity_tolerance_[joint])
    {
      detail.reason = admittance_controller::StopReason::StopConfirmationTimeout;
      detail.status = admittance_controller::CheckStatus::NotReady;
      detail.joint = static_cast<int>(joint);
      detail.value = speed;
      detail.limit = stop_velocity_tolerance_[joint];
      satisfied = false;
      break;
    }
    if (endpoint_error > stop_position_tolerance_[joint])
    {
      detail.reason = admittance_controller::StopReason::StopConfirmationTimeout;
      detail.status = admittance_controller::CheckStatus::NotReady;
      detail.joint = static_cast<int>(joint);
      detail.value = endpoint_error;
      detail.limit = stop_position_tolerance_[joint];
      satisfied = false;
      break;
    }
    if (following_error > stop_following_error_[joint])
    {
      detail.reason = admittance_controller::StopReason::StopFollowingError;
      detail.status = admittance_controller::CheckStatus::ConstraintViolation;
      detail.joint = static_cast<int>(joint);
      detail.value = following_error;
      detail.limit = stop_following_error_[joint];
      satisfied = false;
      break;
    }
  }

  stop_runtime_.feedback_settled = satisfied;
  if (satisfied)
  {
    ++stop_runtime_.confirm_count;
    stop_runtime_.settle_elapsed += dt;
  }
  else
  {
    reset_settle();
  }

  if (
    satisfied &&
    stop_runtime_.settle_elapsed + 1e-12 >= stop_settle_duration_)
  {
    stop_runtime_.confirmed = true;
    detail = admittance_controller::FaultDetail{};
    return true;
  }
  return false;
}


void MoonJtacController::deliver_goal_results()
{
  std::lock_guard<std::mutex> lock(non_realtime_mutex_);
  deliver_goal_results_locked();
}

void MoonJtacController::deliver_goal_results_locked()
{
  size_t slot = GoalLedger::kInvalidSlot;
  while (goal_ledger_.take_ready(slot))
  {
    const bool was_active = goal_ledger_.active_slot() == slot;
    std::shared_ptr<GoalHandle> handle = goal_handles_[slot];
    const auto * context = goal_ledger_.context(slot);
    if (handle == nullptr || context == nullptr)
    {
      // 非实时线程暂忙或 handle 尚未就绪：保留 ResultReady 状态，下次重试。
      RCLCPP_ERROR(
        get_node()->get_logger(), "目标结果缺少 handle 或上下文，槽位 %zu，保留待发送",
        slot);
      goal_ledger_.requeue(slot);
      break;
    }

    // 终态发送前确保 final 反馈已经交付；即使周期发布被限频或延迟，
    // 这里也按槽位独立锁存补发一次。
    publish_final_feedback_locked(slot);

    auto result = std::make_shared<FollowJointTrajectory::Result>();
    const auto mapping = map_action_result(
      context->outcome, context->original_reason, context->stop_failure_reason);
    result->error_code = mapping.error_code;

    if (context->outcome == GoalOutcome::Succeeded)
    {
      result->error_string = "succeeded";
    }
    else if (context->outcome == GoalOutcome::Cancelled)
    {
      // 终态 CANCELED 与 error_code 分离：取消是正常终态，code 为 0。
      result->error_string = "cancelled";
    }
    else
    {
      result->error_string = std::string("aborted; code=") + mapping.code_name;
      if (context->original_reason != admittance_controller::StopReason::None)
      {
        result->error_string += std::string("; task=") + stop_reason_name(
          static_cast<int>(context->original_reason));
      }
      if (context->stop_failure_reason != admittance_controller::StopReason::None)
      {
        result->error_string += std::string("; stop=") + stop_reason_name(
          static_cast<int>(context->stop_failure_reason));
      }
      const auto & detail = context->result_detail;
      if (detail.joint >= 0 &&
          static_cast<size_t>(detail.joint) < joint_names_.size())
      {
        result->error_string += "; joint=" + joint_names_[detail.joint] +
          " error=" + std::to_string(detail.value) +
          " limit=" + std::to_string(detail.limit);
      }
      const auto & stop_detail = context->stop_failure_detail;
      if (stop_detail.joint >= 0 &&
          static_cast<size_t>(stop_detail.joint) < joint_names_.size())
      {
        result->error_string += "; stop_joint=" + joint_names_[stop_detail.joint] +
          " stop_error=" + std::to_string(stop_detail.value);
      }
      if (mapping.stop_unconfirmed)
      {
        result->error_string += "; stop not confirmed";
      }
    }

    // 每个已接受目标只允许一次终态调用。若发送抛出异常：
    // - handle 仍 active：终态未完成，放回 ResultReady 保留待发送；
    // - handle 已不 active：终态已经生效（或已被其它路径终结），不得再次发送。
    bool send_complete = false;
    try
    {
      switch (context->outcome)
      {
        case GoalOutcome::Succeeded:
          handle->succeed(result);
          break;
        case GoalOutcome::Cancelled:
          handle->canceled(result);
          break;
        case GoalOutcome::Aborted:
        default:
          handle->abort(result);
          break;
      }
      send_complete = true;
    }
    catch (const std::exception & exception)
    {
      if (handle->is_active())
      {
        RCLCPP_ERROR(
          get_node()->get_logger(),
          "目标结果发送失败，保留待发送: 槽位 %zu, %s", slot, exception.what());
        goal_ledger_.requeue(slot);
        break;
      }
      // 终态已不可逆地生效，重复发送会产生第二个终态；只记录并回收。
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "目标终态已生效但结果发送报错，不重复发送: 槽位 %zu, %s", slot,
        exception.what());
      send_complete = true;
    }

    if (!send_complete)
    {
      goal_ledger_.requeue(slot);
      break;
    }

    // 结果发布后再回收目标资源；只有核心确认该槽位仍处于 Delivering 时
    // 才释放。释放后槽位才允许接收下一目标。
    if (!goal_ledger_.acknowledge_result(slot))
    {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "目标结果送达确认失败，槽位 %zu 状态不符；保留 handle 以便诊断", slot);
      break;
    }
    goal_handles_[slot].reset();
    // 该槽位的 final 只属于刚发送的目标；清空后才允许下一目标复用。
    final_feedback_slots_[slot] = GoalFeedbackSnapshot{};
    final_feedback_sequences_[slot].store(0, std::memory_order_release);
    last_published_final_sequence_[slot] = 0;
    if (was_active)
    {
      goal_active_.store(false);
    }
  }
}

bool MoonJtacController::takeover_state_stationary() const
{
  const size_t joint_count = joint_names_.size();
  if (
    velocity_source_ == VelocitySource::Unavailable ||
    actual_velocities_.size() != joint_count ||
    feedback_.size() != joint_count ||
    hold_positions_.size() != joint_count || joint_count > kMaxFeedbackJoints)
  {
    return false;
  }
  for (size_t joint = 0; joint < joint_count; ++joint)
  {
    if (
      !std::isfinite(actual_velocities_[joint]) ||
      !std::isfinite(feedback_[joint]) ||
      !std::isfinite(hold_positions_[joint]))
    {
      return false;
    }
    if (std::abs(actual_velocities_[joint]) > start_velocity_tolerance_)
    {
      return false;
    }
    if (std::abs(feedback_[joint] - hold_positions_[joint]) > start_position_tolerance_)
    {
      return false;
    }
  }
  return true;
}

void MoonJtacController::publish_takeover_state()
{
  const size_t joint_count = joint_names_.size();
  TakeoverStateSnapshot snapshot;
  snapshot.sequence = next_takeover_sequence_++;
  snapshot.joint_count = joint_count;
  snapshot.position_valid =
    feedback_.size() == joint_count && all_finite(feedback_);
  snapshot.velocity_valid =
    velocity_source_ != VelocitySource::Unavailable &&
    actual_velocities_.size() == joint_count &&
    all_finite(actual_velocities_);
  if (snapshot.position_valid)
  {
    std::copy(
      feedback_.begin(), feedback_.end(), snapshot.position.begin());
  }
  if (snapshot.velocity_valid)
  {
    std::copy(
      actual_velocities_.begin(), actual_velocities_.end(),
      snapshot.velocity.begin());
  }
  takeover_stationary_verified_.store(
    takeover_state_stationary(), std::memory_order_release);
  takeover_buffer_.write(snapshot);
}

bool MoonJtacController::read_takeover_state(TakeoverStateSnapshot & snapshot)
{
  snapshot = takeover_buffer_.read();
  return snapshot.sequence != 0;
}

void MoonJtacController::capture_feedback_snapshot(
  size_t slot, const GoalContext & context, bool final,
  bool admittance_candidate_valid, bool admittance_candidate_committed,
  const ExecutionTrace * trace, DiagnosticEventKind event_kind,
  const admittance_controller::FaultDetail * candidate_rejection)
{
  const size_t joint_count = joint_names_.size();
  if (
    slot == GoalLedger::kInvalidSlot || joint_count > kMaxFeedbackJoints ||
    feedback_.size() != joint_count || reference_positions_.size() != joint_count ||
    reference_velocities_.size() != joint_count ||
    command_positions_.size() != joint_count ||
    command_velocities_.size() != joint_count ||
    command_accelerations_.size() != joint_count)
  {
    return;
  }
  // 栈上组装完整快照，再交给三缓冲。实时线程只写自己独占的槽位，
  // 消费者复制期间生产者不会覆盖它；不分配、不发布。
  GoalFeedbackSnapshot snapshot;
  snapshot.sequence = next_feedback_sequence_++;
  snapshot.slot = slot;
  snapshot.goal_id = context.goal_id;
  snapshot.execution_generation = context.execution_generation;
  snapshot.trajectory_time = context.trajectory_time;
  snapshot.segment_index = context.segment_index;
  snapshot.joint_count = joint_count;
  snapshot.goal_phase = static_cast<uint8_t>(context.phase);
  snapshot.execution_state = static_cast<uint8_t>(state_machine_.state());
  snapshot.final = final;
  snapshot.event = event_kind != DiagnosticEventKind::None;
  snapshot.event_kind = static_cast<uint8_t>(event_kind);
  snapshot.outcome = static_cast<uint8_t>(context.outcome);
  snapshot.diagnostic_event_drops = diagnostic_events_.dropped();
  snapshot.cycle_sequence = cycle_sequence_;
  snapshot.control_time_ns = current_cycle_time_ns_;
  snapshot.cycle_compute_ns = cycle_compute_ns_;
  snapshot.cycle_compute_max_ns = cycle_compute_max_ns_;
  snapshot.cycle_overrun_count = cycle_overrun_count_;
  snapshot.measured_cycle_count = measured_cycle_count_;
  snapshot.written_command_sequence = written_command_sequence_;
  snapshot.written_command_hash = written_command_hash_;
  snapshot.goal_uuid = context.uuid;
  snapshot.fixed_configuration = fixed_configuration_;
  snapshot.admittance_enabled = admittance_enabled_;
  snapshot.admittance_inputs_evaluated = wrench_sample_fresh_;
  snapshot.velocity_source = static_cast<uint8_t>(velocity_source_);
  snapshot.reference_acceleration_source =
    static_cast<uint8_t>(reference_acceleration_source_);
  snapshot.reference_acceleration_valid = reference_acceleration_valid_;
  snapshot.stop_phase =
    state_machine_.state() == admittance_controller::ExecutionState::Stopping
    ? 1
    : (state_machine_.state() == admittance_controller::ExecutionState::Fault ? 2 : 0);
  snapshot.velocity_valid =
    velocity_source_ != VelocitySource::Unavailable &&
    actual_velocities_.size() == joint_count;
  // 导纳偏移只在本次确实生成了导纳候选时有效；否则用 null，不补零。
  snapshot.admittance_offset_valid =
    admittance_enabled_ && admittance_candidate_valid &&
    candidate_point_.positions.size() == joint_count &&
    candidate_point_.velocities.size() == joint_count;
  snapshot.admittance_candidate_valid =
    admittance_candidate_valid &&
    candidate_point_.positions.size() == joint_count &&
    candidate_point_.velocities.size() == joint_count &&
    candidate_point_.accelerations.size() == joint_count;
  snapshot.admittance_candidate_committed =
    snapshot.admittance_candidate_valid && admittance_candidate_committed;
  snapshot.candidate_commit_result = static_cast<uint8_t>(
    snapshot.admittance_candidate_valid
    ? (snapshot.admittance_candidate_committed
    ? CandidateCommitResult::Committed
    : CandidateCommitResult::Rejected)
    : CandidateCommitResult::NotApplicable);
  if (candidate_rejection != nullptr &&
    candidate_rejection->reason != admittance_controller::StopReason::None)
  {
    snapshot.candidate_rejected = true;
    snapshot.candidate_rejection.reason =
      static_cast<int32_t>(candidate_rejection->reason);
    snapshot.candidate_rejection.status =
      static_cast<int32_t>(candidate_rejection->status);
    snapshot.candidate_rejection.constraint =
      static_cast<int32_t>(candidate_rejection->constraint);
    snapshot.candidate_rejection.joint = candidate_rejection->joint;
    snapshot.candidate_rejection.component = candidate_rejection->component;
    snapshot.candidate_rejection.value = candidate_rejection->value;
    snapshot.candidate_rejection.limit = candidate_rejection->limit;
    snapshot.candidate_rejection.allowed_lower =
      candidate_rejection->allowed_lower;
    snapshot.candidate_rejection.allowed_upper =
      candidate_rejection->allowed_upper;
    snapshot.candidate_rejection.required_space =
      candidate_rejection->required_space;
    snapshot.candidate_rejection.remaining_space =
      candidate_rejection->remaining_space;
  }
  // 最终命令必须来自“最后成功写入”的快照；拒绝候选周期里 command_positions_
  // 仍持有未被接受的候选，不能把它当成本周期已写命令。
  const bool use_written_command =
    written_command_sequence_ != 0 &&
    last_commanded_.positions.size() == joint_count &&
    last_commanded_.velocities.size() == joint_count &&
    last_commanded_.accelerations.size() == joint_count;
  for (size_t joint = 0; joint < joint_count; ++joint)
  {
    // Action desired 保持名义参考；error 使用同一符号约定：
    // e_path = q_actual - q_nominal。
    snapshot.desired_position[joint] = reference_positions_[joint];
    snapshot.desired_velocity[joint] = reference_velocities_[joint];
    snapshot.actual_position[joint] = feedback_[joint];
    snapshot.error[joint] = feedback_[joint] - reference_positions_[joint];
    if (snapshot.velocity_valid)
    {
      snapshot.actual_velocity[joint] = actual_velocities_[joint];
      snapshot.error_velocity[joint] =
        actual_velocities_[joint] - reference_velocities_[joint];
    }
    // 最终命令是“已经成功写入”的命令，不是本周期的候选。
    snapshot.command_position[joint] = use_written_command
      ? last_commanded_.positions[joint] : command_positions_[joint];
    snapshot.command_velocity[joint] = use_written_command
      ? last_commanded_.velocities[joint] : command_velocities_[joint];
    snapshot.command_acceleration[joint] = use_written_command
      ? last_commanded_.accelerations[joint] : command_accelerations_[joint];
    if (snapshot.admittance_candidate_valid)
    {
      snapshot.candidate_position[joint] = candidate_point_.positions[joint];
      snapshot.candidate_velocity[joint] = candidate_point_.velocities[joint];
      snapshot.candidate_acceleration[joint] =
        candidate_point_.accelerations[joint];
    }
    if (snapshot.admittance_offset_valid)
    {
      snapshot.offset_position[joint] =
        candidate_point_.positions[joint] - reference_positions_[joint];
      snapshot.offset_velocity[joint] =
        candidate_point_.velocities[joint] - reference_velocities_[joint];
    }
  }

  // 检查/拒绝/停止原因：只复制 POD，不在实时线程构造字符串。
  if (trace != nullptr)
  {
    snapshot.path_check = trace->path_check;
    snapshot.goal_check = trace->goal_check;
    snapshot.following_check = trace->following_check;
    snapshot.completion_check = trace->completion_check;
    snapshot.worst_joint = trace->check_joint;
    snapshot.trigger.reason = trace->reason;
    snapshot.trigger.constraint = trace->check_component;
    snapshot.trigger.joint = trace->check_joint;
    snapshot.trigger.value = trace->check_value;
    snapshot.trigger.limit = trace->check_limit;
  }
  // 有完整 FaultDetail 时优先使用它：ExecutionTrace 为了定长记录只保存
  // 部分字段，且历史字段对 component/constraint 的含义不完全一致。
  const auto assign_trigger_detail = [&snapshot](
    const admittance_controller::FaultDetail & detail_value) {
      snapshot.trigger.reason = static_cast<int32_t>(detail_value.reason);
      snapshot.trigger.status = static_cast<int32_t>(detail_value.status);
      snapshot.trigger.constraint = static_cast<int32_t>(detail_value.constraint);
      snapshot.trigger.joint = detail_value.joint;
      snapshot.trigger.component = detail_value.component;
      snapshot.trigger.value = detail_value.value;
      snapshot.trigger.limit = detail_value.limit;
      snapshot.trigger.allowed_lower = detail_value.allowed_lower;
      snapshot.trigger.allowed_upper = detail_value.allowed_upper;
      snapshot.trigger.required_space = detail_value.required_space;
      snapshot.trigger.remaining_space = detail_value.remaining_space;
    };
  if (context.result_detail.reason != admittance_controller::StopReason::None)
  {
    assign_trigger_detail(context.result_detail);
  }
  else if (
    stop_runtime_.task_detail_valid &&
    stop_runtime_.task_detail.reason != admittance_controller::StopReason::None)
  {
    assign_trigger_detail(stop_runtime_.task_detail);
  }
  else if (snapshot.candidate_rejected)
  {
    assign_trigger_detail(*candidate_rejection);
  }
  if (!snapshot.candidate_rejected && candidate_rejection != nullptr)
  {
    // 允许调用方传入“原因仍为 None”的详情；不把它标记成拒绝。
    snapshot.candidate_rejection.joint = candidate_rejection->joint;
  }
  snapshot.original_reason = static_cast<int32_t>(context.original_reason);
  snapshot.stop_requested = stop_runtime_.stop_id != 0;
  snapshot.stop_confirmed = stop_runtime_.confirmed;
  snapshot.stop_unconfirmed = context.stop_unconfirmed;
  snapshot.stop_failure.reason =
    static_cast<int32_t>(context.stop_failure_reason);
  snapshot.stop_failure.status =
    static_cast<int32_t>(context.stop_failure_detail.status);
  snapshot.stop_failure.constraint =
    static_cast<int32_t>(context.stop_failure_detail.constraint);
  snapshot.stop_failure.joint = context.stop_failure_detail.joint;
  snapshot.stop_failure.component = context.stop_failure_detail.component;
  snapshot.stop_failure.value = context.stop_failure_detail.value;
  snapshot.stop_failure.limit = context.stop_failure_detail.limit;
  snapshot.stop_failure.allowed_lower = context.stop_failure_detail.allowed_lower;
  snapshot.stop_failure.allowed_upper = context.stop_failure_detail.allowed_upper;
  snapshot.stop_failure.required_space =
    context.stop_failure_detail.required_space;
  snapshot.stop_failure.remaining_space =
    context.stop_failure_detail.remaining_space;
  snapshot.goal_motion_parameter_version = context.parameter_version;
  snapshot.goal_admittance_parameter_version =
    context.admittance_parameter_version;
  snapshot.goal_stop_parameter_version = context.stop_parameter_version;
  const ParameterVersions active_versions = current_parameter_versions();
  snapshot.active_motion_parameter_version = active_versions.motion;
  snapshot.active_admittance_parameter_version = active_versions.admittance;
  snapshot.active_stop_parameter_version = active_versions.stop;
  if (wrench_sample_fresh_)
  {
    // 原始输入与补偿后控制输入分别保存，并各自带自己的坐标系名称。
    snapshot.raw_wrench_valid = wrench_sample_.raw_valid;
    snapshot.compensated_wrench_valid = wrench_sample_.compensated_valid;
    snapshot.raw_wrench = wrench_sample_.raw;
    snapshot.compensated_wrench = wrench_sample_.compensated;
    copy_frame_name(snapshot.raw_wrench_frame, raw_wrench_frame_);
    copy_frame_name(snapshot.compensated_wrench_frame, compensated_wrench_frame_);
    snapshot.external_transform_required = transform_sample_.required;
    snapshot.external_transform_valid = transform_sample_.valid;
  }
  if (ft_freshness_fresh_)
  {
    snapshot.ft_freshness_available = true;
    snapshot.ft_freshness_valid = ft_freshness_valid_;
    snapshot.ft_valid_value = ft_valid_value_;
    snapshot.ft_age = ft_age_value_;
    snapshot.ft_sequence = ft_sequence_value_;
  }

  // 配置身份整个配置期不变；每次快照只做定长复制。
  copy_frame_name(snapshot.configuration_name, configuration_name_);
  copy_frame_name(snapshot.configuration_source, configuration_source_);
  copy_frame_name(snapshot.configuration_session, configuration_session_id_);
  copy_frame_name(
    snapshot.configuration_parameter_digest, configuration_parameter_digest_);
  copy_frame_name(
    snapshot.configuration_source_digest, configuration_source_digest_);
  copy_frame_name(snapshot.configuration_code_version, configuration_code_version_);

  // 逐目标有效容差：默认值与 Action 覆盖已在接收阶段合并为快照。
  // 这里只按索引复制，不访问参数服务器，也不改变配置摘要。
  const auto & tolerances = context.tolerances;
  if (
    tolerances.path.size() == joint_count &&
    tolerances.goal.size() == joint_count &&
    tolerances.following.size() == joint_count &&
    tolerances.completion.size() == joint_count)
  {
    snapshot.goal_tolerances_available = true;
    snapshot.action_goal_time_tolerance = tolerances.action_goal_time_tolerance;
    snapshot.effective_completion_timeout = tolerances.completion_timeout;
    for (size_t joint = 0; joint < joint_count; ++joint)
    {
      const auto & path = tolerances.path[joint];
      const auto & goal_state = tolerances.goal[joint];
      const auto & following = tolerances.following[joint];
      const auto & completion = tolerances.completion[joint];
      snapshot.path_position_tolerance[joint] = path.position.value;
      snapshot.path_position_tolerance_source[joint] =
        static_cast<uint8_t>(path.position.source);
      snapshot.goal_position_tolerance[joint] = goal_state.position.value;
      snapshot.goal_position_tolerance_source[joint] =
        static_cast<uint8_t>(goal_state.position.source);
      snapshot.goal_velocity_tolerance[joint] = goal_state.velocity.value;
      snapshot.goal_velocity_tolerance_source[joint] =
        static_cast<uint8_t>(goal_state.velocity.source);
      snapshot.following_position_tolerance[joint] = following.position.value;
      snapshot.following_position_tolerance_source[joint] =
        static_cast<uint8_t>(following.position.source);
      snapshot.completion_position_tolerance[joint] = completion.position.value;
      snapshot.completion_position_tolerance_source[joint] =
        static_cast<uint8_t>(completion.position.source);
      snapshot.completion_velocity_tolerance[joint] = completion.velocity.value;
      snapshot.completion_velocity_tolerance_source[joint] =
        static_cast<uint8_t>(completion.velocity.source);
      if (path.position.source == ToleranceSource::Action)
      {
        ++snapshot.path_action_override_count;
      }
      if (
        goal_state.position.source == ToleranceSource::Action ||
        goal_state.velocity.source == ToleranceSource::Action)
      {
        ++snapshot.goal_action_override_count;
      }
    }
  }
  // 终态/拒绝事件独立排队：即使周期采样被后续周期覆盖或诊断限频为 0，
  // 事件仍会逐条交付给非实时侧。事件与采样共用同一份完整快照字段。
  if (event_kind != DiagnosticEventKind::None)
  {
    diagnostic_events_.push(snapshot);
  }
  feedback_buffer_.write(snapshot);
  if (final)
  {
    // final 还按槽位独立锁存：即使发布线程慢于更新线程、或下一目标已经
    // 开始产生周期快照，上一目标的最后一帧仍能交付。
    latch_final_feedback(slot, snapshot);
  }
}

void MoonJtacController::latch_final_feedback(
  size_t slot, const GoalFeedbackSnapshot & snapshot)
{
  if (slot >= GoalLedger::kSlotCount)
  {
    return;
  }
  final_feedback_slots_[slot] = snapshot;
  final_feedback_sequences_[slot].store(
    snapshot.sequence, std::memory_order_release);
}

void MoonJtacController::reset_feedback_channels()
{
  feedback_buffer_.reset();
  diagnostic_events_.reset();
  last_reported_diagnostic_event_drops_ = 0;
  latest_feedback_snapshot_ = GoalFeedbackSnapshot{};
  last_feedback_sequence_.store(0, std::memory_order_release);
  for (size_t slot = 0; slot < GoalLedger::kSlotCount; ++slot)
  {
    final_feedback_slots_[slot] = GoalFeedbackSnapshot{};
    final_feedback_sequences_[slot].store(0, std::memory_order_release);
    last_published_final_sequence_[slot] = 0;
  }
  takeover_buffer_.reset();
  next_takeover_sequence_ = 1;
  takeover_stationary_verified_.store(false, std::memory_order_release);
}

void MoonJtacController::publish_feedback()
{
  std::lock_guard<std::mutex> lock(non_realtime_mutex_);
  publish_feedback_locked();
}

void MoonJtacController::publish_feedback_locked()
{
  // 周期快照：消费者从三缓冲取一份完整副本；发布线程慢于更新线程时只会
  // 跳过中间帧，不会读到撕裂或混合周期的字段。
  const GoalFeedbackSnapshot snapshot = feedback_buffer_.read();
  if (snapshot.sequence != 0)
  {
    latest_feedback_snapshot_ = snapshot;
  }
  if (
    snapshot.sequence != 0 && !snapshot.final &&
    snapshot.sequence != last_feedback_sequence_.load(std::memory_order_acquire))
  {
    if (publish_feedback_snapshot_locked(snapshot, false))
    {
      last_feedback_sequence_.store(snapshot.sequence, std::memory_order_release);
    }
  }
  // final 反馈按槽位独立交付，不受周期快照覆盖和限频影响。
  for (size_t slot = 0; slot < GoalLedger::kSlotCount; ++slot)
  {
    publish_final_feedback_locked(slot);
  }
}

bool MoonJtacController::publish_final_feedback_locked(size_t slot)
{
  if (slot >= GoalLedger::kSlotCount)
  {
    return false;
  }
  const uint64_t sequence =
    final_feedback_sequences_[slot].load(std::memory_order_acquire);
  if (
    sequence == 0 || sequence == last_published_final_sequence_[slot])
  {
    return false;
  }
  const GoalFeedbackSnapshot snapshot = final_feedback_slots_[slot];
  if (!publish_feedback_snapshot_locked(snapshot, true))
  {
    return false;
  }
  last_published_final_sequence_[slot] = sequence;
  return true;
}

bool MoonJtacController::publish_feedback_snapshot_locked(
  const GoalFeedbackSnapshot & snapshot, bool bypass_rate)
{
  if (
    snapshot.sequence == 0 || snapshot.slot >= GoalLedger::kSlotCount ||
    snapshot.joint_count == 0)
  {
    return false;
  }
  const size_t slot = snapshot.slot;
  // 周期反馈只属于活动目标；final 反馈在槽位进入 ResultReady、结果尚未发送时
  // 仍可发布，即使新目标已接管运动输出权。
  if (!goal_ledger_.is_active(slot) && !goal_ledger_.is_ready(slot))
  {
    return false;
  }
  const auto * context = goal_ledger_.context(slot);
  std::shared_ptr<GoalHandle> handle = goal_handles_[slot];
  if (
    context == nullptr || handle == nullptr || context->goal_id != snapshot.goal_id ||
    context->execution_generation != snapshot.execution_generation)
  {
    return false;
  }
  if (!bypass_rate)
  {
    if (feedback_rate_hz_ <= 0.0)
    {
      return false;
    }
    const auto now = std::chrono::steady_clock::now();
    const auto period = std::chrono::duration<double>(1.0 / feedback_rate_hz_);
    if (
      last_feedback_publish_ != std::chrono::steady_clock::time_point{} &&
      now - last_feedback_publish_ < period)
    {
      return false;
    }
    last_feedback_publish_ = now;
  }

  auto feedback = std::make_shared<FollowJointTrajectory::Feedback>();
  feedback->header.stamp = get_node()->now();
  // 标准 Feedback 没有阶段字段；用 frame_id 明确标记执行/停止/故障阶段，
  // 不增加非标准消息字段，MoveIt 等客户端会忽略该标签。
  feedback->header.frame_id = feedback_phase_name(
    snapshot.goal_phase, snapshot.execution_state, snapshot.stop_phase);
  feedback->joint_names = joint_names_;
  feedback->desired.positions.assign(
    snapshot.desired_position.begin(),
    snapshot.desired_position.begin() + static_cast<std::ptrdiff_t>(snapshot.joint_count));
  feedback->desired.velocities.assign(
    snapshot.desired_velocity.begin(),
    snapshot.desired_velocity.begin() + static_cast<std::ptrdiff_t>(snapshot.joint_count));
  feedback->actual.positions.assign(
    snapshot.actual_position.begin(),
    snapshot.actual_position.begin() + static_cast<std::ptrdiff_t>(snapshot.joint_count));
  feedback->error.positions.assign(
    snapshot.error.begin(),
    snapshot.error.begin() + static_cast<std::ptrdiff_t>(snapshot.joint_count));
  if (snapshot.velocity_valid)
  {
    feedback->actual.velocities.assign(
      snapshot.actual_velocity.begin(),
      snapshot.actual_velocity.begin() +
        static_cast<std::ptrdiff_t>(snapshot.joint_count));
    feedback->error.velocities.assign(
      snapshot.error_velocity.begin(),
      snapshot.error_velocity.begin() +
        static_cast<std::ptrdiff_t>(snapshot.joint_count));
  }
  // 实际加速度没有可靠来源：不填 accelerations，也不补零冒充测量。
  try
  {
    handle->publish_feedback(feedback);
  }
  catch (const std::exception & exception)
  {
    // 终态已发送或 handle 已失效时反馈发布可能抛异常；不能让它拖垮
    // 非实时定时器，也不能因此丢弃仍待发送的终态结果。
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "反馈发布失败（槽位 %zu，序号 %llu）: %s", slot,
      static_cast<unsigned long long>(snapshot.sequence), exception.what());
    return false;
  }
  return true;
}

void MoonJtacController::publish_diagnostic_status_locked()
{
  if (diagnostic_status_publisher_ == nullptr)
  {
    return;
  }
  // 事件通道优先且不受 diagnostic_rate_hz 影响：候选拒绝、目标终态和停止
  // 失败必须逐条交付，不能被采样限频或“0 关闭周期诊断”吞掉。
  GoalFeedbackSnapshot event;
  while (diagnostic_events_.pop(event))
  {
    if (event.sequence == 0 || event.joint_count == 0)
    {
      continue;
    }
    std_msgs::msg::String message;
    message.data = feedback_status_json(
      event, get_node()->now().nanoseconds());
    diagnostic_status_publisher_->publish(message);
  }
  const uint64_t dropped_events = diagnostic_events_.dropped();
  if (dropped_events != last_reported_diagnostic_event_drops_)
  {
    RCLCPP_WARN(
      get_node()->get_logger(),
      "诊断事件丢弃 %llu 条：非实时侧消费不及时",
      static_cast<unsigned long long>(
        dropped_events - last_reported_diagnostic_event_drops_));
    last_reported_diagnostic_event_drops_ = dropped_events;
  }

  // 周期采样使用周期发布器最近取出的完整快照；事件已经单独发布，
  // 不再作为采样重复发送。
  const auto & snapshot = latest_feedback_snapshot_;
  if (
    snapshot.sequence == 0 || snapshot.slot == GoalLedger::kInvalidSlot ||
    snapshot.sequence == last_diagnostic_sequence_ || snapshot.event)
  {
    return;
  }
  if (
    !goal_ledger_.is_active(snapshot.slot) &&
    !goal_ledger_.is_ready(snapshot.slot))
  {
    return;
  }
  if (!snapshot.final)
  {
    if (diagnostic_rate_hz_ <= 0.0)
    {
      return;
    }
    const auto now = std::chrono::steady_clock::now();
    const auto period = std::chrono::duration<double>(1.0 / diagnostic_rate_hz_);
    if (
      last_diagnostic_publish_ != std::chrono::steady_clock::time_point{} &&
      now - last_diagnostic_publish_ < period)
    {
      return;
    }
    last_diagnostic_publish_ = now;
  }
  last_diagnostic_sequence_ = snapshot.sequence;

  std_msgs::msg::String message;
  message.data = feedback_status_json(
    snapshot, get_node()->now().nanoseconds());
  diagnostic_status_publisher_->publish(message);
}

void MoonJtacController::publish_traces()
{
  std::lock_guard<std::mutex> lock(non_realtime_mutex_);
  publish_traces_locked();
}

void MoonJtacController::publish_traces_locked()
{
  // 非实时侧消费定长记录。逐周期记录为 DEBUG；目标开始/首次提交/结束为 INFO；
  // 取消、中止、超时、周期异常为 WARN。记录本身包含采样 tau、写入命令序号与
  // 提交后的 tau，因此可以从日志逐周期对应“采样了哪份参考、写入了哪份命令”。
  auto logger = get_node()->get_logger();
  ExecutionTrace trace;
  if (!trace_logging_enabled_.load(std::memory_order_acquire))
  {
    // 诊断参数可独立关闭日志；仍然排空缓冲，避免下一次开启时打印陈旧记录。
    while (trace_buffer_.pop(trace))
    {
    }
    last_reported_trace_drops_ = trace_buffer_.dropped();
    return;
  }
  while (trace_buffer_.pop(trace))
  {
    if (trace.kind == TraceKind::Cycle && !trace.have_goal)
    {
      continue;
    }
    const auto * format =
      "[trace] cycle=%llu kind=%s src=%s state=%s phase=%s goal=%llu gen=%llu slot=%llu "
      "dt=%.6f sample_tau=%.6f seg=%zu first=%d write#%llu ok=%d commit=%d "
      "cand_attempt=%d cand_ok=%d "
      "tau_before=%.6f tau_after=%.6f frozen=%d wait=%.3f "
      "goal_check=%d goal_err=%.6f goal_vel=%.6f goal_joint=%d "
      "path_check=%d follow_check=%d completion_check=%d "
      "path_err=%.6f follow_err=%.6f actual_vel=%.6f vel_src=%s "
      "stop_fail=%s stop(j=%d,val=%.6f,lim=%.6f) "
      "check(j=%d,c=%d,val=%.6f,lim=%.6f) "
      "adm=%d cand=%d acc_src=%s acc_valid=%d "
      "ref(q=%.6f,v=%.6f,a=%.6f) corr(q=%.6f,v=%.6f,a=%.6f) "
      "cmd(q=%.6f,v=%.6f,a=%.6f) ref_hash=%016llx hash=%016llx reason=%s";
    const auto cycle = static_cast<unsigned long long>(trace.cycle);
    const auto goal = static_cast<unsigned long long>(trace.goal_id);
    const auto generation = static_cast<unsigned long long>(trace.execution_generation);
    const auto slot = static_cast<unsigned long long>(trace.trajectory_slot);
    const auto write_sequence = static_cast<unsigned long long>(trace.command_sequence);
    const auto hash = static_cast<unsigned long long>(trace.command_hash);
    const auto ref_hash = static_cast<unsigned long long>(trace.reference_hash);
    const auto * kind = trace_kind_name(trace.kind);
    const auto * source_name = output_source_name(trace.output_source);
    const auto * state = execution_state_name(trace.execution_state);
    const auto * phase = goal_phase_name(trace.goal_phase);
    const auto * acc_src = acceleration_source_name(trace.reference_acceleration_source);
    const auto * reason = stop_reason_name(trace.reason);
    if (trace_is_warning(trace.kind))
    {
      RCLCPP_WARN(
        logger, format, cycle, kind, source_name, state, phase, goal, generation, slot,
        trace.dt,
        trace.sampled_time, trace.segment_index, static_cast<int>(trace.first_sample),
        write_sequence, static_cast<int>(trace.write_ok),
        static_cast<int>(trace.committed),
        static_cast<int>(trace.candidate_write_attempted),
        static_cast<int>(trace.candidate_write_ok), trace.committed_before,
        trace.committed_after, static_cast<int>(trace.frozen), trace.wait_elapsed,
        static_cast<int>(trace.goal_check), trace.goal_position_error,
        trace.goal_velocity_error, static_cast<int>(trace.goal_worst_joint),
        static_cast<int>(trace.path_check), static_cast<int>(trace.following_check),
        static_cast<int>(trace.completion_check), trace.path_error0,
        trace.following_error0, trace.actual_velocity0,
        velocity_source_name(trace.velocity_source),
        stop_reason_name(trace.stop_failure_reason),
        static_cast<int>(trace.stop_failure_joint), trace.stop_failure_value,
        trace.stop_failure_limit,
        static_cast<int>(trace.check_joint), static_cast<int>(trace.check_component),
        trace.check_value, trace.check_limit,
        static_cast<int>(trace.admittance_enabled),
        static_cast<int>(trace.admittance_candidate_prepared), acc_src,
        static_cast<int>(trace.reference_acceleration_valid),
        trace.reference_position0, trace.reference_velocity0,
        trace.reference_acceleration0, trace.correction_position0,
        trace.correction_velocity0, trace.correction_acceleration0,
        trace.command_position0, trace.command_velocity0,
        trace.command_acceleration0, ref_hash, hash, reason);
    }
    else if (trace.kind == TraceKind::Cycle)
    {
      RCLCPP_DEBUG(
        logger, format, cycle, kind, source_name, state, phase, goal, generation, slot,
        trace.dt,
        trace.sampled_time, trace.segment_index, static_cast<int>(trace.first_sample),
        write_sequence, static_cast<int>(trace.write_ok),
        static_cast<int>(trace.committed),
        static_cast<int>(trace.candidate_write_attempted),
        static_cast<int>(trace.candidate_write_ok), trace.committed_before,
        trace.committed_after, static_cast<int>(trace.frozen), trace.wait_elapsed,
        static_cast<int>(trace.goal_check), trace.goal_position_error,
        trace.goal_velocity_error, static_cast<int>(trace.goal_worst_joint),
        static_cast<int>(trace.path_check), static_cast<int>(trace.following_check),
        static_cast<int>(trace.completion_check), trace.path_error0,
        trace.following_error0, trace.actual_velocity0,
        velocity_source_name(trace.velocity_source),
        stop_reason_name(trace.stop_failure_reason),
        static_cast<int>(trace.stop_failure_joint), trace.stop_failure_value,
        trace.stop_failure_limit,
        static_cast<int>(trace.check_joint), static_cast<int>(trace.check_component),
        trace.check_value, trace.check_limit,
        static_cast<int>(trace.admittance_enabled),
        static_cast<int>(trace.admittance_candidate_prepared), acc_src,
        static_cast<int>(trace.reference_acceleration_valid),
        trace.reference_position0, trace.reference_velocity0,
        trace.reference_acceleration0, trace.correction_position0,
        trace.correction_velocity0, trace.correction_acceleration0,
        trace.command_position0, trace.command_velocity0,
        trace.command_acceleration0, ref_hash, hash, reason);
    }
    else
    {
      RCLCPP_INFO(
        logger, format, cycle, kind, source_name, state, phase, goal, generation, slot,
        trace.dt,
        trace.sampled_time, trace.segment_index, static_cast<int>(trace.first_sample),
        write_sequence, static_cast<int>(trace.write_ok),
        static_cast<int>(trace.committed),
        static_cast<int>(trace.candidate_write_attempted),
        static_cast<int>(trace.candidate_write_ok), trace.committed_before,
        trace.committed_after, static_cast<int>(trace.frozen), trace.wait_elapsed,
        static_cast<int>(trace.goal_check), trace.goal_position_error,
        trace.goal_velocity_error, static_cast<int>(trace.goal_worst_joint),
        static_cast<int>(trace.path_check), static_cast<int>(trace.following_check),
        static_cast<int>(trace.completion_check), trace.path_error0,
        trace.following_error0, trace.actual_velocity0,
        velocity_source_name(trace.velocity_source),
        stop_reason_name(trace.stop_failure_reason),
        static_cast<int>(trace.stop_failure_joint), trace.stop_failure_value,
        trace.stop_failure_limit,
        static_cast<int>(trace.check_joint), static_cast<int>(trace.check_component),
        trace.check_value, trace.check_limit,
        static_cast<int>(trace.admittance_enabled),
        static_cast<int>(trace.admittance_candidate_prepared), acc_src,
        static_cast<int>(trace.reference_acceleration_valid),
        trace.reference_position0, trace.reference_velocity0,
        trace.reference_acceleration0, trace.correction_position0,
        trace.correction_velocity0, trace.correction_acceleration0,
        trace.command_position0, trace.command_velocity0,
        trace.command_acceleration0, ref_hash, hash, reason);
    }
  }
  const uint64_t dropped = trace_buffer_.dropped();
  if (dropped != last_reported_trace_drops_)
  {
    RCLCPP_WARN(
      logger, "轨迹诊断记录丢弃 %llu 条：非实时侧消费不及时",
      static_cast<unsigned long long>(dropped - last_reported_trace_drops_));
    last_reported_trace_drops_ = dropped;
  }
}

rclcpp_action::GoalResponse MoonJtacController::handle_goal(
  const rclcpp_action::GoalUUID & uuid,
  std::shared_ptr<const FollowJointTrajectory::Goal> goal)
{
  std::lock_guard<std::mutex> lock(non_realtime_mutex_);
  GoalAdmissionInput admission_input;
  admission_input.controller_active = active_.load();
  admission_input.exit_requested = exit_requested_.load(std::memory_order_acquire);
  admission_input.execution_state = state_machine_.state();
  admission_input.has_reserved_goal =
    reserved_goal_slot_ != GoalLedger::kInvalidSlot;
  admission_input.ledger_has_active_goal = goal_ledger_.has_active_goal();
  admission_input.ledger_has_free_slot = goal_ledger_.has_free_slot();
  const GoalAdmissionDecision admission = evaluate_goal_admission(admission_input);
  if (!admission.accepted)
  {
    const char * message = "目标接收被拒绝";
    switch (admission.reason)
    {
      case GoalRejectionReason::ControllerInactive:
        message = "控制器未激活";
        break;
      case GoalRejectionReason::ExitRequested:
        message = "停止并退出已请求：拒绝新目标，避免与停止确认竞争";
        break;
      case GoalRejectionReason::ExecutionStateNotHold:
        message = "控制器当前执行状态不接受新目标";
        break;
      case GoalRejectionReason::ReservedGoalExists:
      case GoalRejectionReason::ActiveGoalExists:
        message = "已有活动/预留目标，拒绝新目标";
        break;
      case GoalRejectionReason::NoFreeSlot:
        message = "目标账本没有空闲槽位，拒绝新目标";
        break;
      default:
        break;
    }
    RCLCPP_WARN(get_node()->get_logger(), "%s", message);
    return rclcpp_action::GoalResponse::REJECT;
  }
  // ROS 字段只在这里转换一次；后续校验和容差解析都使用纯请求。
  TrajectoryRequest request;
  ConversionError conversion_error;
  static_cast<void>(
    trajectory_request_from_ros(*goal, 0, request, conversion_error));
  const int64_t now_ns = get_node()->now().nanoseconds();
  TrajectoryStartState start;
  GoalPreparationInput preparation_input;
  preparation_input.request = request;
  preparation_input.start_snapshot_available = make_start_state(start);
  preparation_input.start = start;
  preparation_input.joint_names = joint_names_;
  preparation_input.limits = limits_;
  preparation_input.tolerance_defaults = tolerance_defaults_;
  preparation_input.continuous_joints = continuous_joints_;
  preparation_input.now_ns = now_ns;
  preparation_input.start_lateness_tolerance = goal_start_lateness_tolerance_;
  preparation_input.build_tolerances = false;
  GoalPreparationResult preparation;
  if (!prepare_goal(preparation_input, preparation))
  {
    if (
      preparation.rejection == GoalRejectionReason::InvalidStartTimestamp ||
      preparation.rejection == GoalRejectionReason::ExpiredStartTimestamp)
    {
      RCLCPP_WARN(
        get_node()->get_logger(), "拒绝非法目标: %s",
        preparation.error.format().c_str());
    }
    else
    {
      RCLCPP_WARN(
        get_node()->get_logger(), "拒绝目标: %s",
        preparation.error.format().c_str());
    }
    return rclcpp_action::GoalResponse::REJECT;
  }

  // 通过校验后立即预留账本槽位；此时还没有 pending 请求，实时侧不会启动。
  GoalContext reservation;
  reservation.uuid = uuid;
  reservation.goal_id = next_goal_id_++;
  reservation.execution_generation = next_execution_generation_++;
  reservation.received_time_ns = now_ns;
  reservation.phase = GoalPhase::Pending;
  reservation.parameter_version = parameter_version_.load(std::memory_order_acquire);
  const size_t slot = goal_ledger_.admit(reservation);
  if (slot == GoalLedger::kInvalidSlot)
  {
    RCLCPP_WARN(get_node()->get_logger(), "目标账本预留失败，拒绝新目标");
    return rclcpp_action::GoalResponse::REJECT;
  }
  reserved_goal_slot_ = slot;
  goal_active_.store(true);
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse MoonJtacController::handle_cancel(
  const std::shared_ptr<GoalHandle> goal_handle)
{
  std::lock_guard<std::mutex> lock(non_realtime_mutex_);
  const size_t slot = goal_ledger_.active_slot();
  const auto * context = goal_ledger_.context(slot);
  if (
    slot == GoalLedger::kInvalidSlot || context == nullptr ||
    goal_handles_[slot].get() != goal_handle.get())
  {
    return rclcpp_action::CancelResponse::REJECT;
  }
  const auto match = goal_ledger_.match_cancel(
    goal_handle->get_goal_id(), context->goal_id,
    context->execution_generation);
  if (match.status != GoalLedger::CancelMatchStatus::Matched)
  {
    return rclcpp_action::CancelResponse::REJECT;
  }

  PendingCancel cancel;
  cancel.slot = match.slot;
  cancel.goal_id = context->goal_id;
  cancel.execution_generation = context->execution_generation;
  cancel.request_sequence = next_cancel_sequence_++;
  pending_cancel_.writeFromNonRT(cancel);
  return rclcpp_action::CancelResponse::ACCEPT;
}

void MoonJtacController::handle_accepted(const std::shared_ptr<GoalHandle> goal_handle)
{
  std::lock_guard<std::mutex> lock(non_realtime_mutex_);
  const auto goal = goal_handle->get_goal();
  const auto goal_uuid = goal_handle->get_goal_id();
  const size_t slot = reserved_goal_slot_;
  auto * context = goal_ledger_.context(slot);
  if (
    slot == GoalLedger::kInvalidSlot || context == nullptr ||
    !goal_ledger_.is_active(slot) ||
    !GoalLedger::same_uuid(context->uuid, goal_uuid))
  {
    auto result = std::make_shared<FollowJointTrajectory::Result>();
    result->error_code = FollowJointTrajectory::Result::INVALID_GOAL;
    result->error_string = "goal reservation is missing or stale";
    try
    {
      goal_handle->abort(result);
    }
    catch (const std::exception & exception)
    {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "accepted 预留失效终态发送失败（不重复发送）: %s", exception.what());
    }
    return;
  }
  // 预留资源在 accepted 阶段转换为正式目标；失败时必须释放。
  reserved_goal_slot_ = GoalLedger::kInvalidSlot;
  const auto release_reservation = [this, slot]() {
      goal_handles_[slot].reset();
      goal_ledger_.release(slot);
      goal_active_.store(false);
    };

  // 新目标接收是延迟运动/停止参数的唯一应用点：此时旧目标的运动输出权已经
  // 释放，本目标尚未启动，且 handle_accepted 与参数回调共用 non_realtime_mutex_。
  const bool had_deferred_parameters =
    pending_motion_parameter_update_.load(std::memory_order_acquire) ||
    pending_stop_parameter_update_.load(std::memory_order_acquire);
  const bool deferred_version_changed = apply_admittance_parameters_locked();
  if (had_deferred_parameters && !deferred_parameter_names_.empty())
  {
    bool deferred_has_stop = false;
    bool deferred_has_motion = false;
    for (const auto & name : deferred_parameter_names_)
    {
      const auto parameter_class = classify_parameter(name);
      deferred_has_stop = deferred_has_stop || parameter_class == ParameterClass::Stop;
      deferred_has_motion =
        deferred_has_motion || parameter_class == ParameterClass::Motion;
    }
    if (stop_parameter_apply_rejected_)
    {
      publish_parameter_status(
        ParameterClass::Stop, ParameterDecision::Rejected,
        deferred_parameter_names_,
        "invalid stop values; previous values retained");
    }
    else
    {
      publish_parameter_status(
        deferred_has_motion ? ParameterClass::Motion : ParameterClass::Stop,
        ParameterDecision::Applied, deferred_parameter_names_,
        deferred_version_changed
          ? "deferred update applied at goal acceptance"
          : "deferred values applied; no configuration delta");
    }
  }
  deferred_parameter_names_.clear();

  const int64_t now_ns = get_node()->now().nanoseconds();
  // ROS 字段只在这里转换一次；启动时间戳无效仍对应 OLD_HEADER_TIMESTAMP，
  // 其余时间/字段错误由纯准备入口按字段和点定位。
  TrajectoryRequest request;
  ConversionError conversion_error;
  static_cast<void>(
    trajectory_request_from_ros(*goal, 0, request, conversion_error));
  // accepted 阶段的直接终态也必须保证只发送一次并释放预留资源。
  const auto abort_direct =
    [this, &goal_handle, &release_reservation](
      int32_t code, const std::string & message) {
      auto result = std::make_shared<FollowJointTrajectory::Result>();
      result->error_code = code;
      result->error_string = message;
      try
      {
        goal_handle->abort(result);
      }
      catch (const std::exception & exception)
      {
        // 已经处于终态时不再重复发送；资源仍然必须释放。
        RCLCPP_ERROR(
          get_node()->get_logger(),
          "accepted 阶段终态发送失败（不重复发送）: %s", exception.what());
      }
      release_reservation();
    };

  if (exit_requested_.load(std::memory_order_acquire))
  {
    abort_direct(
      result_code::kProjectDeactivated,
      "JTAC stop-and-exit requested before goal start; target not executed");
    return;
  }

  TrajectoryStartState start;
  GoalPreparationInput preparation_input;
  preparation_input.request = request;
  preparation_input.start_snapshot_available = make_start_state(start);
  preparation_input.start = start;
  preparation_input.joint_names = joint_names_;
  preparation_input.limits = limits_;
  preparation_input.tolerance_defaults = tolerance_defaults_;
  preparation_input.continuous_joints = continuous_joints_;
  preparation_input.now_ns = now_ns;
  preparation_input.start_lateness_tolerance = goal_start_lateness_tolerance_;
  GoalPreparationResult preparation;
  if (!prepare_goal(preparation_input, preparation))
  {
    const bool timestamp_error =
      preparation.rejection == GoalRejectionReason::InvalidStartTimestamp ||
      preparation.rejection == GoalRejectionReason::ExpiredStartTimestamp;
    abort_direct(
      timestamp_error
        ? FollowJointTrajectory::Result::OLD_HEADER_TIMESTAMP
        : (goal_rejection_is_joint_related(preparation.rejection)
          ? FollowJointTrajectory::Result::INVALID_JOINTS
          : FollowJointTrajectory::Result::INVALID_GOAL),
      preparation.error.format());
    return;
  }

  // 就地补全预留上下文；pending 请求写入后实时侧才会读取这些字段。
  context->start_time_ns = preparation.start_time_ns;
  context->start_position = start.position;
  context->start_velocity = start.velocity;
  context->prepared_execution_state =
    static_cast<int32_t>(state_machine_.state());
  context->trajectory_slot = next_trajectory_slot_++;
  context->phase = GoalPhase::Pending;
  context->trajectory = std::move(preparation.prepared);
  context->path_tolerance = request.path_tolerance;
  context->goal_tolerance = request.goal_tolerance;
  context->tolerances = std::move(preparation.tolerances);
  // 在参数应用完成后固化三个版本；本目标只会使用这一份配置。
  capture_parameter_versions(*context);
  context->stop_unconfirmed = false;

  // 有效容差来源只在非实时侧输出；控制周期不打印、不查找名称。
  size_t path_enabled = 0;
  size_t goal_enabled = 0;
  size_t following_enabled = 0;
  size_t completion_enabled = 0;
  size_t path_action_overrides = 0;
  size_t goal_action_overrides = 0;
  for (size_t joint = 0; joint < joint_names_.size(); ++joint)
  {
    const auto & path = context->tolerances.path[joint];
    const auto & goal_state = context->tolerances.goal[joint];
    const auto & following = context->tolerances.following[joint];
    const auto & completion = context->tolerances.completion[joint];
    RCLCPP_DEBUG(
      get_node()->get_logger(),
      "目标容差 %s: path(q=%d/%.6g/%s,v=%d/%.6g/%s) "
      "goal(q=%d/%.6g/%s,v=%d/%.6g/%s) follow(q=%d/%.6g/%s) "
      "completion(q=%d/%.6g/%s,v=%d/%.6g/%s) continuous=%d",
      joint_names_[joint].c_str(),
      static_cast<int>(path.position.enabled), path.position.value,
      tolerance_source_name(path.position.source),
      static_cast<int>(path.velocity.enabled), path.velocity.value,
      tolerance_source_name(path.velocity.source),
      static_cast<int>(goal_state.position.enabled), goal_state.position.value,
      tolerance_source_name(goal_state.position.source),
      static_cast<int>(goal_state.velocity.enabled), goal_state.velocity.value,
      tolerance_source_name(goal_state.velocity.source),
      static_cast<int>(following.position.enabled), following.position.value,
      tolerance_source_name(following.position.source),
      static_cast<int>(completion.position.enabled), completion.position.value,
      tolerance_source_name(completion.position.source),
      static_cast<int>(completion.velocity.enabled), completion.velocity.value,
      tolerance_source_name(completion.velocity.source),
      static_cast<int>(path.continuous));
    path_enabled +=
      (path.position.enabled || path.velocity.enabled) ? 1u : 0u;
    goal_enabled +=
      (goal_state.position.enabled || goal_state.velocity.enabled) ? 1u : 0u;
    following_enabled += following.position.enabled ? 1u : 0u;
    completion_enabled +=
      (completion.position.enabled || completion.velocity.enabled) ? 1u : 0u;
    path_action_overrides +=
      (path.position.source == ToleranceSource::Action ||
      path.velocity.source == ToleranceSource::Action) ? 1u : 0u;
    goal_action_overrides +=
      (goal_state.position.source == ToleranceSource::Action ||
      goal_state.velocity.source == ToleranceSource::Action) ? 1u : 0u;
  }
  RCLCPP_INFO(
    get_node()->get_logger(),
    "目标有效容差: path=%zu/%zu goal=%zu/%zu following=%zu/%zu "
    "completion=%zu/%zu goal_time=%.3f completion_timeout=%.3f",
    path_enabled, joint_names_.size(), goal_enabled, joint_names_.size(),
    following_enabled, joint_names_.size(), completion_enabled, joint_names_.size(),
    context->tolerances.action_goal_time_tolerance,
    context->tolerances.completion_timeout);
  RCLCPP_INFO(
    get_node()->get_logger(),
    "目标容差快照: 会话=%s 配置摘要=%s Action覆盖(path=%zu关节, goal=%zu关节) "
    "goal_time=%.3f; 这是单次 Action 覆盖，不改变运行配置摘要",
    configuration_session_id_.c_str(), configuration_parameter_digest_.c_str(),
    path_action_overrides, goal_action_overrides,
    context->tolerances.action_goal_time_tolerance);

  PendingGoal pending;
  pending.slot = slot;
  pending.goal_id = context->goal_id;
  pending.execution_generation = context->execution_generation;
  pending.request_sequence = next_request_sequence_++;
  if (!goal_ledger_.publish_pending(slot, pending.request_sequence))
  {
    abort_direct(
      FollowJointTrajectory::Result::INVALID_GOAL,
      "goal reservation could not be published for execution");
    return;
  }
  goal_handles_[slot] = goal_handle;
  pending_goal_.writeFromNonRT(pending);
}

MoonJtacController::UpdateTimingGuard::UpdateTimingGuard(
  MoonJtacController & controller, double dt)
: controller_(controller), start_(std::chrono::steady_clock::now()), dt_(dt)
{
}

MoonJtacController::UpdateTimingGuard::~UpdateTimingGuard()
{
  const auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now() - start_).count();
  controller_.record_cycle_timing(
    elapsed > 0 ? static_cast<uint64_t>(elapsed) : 0u, dt_);
}

void MoonJtacController::record_cycle_timing(uint64_t elapsed_ns, double dt)
{
  cycle_compute_ns_ = elapsed_ns;
  if (elapsed_ns > cycle_compute_max_ns_)
  {
    cycle_compute_max_ns_ = elapsed_ns;
  }
  ++measured_cycle_count_;
  // 超周期只按本次 update() 的执行时间与调用方给出的周期比较；实际调度
  // 抖动由上层/硬件统计，不在这里用 ROS 时间差猜测。
  if (std::isfinite(dt) && dt > 0.0)
  {
    const double period_ns = dt * 1e9;
    if (period_ns >= 1.0 && static_cast<double>(elapsed_ns) > period_ns)
    {
      ++cycle_overrun_count_;
    }
  }
}

void MoonJtacController::reset_cycle_timing()
{
  cycle_compute_ns_ = 0;
  cycle_compute_max_ns_ = 0;
  cycle_overrun_count_ = 0;
  measured_cycle_count_ = 0;
}

controller_interface::return_type MoonJtacController::update(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  if (!configured_)
  {
    return controller_interface::return_type::ERROR;
  }

  // 周期耗时统计覆盖本函数所有返回路径；dt 仍是控制计算唯一使用的时间。
  const double dt = period.seconds();
  UpdateTimingGuard timing_guard(*this, dt);

  // 本周期可能访问当前目标及待接管目标的上下文；两者都在读取前登记，
  // 非实时 release() 必须等待本周期结束才能清空/复用对应槽位。
  // 所有返回路径都由 RAII 退出登记。
  RtSlotGuard rt_slot_guard(goal_ledger_);
  rt_slot_guard.enter(current_goal_slot_);

  // 实际控制周期 dt 只用于导纳积分、命令差分、轨迹时间推进和超时计时。
  // ROS 时间只用于外部启动时刻判定，绝不参与积分；这里保存一份仅用于
  // 诊断的采样时间戳，随快照交给非实时侧。
  current_cycle_time_ns_ = time.nanoseconds();

  // 力/变换诊断只在本周期真正调用导纳规则时有效；停止、保持和故障周期
  // 不沿用上一周期的值。
  wrench_sample_fresh_ = false;
  ft_freshness_fresh_ = false;
  ExecutionTrace trace;
  trace.cycle = ++cycle_sequence_;
  trace.dt = dt;
  trace.execution_state = static_cast<int32_t>(state_machine_.state());
  // 即使本周期在读取反馈前就失败，也让诊断记录带上当前目标身份。
  if (const auto * active = goal_ledger_.context(current_goal_slot_); active != nullptr)
  {
    trace.have_goal = true;
    trace.goal_id = active->goal_id;
    trace.execution_generation = active->execution_generation;
    trace.trajectory_slot = active->trajectory_slot;
    trace.goal_phase = static_cast<int32_t>(active->phase);
    trace.committed_before = active->trajectory_time;
    trace.committed_after = active->trajectory_time;
    trace.frozen = active->trajectory_frozen;
    trace.wait_elapsed = active->wait_elapsed;
  }

  if (!control_period_valid(dt))
  {
    // 第五步异常周期策略：本周期不推进任何时间，也不带着旧轨迹继续。
    // 非有限/非正周期与越界周期都走这里，避免负时间积分和静默跳段。
    trace.kind = TraceKind::PeriodAnomaly;
    trace.reason = static_cast<int32_t>(admittance_controller::StopReason::PeriodAnomaly);
    trace_buffer_.push(trace);
    return controller_interface::return_type::ERROR;
  }

  if (!read_joint_positions(feedback_))
  {
    // 位置反馈失效时不能继续等到“超时”：明确结束为停止未确认，
    // 不尝试用不可信反馈生成新的停止命令。
    trace.kind = TraceKind::Anomaly;
    trace.reason = static_cast<int32_t>(
      admittance_controller::StopReason::FeedbackStale);
    trace.stop_failure_reason = static_cast<int32_t>(
      admittance_controller::StopReason::StopNotAvailable);
    if (current_goal_slot_ != GoalLedger::kInvalidSlot)
    {
      admittance_controller::FaultDetail detail;
      detail.reason = admittance_controller::StopReason::FeedbackStale;
      detail.status = admittance_controller::CheckStatus::NotReady;
      finish_goal_with_stop_failure(
        admittance_controller::StopReason::FeedbackStale,
        admittance_controller::StopReason::StopNotAvailable, detail);
    }
    trace_buffer_.push(trace);
    return controller_interface::return_type::ERROR;
  }
  const auto & feedback = feedback_;
  update_feedback_velocity_estimate(dt);
  update_actual_velocity();
  trace.velocity_source = static_cast<uint8_t>(velocity_source_);
  if (actual_velocities_.size() == joint_names_.size())
  {
    trace.actual_velocity0 = actual_velocities_[0];
  }
  // 每周期发布一份完整接管状态；目标接收/接管检查只读该快照，
  // 不在非实时回调中直接读写实时数组。
  publish_takeover_state();

  auto state = state_machine_.state();
  if (state == admittance_controller::ExecutionState::Uninitialized)
  {
    hold_positions_ = feedback;
    admittance_controller::TransitionConditions conditions;
    conditions.baseline_ready = true;
    state_machine_.handle(admittance_controller::ExecutionEvent::BaselineEstablished, conditions);
    state = state_machine_.state();
  }

  // 周期边界消费已准备目标。取消请求携带目标身份，必须同时匹配槽位和代次。
  const GoalContext * pending_trace_context = nullptr;
  const PendingGoal * pending = pending_goal_.readFromRT();
  const PendingCancel * cancel = pending_cancel_.readFromRT();
  // 待接管目标在本周期会被读取、启动或拒绝；在访问其上下文之前登记，
  // 覆盖“Pending 取消/过期/起点拒绝/首次接管成功”的所有分支。
  if (pending != nullptr)
  {
    rt_slot_guard.enter(pending->slot);
  }
  // 停止并退出开始后，已经在队列中的待接管目标也不能再启动。
  if (
    exit_requested_.load(std::memory_order_acquire) &&
    pending != nullptr && pending->request_sequence != 0 &&
    pending->request_sequence != last_consumed_request_)
  {
    const auto * pending_context = goal_ledger_.context(pending->slot);
    if (
      pending_context != nullptr &&
      goal_ledger_.pending_request_matches(
        pending->slot, pending->goal_id, pending->execution_generation,
        pending->request_sequence))
    {
      goal_ledger_.finish(
        pending->slot, GoalOutcome::Aborted,
        admittance_controller::StopReason::Deactivated);
      goal_active_.store(false);
    }
    last_consumed_request_ = pending->request_sequence;
  }
  bool cancel_available =
    cancel != nullptr && cancel->request_sequence != 0 &&
    cancel->request_sequence != last_consumed_cancel_;
  if (
    pending != nullptr && pending->request_sequence != 0 &&
    pending->request_sequence != last_consumed_request_)
  {
    const auto * pending_context = goal_ledger_.context(pending->slot);
    const bool identity_ok =
      pending_context != nullptr &&
      goal_ledger_.pending_request_matches(
        pending->slot, pending->goal_id, pending->execution_generation,
        pending->request_sequence);
    if (!identity_ok)
    {
      // 陈旧 pending 请求：只消费，不影响槽位当前目标，也不启动。
      last_consumed_request_ = pending->request_sequence;
    }
    else
    {
      pending_trace_context = pending_context;
      bool consume = true;
      bool can_start =
        state == admittance_controller::ExecutionState::Hold &&
        goal_ledger_.is_active(pending->slot);
      admittance_controller::StopReason start_reject_reason =
        admittance_controller::StopReason::StartRejected;

      if (!can_start)
      {
        // 控制器已不在 Hold、槽位失效或目标已结束：立即终结，不无限等待。
        consume = true;
      }
      else if (
        cancel_available && cancel->slot == pending->slot &&
        cancel->goal_id == pending->goal_id &&
        cancel->execution_generation == pending->execution_generation)
      {
        // 尚未启动的目标可以直接取消，不进入执行状态，也不生成运动。
        consume = true;
        can_start = false;
        last_consumed_cancel_ = cancel->request_sequence;
        cancel_available = false;
        goal_ledger_.finish(
          pending->slot, GoalOutcome::Cancelled,
          admittance_controller::StopReason::Cancel);
        trace.kind = TraceKind::Cancel;
        trace.reason = static_cast<int32_t>(
          admittance_controller::StopReason::Cancel);
      }
      else if (pending_context->start_time_ns != 0)
      {
        const double now_s = time.seconds();
        const double start_s =
          static_cast<double>(pending_context->start_time_ns) / 1e9;
        if (now_s + 1e-9 < start_s)
        {
          // 未来时间戳：继续保持，不消费请求。ROS 时间回退时同样继续等待，
          // 不会因时钟跳变产生负的等待时间或错误启动。
          consume = false;
        }
        else if (now_s > start_s + goal_start_lateness_tolerance_)
        {
          // 已过期：第一版拒绝，不截去前半段执行。使用标准时间戳语义。
          consume = true;
          can_start = false;
          start_reject_reason =
            admittance_controller::StopReason::OldHeaderTimestamp;
          trace.kind = TraceKind::Abort;
          trace.reason = static_cast<int32_t>(
            admittance_controller::StopReason::OldHeaderTimestamp);
        }
      }

      if (consume && can_start)
      {
        // 接管时复核反馈、保持基准、故障状态/三个参数版本与起点连续性。
        const auto start_check = start_snapshot_matches(*pending_context);
        if (start_check != admittance_controller::StopReason::None)
        {
          can_start = false;
          start_reject_reason = start_check;
        }
        // 新目标开始时按恢复规则建立一致的参考与积分基准：名义参考=保持点，
        // 导纳修正与滤波记忆清零。只写预分配状态，不分配内存。
        if (can_start && admittance_input_ != nullptr)
        {
          can_start = admittance_input_->reset_for_hold(pending_context->start_position);
          if (!can_start)
          {
            start_reject_reason = admittance_controller::StopReason::ExecutionNotReady;
          }
        }
      }

      if (consume)
      {
        last_consumed_request_ = pending->request_sequence;
        if (can_start && goal_ledger_.start(pending->slot))
        {
          // 新目标从干净的停止诊断状态开始：上一个目标的 stop_confirmed/
          // stop_id 不能延续到本目标，否则新目标的采样会被误报为已确认停止。
          reset_stop_runtime();
          // 命令历史基准与接管时的实际状态对齐：位置取准备/保持点，速度取
          // 已校验的接管速度。这样首段候选的差分加速度不会把“真实起始速度”
          // 误当成从零速度跳变。
          admittance_controller::establish_command_history_baseline(
            command_history_, pending_context->start_position,
            joint_names_.size(), true);
          if (
            pending_context->start_velocity.size() == joint_names_.size() &&
            all_finite(pending_context->start_velocity))
          {
            std::copy(
              pending_context->start_velocity.begin(),
              pending_context->start_velocity.end(),
              command_history_.velocity.begin());
            command_history_.velocity_valid = true;
          }
          current_goal_slot_ = pending->slot;
          current_trajectory_slot_ = pending_context->trajectory_slot;
          admittance_controller::TransitionConditions conditions;
          conditions.reference_synced = true;
          conditions.blocking_fault = false;
          state_machine_.handle(
            admittance_controller::ExecutionEvent::StartRequested, conditions);
          state = state_machine_.state();
          trace.kind = TraceKind::Start;
        }
        else if (goal_ledger_.is_active(pending->slot))
        {
          // 起点复核失败或状态不允许启动：拒绝，不在实时线程重新规划。
          goal_ledger_.finish(
            pending->slot, GoalOutcome::Aborted, start_reject_reason);
          trace.have_goal = true;
          trace.goal_id = pending_context->goal_id;
          trace.execution_generation = pending_context->execution_generation;
          trace.trajectory_slot = pending_context->trajectory_slot;
          trace.kind = TraceKind::Abort;
          trace.reason = static_cast<int32_t>(start_reject_reason);
        }
      }
      if (pending_trace_context != nullptr && goal_ledger_.is_ready(pending->slot) &&
          pending->slot != current_goal_slot_)
      {
        // 取消/过期等在本周期已决定结果：把身份带进诊断记录。
        trace.have_goal = true;
        trace.goal_id = pending_trace_context->goal_id;
        trace.execution_generation = pending_trace_context->execution_generation;
        trace.trajectory_slot = pending_trace_context->trajectory_slot;
        trace.goal_phase = static_cast<int32_t>(pending_trace_context->phase);
        if (trace.kind == TraceKind::Cycle)
        {
          trace.kind = TraceKind::Cancel;
          trace.reason = static_cast<int32_t>(
            admittance_controller::StopReason::Cancel);
        }
      }
    }
  }

  // 本周期诊断身份：优先当前活动目标；等待启动的目标也记录为 Pending。
  GoalContext * goal_context = goal_ledger_.context(current_goal_slot_);
  if (goal_context != nullptr)
  {
    trace.have_goal = true;
    trace.goal_id = goal_context->goal_id;
    trace.execution_generation = goal_context->execution_generation;
    trace.trajectory_slot = goal_context->trajectory_slot;
    trace.goal_phase = static_cast<int32_t>(goal_context->phase);
    trace.committed_before = goal_context->trajectory_time;
    trace.committed_after = goal_context->trajectory_time;
    trace.segment_index = goal_context->segment_index;
    trace.frozen = goal_context->trajectory_frozen;
    trace.wait_elapsed = goal_context->wait_elapsed;
  }
  else if (
    pending_trace_context != nullptr && pending != nullptr &&
    goal_ledger_.is_active(pending->slot))
  {
    // 等待未来启动时刻的目标还没有成为 current，但仍属于本周期诊断上下文。
    trace.have_goal = true;
    trace.goal_id = pending_trace_context->goal_id;
    trace.execution_generation = pending_trace_context->execution_generation;
    trace.trajectory_slot = pending_trace_context->trajectory_slot;
    trace.goal_phase = static_cast<int32_t>(pending_trace_context->phase);
    trace.committed_before = pending_trace_context->trajectory_time;
    trace.committed_after = pending_trace_context->trajectory_time;
  }

  // ===== 唯一实时更新流水线 =====
  // 每周期最多选择一个运动输出来源；所有来源共用同一次最终检查与写入。
  // 固定顺序：选择来源 -> 组装候选 -> 最终检查/写入 -> 提交该来源状态 -> 结果事件。
  OutputSource source = OutputSource::None;
  bool stop_requested = false;
  bool finish_after_write = false;
  // 本周期写入的轨迹候选是否已经到达 tau=T；到达只进入末端等待，不产生成功。
  bool endpoint_reach = false;
  // 正常轨迹来源是否提交 tau 进度；末端等待周期只提交导纳候选，不推进 tau。
  bool commit_trajectory_progress = false;
  bool require_normal_tracking = false;
  GoalOutcome pending_outcome = GoalOutcome::None;
  admittance_controller::StopReason pending_reason =
    admittance_controller::StopReason::None;
  admittance_controller::FaultDetail pending_detail;
  bool pending_detail_valid = false;
  bool pending_stop_failure = false;
  admittance_controller::StopReason pending_stop_failure_reason =
    admittance_controller::StopReason::None;
  admittance_controller::FaultDetail pending_stop_failure_detail;
  TraceKind stop_trace_kind = TraceKind::Abort;
  double progress_time = 0.0;
  size_t progress_segment = 0;
  bool first_sample = false;
  admittance_controller::FaultDetail detail;
  const size_t joint_count = joint_names_.size();
  const ParameterVersions cycle_parameter_versions = current_parameter_versions();

  // 所有退出路径（取消、路径/跟随超限、数值失败、参数变化、正常完成）都必须经过
  // 同一套多周期停止。第一个原因决定任务结果；已经处于 Stopping 时不覆盖它。
  // 停止能力不可用时状态机进入 Fault，结果只能按“停止未确认”结案。
  const auto request_stop = [&](
    GoalOutcome outcome, admittance_controller::StopReason task_reason,
    const admittance_controller::FaultDetail * task_detail, TraceKind kind) {
      admittance_controller::FaultDetail failure_detail;
      if (!start_controlled_stop(outcome, task_reason, task_detail, failure_detail))
      {
        pending_outcome = GoalOutcome::Aborted;
        pending_reason = task_reason;
        pending_stop_failure = true;
        pending_stop_failure_reason = failure_detail.reason;
        pending_stop_failure_detail = failure_detail;
        stop_trace_kind = kind;
        trace.stop_failure_reason = static_cast<int32_t>(failure_detail.reason);
        stop_requested = true;
        state = state_machine_.state();
        return;
      }
      stop_requested = true;
      pending_outcome = outcome;
      pending_reason = task_reason;
      stop_trace_kind = kind;
      stop_runtime_.trace_kind = kind;
      state = state_machine_.state();
    };

  // 1) 取消请求按目标身份匹配。旧目标的取消只消费，不影响当前新目标。
  bool cancel_matched_active = false;
  if (cancel_available)
  {
    if (
      goal_context != nullptr && cancel->slot == current_goal_slot_ &&
      cancel->goal_id == goal_context->goal_id &&
      cancel->execution_generation == goal_context->execution_generation)
    {
      cancel_matched_active = true;
    }
    last_consumed_cancel_ = cancel->request_sequence;
    cancel_available = false;
  }

  // 2) 等待监测、冻结与取消/超时。取消请求优先于完成等待超时。
  if (goal_context != nullptr)
  {
    if (state != admittance_controller::ExecutionState::Running)
    {
      goal_context->freeze_trajectory();
      trace.frozen = true;
    }
    if (
      goal_context->phase == GoalPhase::EndpointWait ||
      goal_context->phase == GoalPhase::WaitingStopResult)
    {
      goal_context->advance_wait(dt);
      trace.wait_elapsed = goal_context->wait_elapsed;
    }
    if (cancel_matched_active)
    {
      if (state == admittance_controller::ExecutionState::Running)
      {
        // 取消不是“写一次保持位置”：进入与超限/失败相同的多周期停止闭环，
        // 反馈确认停止前不产生正常取消结果。
        request_stop(
          GoalOutcome::Cancelled, admittance_controller::StopReason::Cancel,
          nullptr, TraceKind::Cancel);
      }
      else if (state == admittance_controller::ExecutionState::Stopping)
      {
        // 已经在停止：第一次停止原因优先，后续取消不覆盖任务结果。
        if (stop_runtime_.outcome == GoalOutcome::None)
        {
          stop_runtime_.outcome = GoalOutcome::Cancelled;
          stop_runtime_.task_reason = admittance_controller::StopReason::Cancel;
        }
      }
    }
  }

  // 3) 参数版本变化：只在没有取消/停止请求时触发新的停止。
  if (!stop_requested && goal_context != nullptr)
  {
    if (goal_context->trajectory_slot != current_trajectory_slot_)
    {
      trace.kind = TraceKind::Anomaly;
      trace.reason = static_cast<int32_t>(
        admittance_controller::StopReason::ExecutionNotReady);
      trace_buffer_.push(trace);
      return controller_interface::return_type::ERROR;
    }
    const ParameterVersions goal_versions{
      goal_context->parameter_version,
      goal_context->admittance_parameter_version,
      goal_context->stop_parameter_version};
    if (
      state == admittance_controller::ExecutionState::Running &&
      goal_context->phase == GoalPhase::Executing &&
      !parameter_versions_match(goal_versions, cycle_parameter_versions))
    {
      // 参数应用只允许发生在目标接收前；执行中出现版本变化说明有路径绕过了
      // 参数边界，必须停止而不是继续混用新旧配置。
      request_stop(
        GoalOutcome::Aborted,
        admittance_controller::StopReason::ParameterChanged, nullptr,
        TraceKind::Abort);
    }
  }

  // 3) 按 ExecutionState 选择唯一来源。
  if (
    !stop_requested && state == admittance_controller::ExecutionState::Running &&
    goal_context != nullptr && goal_context->phase == GoalPhase::Executing &&
    !goal_context->trajectory_frozen)
  {
    // Running：从同一 tau 采样 q_ref/v_ref/a_ref，再生成正常/导纳候选。
    const double candidate_time = goal_context->candidate_trajectory_time(dt);
    first_sample = !goal_context->trajectory_started;
    bool at_trajectory_end = false;
    size_t segment_index = 0;
    const bool sampled = sample_reference(
      goal_context->trajectory, candidate_time, reference_positions_,
      reference_velocities_, reference_accelerations_, segment_index,
      at_trajectory_end, &reference_acceleration_source_);
    reference_acceleration_valid_ =
      sampled && all_finite(reference_positions_) &&
      all_finite(reference_velocities_) && all_finite(reference_accelerations_);
    trace.sampled = true;
    trace.sampled_time = candidate_time;
    trace.first_sample = first_sample;
    trace.segment_index = segment_index;
    trace.admittance_enabled = admittance_enabled_;
    trace.reference_acceleration_valid = reference_acceleration_valid_;
    trace.reference_acceleration_source =
      static_cast<uint8_t>(reference_acceleration_source_);
    if (reference_positions_.size() == joint_count)
    {
      trace.reference_position0 = reference_positions_[0];
      trace.reference_velocity0 = reference_velocities_[0];
      trace.reference_acceleration0 = reference_accelerations_[0];
    }

    if (!reference_acceleration_valid_)
    {
      request_stop(
        GoalOutcome::Aborted,
        admittance_controller::StopReason::NumericalFailure, nullptr,
        TraceKind::Abort);
    }
    else
    {
      // 路径容差与实际反馈比较，对象是本周期名义参考，不是导纳后的候选。
      // 跟随保护比较已写命令，两者都在生成正常候选之前检查。
      admittance_controller::FaultDetail path_detail;
      admittance_controller::FaultDetail following_detail;
      const bool path_ok = check_path_tolerance(
        *goal_context, reference_positions_, reference_velocities_, trace, path_detail);
      const bool following_ok = check_following_protection(
        *goal_context, trace, following_detail);
      if (!path_ok || !following_ok)
      {
        detail = path_ok ? following_detail : path_detail;
        request_stop(GoalOutcome::Aborted, detail.reason, &detail, TraceKind::Abort);
        trace.check_joint = detail.joint;
        trace.check_component = static_cast<int32_t>(detail.constraint);
        trace.check_value = detail.value;
        trace.check_limit = detail.limit;
        trace.reason = static_cast<int32_t>(detail.reason);
      }
      else if (!prepare_normal_candidate(period, trace, detail))
      {
        request_stop(GoalOutcome::Aborted, detail.reason, &detail, TraceKind::Abort);
      }
      else
      {
        progress_time = candidate_time;
        progress_segment = segment_index;
        source = OutputSource::Trajectory;
        require_normal_tracking = true;
        commit_trajectory_progress = true;
        endpoint_reach = at_trajectory_end;
      }
    }
  }
  else if (
    !stop_requested && state == admittance_controller::ExecutionState::Running &&
    goal_context != nullptr && goal_context->phase == GoalPhase::EndpointWait &&
    !goal_context->trajectory_frozen)
  {
    // 末端等待：tau 固定在 T，不外推轨迹；名义终点固定，导纳修正仍参与
    // 正常候选和最终检查。名义终点仍继续执行路径容差检查；目标容差与
    // 项目收尾条件分别检查，只有全部满足才请求停止。
    if (
      endpoint_positions_.size() != joint_count ||
      endpoint_velocities_.size() != joint_count || zero_velocity_.size() != joint_count)
    {
      trace.kind = TraceKind::Anomaly;
      trace.reason = static_cast<int32_t>(
        admittance_controller::StopReason::InvalidInput);
      trace_buffer_.push(trace);
      return controller_interface::return_type::ERROR;
    }
    trace.sampled = false;
    trace.sampled_time = goal_context->trajectory_time;
    trace.segment_index = goal_context->segment_index;

    admittance_controller::FaultDetail path_detail;
    admittance_controller::FaultDetail following_detail;
    admittance_controller::FaultDetail goal_detail;
    admittance_controller::FaultDetail completion_detail;
    const bool path_ok = check_path_tolerance(
      *goal_context, endpoint_positions_, zero_velocity_, trace, path_detail);
    bool following_ok = false;
    if (path_ok)
    {
      following_ok = check_following_protection(
        *goal_context, trace, following_detail);
    }

    if (!path_ok || !following_ok)
    {
      detail = path_ok ? following_detail : path_detail;
      request_stop(GoalOutcome::Aborted, detail.reason, &detail, TraceKind::Abort);
      pending_detail = detail;
      pending_detail_valid = true;
      trace.check_joint = detail.joint;
      trace.check_component = static_cast<int32_t>(detail.constraint);
      trace.check_value = detail.value;
      trace.check_limit = detail.limit;
      trace.reason = static_cast<int32_t>(detail.reason);
    }
    else
    {
      const bool goal_ok = standard_goal_satisfied(
        *goal_context, trace, goal_detail);
      const bool completion_ok = completion_conditions_satisfied(
        *goal_context, trace, completion_detail);
      if (goal_ok && completion_ok)
      {
        // 正常完成同样必须经过停止闭环：停止曲线完成且反馈确认后才返回成功。
        request_stop(
          GoalOutcome::Succeeded, admittance_controller::StopReason::None,
          nullptr, TraceKind::Complete);
      }
      else
      {
        // 未到位或尚未静止：在允许时限内继续末端控制。目标时间容差与
        // 控制器级完成超时分别记录，不能混成一个计时器。
        const auto wait_limit = endpoint_wait_limit(*goal_context);
        if (
          wait_limit.seconds > 0.0 &&
          goal_context->wait_elapsed > wait_limit.seconds)
        {
          detail = goal_ok ? completion_detail : goal_detail;
          const auto task_reason = goal_ok
            ? admittance_controller::StopReason::CompletionConditionNotSatisfied
            : wait_limit.reason;
          request_stop(
            GoalOutcome::Aborted, task_reason, &detail, TraceKind::Timeout);
          pending_detail = detail;
          pending_detail_valid = true;
          trace.check_joint = detail.joint;
          trace.check_component = static_cast<int32_t>(detail.constraint);
          trace.check_value = detail.value;
          trace.check_limit = detail.limit;
          trace.reason = static_cast<int32_t>(task_reason);
        }
        else if (!prepare_endpoint_candidate(period, trace, detail))
        {
          request_stop(
            GoalOutcome::Aborted, detail.reason, &detail, TraceKind::Abort);
          pending_detail = detail;
          pending_detail_valid = true;
        }
        else
        {
          progress_time = goal_context->trajectory_time;
          progress_segment = goal_context->segment_index;
          source = OutputSource::Trajectory;
          require_normal_tracking = true;
          commit_trajectory_progress = false;
          endpoint_reach = false;
        }
      }
    }
  }

  // 没有正常轨迹来源时，按执行状态选择停止/保持/故障策略。
  if (source == OutputSource::None)
  {
    if (state == admittance_controller::ExecutionState::Fault)
    {
      // 故障状态优先于取消请求：取消不能把故障伪装成正常取消完成。
      source = OutputSource::Fault;
      if (goal_context != nullptr)
      {
        finish_after_write = true;
        if (!pending_stop_failure)
        {
          pending_outcome = GoalOutcome::Aborted;
          pending_reason = admittance_controller::StopReason::ExecutionNotReady;
          stop_trace_kind = TraceKind::Abort;
        }
      }
    }
    else if (state == admittance_controller::ExecutionState::Stopping)
    {
      // 停止可以跨多个控制周期：没有新请求时仍必须继续生成减速/保持命令，
      // 不能退回 Hold，也不能把状态事件当作已经停止。
      source = OutputSource::Stopping;
    }
    else
    {
      source = OutputSource::Hold;
    }
  }

  // 4) 组装唯一来源的候选。停止/保持/故障都从最后一次已写命令衔接。
  if (
    command_positions_.size() != joint_count ||
    command_velocities_.size() != joint_count ||
    command_accelerations_.size() != joint_count ||
    last_written_positions_.size() != joint_count)
  {
    trace.kind = TraceKind::Anomaly;
    trace.reason = static_cast<int32_t>(
      admittance_controller::StopReason::InvalidInput);
    trace_buffer_.push(trace);
    return controller_interface::return_type::ERROR;
  }

  // 停止生成或停止命令写入失败：记录停止失败原因并进入 Fault。
  // 原始任务原因（取消/超限/完成等）与停止失败原因分开保存。
  const auto enter_fault_for_stop =
    [&](admittance_controller::StopReason stop_reason,
      const admittance_controller::FaultDetail & stop_detail,
      admittance_controller::StopReason task_reason) {
      pending_stop_failure = true;
      pending_stop_failure_reason = stop_reason;
      pending_stop_failure_detail = stop_detail;
      pending_outcome = GoalOutcome::Aborted;
      pending_reason = task_reason;
      stop_runtime_.active = false;
      stop_candidate_ready_ = false;
      admittance_controller::TransitionConditions conditions;
      conditions.stop_capable = false;
      conditions.reference_synced = false;
      conditions.blocking_fault = true;
      state_machine_.handle(
        admittance_controller::ExecutionEvent::StopFailed, conditions);
      state = state_machine_.state();
      source = OutputSource::Fault;
      // 实时线程不直接打印日志：把停止失败写入本周期诊断事件，由非实时
      // 侧消费 trace 后统一输出。这样实时路径不触碰日志/分配/锁。
      trace.kind = stop_trace_kind;
      trace.reason = static_cast<int32_t>(task_reason);
      trace.stop_failure_reason = static_cast<int32_t>(stop_reason);
      trace.stop_failure_joint = stop_detail.joint;
      trace.stop_failure_value = stop_detail.value;
      trace.stop_failure_limit = stop_detail.limit;
    };

  bool write_ok = false;

  // 4a) 正常轨迹来源：先尝试写入正常候选。
  if (source == OutputSource::Trajectory)
  {
    trace.write_attempted = true;
    write_ok = write_checked_command(
      command_positions_, command_velocities_, command_accelerations_, dt,
      require_normal_tracking, detail);
    trace.candidate_write_attempted = true;
    trace.candidate_write_ok = write_ok;
    if (!write_ok)
    {
      // 正常候选被拒绝或写入失败：丢弃未提交的轨迹/导纳候选，并在同周期
      // 发起受控停止，立即生成第一段减速命令（速度来自最后成功写入的历史）。
      const bool rejected_candidate_valid = admittance_candidate_prepared_;
      if (admittance_candidate_prepared_ && admittance_input_ != nullptr)
      {
        admittance_input_->discard_candidate();
        admittance_candidate_prepared_ = false;
      }
      endpoint_reach = false;
      commit_trajectory_progress = false;
      pending_outcome = GoalOutcome::Aborted;
      pending_reason = detail.reason;
      pending_detail = detail;
      pending_detail_valid = true;
      stop_trace_kind = TraceKind::Abort;
      trace.kind = TraceKind::Abort;
      trace.reason = static_cast<int32_t>(detail.reason);
      trace.check_joint = detail.joint;
      trace.check_component = static_cast<int32_t>(detail.constraint);
      trace.check_value = detail.value;
      trace.check_limit = detail.limit;
      admittance_controller::FaultDetail stop_start_detail;
      if (start_controlled_stop(
            GoalOutcome::Aborted, detail.reason, &detail, stop_start_detail))
      {
        source = OutputSource::Stopping;
        require_normal_tracking = false;
        stop_requested = true;
        stop_runtime_.trace_kind = TraceKind::Abort;
      }
      else
      {
        enter_fault_for_stop(
          stop_start_detail.reason, stop_start_detail, detail.reason);
      }
      // 候选已算出但未被接受：立即提交一条独立事件，保留候选、最后已写命令、
      // 提交状态与拒绝原因。不能等最终快照，否则会被停止周期覆盖。
      if (goal_context != nullptr)
      {
        capture_feedback_snapshot(
          current_goal_slot_, *goal_context, false,
          rejected_candidate_valid, false, &trace,
          DiagnosticEventKind::CandidateRejected, &detail);
      }
    }
  }

  // 4b) 停止来源：每周期生成一段减速/终点保持命令，只有写入成功才提交停止状态。
  if (source == OutputSource::Stopping)
  {
    // 跨周期停止的退出类别保存在 StopRuntime；本周期生成/写入失败时，
    // 诊断事件也必须沿用最初的停止原因，不能退回默认类别。
    stop_trace_kind = stop_runtime_.trace_kind;
    admittance_controller::FaultDetail stop_detail;
    if (!prepare_stop_candidate(dt, stop_detail))
    {
      enter_fault_for_stop(
        stop_detail.reason, stop_detail, stop_runtime_.task_reason);
    }
    else
    {
      std::copy(
        stop_positions_.begin(), stop_positions_.end(),
        command_positions_.begin());
      std::copy(
        stop_velocities_.begin(), stop_velocities_.end(),
        command_velocities_.begin());
      std::copy(
        stop_accelerations_.begin(), stop_accelerations_.end(),
        command_accelerations_.begin());
      require_normal_tracking = false;
      trace.write_attempted = true;
      write_ok = write_checked_command(
        command_positions_, command_velocities_, command_accelerations_, dt,
        false, stop_detail);
      if (write_ok)
      {
        if (!commit_stop_candidate())
        {
          admittance_controller::FaultDetail internal_failure;
          internal_failure.reason =
            admittance_controller::StopReason::StopNotAvailable;
          internal_failure.status = admittance_controller::CheckStatus::ExecutionError;
          enter_fault_for_stop(
            internal_failure.reason, internal_failure,
            stop_runtime_.task_reason);
        }
      }
      else
      {
        enter_fault_for_stop(
          stop_detail.reason, stop_detail, stop_runtime_.task_reason);
      }
    }
  }

  // 4c) 保持/故障来源：写保持命令。故障时以“最近一次成功写入”为保持点，
  // 不用较早的保持基准，避免停止失败后命令位置回跳。
  if (source == OutputSource::Hold || source == OutputSource::Fault)
  {
    const std::vector<double> & base =
      source == OutputSource::Fault ? last_written_positions_ : hold_positions_;
    if (base.size() != joint_count)
    {
      trace.kind = TraceKind::Anomaly;
      trace.reason = static_cast<int32_t>(
        admittance_controller::StopReason::InvalidInput);
      trace_buffer_.push(trace);
      return controller_interface::return_type::ERROR;
    }
    std::copy(base.begin(), base.end(), command_positions_.begin());
    std::fill(command_velocities_.begin(), command_velocities_.end(), 0.0);
    std::fill(command_accelerations_.begin(), command_accelerations_.end(), 0.0);
    require_normal_tracking = false;
    trace.write_attempted = true;
    write_ok = write_checked_command(
      command_positions_, command_velocities_, command_accelerations_, dt,
      false, detail);
  }

  if (!write_ok)
  {
    // 停止命令也未能写入：不提交运动状态，但必须给出“停止未确认”的故障结果，
    // 不能静默丢弃，也不能伪装成正常取消完成。原始任务原因与停止失败分开保存。
    const size_t failing_slot = current_goal_slot_;
    if (failing_slot != GoalLedger::kInvalidSlot)
    {
      finish_goal_with_stop_failure(pending_reason, detail.reason, detail);
    }
    trace.write_ok = false;
    trace.kind = TraceKind::Anomaly;
    trace.reason = static_cast<int32_t>(pending_reason);
    trace.stop_failure_reason = static_cast<int32_t>(detail.reason);
    trace.stop_failure_joint = detail.joint;
    trace.stop_failure_value = detail.value;
    trace.stop_failure_limit = detail.limit;
    trace.output_source = static_cast<uint8_t>(source);
    trace.execution_state = static_cast<int32_t>(state_machine_.state());
    if (goal_context != nullptr)
    {
      trace.goal_phase = static_cast<int32_t>(goal_context->phase);
    }
    trace.command_sequence = written_command_sequence_;
    trace.command_hash = written_command_hash_;
    trace.command_position0 = written_command_position0_;
    if (goal_context != nullptr && failing_slot != GoalLedger::kInvalidSlot)
    {
      capture_feedback_snapshot(
        failing_slot, *goal_context, true, false, false, &trace,
        DiagnosticEventKind::Result);
    }
    // 实时线程只提交诊断事件；非实时侧消费 trace 后再输出日志。
    trace_buffer_.push(trace);
    return controller_interface::return_type::ERROR;
  }
  trace.write_ok = true;

  // 6) 写入成功后才提交所选来源的状态；然后才产生结果事件。
  if (source == OutputSource::Trajectory && !endpoint_reach)
  {
    // 正常路径成功：末端等待周期只提交导纳候选，不推进 tau。
    if (commit_trajectory_progress)
    {
      goal_context->commit_trajectory_time(progress_time, progress_segment);
      trace.committed = true;
      trace.committed_after = progress_time;
      trace.segment_index = progress_segment;
      if (trace.first_sample)
      {
        trace.kind = TraceKind::FirstCommit;
      }
    }
    const bool had_admittance_candidate = admittance_candidate_prepared_;
    bool candidate_committed = false;
    if (admittance_candidate_prepared_ && admittance_input_ != nullptr)
    {
      candidate_committed = admittance_input_->commit_candidate();
      admittance_candidate_prepared_ = false;
    }
    capture_feedback_snapshot(
      current_goal_slot_, *goal_context, false, had_admittance_candidate,
      candidate_committed, &trace);
  }
  else if (source == OutputSource::Trajectory && endpoint_reach)
  {
    // tau 到达 T：提交末点进度并把名义终点固定下来，进入末端等待。
    // 此时不产生成功结果；成功必须等实际反馈到位并停止确认之后。
    goal_context->commit_trajectory_time(progress_time, progress_segment);
    const bool had_admittance_candidate = admittance_candidate_prepared_;
    bool candidate_committed = false;
    if (admittance_candidate_prepared_ && admittance_input_ != nullptr)
    {
      candidate_committed = admittance_input_->commit_candidate();
      admittance_candidate_prepared_ = false;
    }
    if (
      reference_positions_.size() == joint_count &&
      reference_velocities_.size() == joint_count &&
      endpoint_positions_.size() == joint_count &&
      endpoint_velocities_.size() == joint_count)
    {
      std::copy(
        reference_positions_.begin(), reference_positions_.end(),
        endpoint_positions_.begin());
      std::copy(
        reference_velocities_.begin(), reference_velocities_.end(),
        endpoint_velocities_.begin());
    }
    goal_context->mark_endpoint_wait();
    trace.committed = true;
    trace.committed_after = progress_time;
    trace.segment_index = progress_segment;
    trace.kind = TraceKind::End;
    capture_feedback_snapshot(
      current_goal_slot_, *goal_context, false, had_admittance_candidate,
      candidate_committed, &trace);
  }
  else if (source == OutputSource::Stopping)
  {
    // 停止可以跨多个周期：退出类别随 StopRuntime 保存，不能依赖请求周期的局部值。
    // 停止命令已成功写入并提交了停止状态；这里推进停止阶段并尝试反馈确认。
    admittance_controller::TransitionConditions stop_conditions;
    stop_conditions.stop_capable = true;
    stop_conditions.reference_synced = true;
    stop_conditions.blocking_fault = false;
    state_machine_.handle(
      admittance_controller::ExecutionEvent::StopCommandReady, stop_conditions);
    if (stop_runtime_.command_complete)
    {
      state_machine_.handle(
        admittance_controller::ExecutionEvent::StopProfileComplete,
        stop_conditions);
    }

    admittance_controller::FaultDetail confirm_detail;
    const bool confirmed = stop_runtime_.command_complete
      ? confirm_stop_feedback(dt, confirm_detail)
      : false;
    if (confirmed)
    {
      // 停止成功：按触发停止的任务结果结案。正常完成还要用实际反馈再核对
      // 一次目标与收尾条件，避免“停止成功但没到位”被报告为成功。
      GoalOutcome final_outcome = stop_runtime_.outcome;
      admittance_controller::StopReason final_reason = stop_runtime_.task_reason;
      admittance_controller::FaultDetail final_detail =
        stop_runtime_.task_detail;
      bool final_detail_valid = stop_runtime_.task_detail_valid;
      if (final_outcome == GoalOutcome::Succeeded && goal_context != nullptr)
      {
        admittance_controller::FaultDetail post_goal_detail;
        admittance_controller::FaultDetail post_completion_detail;
        const bool goal_ok = standard_goal_satisfied(
          *goal_context, trace, post_goal_detail);
        const bool completion_ok = goal_ok
          ? completion_conditions_satisfied(
              *goal_context, trace, post_completion_detail)
          : false;
        if (!goal_ok || !completion_ok)
        {
          final_detail = goal_ok ? post_completion_detail : post_goal_detail;
          final_detail_valid = true;
          final_outcome = GoalOutcome::Aborted;
          final_reason = final_detail.reason;
          stop_trace_kind = TraceKind::Abort;
          trace.check_joint = final_detail.joint;
          trace.check_component = static_cast<int32_t>(final_detail.constraint);
          trace.check_value = final_detail.value;
          trace.check_limit = final_detail.limit;
        }
      }
      if (!establish_hold_baseline() && final_outcome == GoalOutcome::Succeeded)
      {
        final_outcome = GoalOutcome::Aborted;
        final_reason = admittance_controller::StopReason::ExecutionNotReady;
        final_detail = admittance_controller::FaultDetail{};
        final_detail.reason = final_reason;
        final_detail_valid = false;
        stop_trace_kind = TraceKind::Abort;
      }

      // 先决定结果，再采集 final 事件：这样快照同时携带原始原因与停止失败
      // 原因，而状态机仍处于 Stopping，stop_phase 不会丢掉停止阶段。
      const size_t finishing_slot = current_goal_slot_;
      if (finishing_slot != GoalLedger::kInvalidSlot)
      {
        finish_goal(
          final_outcome, final_reason,
          final_detail_valid ? &final_detail : nullptr);
      }
      if (goal_context != nullptr && finishing_slot != GoalLedger::kInvalidSlot)
      {
        capture_feedback_snapshot(
          finishing_slot, *goal_context, true, false, false, &trace,
          DiagnosticEventKind::Result);
      }
      stop_conditions.stop_confirmed = true;
      state_machine_.handle(
        admittance_controller::ExecutionEvent::StopConfirmed, stop_conditions);
      state = state_machine_.state();
      stop_runtime_.active = false;
      if (exit_requested_.load(std::memory_order_acquire))
      {
        // 目标终态已决定且停止反馈已确认；结果发送完成后非实时侧再发布
        // exit_status=stopped，避免入口在目标终态之前卸载控制器。
        exit_phase_.store(static_cast<uint8_t>(ExitPhase::Stopped));
        exit_stop_confirmed_.store(true, std::memory_order_release);
      }
      trace.kind = stop_trace_kind;
      trace.reason = static_cast<int32_t>(final_reason);
    }
    else
    {
      // 反馈尚未确认：继续输出停止终点保持命令并累计整个停止过程的时间。
      // 超时表示停止未被确认，必须进入 Fault 并给出“停止未确认”结果。
      if (stop_requested)
      {
        trace.kind = stop_trace_kind;
        trace.reason = static_cast<int32_t>(stop_runtime_.task_reason);
      }
      stop_runtime_.elapsed += dt;
      if (stop_runtime_.elapsed > stop_timeout_)
      {
        admittance_controller::FaultDetail timeout_detail = confirm_detail;
        if (timeout_detail.reason == admittance_controller::StopReason::None)
        {
          timeout_detail.reason =
            admittance_controller::StopReason::StopConfirmationTimeout;
          timeout_detail.status = admittance_controller::CheckStatus::NotReady;
          timeout_detail.value = stop_runtime_.elapsed;
          timeout_detail.limit = stop_timeout_;
        }
        const auto task_reason = stop_runtime_.task_reason;
        const size_t failing_slot = current_goal_slot_;
        if (goal_context != nullptr)
        {
          // 先过渡到 Fault，再决定结果并采集 final 事件，stop_phase 记录 fault。
          admittance_controller::TransitionConditions fault_conditions;
          fault_conditions.stop_capable = false;
          fault_conditions.reference_synced = false;
          fault_conditions.blocking_fault = true;
          state_machine_.handle(
            admittance_controller::ExecutionEvent::StopFailed, fault_conditions);
          state = state_machine_.state();
        }
        stop_runtime_.active = false;
        if (failing_slot != GoalLedger::kInvalidSlot)
        {
          finish_goal_with_stop_failure(
            task_reason, timeout_detail.reason, timeout_detail);
        }
        if (goal_context != nullptr && failing_slot != GoalLedger::kInvalidSlot)
        {
          capture_feedback_snapshot(
            failing_slot, *goal_context, true, false, false, &trace,
            DiagnosticEventKind::Result);
        }
        trace.kind = TraceKind::Timeout;
        trace.reason = static_cast<int32_t>(task_reason);
        trace.stop_failure_reason = static_cast<int32_t>(timeout_detail.reason);
      }
    }
  }
  else if (source == OutputSource::Fault)
  {
    // 故障策略为保持；状态已经是 Fault，保持命令写入成功后才产生结果。
    const size_t failing_slot = current_goal_slot_;
    bool result_decided_here = false;
    if (failing_slot != GoalLedger::kInvalidSlot)
    {
      if (pending_stop_failure)
      {
        // 停止不可用/生成失败/写入失败：任务原因与停止失败分开保存。
        finish_goal_with_stop_failure(
          pending_reason, pending_stop_failure_reason,
          pending_stop_failure_detail);
        result_decided_here = true;
      }
      else if (finish_after_write)
      {
        finish_goal(
          pending_outcome, pending_reason,
          pending_detail_valid ? &pending_detail : nullptr);
        result_decided_here = true;
      }
    }
    if (result_decided_here)
    {
      trace.kind = stop_trace_kind;
      trace.reason = static_cast<int32_t>(pending_reason);
      if (pending_stop_failure)
      {
        trace.stop_failure_reason =
          static_cast<int32_t>(pending_stop_failure_reason);
        trace.stop_failure_joint = pending_stop_failure_detail.joint;
        trace.stop_failure_value = pending_stop_failure_detail.value;
        trace.stop_failure_limit = pending_stop_failure_detail.limit;
      }
    }
    if (goal_context != nullptr && failing_slot != GoalLedger::kInvalidSlot)
    {
      // 结果原因已经写入上下文后再采集 final 事件，避免只看到状态而看不到
      // “为什么停止/为什么故障”。
      capture_feedback_snapshot(
        failing_slot, *goal_context, true, false, false, &trace,
        result_decided_here ? DiagnosticEventKind::Result
        : DiagnosticEventKind::Final);
    }
  }
  // Hold：只写保持命令；不提交轨迹、导纳或目标结果。

  trace.execution_state = static_cast<int32_t>(state_machine_.state());
  trace.output_source = static_cast<uint8_t>(source);
  if (goal_context != nullptr)
  {
    trace.goal_phase = static_cast<int32_t>(goal_context->phase);
    trace.frozen = goal_context->trajectory_frozen;
    trace.wait_elapsed = goal_context->wait_elapsed;
  }
  trace.command_sequence = written_command_sequence_;
  trace.command_hash = written_command_hash_;
  trace.command_position0 = written_command_position0_;
  trace.command_velocity0 =
    last_commanded_.velocities.size() == joint_names_.size()
      ? last_commanded_.velocities[0]
      : 0.0;
  trace.command_acceleration0 =
    last_commanded_.accelerations.size() == joint_names_.size()
      ? last_commanded_.accelerations[0]
      : 0.0;
  trace_buffer_.push(trace);
  return controller_interface::return_type::OK;
}

}  // namespace moon_jtac_controller

PLUGINLIB_EXPORT_CLASS(
  moon_jtac_controller::MoonJtacController, controller_interface::ControllerInterface)
