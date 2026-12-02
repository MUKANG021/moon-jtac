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

#include "moon_jtac_controller/parameter_snapshot.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <sstream>
#include <string_view>

namespace moon_jtac_controller
{
namespace
{
constexpr std::string_view kAdmittanceMarker = "admittance_controller.";

template <size_t N>
bool matches_any(
  const std::string & value, const std::array<std::string_view, N> & names)
{
  return std::any_of(
    names.begin(), names.end(), [&value](std::string_view candidate) {
      return value == candidate;
    });
}

/// 去掉可选的前导 '/'；若名称包含节点命名空间后的导纳参数前缀，返回其后半段。
std::string admittance_tail(const std::string & name, bool & is_admittance)
{
  std::string_view view(name);
  while (!view.empty() && view.front() == '/')
  {
    view.remove_prefix(1);
  }
  is_admittance = false;
  if (view.rfind(kAdmittanceMarker, 0) == 0)
  {
    is_admittance = true;
    return std::string(view.substr(kAdmittanceMarker.size()));
  }
  // 允许 "/node_ns/admittance_controller.admittance.mass" 形式。
  const size_t position = view.find(kAdmittanceMarker);
  if (
    position != std::string_view::npos && position > 0 &&
    view[position - 1] == '/')
  {
    is_admittance = true;
    return std::string(view.substr(position + kAdmittanceMarker.size()));
  }
  // 控制器级参数可能带节点命名空间；ROS 参数名的层级分隔符是 '.'，
  // 因此最后一个 '/' 之后就是相对参数名。
  const size_t slash = view.rfind('/');
  if (slash != std::string_view::npos)
  {
    view.remove_prefix(slash + 1);
  }
  return std::string(view);
}

void append_json_string(std::ostringstream & stream, const std::string & value)
{
  stream << '"';
  for (const char character : value)
  {
    switch (character)
    {
      case '"':
        stream << "\\\"";
        break;
      case '\\':
        stream << "\\\\";
        break;
      case '\n':
        stream << "\\n";
        break;
      case '\r':
        stream << "\\r";
        break;
      case '\t':
        stream << "\\t";
        break;
      default:
        if (static_cast<unsigned char>(character) < 0x20)
        {
          // 参数名不应包含控制字符；仍然输出合法 JSON，避免状态话题损坏。
          static constexpr char kHex[] = "0123456789abcdef";
          const auto byte = static_cast<unsigned char>(character);
          stream << "\\u00" << kHex[(byte >> 4) & 0x0F] << kHex[byte & 0x0F];
        }
        else
        {
          stream << character;
        }
        break;
    }
  }
  stream << '"';
}
}  // namespace

ParameterClass classify_parameter(const std::string & name)
{
  bool admittance_parameter = false;
  const std::string tail = admittance_tail(name, admittance_parameter);

  if (admittance_parameter)
  {
    // 导纳块中不允许运行中替换的结构参数。
    static constexpr std::array<std::string_view, 6> kImmutable = {
      "joints", "command_joints", "command_interfaces", "state_interfaces",
      "chainable_command_interfaces", "robot_description"};
    if (matches_any(tail, kImmutable))
    {
      return ParameterClass::Immutable;
    }
    // 上游把运行时参数更新开关放在导纳块内；它只是策略开关，不影响运动。
    if (tail == "enable_parameter_update_without_reactivation")
    {
      return ParameterClass::Diagnostic;
    }
    // stop.* 与显式恢复容差属于停止边界，单独记录版本。
    if (
      tail.rfind("stop.", 0) == 0 || tail == "recover_position_tolerance")
    {
      return ParameterClass::Stop;
    }
    // 其余导纳参数（运动学、FT、重力补偿、增益、导纳限值）都影响运动。
    return ParameterClass::Motion;
  }

  static constexpr std::array<std::string_view, 11> kImmutable = {
    "joints", "command_interfaces", "state_interfaces", "action_name",
    "enable_admittance", "robot_description", "fixed_configuration",
    "configuration_name", "configuration_source",
    "configuration_source_digest", "configuration_record_dir"};
  if (matches_any(tail, kImmutable))
  {
    return ParameterClass::Immutable;
  }
  if (tail == "trace_logging_enabled" || tail == "use_sim_time")
  {
    return ParameterClass::Diagnostic;
  }
  // FT 有效性和独立力阈值只在配置期读取，没有运行时应用路径；即使固定配置
  // 开关被关闭，也不能接受后静默不生效。
  if (
    tail.rfind("force_exit.", 0) == 0 || tail == "ft_freshness_max_age")
  {
    return ParameterClass::Immutable;
  }
  // 顶层 stop.* 与显式恢复容差属于停止边界，单独记录版本。
  if (tail.rfind("stop.", 0) == 0 || tail == "recover_position_tolerance")
  {
    return ParameterClass::Stop;
  }
  // 未知的控制器级参数不阻塞 ROS 内部参数；只把已知的运动参数当作运动配置。
  static constexpr std::array<std::string_view, 6> kMotionPrefixes = {
    "max_", "min_", "default_", "following_", "completion_", "start_"};
  const bool known_motion =
    tail == "alpha" || tail == "position_min" || tail == "position_max" ||
    tail == "max_trajectory_points" || tail == "max_trajectory_duration" ||
    tail == "goal_start_lateness_tolerance" ||
    tail == "endpoint_velocity_tolerance" ||
    tail == "control_period.min" || tail == "control_period.max" ||
    tail == "goal_completion_timeout" ||
    std::any_of(
      kMotionPrefixes.begin(), kMotionPrefixes.end(),
      [&tail](std::string_view prefix) {
        return tail.rfind(prefix, 0) == 0;
      });
  return known_motion ? ParameterClass::Motion : ParameterClass::Diagnostic;
}

ParameterDecision decide_parameter_update(
  ParameterClass parameter_class, bool fixed_configuration)
{
  if (fixed_configuration &&
    (parameter_class == ParameterClass::Motion ||
    parameter_class == ParameterClass::Stop))
  {
    return ParameterDecision::Rejected;
  }
  switch (parameter_class)
  {
    case ParameterClass::Immutable:
      return ParameterDecision::Rejected;
    case ParameterClass::Motion:
    case ParameterClass::Stop:
      return ParameterDecision::Deferred;
    case ParameterClass::Diagnostic:
    default:
      return ParameterDecision::Applied;
  }
}

bool parameter_versions_match(
  const ParameterVersions & goal_versions,
  const ParameterVersions & current_versions)
{
  return goal_versions.motion == current_versions.motion &&
         goal_versions.admittance == current_versions.admittance &&
         goal_versions.stop == current_versions.stop;
}

std::string parameter_status_json(const ParameterUpdateStatus & status)
{
  std::ostringstream stream;
  stream << "{\"seq\":" << status.sequence
         << ",\"state\":\"" << parameter_decision_name(status.decision) << '"'
         << ",\"class\":\"" << parameter_class_name(status.parameter_class) << '"'
         << ",\"names\":[";
  for (size_t index = 0; index < status.names.size(); ++index)
  {
    if (index != 0)
    {
      stream << ',';
    }
    append_json_string(stream, status.names[index]);
  }
  stream << "],\"motion_version\":" << status.versions.motion
         << ",\"admittance_version\":" << status.versions.admittance
         << ",\"stop_version\":" << status.versions.stop
         << ",\"detail\":";
  append_json_string(stream, status.detail);
  stream << ",\"session_id\":";
  append_json_string(stream, status.session_id);
  stream << ",\"published_ns\":" << status.published_ns << '}';
  return stream.str();
}

}  // namespace moon_jtac_controller
