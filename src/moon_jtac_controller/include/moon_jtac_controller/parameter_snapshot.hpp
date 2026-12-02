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

#ifndef MOON_JTAC_CONTROLLER__PARAMETER_SNAPSHOT_HPP_
#define MOON_JTAC_CONTROLLER__PARAMETER_SNAPSHOT_HPP_

#include <cstdint>
#include <string>
#include <vector>

namespace moon_jtac_controller
{
/**
 * @brief 参数类别决定运行时修改的生效边界。
 *
 * Immutable：关节顺序、接口、插件等结构参数；运行中一律拒绝。
 * Motion：轨迹验证限值、容差、时间参数、导纳增益与导纳限值；有活动目标时
 *         延后到下一个目标接收，空闲时可立即应用。
 * Stop：停止减速度、停止确认边界；与 Motion 分开记录版本，停止过程中永不应用。
 * Diagnostic：只影响诊断输出，可随时立即更新，不改变运动状态。
 */
enum class ParameterClass : uint8_t
{
  Immutable = 0,
  Motion,
  Stop,
  Diagnostic,
};

inline const char * parameter_class_name(ParameterClass parameter_class)
{
  switch (parameter_class)
  {
    case ParameterClass::Immutable:
      return "immutable";
    case ParameterClass::Motion:
      return "motion";
    case ParameterClass::Stop:
      return "stop";
    case ParameterClass::Diagnostic:
    default:
      return "diagnostic";
  }
}

/// 一次参数修改在控制器侧的最终去向。
enum class ParameterDecision : uint8_t
{
  Applied = 0,  // 已进入当前有效配置
  Deferred,     // 已接受，但延迟到下一个目标接收时生效
  Rejected,     // 不允许修改，参数值保持不变
};

inline const char * parameter_decision_name(ParameterDecision decision)
{
  switch (decision)
  {
    case ParameterDecision::Applied:
      return "applied";
    case ParameterDecision::Deferred:
      return "deferred";
    case ParameterDecision::Rejected:
    default:
      return "rejected";
  }
}

/// 按名称分类。接受裸参数名和带 "admittance_controller." 前缀的导纳参数块，
/// 也接受带节点命名空间的全限定名。未知的裸参数按诊断参数处理（例如
/// use_sim_time 等 ROS 内部参数）；未知的导纳参数按运动参数处理（保守）。
ParameterClass classify_parameter(const std::string & name);

/**
 * @brief 纯策略函数：类别 -> 参数设置回调中的处理方式。
 *
 * 结构参数永远拒绝；诊断参数立即应用。固定配置模式下运动/停止参数直接拒绝；
 * 非固定模式保留旧的“接受并延后”语义，供后续能力使用。
 */
ParameterDecision decide_parameter_update(
  ParameterClass parameter_class, bool fixed_configuration = false);

/// 目标接收时固化的三个独立版本号。执行期间只比较数值，不读取参数服务器。
struct ParameterVersions
{
  uint64_t motion = 0;       // 控制器运动限值/容差/时间参数
  uint64_t admittance = 0;   // 导纳规则自身参数版本
  uint64_t stop = 0;         // 停止边界参数
};

/// 三个版本都必须完全一致；任何一项变化都表示准备/启动不再使用同一配置。
bool parameter_versions_match(
  const ParameterVersions & goal_versions,
  const ParameterVersions & current_versions);

/// 非实时参数更新结果，用于锁存状态话题和日志；不参与实时周期。
struct ParameterUpdateStatus
{
  uint64_t sequence = 0;
  ParameterClass parameter_class = ParameterClass::Diagnostic;
  ParameterDecision decision = ParameterDecision::Applied;
  std::vector<std::string> names;
  ParameterVersions versions;
  std::string detail;
  // 本次配置会话与发布时刻：日志器据此丢弃上一会话的锁存旧消息，并把参数
  // 事件关联到同一次运行。
  std::string session_id;
  int64_t published_ns = 0;
};

/// 生成单行 JSON。只在非实时线程调用（允许分配）。
std::string parameter_status_json(const ParameterUpdateStatus & status);

}  // namespace moon_jtac_controller

#endif  // MOON_JTAC_CONTROLLER__PARAMETER_SNAPSHOT_HPP_
