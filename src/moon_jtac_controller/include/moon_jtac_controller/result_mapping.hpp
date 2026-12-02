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

#ifndef MOON_JTAC_CONTROLLER__RESULT_MAPPING_HPP_
#define MOON_JTAC_CONTROLLER__RESULT_MAPPING_HPP_

#include <cstdint>

#include "admittance_controller/fault_types.hpp"
#include "moon_jtac_controller/goal_context.hpp"

namespace moon_jtac_controller
{
/// FollowJointTrajectory 官方 error_code 只覆盖 -1..-5 与 0。
/// 本项目扩展码故意使用 -1001 以下的独立区间，并在错误字符串中带 PROJECT_ 名称，
/// 不冒充官方常量；MoveIt 等客户端按“非 0 即失败”处理时仍然安全。
namespace result_code
{
inline constexpr int32_t kProjectForceLimit = -1001;
inline constexpr int32_t kProjectAdmittanceLimit = -1002;
inline constexpr int32_t kProjectKinematicsFailure = -1003;
inline constexpr int32_t kProjectNumericalFailure = -1004;
inline constexpr int32_t kProjectFollowingError = -1005;
inline constexpr int32_t kProjectCommandConstraint = -1006;
inline constexpr int32_t kProjectCommandWriteFailure = -1007;
inline constexpr int32_t kProjectFeedbackUnavailable = -1008;
inline constexpr int32_t kProjectExecutionNotReady = -1009;
inline constexpr int32_t kProjectStopNotConfirmed = -1010;
inline constexpr int32_t kProjectCompletionCondition = -1011;
inline constexpr int32_t kProjectCompletionTimeout = -1012;
inline constexpr int32_t kProjectPeriodAnomaly = -1013;
inline constexpr int32_t kProjectDeactivated = -1014;
inline constexpr int32_t kProjectInternalError = -1015;
inline constexpr int32_t kProjectParameterChanged = -1016;
inline constexpr int32_t kProjectFtInputInvalid = -1017;

static_assert(kProjectForceLimit < -1000, "project codes must be outside official range");
static_assert(kProjectParameterChanged < -1000, "project codes must be outside official range");
static_assert(kProjectFtInputInvalid < -1000, "project codes must be outside official range");
}  // namespace result_code

/// 终态由 GoalOutcome 决定；error_code 只补充原因，不能反过来改变终态。
/// `stop_unconfirmed` 表示停止阶段没有完成，结果必须明确说明，不能伪装成正常完成。
struct ActionResult
{
  int32_t error_code = 0;
  const char * code_name = "SUCCESSFUL";
  bool stop_unconfirmed = false;
};

/// 纯映射，不访问 Action handle、硬件或状态机。
/// - SUCCEEDED / CANCELED：error_code 0；
/// - 路径/目标容差：官方 PATH/GOAL_TOLERANCE_VIOLATED；
/// - 启动拒绝：INVALID_GOAL；
/// - 跟随、力/导纳、运动学、数值、停止、收尾等：项目扩展码。
ActionResult map_action_result(
  GoalOutcome outcome, admittance_controller::StopReason original_reason,
  admittance_controller::StopReason stop_failure_reason);

/// 扩展码是否落在项目区间，便于测试和诊断。
inline bool is_project_error_code(int32_t code)
{
  return code <= result_code::kProjectForceLimit;
}

}  // namespace moon_jtac_controller

#endif  // MOON_JTAC_CONTROLLER__RESULT_MAPPING_HPP_
