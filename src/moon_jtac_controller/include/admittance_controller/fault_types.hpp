// Copyright (c) 2026, MoonDynamics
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

#ifndef ADMITTANCE_CONTROLLER__FAULT_TYPES_HPP_
#define ADMITTANCE_CONTROLLER__FAULT_TYPES_HPP_

namespace admittance_controller
{
/// 本周期故障或候选拒绝原因，仅用于诊断记录。
/// 记录原因不代表机械臂已经停止：拒绝候选、返回 ERROR 只是不再推进本周期命令，
/// 停止、保持或回退动作由外层异常策略决定。
/// None 表示本周期规则正常完成。
enum class StopReason
{
  None = 0,           // 本周期正常
  Cancel,             // 取消/中止请求
  ForceLimit,         // 力/力矩超限
  FollowingError,     // 跟随误差超限
  AdmittanceLimit,    // 导纳位移/速度超限
  InvalidInput,       // 输入无效（NaN/Inf、尺寸错误、参数无效等）
  KinematicsFailure,  // 运动学插件返回失败
  KinematicsInvalidOutput,  // 运动学插件返回成功，但输出尺寸或数值无效
  NumericalFailure,         // 积分或最终候选结果非有限
  PeriodAnomaly,      // 控制周期异常
  JointLimit,         // 最终关节命令超出关节位置限制
  StepLimit,          // 相对上一次命令的位置变化超限
  ExecutionNotReady,  // 没有有效命令基准或执行状态不允许跟踪
  Unknown,            // 未分类原因
  VelocityLimit,      // 最终关节命令超出速度限制
  AccelerationLimit,  // 最终关节命令超出加速度限制
  VelocityStepLimit,  // 相对上一次命令的速度变化超限
  CommandHistoryInvalid,  // 命令历史不连续，无法建立本周期差分基准
  WriteFailure,           // 本地命令接口写入前检查失败或写入被检测为失败
  StopNotAvailable,       // 缺少停止基准/减速度，或停止目标不可行
  StopCommandRejected,    // 停止候选未通过最终命令检查
  StopConfirmationTimeout,  // 停止曲线完成后反馈未在超时内确认
  HoldCommandRejected,    // 保持目标未通过最终命令检查
  RecoveryRejected,       // 显式恢复条件不满足
  StartRejected,          // 未恢复/参考未同步时拒绝启动
  StopFollowingError,     // 停止过程中反馈相对停止命令的跟随误差超限
  BrakeInfeasible,        // 预计制动距离/时间超出位置边界或停止超时
  FeedbackStale,          // 反馈已被明确标记为过期，不能作为当前执行依据
  GoalToleranceViolation,     // 停止后最终反馈仍不在目标容差内
  GoalTimeToleranceViolation,  // 轨迹结束后超过允许的完成时间仍未到位
  GoalCompletionTimeout,       // 超过控制器级完成等待上限（非 Action 时间容差）
  PathToleranceViolation,      // 实际反馈偏离当前名义参考
  ToleranceUnavailable,        // 容差检查所需的反馈或反馈历史不可用
  CompletionConditionNotSatisfied,  // 项目附加收尾条件未满足
  Deactivated,                 // 控制器停用/切换导致目标强制结束，停止未确认
  OldHeaderTimestamp,          // 已接受目标的启动时间在接管时已过期
  ParameterChanged,            // 目标准备/执行期间运动配置版本发生变化
  FtInputInvalid,              // 力输入失效、未知新鲜度或无法验证；与力超限不同
};

// 检查结果分类：通过、输入错误、约束违反、执行未就绪。
// 与 StopReason 分开，调用方不必从具体原因反推结果类别。
enum class CheckStatus
{
  Pass = 0,
  InputError,
  ConstraintViolation,
  NotReady,
  ExecutionError,
  Cancelled,  // 正常取消/停止请求；不是输入错误，也不表示发生故障
};

// 被违反的约束类型。只描述检查对象，不替代 StopReason。
// 数值只在本版本内部使用；新增类型追加在末尾。
enum class ConstraintType
{
  None = 0,
  OffsetPosition,       // 导纳位置修正
  OffsetVelocity,       // 导纳速度修正
  OffsetAcceleration,   // 导纳加速度修正
  CommandPosition,      // 最终命令位置
  CommandVelocity,      // 最终命令速度
  CommandAcceleration,  // 最终命令加速度
  CommandStepPosition,  // 单周期位置变化
  CommandStepVelocity,  // 单周期速度变化（来自命令历史差分）
  CommandVelocityFromHistory,      // 位置指令差分速度
  CommandAccelerationFromHistory,  // 位置指令差分加速度
  PathPosition,                    // Action 路径位置容差
  PathVelocity,                    // Action 路径速度容差
  GoalPosition,                    // Action 目标位置容差
  GoalVelocity,                    // Action 目标速度容差
  FollowingPosition,               // 项目级命令跟随保护
  CompletionCommandPosition,       // 项目级收尾命令位置条件
  CompletionVelocity,              // 项目级收尾静止速度条件
};

/// 拒绝/故障的具体位置与数值，用于诊断记录；不参与控制计算。
/// joint：关节索引，-1 表示不涉及具体关节；component：六维分量索引 0..5，-1 表示不涉及。
/// 新增字段放在末尾，保持已有 {reason, joint, component, value, limit} 初始化兼容。
struct FaultDetail
{
  StopReason reason = StopReason::None;
  int joint = -1;
  int component = -1;
  double value = 0.0;  // 触发值（或实际值）
  double limit = 0.0;  // 相关阈值；不适用时为 0
  CheckStatus status = CheckStatus::Pass;
  ConstraintType constraint = ConstraintType::None;
  double allowed_lower = 0.0;  // 允许范围下界（含）
  double allowed_upper = 0.0;  // 允许范围上界（含）
  // 制动可行性诊断：沿运动方向所需/剩余空间（不参与检查计算）。
  double required_space = 0.0;
  double remaining_space = 0.0;
};

/// 由故障原因得到检查结果分类，供不直接返回 FaultDetail 的路径使用。
inline CheckStatus check_status_for_reason(StopReason reason)
{
  switch (reason)
  {
    case StopReason::None:
      return CheckStatus::Pass;
    case StopReason::ExecutionNotReady:
      return CheckStatus::NotReady;
    case StopReason::CommandHistoryInvalid:
    case StopReason::StopNotAvailable:
    case StopReason::StopConfirmationTimeout:
    case StopReason::RecoveryRejected:
    case StopReason::StartRejected:
    case StopReason::ToleranceUnavailable:
    case StopReason::ParameterChanged:
    case StopReason::FtInputInvalid:
      return CheckStatus::NotReady;
    case StopReason::WriteFailure:
      return CheckStatus::ExecutionError;
    case StopReason::Cancel:
      // 正常取消不是输入错误；是否进入停止由执行状态机决定。
      return CheckStatus::Cancelled;
    case StopReason::InvalidInput:
    case StopReason::KinematicsFailure:
    case StopReason::KinematicsInvalidOutput:
    case StopReason::NumericalFailure:
    case StopReason::PeriodAnomaly:
    case StopReason::FeedbackStale:
    case StopReason::Unknown:
      return CheckStatus::InputError;
    default:
      return CheckStatus::ConstraintViolation;
  }
}

}  // namespace admittance_controller

#endif  // ADMITTANCE_CONTROLLER__FAULT_TYPES_HPP_
