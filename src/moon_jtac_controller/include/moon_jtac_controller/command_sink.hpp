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

#ifndef MOON_JTAC_CONTROLLER__COMMAND_SINK_HPP_
#define MOON_JTAC_CONTROLLER__COMMAND_SINK_HPP_

#include <cstdint>

#include "admittance_controller/fault_types.hpp"
#include "admittance_controller/joint_command_types.hpp"

namespace moon_jtac_controller
{
/// 同步命令出口的本地接收结果。
///
/// Accepted 只表示宿主命令接口完整接受本次写入，**不表示机器人已经执行
/// 完成**。Partial 表示部分写入，Unknown 表示结果未知；后两者都不能按
/// 成功提交轨迹/停止/导纳状态。
enum class WriteOutcome : std::uint8_t
{
  Accepted = 0,
  Rejected,
  Partial,
  Unknown,
};

struct WriteResult
{
  WriteOutcome outcome = WriteOutcome::Rejected;
  admittance_controller::StopReason reason =
    admittance_controller::StopReason::WriteFailure;
  int joint = -1;
  int component = -1;
  double value = 0.0;
  double limit = 0.0;

  bool accepted() const noexcept { return outcome == WriteOutcome::Accepted; }
  /// 本地已明确拒绝或接受；Partial/Unknown 仍需按失败处理。
  bool definite() const noexcept
  {
    return outcome == WriteOutcome::Accepted || outcome == WriteOutcome::Rejected;
  }
};

/**
 * @brief 纯同步命令出口。
 *
 * 契约：
 * - write() 同步返回，不抛异常；必须报告本地是否完整接受。
 * - 可在同一控制周期多次调用（正常→停止→故障保持）。
 * - 只在调用期间借用 command 视图；实现不得保存指针或容器引用。
 * - 出口只负责本地命令接口写入，不推进轨迹、不提交停止阶段、不修改
 *   导纳积分；这些提交由调用方在 accepted 后完成。
 * - 关节顺序映射和硬件/接口写入由宿主实现负责。
 */
class CommandSink
{
public:
  virtual ~CommandSink() = default;
  virtual WriteResult write(
    const admittance_controller::JointCommandView & command) noexcept = 0;
};

}  // namespace moon_jtac_controller

#endif  // MOON_JTAC_CONTROLLER__COMMAND_SINK_HPP_
