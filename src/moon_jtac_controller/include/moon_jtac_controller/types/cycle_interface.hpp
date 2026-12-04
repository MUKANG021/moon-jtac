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

#ifndef MOON_JTAC_CONTROLLER__TYPES__CYCLE_INTERFACE_HPP_
#define MOON_JTAC_CONTROLLER__TYPES__CYCLE_INTERFACE_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "admittance_controller/fault_types.hpp"
#include "admittance_controller/joint_command_types.hpp"

namespace moon_jtac_controller
{
/**
 * @brief 纯周期接口的数据所有权。
 *
 * | 数据 | 所有者及有效期 |
 * |---|---|
 * | 关节反馈、FT 元数据、原始力 | 宿主读取；核心在本周期内借用或复制到预分配缓冲 |
 * | 待执行目标、取消请求 | 宿主交接设施持有；核心消费纯请求快照 |
 * | 参数版本 | 非实时更新；核心按固定边界读取 |
 * | 候选、命令历史、停止状态 | 核心持有 |
 * | 最终反馈、诊断事件 | 核心生成；ROS 非实时侧发送 |
 * | GoalHandle、ROS 接口句柄 | ROS 封装持有 |
 *
 * 输入视图只在本次读取/本周期内有效。核心如果要跨周期保留，必须复制到
 * configure/activate 阶段预分配的缓冲，不得保存 BorrowedSpan 或指针。
 *
 * 现有 `CycleClock`（types/cycle_clock.hpp）由宿主在周期入口单独传入；
 * 本头只定义输入/输出视图和返回状态，不复制时钟字段。
 */

/// 宿主交接设施中的纯待执行请求快照。RealtimeBuffer 仍由 ROS 层持有。
struct PendingGoal
{
  std::size_t slot = static_cast<std::size_t>(-1);
  std::uint64_t goal_id = 0;
  std::uint64_t execution_generation = 0;
  std::uint64_t request_sequence = 0;
};

/// 取消请求必须携带目标身份；只匹配槽位、代次和请求序号都一致的请求。
struct PendingCancel
{
  std::size_t slot = static_cast<std::size_t>(-1);
  std::uint64_t goal_id = 0;
  std::uint64_t execution_generation = 0;
  std::uint64_t request_sequence = 0;
};

/// 纯周期返回状态。ROS 层只做 return_type::OK/ERROR 映射，不重新解释原因。
enum class CycleStatus : std::uint8_t
{
  Ok = 0,
  NotConfigured,
  InvalidPeriod,
  FeedbackUnavailable,
  InternalStateMismatch,
  InvalidBuffers,
  CommandWriteFailed,
};

constexpr bool cycle_status_ok(CycleStatus status) noexcept
{
  return status == CycleStatus::Ok;
}

/// 关节反馈借用视图。宿主每周期读取；核心只在本周期内使用。
struct JointFeedbackView
{
  admittance_controller::BorrowedSpan<const double> positions;
  admittance_controller::BorrowedSpan<const double> velocities;
  bool positions_available = false;
  bool velocities_available = false;
  bool positions_finite = false;
  bool velocities_finite = false;
  // 当前 ROS 状态接口没有硬件序列/接收时间证据；字段保留完整契约，不能
  // 用数值或时间戳构造虚假证据。
  bool has_sequence = false;
  std::uint64_t sequence = 0;
  bool has_receive_time = false;
  std::int64_t receive_time_ns = 0;
  bool hardware_freshness_evidence = false;
};

/// FT 有效性元数据视图。核心只在原有 FT 检查点按需读取，不提前组装。
struct FtMetadataView
{
  bool valid_present = false;
  bool age_present = false;
  bool sequence_present = false;
  double valid = 0.0;
  double age_seconds = -1.0;
  double sequence = -1.0;
  bool values_finite = false;
};

/// 原始/补偿后六维力视图。读取时点必须在 FT 有效性检查通过之后。
struct WrenchView
{
  bool raw_valid = false;
  bool compensated_valid = false;
  std::array<double, 6> raw{};
  std::array<double, 6> compensated{};
};

/// 外部基座变换的本周期状态；required=false 表示该实现不依赖外部变换。
struct TransformView
{
  bool required = false;
  bool valid = false;
};

/**
 * @brief 宿主输入适配器。
 *
 * 核心只能通过本接口读取本周期输入，不得直接访问 ROS 传感器、TF 或
 * controller_interface 对象。关节反馈在周期入口读取一次；FT 元数据、
 * 六维力和外部变换保留按需读取，只在原分支的检查位置调用。把所有输入
 * 提前组装成一个大输入包会改变检查优先级和 fresh 的含义，禁止这样做。
 *
 * 所有 read_* 填充的视图只在本次读取/本周期内有效；实现可以复用同一块
 * 调用方缓冲，但不得跨周期保存视图指针。
 */
class CycleInputSource
{
public:
  virtual ~CycleInputSource() = default;

  virtual bool read_joint_feedback(JointFeedbackView & view) = 0;

  /// 以下三项按需读取；调用顺序由控制分支决定，不由适配器预取。
  virtual bool read_ft_metadata(FtMetadataView & view) = 0;
  virtual bool read_wrench(WrenchView & view) = 0;
  virtual bool read_transform(TransformView & view) = 0;
};

/// 核心输出的借用命令视图与故障详情。命令缓冲区由核心持有，只在同步
/// 写入调用期间有效；ROS 命令出口不得保存视图。
struct CycleOutput
{
  admittance_controller::JointCommandView command;
  admittance_controller::FaultDetail fault;
  bool write_attempted = false;
  bool write_accepted = false;
};

static_assert(
  std::is_trivially_copyable<PendingGoal>::value,
  "PendingGoal must be a pure POD snapshot");
static_assert(
  std::is_trivially_copyable<PendingCancel>::value,
  "PendingCancel must be a pure POD snapshot");
static_assert(
  std::is_trivially_copyable<JointFeedbackView>::value,
  "JointFeedbackView must stay borrow-only and non-owning");
static_assert(
  std::is_trivially_copyable<FtMetadataView>::value,
  "FtMetadataView must stay a pure POD");
static_assert(
  std::is_trivially_copyable<WrenchView>::value,
  "WrenchView must stay a pure POD");
static_assert(
  std::is_trivially_copyable<CycleOutput>::value,
  "CycleOutput must not own strings or containers");

}  // namespace moon_jtac_controller

#endif  // MOON_JTAC_CONTROLLER__TYPES__CYCLE_INTERFACE_HPP_
