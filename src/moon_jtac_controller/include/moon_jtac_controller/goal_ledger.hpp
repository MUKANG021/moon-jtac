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

#ifndef MOON_JTAC_CONTROLLER__GOAL_LEDGER_HPP_
#define MOON_JTAC_CONTROLLER__GOAL_LEDGER_HPP_

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

#include "moon_jtac_controller/goal_context.hpp"

namespace moon_jtac_controller
{
/**
 * @brief 每个目标的身份、阶段和待发送结果账本。
 *
 * 不是第二套执行状态机：本类不决定本周期谁生成命令，也不管理停止轨迹。
 * 它只回答“哪个目标、执行到哪里、结果是否已经决定、结果是否已经发送”。
 * 每个槽位只属于一个目标；结果发送依据槽位内的 handle 对应关系，
 * 不从“当前 active goal”临时推断。
 */
class GoalLedger
{
public:
  static constexpr size_t kSlotCount = 8;
  static constexpr size_t kInvalidSlot = static_cast<size_t>(-1);

  // 槽位投递状态；公开只为了让测试/诊断读取，不参与执行状态判断。
  enum class SlotState : uint32_t
  {
    Free = 0,
    Reserved,
    Active,
    ResultReady,
    Delivering,
  };

  GoalLedger();

  /// 生命周期切换时清空所有槽位；只允许在非实时线程调用。
  /// 清空前等待实时线程退出所有槽位，不能直接把访问计数强制清零。
  void reset();

  /// 为非实时接收的目标预留槽位并写入上下文；没有空槽时返回 kInvalidSlot。
  size_t admit(const GoalContext & context);

  /// 按 Goal UUID 查找仍在账本中的目标槽位（Reserved/Active/待发送结果）。
  /// 用于 handle_accepted 晚到时，按身份找到停用/清理前已记录终态的目标。
  size_t find_by_uuid(const std::array<uint8_t, 16> & uuid) const;

  /// 是否还有 ResultReady/Delivering 的结果等待送达确认。
  bool has_pending_results() const;
  size_t pending_result_count() const;

  /// 只读或由实时线程更新当前目标；返回 nullptr 表示槽位无效。
  GoalContext * context(size_t slot);
  const GoalContext * context(size_t slot) const;

  bool is_active(size_t slot) const;
  bool is_ready(size_t slot) const;
  bool has_free_slot() const;
  size_t active_slot() const;

  /// 运动输出权是否仍被 Reserved/Active 目标持有。
  /// ResultReady/Delivering 只占结果槽位，不再持有运动输出权，因此不阻止
  /// 下一个目标入账；旧结果继续留在自己的槽位直到非实时发送并释放。
  bool has_active_goal() const;

  /// 目标进入执行阶段；仅 Active 槽位可转换。
  bool start(size_t slot);
  bool mark_endpoint_wait(size_t slot);
  bool mark_waiting_stop_result(size_t slot);

  /// 非实时侧发布“待执行”请求前调用的明确入口：槽位必须仍为 Active、
  /// 上下文仍在 Pending，且尚未发布过请求。序列号写入上下文，供 RT 侧
  /// 与它收到的请求快照对照；重复发布返回 false。
  bool publish_pending(size_t slot, uint64_t request_sequence);

  /// 实时侧接受已发布请求快照：槽位、目标身份、代次、阶段和序列号必须全部一致。
  bool pending_request_matches(
    size_t slot, uint64_t goal_id, uint64_t execution_generation,
    uint64_t request_sequence) const;

  /// 取消匹配：同时校验活动槽位、目标 ID/代次和 UUID。
  /// 不检查 ROS handle；handle 绑定由 ROS 层自行校验。
  enum class CancelMatchStatus : uint8_t
  {
    Matched = 0,
    NoActiveGoal,
    StaleIdentity,
    ResultDecided,
  };

  struct CancelMatch
  {
    CancelMatchStatus status = CancelMatchStatus::NoActiveGoal;
    size_t slot = kInvalidSlot;
  };

  CancelMatch match_cancel(
    const std::array<uint8_t, 16> & uuid, uint64_t goal_id,
    uint64_t execution_generation) const;

  /// 决定结果并置为待发送。重复调用不会覆盖已决定的结果。
  /// 只写枚举与状态，不分配/释放内存，可在实时线程调用。
  bool finish(
    size_t slot, GoalOutcome outcome, admittance_controller::StopReason reason);

  /// 停止阶段失败的专用终态：保留任务原因，单独保存停止失败，结果固定 Aborted。
  bool finish_with_stop_failure(
    size_t slot, admittance_controller::StopReason task_reason,
    admittance_controller::StopReason stop_reason);

  /// 结果领取凭据：槽位只是存储位置，不能单独代表目标身份。
  /// goal_id + execution_generation 标识目标，delivery_sequence 标识本次领取尝试；
  /// 三者都不随 reset() 或槽位回收回退，旧凭据不能确认或重排新目标/新尝试。
  struct ResultReceipt
  {
    size_t slot = kInvalidSlot;
    uint64_t goal_id = 0;
    uint64_t execution_generation = 0;
    uint64_t delivery_sequence = 0;
  };

  /// 非实时消费者领取一个已决定但未发送的结果；成功后该槽位进入 Delivering，
  /// 并返回本次领取的完整凭据。后续 requeue/acknowledge 必须使用同一凭据。
  bool take_ready(ResultReceipt & receipt);

  /// 发送前发现 handle/上下文缺失时把槽位放回待发送，避免静默丢弃终态。
  /// 只接受与当前 Delivering 领取完全匹配的凭据；否则不改动槽位并返回 false。
  bool requeue(const ResultReceipt & receipt);

  /// 实时线程在访问槽位上下文期间登记；非实时回收会等待计数归零后才
  /// 清空上下文并标记 Free，保证非实时线程不会在实时线程仍持有指针时回收。
  void rt_enter(size_t slot);
  void rt_exit(size_t slot);
  uint32_t rt_access_count(size_t slot) const;

  /// 撤销尚未决定结果的预留/活动槽位（例如 accepted 阶段失败回滚）。
  /// 必须同时匹配槽位、目标 ID 与执行代次；结果已决定的槽位只能经送达确认回收。
  bool cancel_reservation(
    size_t slot, uint64_t goal_id, uint64_t execution_generation);

  /// 结果送达确认：只接受与当前 Delivering 领取完全匹配的凭据；
  /// 成功后释放并返回 true。重复确认、旧领取或未领取的结果返回 false，
  /// 且不改其他槽位。
  bool acknowledge_result(const ResultReceipt & receipt);

  /// 校验请求是否属于当前活动目标；用于拒绝旧目标的延迟取消。
  bool matches_active(uint64_t goal_id, uint64_t execution_generation) const;
  static bool same_uuid(
    const std::array<uint8_t, 16> & lhs, const std::array<uint8_t, 16> & rhs);

private:
  struct Entry
  {
    std::atomic<uint32_t> state{static_cast<uint32_t>(SlotState::Free)};
    // 当前 Delivering 领取的序号；0 表示没有领取。新领取覆盖该值，
    // 使同一槽位上一次领取产生的旧凭据失效。
    std::atomic<uint64_t> delivery_sequence{0};
    GoalContext context;
  };

  static SlotState load_state(const Entry & entry);
  static void store_state(Entry & entry, SlotState state);

  /// 凭据必须同时匹配槽位、状态、目标身份和本次领取序号。
  bool receipt_matches(const ResultReceipt & receipt) const;

  /// 无条件回收槽位（内部使用）。等待实时线程退出后才清空上下文。
  void discard_slot(size_t slot);

  std::array<Entry, kSlotCount> entries_;
  std::atomic<int32_t> active_slot_{-1};
  // 领取序号只增不减，reset() 也不回退；旧凭据在随后命中同一槽位时必然
  // 与本次领取序号不同，不会被误认为当前尝试。
  std::atomic<uint64_t> next_delivery_sequence_{1};
  // 实时线程对槽位上下文的访问计数。只允许单写者递增/递减；
  // 非实时回收在非实时线程等待归零，之后才允许清空/复用上下文。
  std::array<std::atomic<uint32_t>, kSlotCount> rt_access_{};
};

}  // namespace moon_jtac_controller

#endif  // MOON_JTAC_CONTROLLER__GOAL_LEDGER_HPP_
