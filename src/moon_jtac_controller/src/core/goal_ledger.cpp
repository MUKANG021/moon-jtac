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

#include "moon_jtac_controller/goal_ledger.hpp"

#include <algorithm>
#include <thread>

namespace moon_jtac_controller
{
GoalLedger::GoalLedger() = default;

GoalLedger::SlotState GoalLedger::load_state(const Entry & entry)
{
  return static_cast<SlotState>(entry.state.load(std::memory_order_acquire));
}

void GoalLedger::store_state(Entry & entry, SlotState state)
{
  entry.state.store(static_cast<uint32_t>(state), std::memory_order_release);
}

void GoalLedger::reset()
{
  // 非实时回收必须等待实时线程退出所有槽位。直接把计数清零会让仍持有
  // 上下文指针的实时周期读到已清空/复用的槽位。
  for (size_t slot = 0; slot < entries_.size(); ++slot)
  {
    while (rt_access_[slot].load(std::memory_order_acquire) != 0)
    {
      std::this_thread::yield();
    }
  }
  active_slot_.store(-1, std::memory_order_release);
  for (size_t slot = 0; slot < entries_.size(); ++slot)
  {
    entries_[slot].delivery_sequence.store(0, std::memory_order_release);
    entries_[slot].context = GoalContext{};
    store_state(entries_[slot], SlotState::Free);
  }
}

size_t GoalLedger::find_by_uuid(const std::array<uint8_t, 16> & uuid) const
{
  for (size_t slot = 0; slot < entries_.size(); ++slot)
  {
    if (load_state(entries_[slot]) == SlotState::Free)
    {
      continue;
    }
    if (same_uuid(entries_[slot].context.uuid, uuid))
    {
      return slot;
    }
  }
  return kInvalidSlot;
}

bool GoalLedger::has_pending_results() const
{
  return pending_result_count() != 0;
}

size_t GoalLedger::pending_result_count() const
{
  size_t count = 0;
  for (const auto & entry : entries_)
  {
    const SlotState state = load_state(entry);
    if (state == SlotState::ResultReady || state == SlotState::Delivering)
    {
      ++count;
    }
  }
  return count;
}

void GoalLedger::rt_enter(size_t slot)
{
  if (slot < rt_access_.size())
  {
    rt_access_[slot].fetch_add(1, std::memory_order_acq_rel);
  }
}

void GoalLedger::rt_exit(size_t slot)
{
  if (slot < rt_access_.size())
  {
    rt_access_[slot].fetch_sub(1, std::memory_order_acq_rel);
  }
}

uint32_t GoalLedger::rt_access_count(size_t slot) const
{
  return slot < rt_access_.size()
    ? rt_access_[slot].load(std::memory_order_acquire)
    : 0u;
}

size_t GoalLedger::admit(const GoalContext & context)
{
  for (size_t slot = 0; slot < entries_.size(); ++slot)
  {
    auto & entry = entries_[slot];
    uint32_t expected = static_cast<uint32_t>(SlotState::Free);
    if (!entry.state.compare_exchange_strong(
          expected, static_cast<uint32_t>(SlotState::Reserved), std::memory_order_acq_rel))
    {
      continue;
    }

    // 上下文在标记 Active 之前写入；另一个目标的延迟取消只能看到旧 active_slot。
    entry.context = context;

    // 运动输出权只允许一个 Reserved/Active 目标持有。
    // 旧目标 finish 后状态为 ResultReady，不再持有运动输出权；它的结果
    // 继续留在本槽位，active_slot 可以切换到新目标，二者互不覆盖。
    int32_t current = active_slot_.load(std::memory_order_acquire);
    bool acquired = false;
    while (true)
    {
      if (current >= 0)
      {
        const SlotState current_state =
          load_state(entries_[static_cast<size_t>(current)]);
        if (
          current_state == SlotState::Reserved ||
          current_state == SlotState::Active)
        {
          break;
        }
      }
      if (active_slot_.compare_exchange_weak(
            current, static_cast<int32_t>(slot), std::memory_order_acq_rel))
      {
        acquired = true;
        break;
      }
    }
    if (!acquired)
    {
      entry.context = GoalContext{};
      store_state(entry, SlotState::Free);
      return kInvalidSlot;
    }
    store_state(entry, SlotState::Active);
    return slot;
  }
  return kInvalidSlot;
}

GoalContext * GoalLedger::context(size_t slot)
{
  return slot < entries_.size() ? &entries_[slot].context : nullptr;
}

const GoalContext * GoalLedger::context(size_t slot) const
{
  return slot < entries_.size() ? &entries_[slot].context : nullptr;
}

bool GoalLedger::is_active(size_t slot) const
{
  return slot < entries_.size() && load_state(entries_[slot]) == SlotState::Active;
}

bool GoalLedger::is_ready(size_t slot) const
{
  return slot < entries_.size() && load_state(entries_[slot]) == SlotState::ResultReady;
}

bool GoalLedger::has_free_slot() const
{
  for (const auto & entry : entries_)
  {
    if (load_state(entry) == SlotState::Free)
    {
      return true;
    }
  }
  return false;
}

size_t GoalLedger::active_slot() const
{
  const int32_t slot = active_slot_.load(std::memory_order_acquire);
  return slot < 0 ? kInvalidSlot : static_cast<size_t>(slot);
}

bool GoalLedger::has_active_goal() const
{
  const int32_t slot = active_slot_.load(std::memory_order_acquire);
  if (slot < 0)
  {
    return false;
  }
  const SlotState state = load_state(entries_[static_cast<size_t>(slot)]);
  return state == SlotState::Reserved || state == SlotState::Active;
}

bool GoalLedger::start(size_t slot)
{
  if (!is_active(slot))
  {
    return false;
  }
  entries_[slot].context.start();
  return true;
}

bool GoalLedger::mark_endpoint_wait(size_t slot)
{
  if (!is_active(slot))
  {
    return false;
  }
  entries_[slot].context.mark_endpoint_wait();
  return true;
}

bool GoalLedger::mark_waiting_stop_result(size_t slot)
{
  if (!is_active(slot))
  {
    return false;
  }
  entries_[slot].context.mark_waiting_stop_result();
  return true;
}

bool GoalLedger::publish_pending(size_t slot, uint64_t request_sequence)
{
  if (!is_active(slot) || request_sequence == 0)
  {
    return false;
  }
  auto & context = entries_[slot].context;
  if (context.phase != GoalPhase::Pending || context.pending_request_sequence != 0)
  {
    return false;
  }
  context.pending_request_sequence = request_sequence;
  return true;
}

bool GoalLedger::pending_request_matches(
  size_t slot, uint64_t goal_id, uint64_t execution_generation,
  uint64_t request_sequence) const
{
  if (slot >= entries_.size() || !is_active(slot) || request_sequence == 0)
  {
    return false;
  }
  const auto & context = entries_[slot].context;
  return context.phase == GoalPhase::Pending &&
         context.pending_request_sequence == request_sequence &&
         context.goal_id == goal_id &&
         context.execution_generation == execution_generation;
}

GoalLedger::CancelMatch GoalLedger::match_cancel(
  const std::array<uint8_t, 16> & uuid, uint64_t goal_id,
  uint64_t execution_generation) const
{
  CancelMatch match;
  const size_t slot = active_slot();
  if (slot == kInvalidSlot || !is_active(slot))
  {
    match.status = CancelMatchStatus::NoActiveGoal;
    return match;
  }
  match.slot = slot;
  const auto & context = entries_[slot].context;
  if (
    context.goal_id != goal_id ||
    context.execution_generation != execution_generation ||
    !same_uuid(context.uuid, uuid))
  {
    match.status = CancelMatchStatus::StaleIdentity;
    return match;
  }
  if (context.result_decided() || context.phase == GoalPhase::ResultPending)
  {
    match.status = CancelMatchStatus::ResultDecided;
    return match;
  }
  match.status = CancelMatchStatus::Matched;
  return match;
}

bool GoalLedger::finish(
  size_t slot, GoalOutcome outcome, admittance_controller::StopReason reason)
{
  if (!is_active(slot))
  {
    return false;
  }
  entries_[slot].context.finish(outcome, reason);
  store_state(entries_[slot], SlotState::ResultReady);
  return true;
}

bool GoalLedger::finish_with_stop_failure(
  size_t slot, admittance_controller::StopReason task_reason,
  admittance_controller::StopReason stop_reason)
{
  if (!is_active(slot))
  {
    return false;
  }
  entries_[slot].context.finish_with_stop_failure(task_reason, stop_reason);
  store_state(entries_[slot], SlotState::ResultReady);
  return true;
}

bool GoalLedger::take_ready(ResultReceipt & receipt)
{
  for (size_t candidate = 0; candidate < entries_.size(); ++candidate)
  {
    auto & entry = entries_[candidate];
    uint32_t expected = static_cast<uint32_t>(SlotState::ResultReady);
    if (entry.state.compare_exchange_strong(
          expected, static_cast<uint32_t>(SlotState::Delivering), std::memory_order_acq_rel))
    {
      // 每次领取（含同一目标的重试）都分配新序号，旧领取凭据随即失效。
      const uint64_t sequence =
        next_delivery_sequence_.fetch_add(1, std::memory_order_acq_rel);
      entry.delivery_sequence.store(sequence, std::memory_order_release);
      receipt.slot = candidate;
      receipt.goal_id = entry.context.goal_id;
      receipt.execution_generation = entry.context.execution_generation;
      receipt.delivery_sequence = sequence;
      return true;
    }
  }
  return false;
}

bool GoalLedger::receipt_matches(const ResultReceipt & receipt) const
{
  if (
    receipt.slot >= entries_.size() || receipt.delivery_sequence == 0)
  {
    return false;
  }
  const auto & entry = entries_[receipt.slot];
  if (load_state(entry) != SlotState::Delivering)
  {
    return false;
  }
  if (entry.delivery_sequence.load(std::memory_order_acquire) != receipt.delivery_sequence)
  {
    return false;
  }
  return entry.context.goal_id == receipt.goal_id &&
         entry.context.execution_generation == receipt.execution_generation;
}

bool GoalLedger::requeue(const ResultReceipt & receipt)
{
  if (!receipt_matches(receipt))
  {
    return false;
  }
  uint32_t expected = static_cast<uint32_t>(SlotState::Delivering);
  return entries_[receipt.slot].state.compare_exchange_strong(
    expected, static_cast<uint32_t>(SlotState::ResultReady), std::memory_order_acq_rel);
}

bool GoalLedger::cancel_reservation(
  size_t slot, uint64_t goal_id, uint64_t execution_generation)
{
  if (slot >= entries_.size())
  {
    return false;
  }
  auto & entry = entries_[slot];
  if (load_state(entry) != SlotState::Active)
  {
    return false;
  }
  // 身份不匹配说明槽位已经复用或调用方持有旧目标；不能回收当前目标。
  if (
    entry.context.goal_id != goal_id ||
    entry.context.execution_generation != execution_generation ||
    entry.context.result_decided())
  {
    return false;
  }
  discard_slot(slot);
  return true;
}

void GoalLedger::discard_slot(size_t slot)
{
  if (slot >= entries_.size())
  {
    return;
  }
  // 非实时回收必须先等实时线程退出该槽位。实时线程在 update() 期间
  // 通过 rt_enter/rt_exit 登记；这里阻塞到计数归零后再清空上下文，
  // 防止上一周期仍持有指针时上下文被回收或被下一目标覆盖。
  while (rt_access_[slot].load(std::memory_order_acquire) != 0)
  {
    std::this_thread::yield();
  }
  int32_t expected = static_cast<int32_t>(slot);
  active_slot_.compare_exchange_strong(
    expected, -1, std::memory_order_acq_rel);
  entries_[slot].delivery_sequence.store(0, std::memory_order_release);
  entries_[slot].context = GoalContext{};
  store_state(entries_[slot], SlotState::Free);
}

bool GoalLedger::acknowledge_result(const ResultReceipt & receipt)
{
  if (!receipt_matches(receipt))
  {
    return false;
  }
  discard_slot(receipt.slot);
  return true;
}

bool GoalLedger::matches_active(uint64_t goal_id, uint64_t execution_generation) const
{
  const size_t slot = active_slot();
  if (slot == kInvalidSlot || !is_active(slot))
  {
    return false;
  }
  const auto & context = entries_[slot].context;
  return context.goal_id == goal_id && context.execution_generation == execution_generation;
}

bool GoalLedger::same_uuid(
  const std::array<uint8_t, 16> & lhs, const std::array<uint8_t, 16> & rhs)
{
  return std::equal(lhs.begin(), lhs.end(), rhs.begin());
}

}  // namespace moon_jtac_controller
