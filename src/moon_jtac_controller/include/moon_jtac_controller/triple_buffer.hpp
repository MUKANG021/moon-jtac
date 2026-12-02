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

#ifndef MOON_JTAC_CONTROLLER__TRIPLE_BUFFER_HPP_
#define MOON_JTAC_CONTROLLER__TRIPLE_BUFFER_HPP_

#include <array>
#include <atomic>
#include <cstdint>
#include <type_traits>

namespace moon_jtac_controller
{
/**
 * @brief 单生产者/单消费者、无锁的三缓冲交接。
 *
 * 双缓冲 + 原子索引不足以保证消费者读取期间不被生产者覆盖：生产者在下一
 * 周期可能重新选中消费者正在复制的槽位。本实现固定占用三个槽位：
 * - `back` 只由生产者写入；
 * - `middle` 是最近一次完成写入、等待消费者取走的槽位；
 * - `front` 归消费者所有，生产者永远不会写入。
 *
 * 槽位索引与发布代数打包在同一个原子状态里。生产者的 CAS 一次完成
 * “把刚写完的 back 变成 middle”和“发布代数 +1”；消费者成功交换
 * middle/front 时，读到的代数就是它所取走槽位对应的那一代。代数和槽位
 * 不会出现“看到新代数，却交换到更旧槽位”的错配——这正是分开使用两个
 * 原子量时会出现序号回退的原因。
 *
 * 消费者复制自己独占的 `front` 期间，生产者只会写 `back`，因此不需要锁，
 * 也不会读到撕裂的快照。消费者不得在复制完成后重新读取发布代数：那会把
 * 尚未取走的更新帧误记为“已读”，造成遗漏。
 *
 * T 必须是可平凡复制的定长类型；写入/读取都不分配内存。
 * 槽位初始化为 T{}，调用方可使用其中的 sequence/valid 字段判断是否已有数据。
 */
template <typename T>
class TripleBuffer
{
  static_assert(
    std::is_trivially_copyable<T>::value,
    "TripleBuffer requires a trivially copyable payload");

public:
  TripleBuffer() = default;

  /// 生产者入口；只允许一个线程调用。
  void write(const T & value)
  {
    uint64_t state = state_.load(std::memory_order_acquire);
    // back 在生产者本次 write 期间归生产者所有：消费者的 CAS 只交换
    // middle/front，不会改变 back，因此重试时仍写同一槽位。
    const uint32_t back = index(state, kBackShift);
    slots_[back] = value;
    for (;;)
    {
      const uint32_t middle = index(state, kMiddleShift);
      const uint32_t front = index(state, kFrontShift);
      // 新 back = 旧 middle（下一块可写区），新 middle = 刚写完的 back。
      // 代数与槽位在同一次 CAS 中交接，消费者不会看到错配。
      const uint64_t desired = pack(middle, back, front, counter(state) + 1);
      if (state_.compare_exchange_weak(
            state, desired, std::memory_order_acq_rel,
            std::memory_order_acquire))
      {
        return;
      }
      // CAS 失败只可能是消费者交换了 middle/front；state 已被更新为最新值。
      // back 仍归生产者所有，按新的 middle/front 重试。
    }
  }

  /// 消费者入口；只允许一个线程调用。
  /// 没有新数据时返回上一次的完整副本，而不是交换到一个空/旧槽位。
  T read()
  {
    uint64_t state = state_.load(std::memory_order_acquire);
    uint64_t published = counter(state);
    if (published == last_read_counter_)
    {
      return last_read_value_;
    }
    for (;;)
    {
      const uint32_t middle = index(state, kMiddleShift);
      const uint32_t front = index(state, kFrontShift);
      const uint32_t back = index(state, kBackShift);
      // 交换 middle/front；代数保持本次已观察到的发布值，复制完成后
      // 不再读取新代数，避免把未取走的帧标记为已读。
      const uint64_t desired = pack(back, front, middle, published);
      if (state_.compare_exchange_weak(
            state, desired, std::memory_order_acq_rel,
            std::memory_order_acquire))
      {
        // 交换后消费者拥有旧的 middle（新 front），复制期间生产者不会写它。
        last_read_value_ = slots_[middle];
        last_read_counter_ = published;
        return last_read_value_;
      }
      // 生产者已发布了新帧：代数与 middle 一起更新，按新状态重试。
      published = counter(state);
      if (published == last_read_counter_)
      {
        // 防御性分支：没有可用的更新帧时不要交换到旧槽位。
        return last_read_value_;
      }
    }
  }

  /// 不清空槽位，只把“有数据”语义交给 T 内的 sequence/valid 字段。
  void reset()
  {
    state_.store(pack(0, 1, 2, 0), std::memory_order_release);
    last_read_counter_ = 0;
    last_read_value_ = T{};
    slots_[0] = T{};
    slots_[1] = T{};
    slots_[2] = T{};
  }

private:
  static constexpr uint32_t kIndexMask = 0x3u;
  static constexpr uint32_t kBackShift = 0;
  static constexpr uint32_t kMiddleShift = 2;
  static constexpr uint32_t kFrontShift = 4;
  static constexpr uint32_t kCounterShift = 6;
  static constexpr uint64_t pack(
    uint32_t back, uint32_t middle, uint32_t front, uint64_t counter)
  {
    return (static_cast<uint64_t>(back) & kIndexMask) |
           ((static_cast<uint64_t>(middle) & kIndexMask) << kMiddleShift) |
           ((static_cast<uint64_t>(front) & kIndexMask) << kFrontShift) |
           (counter << kCounterShift);
  }
  static constexpr uint32_t index(uint64_t state, uint32_t shift)
  {
    return static_cast<uint32_t>((state >> shift) & kIndexMask);
  }
  static constexpr uint64_t counter(uint64_t state)
  {
    return state >> kCounterShift;
  }

  std::array<T, 3> slots_{};
  // [front:2][middle:2][back:2][published counter:58]，一次性 CAS 交接。
  std::atomic<uint64_t> state_{pack(0, 1, 2, 0)};
  // 以下两个成员只由消费者线程读写。
  uint64_t last_read_counter_ = 0;
  T last_read_value_{};
};

}  // namespace moon_jtac_controller

#endif  // MOON_JTAC_CONTROLLER__TRIPLE_BUFFER_HPP_
