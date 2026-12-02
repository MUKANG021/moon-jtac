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

#include "jtac_test_hardware_state.hpp"

#include <array>
#include <atomic>

namespace jtac_test_hardware
{
namespace
{
std::atomic<int> g_feedback_mode{static_cast<int>(FeedbackMode::Normal)};
std::atomic<double> g_following_deviation{0.0};
std::atomic<double> g_velocity_bias{0.0};
std::array<std::atomic<double>, kMaxTestJoints> g_position{};
std::array<std::atomic<double>, kMaxTestJoints> g_velocity{};
std::array<std::atomic<double>, 6> g_ft_raw{};
std::atomic<bool> g_ft_frozen{false};
}  // namespace

void set_feedback_mode(FeedbackMode mode)
{
  g_feedback_mode.store(static_cast<int>(mode), std::memory_order_release);
}

FeedbackMode feedback_mode()
{
  return static_cast<FeedbackMode>(
    g_feedback_mode.load(std::memory_order_acquire));
}

void set_following_deviation(double deviation)
{
  g_following_deviation.store(deviation, std::memory_order_release);
}

double following_deviation()
{
  return g_following_deviation.load(std::memory_order_acquire);
}

void set_velocity_bias(double bias)
{
  g_velocity_bias.store(bias, std::memory_order_release);
}

double velocity_bias()
{
  return g_velocity_bias.load(std::memory_order_acquire);
}

void publish_simulated_state(size_t joint, double position, double velocity)
{
  if (joint >= kMaxTestJoints)
  {
    return;
  }
  g_position[joint].store(position, std::memory_order_release);
  g_velocity[joint].store(velocity, std::memory_order_release);
}

double simulated_position(size_t joint)
{
  return joint < kMaxTestJoints
    ? g_position[joint].load(std::memory_order_acquire)
    : 0.0;
}

double simulated_velocity(size_t joint)
{
  return joint < kMaxTestJoints
    ? g_velocity[joint].load(std::memory_order_acquire)
    : 0.0;
}

void set_ft_raw(const std::array<double, 6> & raw)
{
  for (size_t index = 0; index < raw.size(); ++index)
  {
    g_ft_raw[index].store(raw[index], std::memory_order_release);
  }
}

double ft_raw(size_t component)
{
  return component < g_ft_raw.size()
    ? g_ft_raw[component].load(std::memory_order_acquire)
    : 0.0;
}

void set_ft_frozen(bool frozen)
{
  g_ft_frozen.store(frozen, std::memory_order_release);
}

bool ft_frozen()
{
  return g_ft_frozen.load(std::memory_order_acquire);
}
}  // namespace jtac_test_hardware
