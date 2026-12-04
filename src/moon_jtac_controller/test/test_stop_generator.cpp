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

#include "admittance_controller/stop_generator.hpp"

#include <array>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <new>

#include "gtest/gtest.h"

namespace
{
thread_local bool g_count_allocations = false;
thread_local size_t g_allocation_count = 0;

constexpr size_t kN = 6;

struct Fixture
{
  Fixture()
  {
    positions.fill(0.0);
    velocities.fill(0.0);
    lower.fill(-10.0);
    upper.fill(10.0);
    deceleration.fill(1.0);
    position_margin.fill(0.0);
    acceleration_limit.fill(0.0);
    velocity_step_limit.fill(0.0);
    output_positions.fill(0.0);
    output_velocities.fill(0.0);
    output_accelerations.fill(0.0);
    output_targets.fill(0.0);
    generator.configure(kN);
  }

  admittance_controller::StopGeneratorInput input()
  {
    admittance_controller::StopGeneratorInput value;
    value.num_joints = kN;
    value.position = positions.data();
    value.velocity = velocities.data();
    value.lower = lower.data();
    value.upper = upper.data();
    value.deceleration = deceleration.data();
    value.position_margin = position_margin.data();
    value.acceleration_limit = use_acceleration_limit ? acceleration_limit.data() : nullptr;
    value.velocity_step_limit = use_velocity_step_limit ? velocity_step_limit.data() : nullptr;
    value.history_valid = history_valid;
    value.velocity_valid = velocity_valid;
    return value;
  }

  admittance_controller::StopGeneratorOutput output()
  {
    admittance_controller::StopGeneratorOutput value;
    value.position = output_positions.data();
    value.velocity = output_velocities.data();
    value.acceleration = output_accelerations.data();
    value.target_position = output_targets.data();
    return value;
  }

  std::array<double, kN> positions{};
  std::array<double, kN> velocities{};
  std::array<double, kN> lower{};
  std::array<double, kN> upper{};
  std::array<double, kN> deceleration{};
  std::array<double, kN> position_margin{};
  std::array<double, kN> acceleration_limit{};
  std::array<double, kN> velocity_step_limit{};
  std::array<double, kN> output_positions{};
  std::array<double, kN> output_velocities{};
  std::array<double, kN> output_accelerations{};
  std::array<double, kN> output_targets{};
  bool history_valid = true;
  bool velocity_valid = true;
  bool use_acceleration_limit = false;
  bool use_velocity_step_limit = false;
  admittance_controller::StopGenerator generator;
};
}  // namespace

void * operator new(std::size_t size)
{
  if (g_count_allocations)
  {
    ++g_allocation_count;
  }
  if (void * pointer = std::malloc(size))
  {
    return pointer;
  }
  throw std::bad_alloc();
}

void * operator new[](std::size_t size)
{
  return ::operator new(size);
}

void operator delete(void * pointer) noexcept { std::free(pointer); }
void operator delete[](void * pointer) noexcept { std::free(pointer); }
void operator delete(void * pointer, std::size_t) noexcept { std::free(pointer); }
void operator delete[](void * pointer, std::size_t) noexcept { std::free(pointer); }

TEST(StopGeneratorTest, zero_velocity_is_immediately_complete)
{
  Fixture f;
  ASSERT_EQ(f.generator.start(f.input()), admittance_controller::StopGeneratorResult::Ok);
  auto state = f.generator.initial_state(1);
  auto output = f.output();
  ASSERT_EQ(
    f.generator.step(state, f.input(), 0.01, output), admittance_controller::StopGeneratorResult::Ok);
  for (size_t i = 0; i < kN; ++i)
  {
    EXPECT_DOUBLE_EQ(output.position[i], 0.0);
    EXPECT_DOUBLE_EQ(output.velocity[i], 0.0);
    EXPECT_DOUBLE_EQ(output.acceleration[i], 0.0);
    EXPECT_DOUBLE_EQ(output.target_position[i], 0.0);
  }
  EXPECT_TRUE(output.profile_complete);
  EXPECT_TRUE(output.next_state.complete);
  EXPECT_EQ(output.next_state.stop_id, 1u);
}

TEST(StopGeneratorTest, candidate_computation_does_not_advance_formal_state)
{
  Fixture f;
  f.velocities[0] = 0.5;
  ASSERT_EQ(f.generator.start(f.input()), admittance_controller::StopGeneratorResult::Ok);
  const auto formal_state = f.generator.initial_state(7);
  auto first = f.output();
  auto second = f.output();
  ASSERT_EQ(
    f.generator.step(formal_state, f.input(), 0.01, first), admittance_controller::StopGeneratorResult::Ok);
  ASSERT_EQ(
    f.generator.step(formal_state, f.input(), 0.01, second), admittance_controller::StopGeneratorResult::Ok);

  // 两次候选完全一致，正式状态没有被候选计算修改。
  EXPECT_DOUBLE_EQ(first.position[0], second.position[0]);
  EXPECT_DOUBLE_EQ(first.next_state.elapsed_time, second.next_state.elapsed_time);
  EXPECT_DOUBLE_EQ(formal_state.elapsed_time, 0.0);
  EXPECT_FALSE(formal_state.complete);
}

TEST(StopGeneratorTest, constant_deceleration_reaches_zero_without_reversal)
{
  Fixture f;
  f.positions[0] = 0.0;
  f.velocities[0] = 0.5;
  ASSERT_EQ(f.generator.start(f.input()), admittance_controller::StopGeneratorResult::Ok);

  auto state = f.generator.initial_state(1);
  auto output = f.output();
  double last_position = 0.0;
  double last_velocity = 0.5;
  bool completed = false;
  for (int cycle = 0; cycle < 10; ++cycle)
  {
    ASSERT_EQ(
      f.generator.step(state, f.input(), 0.1, output),
      admittance_controller::StopGeneratorResult::Ok);
    EXPECT_LE(output.velocity[0], last_velocity);
    EXPECT_GE(output.velocity[0], 0.0);
    EXPECT_GE(output.position[0], last_position);
    // 离散差分必须与输出的速度和加速度一致。
    const double diff_velocity = (output.position[0] - last_position) / 0.1;
    const double diff_acceleration = (diff_velocity - last_velocity) / 0.1;
    EXPECT_NEAR(diff_velocity, output.velocity[0], 1e-12);
    EXPECT_NEAR(diff_acceleration, output.acceleration[0], 1e-12);

    last_position = output.position[0];
    last_velocity = output.velocity[0];
    f.positions[0] = output.position[0];
    f.velocities[0] = output.velocity[0];
    state = output.next_state;
    if (output.profile_complete)
    {
      completed = true;
      break;
    }
  }
  ASSERT_TRUE(completed);
  // 0.5/1.0 在 dt=0.1 下需要 5 个周期；最后一周期 v=0，位置不再前进。
  EXPECT_NEAR(output.position[0], 0.1, 1e-12);
  EXPECT_NEAR(output.velocity[0], 0.0, 1e-12);
  EXPECT_NEAR(output.target_position[0], 0.125, 1e-12);
}

TEST(StopGeneratorTest, position_margin_extends_predicted_braking_distance)
{
  Fixture f;
  f.velocities[0] = 0.5;
  f.position_margin[0] = 0.05;
  ASSERT_EQ(f.generator.start(f.input()), admittance_controller::StopGeneratorResult::Ok);
  auto state = f.generator.initial_state(1);
  auto output = f.output();
  ASSERT_EQ(
    f.generator.step(state, f.input(), 0.5, output), admittance_controller::StopGeneratorResult::Ok);
  EXPECT_NEAR(output.target_position[0], 0.125 + 0.05, 1e-12);
  EXPECT_TRUE(output.profile_complete);

  // 负方向同样沿速度方向预留余量。
  f.velocities[0] = -0.5;
  f.positions[0] = 0.0;
  ASSERT_EQ(f.generator.start(f.input()), admittance_controller::StopGeneratorResult::Ok);
  state = f.generator.initial_state(2);
  output = f.output();
  ASSERT_EQ(
    f.generator.step(state, f.input(), 1.0, output), admittance_controller::StopGeneratorResult::Ok);
  EXPECT_NEAR(output.target_position[0], -0.175, 1e-12);
}

TEST(StopGeneratorTest, negative_velocity_stops_in_negative_direction)
{
  Fixture f;
  f.positions[0] = 1.0;
  f.velocities[0] = -0.4;
  ASSERT_EQ(f.generator.start(f.input()), admittance_controller::StopGeneratorResult::Ok);
  auto state = f.generator.initial_state(1);
  auto output = f.output();
  ASSERT_EQ(
    f.generator.step(state, f.input(), 0.05, output), admittance_controller::StopGeneratorResult::Ok);
  EXPECT_LT(output.position[0], 1.0);
  EXPECT_LT(output.velocity[0], 0.0);
  EXPECT_GT(output.acceleration[0], 0.0);
  EXPECT_NEAR(output.target_position[0], 1.0 - 0.08, 1e-12);
}

TEST(StopGeneratorTest, multi_joint_completes_after_slowest_joint)
{
  Fixture f;
  f.velocities[0] = 0.5;
  f.velocities[1] = 0.2;
  f.deceleration[0] = 1.0;
  f.deceleration[1] = 0.5;
  ASSERT_EQ(f.generator.start(f.input()), admittance_controller::StopGeneratorResult::Ok);
  auto state = f.generator.initial_state(1);
  auto output = f.output();
  ASSERT_EQ(
    f.generator.step(state, f.input(), 0.1, output),
    admittance_controller::StopGeneratorResult::Ok);
  EXPECT_FALSE(output.profile_complete);
  for (size_t i = 0; i < kN; ++i)
  {
    f.positions[i] = output.position[i];
    f.velocities[i] = output.velocity[i];
  }
  state = output.next_state;
  ASSERT_EQ(
    f.generator.step(state, f.input(), 0.3, output),
    admittance_controller::StopGeneratorResult::Ok);
  EXPECT_FALSE(output.profile_complete);
  for (size_t i = 0; i < kN; ++i)
  {
    f.positions[i] = output.position[i];
    f.velocities[i] = output.velocity[i];
  }
  state = output.next_state;
  ASSERT_EQ(
    f.generator.step(state, f.input(), 0.2, output),
    admittance_controller::StopGeneratorResult::Ok);
  EXPECT_TRUE(output.profile_complete);
  EXPECT_NEAR(output.position[0], 0.07, 1e-12);
  EXPECT_NEAR(output.position[1], 0.015, 1e-12);
}

TEST(StopGeneratorTest, effective_deceleration_respects_acceleration_and_step_limits)
{
  Fixture f;
  f.velocities[0] = 0.5;
  f.deceleration[0] = 10.0;
  f.acceleration_limit[0] = 0.2;
  f.use_acceleration_limit = true;
  ASSERT_EQ(f.generator.start(f.input()), admittance_controller::StopGeneratorResult::Ok);
  auto state = f.generator.initial_state(1);
  auto output = f.output();
  ASSERT_EQ(
    f.generator.step(state, f.input(), 0.1, output),
    admittance_controller::StopGeneratorResult::Ok);
  EXPECT_NEAR(output.velocity[0], 0.48, 1e-12);
  EXPECT_NEAR(output.acceleration[0], -0.2, 1e-12);

  Fixture step_f;
  step_f.velocities[0] = 0.5;
  step_f.deceleration[0] = 10.0;
  step_f.velocity_step_limit[0] = 0.01;
  step_f.use_velocity_step_limit = true;
  ASSERT_EQ(step_f.generator.start(step_f.input()), admittance_controller::StopGeneratorResult::Ok);
  state = step_f.generator.initial_state(2);
  output = step_f.output();
  ASSERT_EQ(
    step_f.generator.step(state, step_f.input(), 0.01, output),
    admittance_controller::StopGeneratorResult::Ok);
  EXPECT_NEAR(output.velocity[0], 0.49, 1e-12);
  EXPECT_NEAR(output.acceleration[0], -1.0, 1e-12);
}

TEST(StopGeneratorTest, discrete_stop_handles_both_directions_zero_and_periods)
{
  for (const double initial_velocity : {0.35, -0.35, 0.0})
  {
    for (const double dt : {0.01, 0.02, 0.1})
    {
      Fixture f;
      f.positions[0] = 0.0;
      f.velocities[0] = initial_velocity;
      ASSERT_EQ(f.generator.start(f.input()), admittance_controller::StopGeneratorResult::Ok);
      auto state = f.generator.initial_state(3);
      auto output = f.output();
      bool completed = false;
      for (int cycle = 0; cycle < 200; ++cycle)
      {
        const double previous_position = f.positions[0];
        const double previous_velocity = f.velocities[0];
        ASSERT_EQ(
          f.generator.step(state, f.input(), dt, output),
          admittance_controller::StopGeneratorResult::Ok);
        // 速度只能同向衰减到零，不能反向。
        EXPECT_GE(output.velocity[0] * previous_velocity, 0.0);
        EXPECT_LE(std::abs(output.velocity[0]), std::abs(previous_velocity));
        const double diff_velocity = (output.position[0] - previous_position) / dt;
        const double diff_acceleration = (diff_velocity - previous_velocity) / dt;
        EXPECT_NEAR(diff_velocity, output.velocity[0], 1e-12);
        EXPECT_NEAR(diff_acceleration, output.acceleration[0], 1e-12);
        // 最后一周期接近零时也必须满足本周期减速度上限。
        EXPECT_LE(std::abs(output.acceleration[0]), 1.0 + 1e-12);
        f.positions[0] = output.position[0];
        f.velocities[0] = output.velocity[0];
        state = output.next_state;
        if (output.profile_complete)
        {
          completed = true;
          break;
        }
      }
      EXPECT_TRUE(completed);
      EXPECT_NEAR(output.velocity[0], 0.0, 1e-12);
    }
  }
}

TEST(StopGeneratorTest, invalid_inputs_are_rejected_without_starting)
{
  Fixture f;
  f.history_valid = false;
  EXPECT_EQ(
    f.generator.start(f.input()), admittance_controller::StopGeneratorResult::HistoryUnavailable);
  EXPECT_FALSE(f.generator.active());

  f.history_valid = true;
  f.deceleration[0] = 0.0;
  EXPECT_EQ(
    f.generator.start(f.input()), admittance_controller::StopGeneratorResult::InvalidInput);
  EXPECT_FALSE(f.generator.active());

  f.deceleration[0] = 1.0;
  f.position_margin[0] = -0.01;
  EXPECT_EQ(
    f.generator.start(f.input()), admittance_controller::StopGeneratorResult::InvalidInput);
  EXPECT_FALSE(f.generator.active());

  f.position_margin[0] = 0.0;
  f.velocities[0] = 5.0;
  f.upper[0] = 1.0;
  EXPECT_EQ(
    f.generator.start(f.input()),
    admittance_controller::StopGeneratorResult::TargetOutOfBounds);
  EXPECT_FALSE(f.generator.active());
}

TEST(StopGeneratorTest, invalid_period_does_not_advance_profile)
{
  Fixture f;
  f.velocities[0] = 0.5;
  ASSERT_EQ(f.generator.start(f.input()), admittance_controller::StopGeneratorResult::Ok);
  auto state = f.generator.initial_state(1);
  auto output = f.output();
  EXPECT_EQ(
    f.generator.step(state, f.input(), std::numeric_limits<double>::quiet_NaN(), output),
    admittance_controller::StopGeneratorResult::InvalidInput);
  EXPECT_DOUBLE_EQ(state.elapsed_time, 0.0);
  EXPECT_FALSE(state.complete);
}

TEST(StopGeneratorTest, different_decelerations_change_stop_distance)
{
  const auto run = [](double deceleration) {
      Fixture f;
      f.deceleration.fill(deceleration);
      f.velocities[0] = 0.5;
      EXPECT_EQ(f.generator.start(f.input()), admittance_controller::StopGeneratorResult::Ok);
      auto state = f.generator.initial_state(1);
      auto output = f.output();
      double distance = 0.0;
      for (int cycle = 0; cycle < 200; ++cycle)
      {
        if (f.generator.step(state, f.input(), 0.01, output) !=
            admittance_controller::StopGeneratorResult::Ok)
        {
          break;
        }
        distance += std::abs(output.position[0] - f.positions[0]);
        f.positions[0] = output.position[0];
        f.velocities[0] = output.velocity[0];
        state = output.next_state;
        if (state.complete)
        {
          break;
        }
      }
      return distance;
    };

  const double soft = run(1.0);
  const double hard = run(10.0);
  EXPECT_GT(soft, hard);
  // 离散序列 0.4/0.3/0.2/0.1/0 各推进一个周期。
  EXPECT_NEAR(hard, 0.010, 1e-12);
}

TEST(StopGeneratorTest, last_step_clamps_to_zero_without_overshoot)
{
  Fixture f;
  f.deceleration.fill(10.0);
  f.velocities[0] = 0.05;
  ASSERT_EQ(f.generator.start(f.input()), admittance_controller::StopGeneratorResult::Ok);
  auto state = f.generator.initial_state(1);
  auto output = f.output();
  const double q0 = f.positions[0];
  ASSERT_EQ(
    f.generator.step(state, f.input(), 0.01, output),
    admittance_controller::StopGeneratorResult::Ok);
  // v=0.05, b=10, dt=0.01 -> 本步速度直接归零，位置不得越过终点。
  EXPECT_DOUBLE_EQ(output.velocity[0], 0.0);
  EXPECT_DOUBLE_EQ(output.position[0], q0);
  EXPECT_NEAR(output.acceleration[0], -5.0, 1e-12);
  EXPECT_TRUE(output.profile_complete);

  f.positions[0] = output.position[0];
  f.velocities[0] = output.velocity[0];
  state = output.next_state;
  ASSERT_EQ(
    f.generator.step(state, f.input(), 0.01, output),
    admittance_controller::StopGeneratorResult::Ok);
  EXPECT_DOUBLE_EQ(output.position[0], q0);
  EXPECT_DOUBLE_EQ(output.velocity[0], 0.0);
  EXPECT_DOUBLE_EQ(output.acceleration[0], 0.0);
}

TEST(StopGeneratorTest, step_boundary_infeasible_does_not_advance_formal_state)
{
  Fixture f;
  f.velocities[0] = 0.5;
  ASSERT_EQ(f.generator.start(f.input()), admittance_controller::StopGeneratorResult::Ok);
  auto state = f.generator.initial_state(1);
  ASSERT_FALSE(state.complete);
  auto output = f.output();
  // start 后人为把状态推到边界外，验证 step 自身拒绝且不改正式状态。
  f.positions[0] = 9.99;
  f.velocities[0] = 10.0;
  f.upper[0] = 10.0;
  EXPECT_EQ(
    f.generator.step(state, f.input(), 0.01, output),
    admittance_controller::StopGeneratorResult::TargetOutOfBounds);
  EXPECT_DOUBLE_EQ(state.elapsed_time, 0.0);
  EXPECT_FALSE(state.complete);
  EXPECT_DOUBLE_EQ(f.positions[0], 9.99);
}

TEST(StopGeneratorTest, start_and_step_do_not_allocate)
{
  Fixture f;
  f.velocities[0] = 0.5;
  f.velocities[1] = 0.2;
  auto output = f.output();

  g_allocation_count = 0;
  g_count_allocations = true;
  const auto started = f.generator.start(f.input());
  auto state = f.generator.initial_state(1);
  bool ok = started == admittance_controller::StopGeneratorResult::Ok;
  for (int cycle = 0; cycle < 10 && ok; ++cycle)
  {
    ok = f.generator.step(state, f.input(), 0.05, output) ==
         admittance_controller::StopGeneratorResult::Ok;
    for (size_t i = 0; i < kN; ++i)
    {
      f.positions[i] = output.position[i];
      f.velocities[i] = output.velocity[i];
    }
    state = output.next_state;
  }
  g_count_allocations = false;

  EXPECT_TRUE(ok);
  EXPECT_EQ(g_allocation_count, 0u);
}
