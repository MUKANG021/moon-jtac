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

// 固定条件的核心周期性能测量。用同一份测试夹具和相同场景分别构建/运行在
// 迁移前后提交上，输出可比较的每类样本统计：
//   scenario=<name> allocations=... overruns=... n=... mean_us=... ...
//   category=<normal|stop|fault|all> ...
// 预热 20 周期、计时边界只包住 `PureCoreGoalRunner::step(false)`；测试记录
// 开销（写入尝试记录）在基线与当前版本完全相同，差异只来自生产核心。

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <new>
#include <string>
#include <vector>

#include "pure_core_goal_harness.hpp"

namespace
{
std::atomic<size_t> g_allocations{0};
thread_local bool g_count_allocations = false;
}  // namespace

void * operator new(std::size_t size)
{
  if (g_count_allocations)
  {
    g_allocations.fetch_add(1, std::memory_order_relaxed);
  }
  if (void * pointer = std::malloc(size == 0 ? 1 : size))
  {
    return pointer;
  }
  throw std::bad_alloc();
}

void operator delete(void * pointer) noexcept
{
  std::free(pointer);
}

void operator delete(void * pointer, std::size_t) noexcept
{
  std::free(pointer);
}

void * operator new[](std::size_t size)
{
  if (g_count_allocations)
  {
    g_allocations.fetch_add(1, std::memory_order_relaxed);
  }
  if (void * pointer = std::malloc(size == 0 ? 1 : size))
  {
    return pointer;
  }
  throw std::bad_alloc();
}

void operator delete[](void * pointer) noexcept
{
  std::free(pointer);
}

void operator delete[](void * pointer, std::size_t) noexcept
{
  std::free(pointer);
}

void * operator new(std::size_t size, const std::nothrow_t &) noexcept
{
  if (g_count_allocations)
  {
    g_allocations.fetch_add(1, std::memory_order_relaxed);
  }
  return std::malloc(size == 0 ? 1 : size);
}

void operator delete(void * pointer, const std::nothrow_t &) noexcept
{
  std::free(pointer);
}

namespace
{
struct SampleSet
{
  std::vector<double> values;
  size_t allocations = 0;
  size_t overruns = 0;

  void add(double value_us, size_t allocations_delta, bool overrun)
  {
    values.push_back(value_us);
    allocations += allocations_delta;
    if (overrun)
    {
      ++overruns;
    }
  }

  double mean_us() const
  {
    if (values.empty())
    {
      return 0.0;
    }
    double total = 0.0;
    for (const double value : values)
    {
      total += value;
    }
    return total / static_cast<double>(values.size());
  }

  double p99_us() const
  {
    if (values.empty())
    {
      return 0.0;
    }
    std::vector<double> sorted = values;
    std::sort(sorted.begin(), sorted.end());
    const size_t index = static_cast<size_t>(
      std::floor(0.99 * static_cast<double>(sorted.size() - 1)));
    return sorted[index];
  }

  double max_us() const
  {
    return values.empty() ? 0.0 : *std::max_element(values.begin(), values.end());
  }
};

struct ScenarioSample
{
  std::string name;
  double dt_us = 0.0;
  SampleSet all;
  SampleSet normal;
  SampleSet stopping;
  SampleSet fault;
};

void print_set(const std::string & prefix, const SampleSet & set)
{
  std::cout << " " << prefix << "_n=" << set.values.size()
            << " " << prefix << "_allocations=" << set.allocations
            << " " << prefix << "_overruns=" << set.overruns
            << " " << prefix << "_mean_us=" << set.mean_us()
            << " " << prefix << "_p99_us=" << set.p99_us()
            << " " << prefix << "_max_us=" << set.max_us();
}

ScenarioSample measure(
  const std::string & name, const jtac_test::PureCoreGoalOptions & options,
  jtac_test::PureCoreGoalRunner & runner, size_t extra_fault_cycles)
{
  ScenarioSample sample;
  sample.name = name;
  sample.dt_us = options.dt * 1e6;
  const double period_us = sample.dt_us;
  // 固定预热 20 周期，不计数、不计时。
  for (int warmup = 0; warmup < 20 && !runner.finished(); ++warmup)
  {
    if (runner.step(false) != moon_jtac_controller::CycleStatus::Ok)
    {
      break;
    }
  }

  const auto record = [&](moon_jtac_controller::CycleStatus status,
                          double elapsed_us, size_t allocations_delta) {
      if (status != moon_jtac_controller::CycleStatus::Ok)
      {
        return;
      }
      const bool overrun = elapsed_us > period_us;
      sample.all.add(elapsed_us, allocations_delta, overrun);
      switch (runner.core().state_machine_.state())
      {
        case admittance_controller::ExecutionState::Stopping:
          sample.stopping.add(elapsed_us, allocations_delta, overrun);
          break;
        case admittance_controller::ExecutionState::Fault:
          sample.fault.add(elapsed_us, allocations_delta, overrun);
          break;
        default:
          sample.normal.add(elapsed_us, allocations_delta, overrun);
          break;
      }
    };

  const auto timed_step = [&]() {
      const size_t allocations_before =
        g_allocations.load(std::memory_order_relaxed);
      const auto start = std::chrono::steady_clock::now();
      const auto status = runner.step(false);
      const auto finish = std::chrono::steady_clock::now();
      const size_t allocations_after =
        g_allocations.load(std::memory_order_relaxed);
      record(
        status,
        std::chrono::duration<double, std::micro>(finish - start).count(),
        allocations_after - allocations_before);
      return status;
    };

  g_count_allocations = true;
  int cycles = 0;
  while (!runner.finished() && cycles < static_cast<int>(options.max_cycles))
  {
    if (timed_step() != moon_jtac_controller::CycleStatus::Ok)
    {
      break;
    }
    ++cycles;
  }
  for (size_t fault_cycle = 0; fault_cycle < extra_fault_cycles; ++fault_cycle)
  {
    if (timed_step() != moon_jtac_controller::CycleStatus::Ok)
    {
      break;
    }
  }
  g_count_allocations = false;
  return sample;
}

void add_sets(SampleSet & target, const SampleSet & source)
{
  target.values.insert(
    target.values.end(), source.values.begin(), source.values.end());
  target.allocations += source.allocations;
  target.overruns += source.overruns;
}

int run()
{
  std::vector<ScenarioSample> scenarios;

  jtac_test::PureCoreGoalOptions normal;
  normal.joint_count = 6;
  normal.enable_admittance = true;
  normal.duration = 1.0;
  jtac_test::PureCoreGoalRunner normal_runner(normal);
  if (!normal_runner.setup())
  {
    std::cerr << "normal setup failed: " << normal_runner.setup_error()
              << std::endl;
    return 1;
  }
  scenarios.push_back(measure("normal", normal, normal_runner, 0));
  if (!normal_runner.finished())
  {
    std::cerr << "normal goal did not finish" << std::endl;
    return 1;
  }

  jtac_test::PureCoreGoalOptions cancel;
  cancel.joint_count = 6;
  cancel.enable_admittance = true;
  cancel.duration = 1.0;
  cancel.cancel_cycle = 30;
  jtac_test::PureCoreGoalRunner cancel_runner(cancel);
  if (!cancel_runner.setup())
  {
    std::cerr << "cancel setup failed: " << cancel_runner.setup_error()
              << std::endl;
    return 1;
  }
  scenarios.push_back(measure("cancel", cancel, cancel_runner, 0));
  if (!cancel_runner.finished())
  {
    std::cerr << "cancel goal did not finish" << std::endl;
    return 1;
  }

  jtac_test::PureCoreGoalOptions sampling_failure;
  sampling_failure.joint_count = 6;
  sampling_failure.enable_admittance = true;
  sampling_failure.fail_sampling_cycle = 25;
  jtac_test::PureCoreGoalRunner sampling_failure_runner(sampling_failure);
  if (!sampling_failure_runner.setup())
  {
    std::cerr << "sampling failure setup failed: "
              << sampling_failure_runner.setup_error() << std::endl;
    return 1;
  }
  scenarios.push_back(measure(
    "sampling_failure", sampling_failure, sampling_failure_runner, 0));
  if (!sampling_failure_runner.finished())
  {
    std::cerr << "sampling failure goal did not finish" << std::endl;
    return 1;
  }

  if (!sampling_failure_runner.start_next_goal())
  {
    std::cerr << "recovery setup failed: "
              << sampling_failure_runner.setup_error() << std::endl;
    return 1;
  }
  scenarios.push_back(measure(
    "recovery", sampling_failure, sampling_failure_runner, 0));
  if (!sampling_failure_runner.finished())
  {
    std::cerr << "recovery goal did not finish" << std::endl;
    return 1;
  }

  jtac_test::PureCoreGoalOptions fault_hold;
  fault_hold.joint_count = 6;
  fault_hold.enable_admittance = true;
  fault_hold.duration = 1.0;
  fault_hold.cancel_cycle = 40;
  fault_hold.fail_stop_write_cycle = 40;
  jtac_test::PureCoreGoalRunner fault_hold_runner(fault_hold);
  if (!fault_hold_runner.setup())
  {
    std::cerr << "fault hold setup failed: "
              << fault_hold_runner.setup_error() << std::endl;
    return 1;
  }
  scenarios.push_back(measure("fault_hold", fault_hold, fault_hold_runner, 30));
  if (!fault_hold_runner.finished())
  {
    std::cerr << "fault hold goal did not finish" << std::endl;
    return 1;
  }

  SampleSet all;
  SampleSet normal_total;
  SampleSet stopping_total;
  SampleSet fault_total;
  for (const auto & scenario : scenarios)
  {
    std::cout << "scenario=" << scenario.name
              << " build="
#ifdef NDEBUG
              << "release"
#else
              << "debug"
#endif
              << " dt_us=" << scenario.dt_us;
    print_set("all", scenario.all);
    print_set("normal", scenario.normal);
    print_set("stop", scenario.stopping);
    print_set("fault", scenario.fault);
    std::cout << std::endl;

    add_sets(all, scenario.all);
    add_sets(normal_total, scenario.normal);
    add_sets(stopping_total, scenario.stopping);
    add_sets(fault_total, scenario.fault);
  }

  const auto print_category = [](const char * name, const SampleSet & set) {
      std::cout << "category=" << name;
      print_set("all", set);
      std::cout << std::endl;
    };
  print_category("all", all);
  print_category("normal", normal_total);
  print_category("stop", stopping_total);
  print_category("fault", fault_total);

  const bool empty_phase =
    normal_total.values.empty() || stopping_total.values.empty() ||
    fault_total.values.empty();
  if (empty_phase)
  {
    std::cerr << "expected non-empty normal/stop/fault samples" << std::endl;
    return 1;
  }
  return 0;
}
}  // namespace

int main()
{
  return run();
}
