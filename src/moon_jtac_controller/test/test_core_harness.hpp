// Copyright (c) 2025 ros2_control Development Team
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

#ifndef ADMITTANCE_CONTROLLER__TEST_CORE_HARNESS_HPP_
#define ADMITTANCE_CONTROLLER__TEST_CORE_HARNESS_HPP_

#include <cstddef>

#include "admittance_controller/admittance_core.hpp"

namespace admittance_controller
{
namespace test
{

/// 测试辅助：持有 step 所需的全部显式缓冲，并在成功后模拟上层提交 previous = next。
/// 生产代码中这一步由 AdmittanceRule 完成。
class CoreHarness
{
public:
  explicit CoreHarness(size_t num_joints) { reset(num_joints); }

  void reset(size_t num_joints)
  {
    previous_.reset(num_joints);
    next_.reset(num_joints);
    output_.reset(num_joints);
    workspace_.reset(num_joints);
  }

  void set_parameters(const AdmittanceParameters & parameters) { parameters_ = parameters; }

  CoreStatus update(
    const AdmittanceInput & input, DifferentialKinematics & kinematics, double dt)
  {
    const CoreStatus status = AdmittanceCore::step(
      parameters_, input, previous_, kinematics, dt, next_, output_, workspace_);
    if (status == CoreStatus::Ok)
    {
      previous_ = next_;
    }
    return status;
  }

  const AdmittanceMemory & memory() const { return previous_; }
  const AdmittanceOutput & output() const { return output_; }

private:
  AdmittanceParameters parameters_;
  AdmittanceMemory previous_;
  AdmittanceMemory next_;
  AdmittanceOutput output_;
  AdmittanceWorkspace workspace_;
};

}  // namespace test
}  // namespace admittance_controller

#endif  // ADMITTANCE_CONTROLLER__TEST_CORE_HARNESS_HPP_
