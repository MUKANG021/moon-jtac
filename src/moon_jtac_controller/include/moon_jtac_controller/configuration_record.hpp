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

#ifndef MOON_JTAC_CONTROLLER__CONFIGURATION_RECORD_HPP_
#define MOON_JTAC_CONTROLLER__CONFIGURATION_RECORD_HPP_

#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace moon_jtac_controller
{
/**
 * @brief 一次配置（on_configure）的实际运行记录。
 *
 * 记录在配置期从控制器已经解析的参数生成，不是从磁盘 YAML 重新读取。
 * 因此磁盘文件在运行中被修改不会改变本记录；只有停止、重新加载并再次
 * 配置才会产生新的会话标识和新的参数摘要。
 */
struct ConfigurationRecord
{
  std::string name;             // 配置名称，只作运行标识，不代替参数
  std::string source;           // 配置来源（文件#arm）
  std::string source_digest;    // 生成器写出的展开参数摘要（可选）
  std::string session_id;       // 本次 on_configure 的唯一会话标识
  std::string controller;       // 控制器节点名（本臂）
  std::string code_version;     // 构建时代码版本
  std::string parameter_digest; // 实际加载参数摘要
  std::string loaded_at;        // 本地时间 ISO 8601
  bool fixed_configuration = true;
  bool admittance_enabled = false;
  bool force_exit_enabled = false;
  std::string ft_sensor;
  std::string action_name;
  // 模型/运动学定位：关节顺序与力输入坐标系；日志器据此重建本次运行环境。
  std::vector<std::string> joints;
  std::string raw_wrench_frame;
  std::string compensated_wrench_frame;
  // 本次实际落盘的完整参数记录路径；目录为空或写入失败时为空。
  std::string record_path;
  size_t joint_count = 0;
  uint64_t motion_version = 0;
  uint64_t admittance_version = 0;
  uint64_t stop_version = 0;
  // 已按名称排序；值为规范化字符串，便于跨实例/跨次运行比较。
  std::vector<std::pair<std::string, std::string>> parameters;
  // 默认容差单独记录；Action 单次覆盖不写回这里。
  std::vector<std::pair<std::string, std::string>> default_tolerances;
};

/// 构建时注入的代码版本；未注入时返回 "unknown"。
std::string configuration_code_version();

/// 生成本次配置的会话标识。同一进程内连续调用也不会重复。
std::string new_configuration_session_id(const std::string & controller_name);

/// 稳定的小数文本：17 位有效数字，-0 归一为 0。
std::string canonical_configuration_double(double value);

/// 对键值条目计算稳定摘要（FNV-1a 64，输出 "fnv1a64:<16 hex>"）。
/// 条目顺序不影响结果；同名键按值排序后一起参与计算。
std::string configuration_digest(
  const std::vector<std::pair<std::string, std::string>> & entries);

/// 完整运行记录的 JSON（含参数与默认容差），用于落盘。
std::string configuration_record_json(const ConfigurationRecord & record);

/// 只含运行身份的 JSON 片段，用于状态话题/日志。published_ns 由发布侧
/// 填写，用于日志器丢弃上一会话的锁存旧消息。
std::string configuration_identity_json(
  const ConfigurationRecord & record, int64_t published_ns = 0);

/// 文件名只使用安全字符，包含控制器名和会话标识。
std::string configuration_record_filename(const ConfigurationRecord & record);

}  // namespace moon_jtac_controller

#endif  // MOON_JTAC_CONTROLLER__CONFIGURATION_RECORD_HPP_
