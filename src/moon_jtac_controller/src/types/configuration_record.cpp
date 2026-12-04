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

#include "moon_jtac_controller/configuration_record.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cctype>
#include <cstddef>
#include <ctime>
#include <iomanip>
#include <locale>
#include <sstream>
#include <string_view>

#if defined(__unix__) || defined(__APPLE__)
#include <unistd.h>
#else
#include <process.h>
#endif

#ifndef MOON_JTAC_CODE_VERSION
#define MOON_JTAC_CODE_VERSION "unknown"
#endif

namespace moon_jtac_controller
{
namespace
{
constexpr uint64_t kFnvOffset = 14695981039346656037ULL;
constexpr uint64_t kFnvPrime = 1099511628211ULL;

void append_json_string(std::ostringstream & stream, std::string_view value)
{
  stream << '"';
  for (const char character : value)
  {
    switch (character)
    {
      case '"':
        stream << "\\\"";
        break;
      case '\\':
        stream << "\\\\";
        break;
      case '\n':
        stream << "\\n";
        break;
      case '\r':
        stream << "\\r";
        break;
      case '\t':
        stream << "\\t";
        break;
      default:
        if (static_cast<unsigned char>(character) < 0x20)
        {
          static constexpr char kHex[] = "0123456789abcdef";
          const auto byte = static_cast<unsigned char>(character);
          stream << "\\u00" << kHex[(byte >> 4) & 0x0F] << kHex[byte & 0x0F];
        }
        else
        {
          stream << character;
        }
        break;
    }
  }
  stream << '"';
}

void append_entries(
  std::ostringstream & stream,
  const std::vector<std::pair<std::string, std::string>> & entries)
{
  stream << '{';
  for (size_t index = 0; index < entries.size(); ++index)
  {
    if (index != 0)
    {
      stream << ',';
    }
    append_json_string(stream, entries[index].first);
    stream << ':';
    append_json_string(stream, entries[index].second);
  }
  stream << '}';
}

std::string sanitize_component(std::string_view value)
{
  std::string result;
  result.reserve(value.size());
  for (const char character : value)
  {
    const auto byte = static_cast<unsigned char>(character);
    if (std::isalnum(byte) != 0 || character == '-' || character == '_' ||
      character == '.')
    {
      result.push_back(character);
    }
    else
    {
      result.push_back('_');
    }
  }
  if (result.empty())
  {
    result = "controller";
  }
  return result;
}

int current_process_id()
{
#if defined(__unix__) || defined(__APPLE__)
  return static_cast<int>(getpid());
#else
  return static_cast<int>(_getpid());
#endif
}

std::string utc_timestamp_with_microseconds()
{
  const auto now = std::chrono::system_clock::now();
  const auto seconds = std::chrono::time_point_cast<std::chrono::seconds>(now);
  const auto micros = std::chrono::duration_cast<std::chrono::microseconds>(
    now - seconds).count();
  const std::time_t raw = std::chrono::system_clock::to_time_t(seconds);
  std::tm broken_down{};
#if defined(_WIN32)
  gmtime_s(&broken_down, &raw);
#else
  gmtime_r(&raw, &broken_down);
#endif
  std::ostringstream stream;
  stream << std::put_time(&broken_down, "%Y%m%dT%H%M%S") << '.'
         << std::setw(6) << std::setfill('0') << micros << 'Z';
  return stream.str();
}

std::string local_iso_timestamp()
{
  const auto now = std::chrono::system_clock::now();
  const std::time_t raw = std::chrono::system_clock::to_time_t(now);
  std::tm broken_down{};
#if defined(_WIN32)
  localtime_s(&broken_down, &raw);
#else
  localtime_r(&raw, &broken_down);
#endif
  std::ostringstream stream;
  stream << std::put_time(&broken_down, "%Y-%m-%dT%H:%M:%S%z");
  return stream.str();
}
}  // namespace

std::string configuration_code_version()
{
  return MOON_JTAC_CODE_VERSION;
}

std::string new_configuration_session_id(const std::string & controller_name)
{
  // 时间戳区分进程重启，进程号区分同一机器上的不同控制器进程，
  // 进程内计数器区分同一实例的多次 configure。
  static std::atomic<uint64_t> sequence{0};
  const uint64_t serial =
    sequence.fetch_add(1, std::memory_order_acq_rel) + 1;
  std::ostringstream stream;
  stream << sanitize_component(controller_name) << '-'
         << utc_timestamp_with_microseconds() << '-'
         << current_process_id() << '-' << serial;
  return stream.str();
}

std::string canonical_configuration_double(double value)
{
  if (value == 0.0)
  {
    value = 0.0;  // 把 -0 归一为 0，避免同一配置生成不同摘要。
  }
  std::ostringstream stream;
  stream.imbue(std::locale::classic());
  stream << std::setprecision(17) << value;
  return stream.str();
}

std::string configuration_digest(
  const std::vector<std::pair<std::string, std::string>> & entries)
{
  std::vector<std::pair<std::string, std::string>> sorted = entries;
  std::sort(sorted.begin(), sorted.end());
  uint64_t hash = kFnvOffset;
  const auto mix = [&hash](std::string_view value) {
      for (const unsigned char byte : value)
      {
        hash ^= static_cast<uint64_t>(byte);
        hash *= kFnvPrime;
      }
    };
  for (const auto & entry : sorted)
  {
    mix(entry.first);
    mix(std::string_view("\0", 1));
    mix(entry.second);
    mix(std::string_view("\0", 1));
  }
  std::ostringstream stream;
  stream << "fnv1a64:" << std::hex << std::setw(16) << std::setfill('0') << hash;
  return stream.str();
}

std::string configuration_identity_json(
  const ConfigurationRecord & record, int64_t published_ns)
{
  std::ostringstream stream;
  stream << "{\"name\":";
  append_json_string(stream, record.name);
  stream << ",\"source\":";
  append_json_string(stream, record.source);
  stream << ",\"source_digest\":";
  append_json_string(stream, record.source_digest);
  stream << ",\"session_id\":";
  append_json_string(stream, record.session_id);
  stream << ",\"controller\":";
  append_json_string(stream, record.controller);
  stream << ",\"code_version\":";
  append_json_string(stream, record.code_version);
  stream << ",\"parameter_digest\":";
  append_json_string(stream, record.parameter_digest);
  stream << ",\"fixed_configuration\":"
         << (record.fixed_configuration ? "true" : "false")
         << ",\"admittance_enabled\":"
         << (record.admittance_enabled ? "true" : "false")
         << ",\"force_exit_enabled\":"
         << (record.force_exit_enabled ? "true" : "false")
         << ",\"ft_sensor\":";
  append_json_string(stream, record.ft_sensor);
  stream << ",\"action_name\":";
  append_json_string(stream, record.action_name);
  stream << ",\"joint_count\":" << record.joint_count
         << ",\"joints\":[";
  for (size_t index = 0; index < record.joints.size(); ++index)
  {
    if (index != 0)
    {
      stream << ',';
    }
    append_json_string(stream, record.joints[index]);
  }
  stream << "],\"raw_wrench_frame\":";
  append_json_string(stream, record.raw_wrench_frame);
  stream << ",\"compensated_wrench_frame\":";
  append_json_string(stream, record.compensated_wrench_frame);
  stream << ",\"record_path\":";
  append_json_string(stream, record.record_path);
  stream << ",\"published_ns\":" << published_ns << '}';
  return stream.str();
}

std::string configuration_record_json(const ConfigurationRecord & record)
{
  std::ostringstream stream;
  stream << "{\"schema\":1,\"configuration_name\":";
  append_json_string(stream, record.name);
  stream << ",\"configuration_source\":";
  append_json_string(stream, record.source);
  stream << ",\"configuration_source_digest\":";
  append_json_string(stream, record.source_digest);
  stream << ",\"session_id\":";
  append_json_string(stream, record.session_id);
  stream << ",\"controller\":";
  append_json_string(stream, record.controller);
  stream << ",\"code_version\":";
  append_json_string(stream, record.code_version);
  stream << ",\"parameter_digest\":";
  append_json_string(stream, record.parameter_digest);
  stream << ",\"loaded_at\":";
  append_json_string(
    stream, record.loaded_at.empty() ? local_iso_timestamp() : record.loaded_at);
  stream << ",\"fixed_configuration\":"
         << (record.fixed_configuration ? "true" : "false")
         << ",\"admittance_enabled\":"
         << (record.admittance_enabled ? "true" : "false")
         << ",\"force_exit_enabled\":"
         << (record.force_exit_enabled ? "true" : "false")
         << ",\"ft_sensor\":";
  append_json_string(stream, record.ft_sensor);
  stream << ",\"action_name\":";
  append_json_string(stream, record.action_name);
  stream << ",\"joint_count\":" << record.joint_count
         << ",\"joints\":[";
  for (size_t index = 0; index < record.joints.size(); ++index)
  {
    if (index != 0)
    {
      stream << ',';
    }
    append_json_string(stream, record.joints[index]);
  }
  stream << "],\"raw_wrench_frame\":";
  append_json_string(stream, record.raw_wrench_frame);
  stream << ",\"compensated_wrench_frame\":";
  append_json_string(stream, record.compensated_wrench_frame);
  stream << ",\"parameter_versions\":{\"motion\":" << record.motion_version
         << ",\"admittance\":" << record.admittance_version
         << ",\"stop\":" << record.stop_version << '}'
         << ",\"parameters_are_canonical_strings\":true"
         << ",\"parameters\":";
  append_entries(stream, record.parameters);
  stream << ",\"default_tolerances\":";
  append_entries(stream, record.default_tolerances);
  stream << '}';
  return stream.str();
}

std::string configuration_record_filename(const ConfigurationRecord & record)
{
  // 会话标识本身以控制器名开头，文件名直接使用它即可保持唯一。
  const std::string session = sanitize_component(record.session_id);
  return "jtac_config_" +
         (session.empty() ? sanitize_component(record.controller) : session) +
         ".json";
}

}  // namespace moon_jtac_controller
