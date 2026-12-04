#!/usr/bin/env bash
set -euo pipefail
if [[ "${JTAC_CLEAN_ENV:-}" != 1 ]]; then
  exec env -i HOME="${HOME}" PATH=/usr/bin:/bin LANG=C.UTF-8 \
    JTAC_CLEAN_ENV=1 JTAC_JOBS="${JTAC_JOBS:-2}" \
    /bin/bash "$(realpath "$0")" "$@"
fi
root=$(cd "$(dirname "$0")/.." && pwd)
out=${1:-"$root/.artifacts/install"}
mkdir -p "$out"
out=$(realpath "$out")
exec > >(tee "$out/run.log") 2>&1

cmake -S "$root/src/moon_jtac_controller" -DJTAC_BUILD_ROS=OFF -B "$out/build" \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
  -DJTAC_BUILD_TESTS=ON -DJTAC_BUILD_EXAMPLES=ON \
  -DCMAKE_INSTALL_PREFIX="$out/prefix"
cmake --build "$out/build" -j "${JTAC_JOBS:-2}"
ctest --test-dir "$out/build" --output-on-failure
cmake --install "$out/build"

# 纯安装前缀只允许出现“声明 + 定义都在纯库中”的接口。ROS 适配头
# （实现依赖 control_msgs/rclcpp）不得随纯头安装。
for header in admittance_input_ros.hpp configuration_adapter_ros.hpp \
  external_transform_buffer.hpp moon_jtac_controller.hpp result_mapping.hpp \
  ros_conversions.hpp; do
  if [[ -e "$out/prefix/include/moon_jtac_controller/$header" ]]; then
    echo "ROS-only header installed in pure prefix: $header" >&2
    exit 1
  fi
done
api_archives=(
  "$out/prefix/lib/libjtac_portable_admittance.a"
  "$out/prefix/lib/libjtac_portable_execution.a"
  "$out/prefix/lib/libjtac_portable_trajectory.a"
  "$out/prefix/lib/libjtac_portable_core.a"
)
python3 "$root/tools/check_installed_api.py" "$out/prefix" "${api_archives[@]}"

# 审计自检：注入只有声明、没有实现的头时必须失败，避免审计永远通过。
probe="$out/api_audit_probe"
rm -rf "$probe"
cp -a "$out/prefix" "$probe"
printf '#pragma once\nnamespace audit_probe\n{\nint declared_without_definition();\n}\n' \
  > "$probe/include/moon_jtac_controller/audit_probe.hpp"
if python3 "$root/tools/check_installed_api.py" "$probe" "${api_archives[@]}" \
  >/dev/null 2>&1; then
  echo "installed-API audit did not detect a declaration without definition" >&2
  exit 1
fi
rm -rf "$probe"

# 移动安装目录后再消费，证明安装内容不依赖原前缀。
rm -rf "$out/relocated" "$out/consumer_src" "$out/consumer_build"
cp -a "$out/prefix" "$out/relocated"
cp -a "$root/src/moon_jtac_controller/examples/installed_consumer" "$out/consumer_src"
cmake -S "$out/consumer_src" -B "$out/consumer_build" \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="$out/relocated"
cmake --build "$out/consumer_build" -j "${JTAC_JOBS:-2}"
"$out/consumer_build/core_consumer"
"$out/consumer_build/admittance_consumer"

# 安装树、导出文件和消费者依赖不得出现 ROS/ament 或源码绝对路径。
if grep -RInE '/home/|/opt/ros' \
  "$out/relocated/lib/cmake" "$out/relocated/include" >/dev/null; then
  echo "Unexpected source/ROS absolute path in installed tree" >&2
  exit 1
fi
if grep -RInE '#include.*(rclcpp|rclcpp_action|rclcpp_lifecycle|rcl_interfaces|builtin_interfaces|trajectory_msgs|control_msgs|geometry_msgs|hardware_interface|controller_interface|pluginlib|realtime_tools|tf2)' \
  "$out/relocated/include" >/dev/null; then
  echo "Installed pure headers include ROS" >&2
  exit 1
fi
if grep -RInE '/opt/ros|rclcpp|ament|trajectory_msgs|control_msgs' \
  "$out/build/compile_commands.json" "$out/build" --include='*.d' >/dev/null 2>&1; then
  echo "Unexpected ROS dependency in pure build" >&2
  exit 1
fi
if ldd "$out/consumer_build/core_consumer" "$out/consumer_build/admittance_consumer" \
  | grep -Ei 'ros|rclcpp|ament' >/dev/null; then
  echo "Unexpected ROS runtime dependency" >&2
  exit 1
fi
if grep -q 'libjtac_portable_core' "$out/consumer_build/CMakeFiles/admittance_consumer.dir/link.txt"; then
  echo "admittance-only consumer unexpectedly links core" >&2
  exit 1
fi
if find "$out/relocated" -iname '*gtest*' -o -iname '*gmock*' | grep -q .; then
  echo "Test dependency leaked into install prefix" >&2
  exit 1
fi
if grep -RInE 'FetchContent|ExternalProject|git clone|curl |wget ' "$root/standalone" "$root/src/moon_jtac_controller/cmake" >/dev/null; then
  echo "Pure build must not download dependencies" >&2
  exit 1
fi
echo "Install/export/consumer verification passed: $out"
