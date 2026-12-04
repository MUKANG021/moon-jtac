#!/usr/bin/env bash
# 合包验收：证明指定插件类由预期包声明、解析到预期共享库，并确认环境里
# 没有其他包声明同一个插件类。
#
# 不能只检查“包前缀”或“加载成功”：同名插件 ID 的 provider 顺序由
# pluginlib/ament 索引决定，必须同时核对声明来源和实际映射的 .so。
#
# 用法：
#   tools/check_plugin_origin.sh \
#     --class admittance_controller/AdmittanceController \
#     --expect-package moon_jtac_controller \
#     --expect-library libjtac_legacy_admittance_ros.so \
#     --expect-manifest /share/moon_jtac_controller/jtac_legacy_admittance.xml \
#     --workspace-setup .artifacts/ros/install/local_setup.bash
#
# 可选 --forbid-package PKG 重复多次；包可被发现即失败。
set -euo pipefail

root=$(cd "$(dirname "$0")/.." && pwd)
class_name=""
expect_package=""
expect_library=""
expect_manifest=""
workspace_setup=""
out="$root/.artifacts/plugin_origin"
forbid_packages=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    --class) class_name=$2; shift 2 ;;
    --expect-package) expect_package=$2; shift 2 ;;
    --expect-library) expect_library=$2; shift 2 ;;
    --expect-manifest) expect_manifest=$2; shift 2 ;;
    --workspace-setup) workspace_setup=$2; shift 2 ;;
    --forbid-package) forbid_packages+=("$2"); shift 2 ;;
    --out) out=$2; shift 2 ;;
    *) echo "unknown argument: $1" >&2; exit 2 ;;
  esac
done
if [[ -z "$class_name" || -z "$expect_package" || -z "$expect_library" || \
  -z "$expect_manifest" ]]; then
  echo "class/package/library/manifest expectations are required" >&2
  exit 2
fi

mkdir -p "$out"
out=$(realpath "$out")
exec > >(tee "$out/check.log") 2>&1

# ROS/colcon setup scripts intentionally read optional, unset variables (for
# example COLCON_CURRENT_PREFIX). Keep strict checking for our own code only.
set +u
if [[ -z "${AMENT_PREFIX_PATH:-}" ]]; then
  # Official ROS containers can set ROS_DISTRO before any setup is sourced.
  source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
fi
if [[ -n "$workspace_setup" ]]; then
  source "$workspace_setup"
fi
set -u

# 环境前置检查：同类别名插件只能有一个声明包，且必须是指定包。
python3 - "$class_name" "$expect_package" <<'PY'
import sys
import xml.etree.ElementTree as ET
from ament_index_python.packages import get_resource, get_resources

class_name, expect_package = sys.argv[1], sys.argv[2]
base_class = 'controller_interface::ChainableControllerInterface'
resource = 'controller_interface__pluginlib__plugin'
providers = []
for package, prefix in get_resources(resource).items():
    try:
        content, resource_prefix = get_resource(resource, package)
    except Exception:
        continue
    prefix = resource_prefix or prefix
    for relative in content.splitlines():
        relative = relative.strip()
        if not relative:
            continue
        xml_path = prefix + '/' + relative
        try:
            root = ET.parse(xml_path).getroot()
        except Exception as exc:  # noqa: BLE001 - report and fail
            raise SystemExit(f'cannot parse plugin XML {xml_path}: {exc}')
        for library in root.iter('library'):
            for cls in library.findall('class'):
                if cls.get('name') == class_name and \
                        cls.get('base_class_type') == base_class:
                    providers.append(
                        (package, xml_path, library.get('path')))
print(f'providers={len(providers)}')
for package, xml_path, library in providers:
    print(f'provider package={package} xml={xml_path} library={library}')
unexpected = [p for p in providers if p[0] != expect_package]
if unexpected:
    raise SystemExit(
        'unexpected provider(s) for ' + class_name + ': ' +
        ', '.join(sorted({p[0] for p in unexpected})))
if not providers:
    raise SystemExit('no provider declares ' + class_name)
PY

cmake -S "$root/tools/plugin_origin_probe" -B "$out/build" \
  -DCMAKE_BUILD_TYPE=Release
cmake --build "$out/build" -j "${JTAC_JOBS:-2}"

for package in "${forbid_packages[@]}"; do
  if python3 - "$package" <<'PY'
import sys
from ament_index_python.packages import get_package_prefix

try:
    print(get_package_prefix(sys.argv[1]))
except Exception:
    raise SystemExit(1)
PY
  then
    echo "forbidden package is still discoverable: $package" >&2
    exit 1
  fi
done

"$out/build/plugin_origin_probe" "$class_name" "$expect_package" \
  "$expect_library" "$expect_manifest" | tee "$out/probe.log"
echo "plugin origin verification passed: $out"
