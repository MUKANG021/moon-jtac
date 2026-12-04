#!/usr/bin/env bash
set -eo pipefail
if [[ "${JTAC_CLEAN_ENV:-}" != 1 ]]; then
  exec env -i HOME="${HOME}" PATH=/usr/bin:/bin LANG=C.UTF-8 \
    JTAC_CLEAN_ENV=1 JTAC_JOBS="${JTAC_JOBS:-2}" \
    ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-203}" \
    /bin/bash "$(realpath "$0")" "$@"
fi
root=$(cd "$(dirname "$0")/.." && pwd)
out=${1:-"$root/.artifacts/ros"}
mkdir -p "$out"
out=$(realpath "$out")
exec > >(tee "$out/run.log") 2>&1
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR="$out/ros-logs"
export CMAKE_BUILD_PARALLEL_LEVEL="$JTAC_JOBS"
export MAKEFLAGS="-j$JTAC_JOBS"
cd "$root"
colcon --log-base "$out/log-build" build \
  --base-paths "$root/src" --build-base "$out/build" --install-base "$out/install" \
  --packages-select admittance_controller moon_jtac_controller \
  --allow-overriding admittance_controller \
  --executor sequential --event-handlers console_direct+ \
  --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source "$out/install/local_setup.bash"
python3 - "$out/install" <<'PY'
from pathlib import Path
import sys
from ament_index_python.packages import get_package_prefix
base = Path(sys.argv[1]).resolve()
for name in ('admittance_controller', 'moon_jtac_controller'):
    actual = Path(get_package_prefix(name)).resolve()
    expected = base / name
    if actual != expected:
        raise SystemExit(f'Wrong package provider for {name}: {actual}, expected {expected}')
    print(f'Verified local provider: {name}: {actual}')
PY
colcon --log-base "$out/log-test" test \
  --base-paths "$root/src" --build-base "$out/build" --install-base "$out/install" \
  --packages-select admittance_controller moon_jtac_controller \
  --executor sequential --return-code-on-test-failure --event-handlers console_direct+
colcon test-result --test-result-base "$out/build" --verbose
python3 "$root/tools/audit_isolation.py" "$out"

# 第 12 步删除旧包前的处置门槛：按冻结清单核对每个旧包文件都有处置记录。
python3 "$root/tools/check_legacy_disposition.py" \
  --tracked-list \
  "$root/validation/decoupling/step12_premerge/legacy_tracked_files.txt"
