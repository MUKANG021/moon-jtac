#!/usr/bin/env bash
set -eo pipefail
if [[ "${JTAC_CLEAN_ENV:-}" != 1 ]]; then
  exec env -i HOME="${HOME}" PATH=/usr/bin:/bin LANG=C.UTF-8 \
    JTAC_CLEAN_ENV=1 JTAC_JOBS="${JTAC_JOBS:-2}" \
    JTAC_VERIFY_LEGACY="${JTAC_VERIFY_LEGACY:-ON}" \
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
legacy=${JTAC_VERIFY_LEGACY:-ON}
colcon --log-base "$out/log-build" build \
  --base-paths "$root/src" --build-base "$out/build" --install-base "$out/install" \
  --packages-select moon_jtac_controller \
  --executor sequential --event-handlers console_direct+ \
  --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
  -DJTAC_BUILD_LEGACY_PLUGIN="$legacy"
source "$out/install/local_setup.bash"
python3 - "$out/install" <<'PY'
from pathlib import Path
import sys
from ament_index_python.packages import get_package_prefix
base = Path(sys.argv[1]).resolve()
name = 'moon_jtac_controller'
actual = Path(get_package_prefix(name)).resolve()
expected = base / name
if actual != expected:
    raise SystemExit(f'Wrong package provider for {name}: {actual}, expected {expected}')
print(f'Verified local provider: {name}: {actual}')
PY
if python3 - <<'PY'
from ament_index_python.packages import get_package_prefix
try:
    get_package_prefix('admittance_controller')
except Exception:
    raise SystemExit(1)
PY
then
  echo "legacy admittance_controller package is still discoverable" >&2
  exit 1
fi
colcon --log-base "$out/log-test" test \
  --base-paths "$root/src" --build-base "$out/build" --install-base "$out/install" \
  --packages-select moon_jtac_controller \
  --executor sequential --return-code-on-test-failure --event-handlers console_direct+
colcon --log-base "$out/log-test-result" \
  test-result --test-result-base "$out/build" --verbose
python3 "$root/tools/audit_isolation.py" "$out"

# 第 12 步删除旧包前的处置门槛：按冻结清单核对每个旧包文件都有处置记录。
python3 "$root/tools/check_legacy_disposition.py" \
  --tracked-list \
  "$root/validation/decoupling/step12_premerge/legacy_tracked_files.txt"
