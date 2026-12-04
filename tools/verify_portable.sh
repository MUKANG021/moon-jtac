#!/usr/bin/env bash
set -eo pipefail
if [[ "${JTAC_CLEAN_ENV:-}" != 1 ]]; then
  exec env -i HOME="${HOME}" PATH=/usr/bin:/bin LANG=C.UTF-8 \
    JTAC_CLEAN_ENV=1 JTAC_JOBS="${JTAC_JOBS:-2}" \
    /bin/bash "$(realpath "$0")" "$@"
fi
root=$(cd "$(dirname "$0")/.." && pwd)
out=${1:-"$root/.artifacts/portable"}
mkdir -p "$out"
out=$(realpath "$out")
exec > >(tee "$out/run.log") 2>&1
cmake -S "$root/src/moon_jtac_controller" -DJTAC_BUILD_ROS=OFF -B "$out/build" \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
  -DBUILD_TESTING=ON -DJTAC_BUILD_TESTS=ON -DJTAC_BUILD_EXAMPLES=ON
cmake --build "$out/build" -j "${JTAC_JOBS:-2}"
ctest --test-dir "$out/build" --output-on-failure
python3 "$root/tools/audit_isolation.py" "$out" --no-ros
