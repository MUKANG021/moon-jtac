#!/usr/bin/env bash
# Run the test-only BaselineReplay suite twice in separate processes, write the
# per-cycle corpus, and compare deterministic records.
#
# Usage:
#   bash tools/verify_replay.sh [build_dir] [install_dir] [output_dir]
#
# Defaults match tools/verify_ros.sh:
#   .artifacts/ros/build, .artifacts/ros/install, .artifacts/replay
set -eo pipefail
if [[ "${JTAC_CLEAN_ENV:-}" != 1 ]]; then
  exec env -i HOME="${HOME}" PATH=/usr/bin:/bin LANG=C.UTF-8 \
    JTAC_CLEAN_ENV=1 ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-203}" \
    /bin/bash "$(realpath "$0")" "$@"
fi
root=$(cd "$(dirname "$0")/.." && pwd)
build=${1:-"$root/.artifacts/ros/build"}
install=${2:-"$root/.artifacts/ros/install"}
out=${3:-"$root/.artifacts/replay"}
mkdir -p "$out"
out=$(realpath "$out")
exec > >(tee "$out/run.log") 2>&1

test_bin="$build/moon_jtac_controller/test_moon_jtac_controller"
if [[ ! -x "$test_bin" ]]; then
  echo "test binary not found or not executable: $test_bin" >&2
  echo "run tools/verify_ros.sh first, or pass build/install directories" >&2
  exit 2
fi
if [[ ! -f "$install/local_setup.bash" ]]; then
  echo "install setup not found: $install/local_setup.bash" >&2
  exit 2
fi

source /opt/ros/humble/setup.bash
source "$install/local_setup.bash"
export ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR="$out/ros-logs"

run_once()
{
  local directory=$1
  rm -rf "$directory"
  echo "=== Replay run: $directory ==="
  JTAC_REPLAY_DIR="$directory" "$test_bin" --gtest_filter='BaselineReplay.*'
}

run_once "$out/process1"
run_once "$out/process2"

echo "=== Cross-process deterministic comparison ==="
python3 "$root/tools/compare_replay.py" \
  "$out/process1" "$out/process2" --require-all | tee "$out/compare.log"

echo "=== Cross-process observation comparison (9.1 fields) ==="
python3 "$root/tools/compare_replay.py" \
  "$out/process1" "$out/process2" --require-all \
  --record-file observe1.jsonl | tee "$out/compare_observe.log"

echo "=== Scenario inventory ==="
python3 - "$out" > "$out/summary.json" <<'PY'
import json
import pathlib
import sys

root = pathlib.Path(sys.argv[1])
summary = {"processes": {}, "scenario_count": 0, "total_records": 0}
for process in ("process1", "process2"):
    scenarios = {}
    for path in sorted((root / process).glob("*/run1.jsonl")):
        lines = [json.loads(line) for line in path.read_text().splitlines()]
        records = [item["det"] for item in lines[1:]]
        scenarios[path.parent.name] = len(records)
        summary["total_records"] += len(records)
    summary["processes"][process] = scenarios
    summary["scenario_count"] = len(scenarios)
print(json.dumps(summary, indent=2, ensure_ascii=False))
PY

echo "Replay verification passed: $out"
