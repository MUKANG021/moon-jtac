#!/usr/bin/env python3
"""Alternate baseline/release measurements on one available CPU in a container."""
import argparse
import subprocess

p = argparse.ArgumentParser(description=__doc__)
p.add_argument("container")
p.add_argument("mode", choices=["core", "ros"])
p.add_argument("baseline")
p.add_argument("current")
p.add_argument("--runs", type=int, default=15)
args = p.parse_args()
cpu = subprocess.check_output([
    "podman", "exec", args.container, "python3", "-c",
    "import os; print(min(os.sched_getaffinity(0)))"], text=True).strip()
print(f"mode={args.mode} cpu={cpu} alternating_runs={args.runs}", flush=True)
for run in range(1, args.runs + 1):
    for label, path in [("baseline", args.baseline), ("current", args.current)]:
        print(f"run={run} version={label}", flush=True)
        if args.mode == "core":
            cmd = ["taskset", "-c", cpu, path + "/measure_core_cycle"]
        else:
            cmd = ["env", "-i", "HOME=/root", "PATH=/usr/bin:/bin", "LANG=C.UTF-8",
                   "ROS_DOMAIN_ID=211", "ROS_LOCALHOST_ONLY=1",
                   "bash", "-c", '''set -e
source /opt/ros/humble/setup.bash
source "$1/install/local_setup.bash"
taskset -c "$2" "$1/build/moon_jtac_controller/test_moon_jtac_controller" \
  --gtest_filter=MoonJtacControllerTest.ros_full_update_latency_is_reported_separately:MoonJtacControllerTest.activate_holds_without_goal_and_exports_no_references
''', "bash", path, cpu]
        subprocess.run(["podman", "exec", args.container, *cmd], check=True)
