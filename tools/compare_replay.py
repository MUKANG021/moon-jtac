#!/usr/bin/env python3
"""Compare deterministic replay records from two runs.

Each scenario directory contains run1.jsonl and run2.jsonl. Every line has
{"det": {...}, "nd": {...}}; only "det" participates in comparison. Meta lines
are skipped because they contain the run number.
"""
import argparse
import json
import sys
from pathlib import Path

EXPECTED_SCENARIOS = [
    "normal_trajectory",
    "derivative_field_combinations",
    "delayed_first_point",
    "future_start",
    "expired_start",
    "nonzero_velocity_cancel",
    "endpoint_wait_cancel",
    "candidate_limit",
    "brake_infeasible",
    "write_failure_same_cycle_stop",
    "stop_write_failure",
    "feedback_unavailable",
    "ft_freeze",
    "transform_interruption",
    "stop_confirmation_timeout",
    "parameter_version_mismatch",
    "delayed_cancel",
    "result_consumer_lag",
    "dual_instance_interleaving",
]


def det_records(path):
    records = []
    for line_number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        try:
            item = json.loads(line)
        except json.JSONDecodeError as error:
            raise SystemExit(f"{path}:{line_number}: invalid JSON: {error}") from error
        det = item.get("det", {})
        if det.get("record") == "meta":
            continue
        records.append(det)
    return records


def first_difference(left, right):
    for index, (a, b) in enumerate(zip(left, right)):
        if a != b:
            return index, a, b
    if len(left) != len(right):
        longer = left if len(left) > len(right) else right
        return min(len(left), len(right)), longer[min(len(left), len(right))], None
    return None


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("first", type=Path, help="first replay directory")
    parser.add_argument("second", type=Path, help="second replay directory")
    parser.add_argument(
        "--require-all", action="store_true",
        help="require all 19 baseline scenarios in both directories")
    parser.add_argument(
        "--scenario", action="append", default=[],
        help="only compare this scenario (repeatable)")
    parser.add_argument(
        "--baseline-only", action="store_true",
        help="only compare the 19 frozen baseline scenarios; appended boundary "
             "scenarios are recorded separately")
    parser.add_argument(
        "--record-file", default="run1.jsonl",
        help="file name inside each scenario directory (default: run1.jsonl)")
    args = parser.parse_args()

    if args.baseline_only and args.scenario:
        raise SystemExit("--baseline-only cannot be combined with --scenario")
    if args.baseline_only:
        scenarios = list(EXPECTED_SCENARIOS)
    else:
        scenarios = args.scenario if args.scenario else \
            sorted(set(p.name for p in args.first.iterdir() if p.is_dir()))
    if args.require_all:
        missing = [name for name in EXPECTED_SCENARIOS if name not in scenarios]
        if missing:
            raise SystemExit("missing scenarios: " + ", ".join(missing))

    failures = []
    total_records = 0
    for scenario in scenarios:
        first_path = args.first / scenario / args.record_file
        second_path = args.second / scenario / args.record_file
        if not first_path.is_file() or not second_path.is_file():
            failures.append(f"{scenario}: missing {args.record_file}")
            continue
        first = det_records(first_path)
        second = det_records(second_path)
        total_records += len(first)
        difference = first_difference(first, second)
        if difference is not None:
            index, a, b = difference
            failures.append(
                f"{scenario}: record {index} differs:\n  first:  {a}\n  second: {b}")
        else:
            print(f"OK {scenario:36s} records={len(first)}")

    if args.require_all:
        covered = set(scenarios)
        missing = [name for name in EXPECTED_SCENARIOS if name not in covered]
        if missing:
            failures.append("missing scenarios: " + ", ".join(missing))

    if failures:
        print("\nFAIL", file=sys.stderr)
        for failure in failures:
            print(failure, file=sys.stderr)
        return 1
    print(f"\nPASS: {len(scenarios)} scenarios, {total_records} deterministic records identical")
    return 0


if __name__ == "__main__":
    sys.exit(main())
