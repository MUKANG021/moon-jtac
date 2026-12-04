#!/usr/bin/env python3
"""Verify the legacy ``admittance_controller`` migration disposition table.

Every version-controlled file of the legacy package must appear exactly once,
with a disposition of 迁入 / 废弃 / 历史保留 and a non-empty target.  This is
the deletion gate for step 12: a tracked file without a recorded handling is
an error.

Usage:
  check_legacy_disposition.py [--table PATH] [--source-root PATH]
                              [--require-targets]
"""

from __future__ import annotations

import argparse
import csv
import subprocess
import sys
from collections import Counter
from pathlib import Path

COLUMNS = (
    "original_path",
    "disposition",
    "new_path_or_target",
    "compatibility",
    "acceptance",
)
DISPOSITIONS = {"迁入", "废弃", "历史保留"}


def tracked_files(root: Path, source_root: str) -> list[str]:
    output = subprocess.run(
        ["git", "ls-files", "--", source_root],
        cwd=root,
        check=True,
        capture_output=True,
        text=True,
    ).stdout
    return sorted(line for line in output.splitlines() if line)


def main() -> int:
    root = Path(__file__).resolve().parent.parent
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--table",
        type=Path,
        default=root / "validation/decoupling/step12_premerge/"
        "legacy_file_disposition.tsv",
    )
    parser.add_argument(
        "--source-root", default="src/admittance_controller")
    parser.add_argument(
        "--require-targets",
        action="store_true",
        help="also require migrated repository paths to exist",
    )
    parser.add_argument(
        "--tracked-list",
        type=Path,
        help="frozen file list to use instead of git ls-files "
        "(for checks after the legacy package is deleted)",
    )
    args = parser.parse_args()

    errors: list[str] = []
    # Keep the step-12 disposition evidence frozen. Later path-only moves are
    # recorded separately, so --require-targets still checks the current tree.
    relocations: dict[str, str] = {}
    layout = root / "docs/source_layout.tsv"
    if layout.exists():
        with layout.open(encoding="utf-8") as stream:
            for move in csv.DictReader(stream, delimiter="\t"):
                old, new = move["step12_path"], move["step13_path"]
                if old in relocations:
                    errors.append(f"duplicate relocation: {old}")
                relocations[old] = new
    with args.table.open(encoding="utf-8") as stream:
        reader = csv.DictReader(stream, delimiter="\t")
        if tuple(reader.fieldnames or ()) != COLUMNS:
            errors.append(
                f"header mismatch: {reader.fieldnames}, expected {COLUMNS}")
            rows = list(reader)
        else:
            rows = list(reader)

    seen: Counter[str] = Counter()
    for index, row in enumerate(rows, start=2):
        path = (row.get("original_path") or "").strip()
        seen[path] += 1
        if not path:
            errors.append(f"line {index}: empty original_path")
            continue
        disposition = (row.get("disposition") or "").strip()
        if disposition not in DISPOSITIONS:
            errors.append(
                f"line {index} {path}: invalid disposition {disposition!r}")
        for column in COLUMNS[2:]:
            if not (row.get(column) or "").strip():
                errors.append(f"line {index} {path}: empty {column}")
        if args.require_targets and disposition != "废弃":
            target = (row.get("new_path_or_target") or "").split("；", 1)[0]
            target = target.split(";", 1)[0].strip()
            target = relocations.get(target, target)
            if target.startswith(("src/", "docs/", "include/")) and \
                    not (root / target).exists():
                errors.append(
                    f"line {index} {path}: target does not exist: {target}")

    if not args.tracked_list and not (root / args.source_root).exists():
        frozen = args.table.parent / "legacy_tracked_files.txt"
        if frozen.exists():
            args.tracked_list = frozen
    if args.tracked_list:
        tracked = sorted(
            line.strip()
            for line in args.tracked_list.read_text(
                encoding="utf-8").splitlines()
            if line.strip()
        )
    else:
        tracked = tracked_files(root, args.source_root)
    for path in tracked:
        if seen[path] == 0:
            errors.append(f"tracked file missing from disposition: {path}")
        elif seen[path] > 1:
            errors.append(f"tracked file listed {seen[path]} times: {path}")
    for path in sorted(set(seen) - set(tracked)):
        if path:
            errors.append(f"table lists a file outside {args.source_root}: {path}")

    counts = Counter(
        (row.get("disposition") or "").strip() for row in rows)
    for disposition in sorted(DISPOSITIONS):
        print(f"{disposition}: {counts.get(disposition, 0)}")
    print(f"table rows: {len(rows)}; tracked files: {len(tracked)}")

    for error in errors:
        print(f"ERROR: {error}", file=sys.stderr)
    if errors:
        print(f"disposition check FAILED ({len(errors)} error(s))",
              file=sys.stderr)
        return 1
    print("disposition check passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
