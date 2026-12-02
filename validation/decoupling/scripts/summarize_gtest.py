#!/usr/bin/env python3
"""Summarize colcon/gtest XML results for a baseline record.

Usage:
  python3 summarize_gtest.py <build-dir> <output-json> <output-tsv>

The directory layout is the one produced by `colcon test` with
--test-result-base <build-dir>: <build-dir>/<package>/test_results/<package>/*.gtest.xml
"""
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

build = Path(sys.argv[1])
out_json = Path(sys.argv[2])
out_tsv = Path(sys.argv[3])

packages = {}
rows = []
for xml_path in sorted(build.glob("*/test_results/*/*.gtest.xml")):
    # <build>/<package>/test_results/<package>/<target>.gtest.xml
    package = xml_path.parents[2].name
    target = xml_path.name.removesuffix(".gtest.xml")
    root = ET.parse(xml_path).getroot()
    tests = int(root.attrib.get("tests", 0))
    failures = int(root.attrib.get("failures", 0))
    errors = int(root.attrib.get("errors", 0))
    disabled = int(root.attrib.get("disabled", 0))
    entry = packages.setdefault(
        package, {"ctest_programs": 0, "gtest_cases": 0, "failures": 0,
                  "errors": 0, "disabled": 0, "targets": []})
    entry["ctest_programs"] += 1
    entry["gtest_cases"] += tests
    entry["failures"] += failures
    entry["errors"] += errors
    entry["disabled"] += disabled
    entry["targets"].append({
        "target": target, "tests": tests, "failures": failures,
        "errors": errors, "disabled": disabled,
        "xml": str(xml_path),
    })
    for suite in root.findall("testsuite"):
        for case in suite.findall("testcase"):
            status = case.attrib.get("status", "")
            result = case.attrib.get("result", "")
            skipped = status != "run" or result not in ("completed", "")
            rows.append({
                "package": package,
                "target": target,
                "suite": suite.attrib.get("name", ""),
                "case": case.attrib.get("name", ""),
                "time": case.attrib.get("time", ""),
                "status": status,
                "result": result,
                "skipped_or_disabled": skipped,
            })

summary = {
    "build_dir": str(build),
    "packages": packages,
    "totals": {
        "ctest_programs": sum(p["ctest_programs"] for p in packages.values()),
        "gtest_cases": sum(p["gtest_cases"] for p in packages.values()),
        "failures": sum(p["failures"] for p in packages.values()),
        "errors": sum(p["errors"] for p in packages.values()),
        "disabled": sum(p["disabled"] for p in packages.values()),
        "skipped_or_disabled_cases": sum(r["skipped_or_disabled"] for r in rows),
    },
}
out_json.write_text(json.dumps(summary, indent=2, ensure_ascii=False) + "\n")
with out_tsv.open("w", encoding="utf-8") as handle:
    handle.write("package\ttarget\tsuite\tcase\tstatus\tresult\ttime\tskipped_or_disabled\n")
    for row in rows:
        handle.write("\t".join(str(row[key]) for key in (
            "package", "target", "suite", "case", "status", "result", "time",
            "skipped_or_disabled")) + "\n")
print(json.dumps(summary["totals"], ensure_ascii=False))
for name, entry in packages.items():
    print(f"{name}: {entry['ctest_programs']} programs, "
          f"{entry['gtest_cases']} cases, {entry['failures']} failures, "
          f"{entry['errors']} errors, {entry['disabled']} disabled")
