#!/usr/bin/env python3
"""Summarize the final alternating measurements without discarding worst samples."""
import json
from pathlib import Path
import re
import statistics

root = Path(__file__).resolve().parent
result = {}
for mode in ("core", "ros"):
    groups = {}
    label = None
    for line in (root / "logs" / f"release_performance_{mode}.log").read_text().splitlines():
        if line.startswith("run="):
            label = line.split("version=")[1]
        if not (line.startswith("category=") or line.startswith("[ros-rt] full_update ")):
            continue
        category = line.split()[0].split("=")[1] if mode == "core" else "full_update"
        values = {key: float(value) for key, value in re.findall(r"([\w]+)=([\d.eE+-]+)", line)}
        groups.setdefault(label, {}).setdefault(category, []).append(values)
    result[mode] = {}
    for label, categories in groups.items():
        result[mode][label] = {}
        for category, samples in categories.items():
            assert len(samples) == 15, (mode, label, category, len(samples))
            summary = {key: statistics.median(row[key] for row in samples) for key in samples[0]}
            key = "all_max_us" if mode == "core" else "max_us"
            summary["worst_sample_us"] = max(row[key] for row in samples)
            summary["runs"] = len(samples)
            for row in samples:
                for key, value in row.items():
                    if key.endswith("allocations") or key.endswith("overruns"):
                        assert value == 0, (mode, label, key, value)
            result[mode][label][category] = summary
result["versions"] = {"baseline": "900104760da6693d966c564113a7d5a8454e810d",
                      "current": "1a2cace14e001203c8b95b11b5a7fd11f6e3ed68"}
(root / "release_performance_summary.json").write_text(json.dumps(result, indent=2) + "\n")
print(json.dumps(result, indent=2))
