#!/usr/bin/env python3
"""Check source symlinks and actual generated dependency paths, not old documentation."""
import argparse
import json
from pathlib import Path

parser = argparse.ArgumentParser()
parser.add_argument('artifact_directory', type=Path)
parser.add_argument('--no-ros', action='store_true')
args = parser.parse_args()
root = Path(__file__).resolve().parents[1]
source = json.loads((root / 'docs/SOURCE_IMPORT.json').read_text())['source_repository']
for path in (root / 'src').rglob('*'):
    if path.is_symlink():
        raise SystemExit(f'Unexpected source symlink: {path}')
forbidden = [source]
if args.no_ros:
    forbidden += ['/opt/ros/', 'rclcpp/', 'trajectory_msgs/', 'control_msgs/']
checked = 0
bad = []
for path in args.artifact_directory.rglob('*'):
    if not path.is_file() or path.is_symlink():
        continue
    if path.name in ('CMakeCache.txt', 'compile_commands.json', 'link.txt') or path.suffix in ('.d', '.dsv', '.cmake', '.bash', '.sh'):
        checked += 1
        contents = path.read_text(errors='replace')
        for value in forbidden:
            if value in contents:
                bad.append(f'{path}: {value}')
if checked == 0:
    raise SystemExit('No build dependency files found; build first')
if bad:
    raise SystemExit('Unexpected external dependencies:\n' + '\n'.join(bad))
print(f'Isolation audit passed: {checked} generated dependency files; source has no symlinks.')
