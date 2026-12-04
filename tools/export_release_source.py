#!/usr/bin/env python3
"""Export an immutable Git revision with source identity and file hashes.

Usage: python3 tools/export_release_source.py OUTPUT_DIRECTORY [--ref REVISION]
The output directory must not exist. No build products or untracked files enter
the archive. The source tree and tarball contain the same files.
"""

import argparse
import hashlib
import io
import json
from pathlib import Path
import subprocess
import tarfile


def main():
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--ref", default="HEAD")
    args = parser.parse_args()
    commit = subprocess.check_output(
        ["git", "rev-parse", "--verify", args.ref + "^{commit}"], cwd=root,
        text=True).strip()
    archive = subprocess.check_output(["git", "archive", commit], cwd=root)
    args.output.mkdir(parents=True, exist_ok=False)
    source = args.output / "source"
    source.mkdir()
    with tarfile.open(fileobj=io.BytesIO(archive)) as tar:
        for member in tar.getmembers():
            target = (source / member.name).resolve()
            if not target.is_relative_to(source.resolve()) or not (
                    member.isfile() or member.isdir()):
                raise SystemExit(f"unsupported archive member: {member.name}")
        tar.extractall(source)
    package = source / "src/moon_jtac_controller"
    (package / "SOURCE_VERSION").write_text(commit + "\n")
    files = []
    for path in sorted(source.rglob("*")):
        if path.is_file():
            files.append({"path": str(path.relative_to(source)),
                          "sha256": hashlib.sha256(path.read_bytes()).hexdigest()})
    manifest = {"source_commit": commit, "files": files}
    (source / "RELEASE_MANIFEST.json").write_text(
        json.dumps(manifest, indent=2, ensure_ascii=False) + "\n")
    name = f"jtac-source-{commit[:12]}.tar.gz"
    with tarfile.open(args.output / name, "w:gz") as tar:
        tar.add(source, arcname="jtac")
    digest = hashlib.sha256((args.output / name).read_bytes()).hexdigest()
    (args.output / "SHA256SUMS").write_text(f"{digest}  {name}\n")
    print(f"Exported {commit}: {args.output / name}; {len(files)} hashed files")


if __name__ == "__main__":
    main()
