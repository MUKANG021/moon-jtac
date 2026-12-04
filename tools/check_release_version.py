#!/usr/bin/env python3
"""Compile an installed pure consumer and verify its runtime source identity."""

import argparse
from pathlib import Path
import subprocess
import tempfile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("prefix", type=Path)
    parser.add_argument("expected_commit")
    args = parser.parse_args()
    prefix = args.prefix.resolve()
    recorded = (prefix / "share/MoonJtac/SOURCE_VERSION").read_text().strip()
    if recorded != args.expected_commit:
        raise SystemExit(f"installed source marker mismatch: {recorded}")
    with tempfile.TemporaryDirectory(prefix="jtac-version-") as directory:
        root = Path(directory)
        (root / "CMakeLists.txt").write_text('''cmake_minimum_required(VERSION 3.16)
project(ReleaseVersionConsumer LANGUAGES CXX)
find_package(MoonJtac CONFIG REQUIRED)
add_executable(version_consumer main.cpp)
target_link_libraries(version_consumer PRIVATE MoonJtac::core)
''')
        (root / "main.cpp").write_text('''#include <iostream>
#include "moon_jtac_controller/configuration_record.hpp"
int main() { std::cout << moon_jtac_controller::configuration_code_version(); }
''')
        subprocess.run(["cmake", "-S", str(root), "-B", str(root / "build"),
                        f"-DCMAKE_PREFIX_PATH={prefix}"], check=True)
        subprocess.run(["cmake", "--build", str(root / "build"), "-j2"], check=True)
        actual = subprocess.check_output(
            [str(root / "build/version_consumer")], text=True).strip()
        if actual != args.expected_commit:
            raise SystemExit(f"runtime version mismatch: {actual}")
        print(f"PASS: installed marker and runtime API identify {actual}")


if __name__ == "__main__":
    main()
