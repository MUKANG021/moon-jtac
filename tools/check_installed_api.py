#!/usr/bin/env python3
"""Check that the installed pure headers only declare linkable API.

The pure install prefix ships headers and static libraries.  A header that
declares a non-inline free function which is implemented only in the ROS
plugin is unusable for a non-ROS consumer: it compiles, then fails to link.
This audit extracts namespace-scope free-function declarations from every
installed header and verifies that each name has a definition in the installed
archives.

Usage:
  check_installed_api.py <prefix> <archive> [<archive> ...]

Exit status is non-zero when a declaration has no matching definition.
"""

from __future__ import annotations

import re
import subprocess
import sys
from pathlib import Path

SKIP_PREFIXES = (
    "#",
    "//",
    "/*",
    "*",
    "inline",
    "static",
    "constexpr",
    "consteval",
    "constinit",
    "template",
    "using",
    "typedef",
    "friend",
    "extern",
    "namespace",
    "struct",
    "class",
    "enum",
    "union",
    "public:",
    "private:",
    "protected:",
    "return",
    "decltype",
    "static_assert",
)

FUNCTION_NAME = re.compile(r"(?<![A-Za-z0-9_])([A-Za-z_]\w*)\s*\(")


def demangled_definitions(archives: list[Path]) -> list[str]:
    symbols: list[str] = []
    for archive in archives:
        output = subprocess.run(
            ["nm", "-C", "--defined-only", str(archive)],
            check=True,
            capture_output=True,
            text=True,
        ).stdout
        symbols.extend(output.splitlines())
    return symbols


def declarations(path: Path):
    """Yield (name, line_number) for namespace-scope free declarations."""
    lines = path.read_text(encoding="utf-8").splitlines()
    index = 0
    while index < len(lines):
        line = lines[index]
        start = index
        index += 1
        if not line or line[0].isspace() or line.startswith(SKIP_PREFIXES):
            continue
        if "(" not in line:
            continue
        declaration = line
        # Accumulate wrapped parameter lists until the declaration ends.
        while ";" not in declaration and index < len(lines):
            declaration += " " + lines[index].strip()
            index += 1
        if ";" not in declaration:
            continue
        # Header-defined bodies are already linkable; skip them.
        if "{" in declaration.split(";", 1)[0]:
            continue
        head = declaration.split("(", 1)[0]
        match = re.search(r"([A-Za-z_]\w*)\s*$", head.strip())
        if not match:
            continue
        name = match.group(1)
        if name in ("if", "for", "while", "switch", "sizeof", "noexcept",
                    "operator", "alignof"):
            continue
        yield name, start + 1


def main() -> int:
    if len(sys.argv) < 3:
        print(__doc__.strip(), file=sys.stderr)
        return 2
    prefix = Path(sys.argv[1])
    archives = [Path(arg) for arg in sys.argv[2:]]
    include = prefix / "include"
    headers = sorted(include.rglob("*.hpp"))
    if not headers:
        print(f"no installed headers under {include}", file=sys.stderr)
        return 1
    symbols = demangled_definitions(archives)
    missing = []
    checked = 0
    for header in headers:
        for name, line in declarations(header):
            checked += 1
            # c++filt inserts "[abi:cxx11]" before the parameter list for
            # functions returning std::string.
            pattern = re.compile(
                r"(?<![A-Za-z0-9_])" + re.escape(name)
                + r"(?:\s*\[[^\]]*\])?\s*\(")
            if not any(pattern.search(symbol) for symbol in symbols):
                missing.append((header.relative_to(include), line, name))
    for header, line, name in missing:
        print(f"declared but not defined in installed libraries: "
              f"{header}:{line}: {name}")
    print(f"checked {checked} free-function declarations in {len(headers)} "
          f"installed headers against {len(archives)} archives")
    return 1 if missing else 0


if __name__ == "__main__":
    sys.exit(main())
