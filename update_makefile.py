#!/usr/bin/env python3
"""Sync Application/*.c files and include directories into a CubeMX Makefile."""

from __future__ import annotations

import argparse
import os
import re
import sys
import tempfile
import time
from pathlib import Path, PurePosixPath


APPLICATION_DIR = "Application"
SOURCE_VARIABLE = "C_SOURCES"
INCLUDE_VARIABLE = "C_INCLUDES"


def normalize_make_entry(entry: str) -> str:
    """Use Make-style forward slashes and remove duplicated or leading ./ parts."""
    prefix = ""
    path = entry

    if path.startswith("-I"):
        prefix = "-I"
        path = path[2:]

    path = path.replace("\\", "/")
    while path.startswith("./"):
        path = path[2:]

    path = re.sub(r"/+", "/", path).rstrip("/")
    result = prefix + path

    if "//" in result:
        raise ValueError(f"Path still contains duplicated slashes: {result}")

    return result


def is_application_entry(entry: str) -> bool:
    path = entry[2:] if entry.startswith("-I") else entry
    path = normalize_make_entry(path)
    return path.casefold() == APPLICATION_DIR.casefold() or path.casefold().startswith(
        APPLICATION_DIR.casefold() + "/"
    )


def make_relative(root: Path, path: Path) -> str:
    relative = path.resolve().relative_to(root).as_posix()
    entry = normalize_make_entry(relative)

    if re.search(r"[\s#]", entry):
        raise ValueError(
            f"Unsupported character in Makefile path ({entry!r}). "
            "Please rename the file or directory."
        )
    if entry.endswith("/"):
        raise ValueError(f"Directory path must not end with '/': {entry}")

    return entry


def find_variable(text: str, name: str) -> tuple[int, int, list[str]]:
    """Return the start line, exclusive end line and entries of one Make variable."""
    lines = text.splitlines(keepends=True)
    pattern = re.compile(rf"^[ \t]*{re.escape(name)}[ \t]*=")
    starts = [index for index, line in enumerate(lines) if pattern.match(line)]

    if not starts:
        raise ValueError(f"{name} was not found in the Makefile")
    if len(starts) > 1:
        raise ValueError(f"{name} is defined more than once")

    start = starts[0]
    end = start

    while True:
        stripped = lines[end].rstrip("\r\n").rstrip()
        if not stripped.endswith("\\"):
            break

        end += 1
        if end >= len(lines):
            raise ValueError(f"{name} ends with an unexpected line continuation")

    block = "".join(lines[start : end + 1])
    block = re.sub(
        rf"^[ \t]*{re.escape(name)}[ \t]*=",
        "",
        block,
        count=1,
        flags=re.MULTILINE,
    )
    block = re.sub(r"\\[ \t]*(?:\r?\n|$)", " ", block)
    entries = [normalize_make_entry(entry) for entry in block.split()]

    return start, end + 1, entries


def assert_unique(entries: list[str], variable_name: str) -> None:
    seen: dict[str, str] = {}

    for entry in entries:
        key = entry.casefold()
        if key in seen:
            raise ValueError(
                f"Duplicate entry in {variable_name}: "
                f"{seen[key]!r} and {entry!r}"
            )
        seen[key] = entry


def assert_unique_source_names(entries: list[str]) -> None:
    """The CubeMX Makefile puts objects in one flat build directory."""
    seen: dict[str, str] = {}

    for entry in entries:
        if "$(" in entry:
            continue

        name = PurePosixPath(entry).name.casefold()
        if name in seen:
            raise ValueError(
                "Two C files have the same name, so their object files would "
                f"collide in build/: {seen[name]!r} and {entry!r}"
            )
        seen[name] = entry


def build_block(name: str, entries: list[str], newline: str) -> str:
    if not entries:
        return f"{name} ={newline}"

    lines = [f"{name} = \\"]
    for index, entry in enumerate(entries):
        suffix = " \\" if index < len(entries) - 1 else ""
        lines.append(f"{entry}{suffix}")
    return newline.join(lines) + newline


def write_atomic(path: Path, content: str) -> None:
    with tempfile.NamedTemporaryFile(
        mode="w",
        encoding="utf-8",
        newline="",
        dir=path.parent,
        prefix=f".{path.name}.",
        delete=False,
    ) as temporary:
        temporary.write(content)
        temporary_path = Path(temporary.name)

    try:
        for _ in range(10):
            try:
                os.replace(temporary_path, path)
                return
            except PermissionError:
                time.sleep(0.05)

        # Some Windows editors keep Makefile open without allowing rename/delete.
        with path.open("w", encoding="utf-8", newline="") as file:
            file.write(content)
    finally:
        if temporary_path.exists():
            temporary_path.unlink()


def read_text_preserving_newlines(path: Path) -> str:
    with path.open("r", encoding="utf-8", newline="") as file:
        return file.read()


def update_makefile(project_root: Path, check_only: bool) -> int:
    makefile = project_root / "Makefile"
    application = project_root / APPLICATION_DIR

    if not makefile.is_file():
        raise ValueError(f"Makefile not found: {makefile}")
    if not application.is_dir():
        raise ValueError(f"Application directory not found: {application}")

    c_files = sorted(
        (
            path
            for path in application.rglob("*")
            if path.is_file() and path.suffix == ".c"
        ),
        key=lambda path: path.as_posix().casefold(),
    )
    directories = sorted(
        {application, *(path for path in application.rglob("*") if path.is_dir())},
        key=lambda path: path.as_posix().casefold(),
    )

    source_entries = [make_relative(project_root, path) for path in c_files]
    include_entries = [
        "-I" + make_relative(project_root, path) for path in directories
    ]

    assert_unique(source_entries, "Application source files")
    assert_unique(include_entries, "Application include directories")

    original = read_text_preserving_newlines(makefile)
    newline = "\r\n" if "\r\n" in original else "\n"

    source_start, source_end, existing_sources = find_variable(
        original, SOURCE_VARIABLE
    )
    include_start, include_end, existing_includes = find_variable(
        original, INCLUDE_VARIABLE
    )

    assert_unique(existing_sources, SOURCE_VARIABLE)
    assert_unique(existing_includes, INCLUDE_VARIABLE)

    final_sources = [
        entry for entry in existing_sources if not is_application_entry(entry)
    ]
    final_includes = [
        entry for entry in existing_includes if not is_application_entry(entry)
    ]
    final_sources.extend(source_entries)
    final_includes.extend(include_entries)

    assert_unique(final_sources, SOURCE_VARIABLE)
    assert_unique(final_includes, INCLUDE_VARIABLE)
    assert_unique_source_names(final_sources)

    lines = original.splitlines(keepends=True)
    replacements = [
        (include_start, include_end, build_block(INCLUDE_VARIABLE, final_includes, newline)),
        (source_start, source_end, build_block(SOURCE_VARIABLE, final_sources, newline)),
    ]
    replacements.sort(key=lambda item: item[0], reverse=True)

    for start, end, replacement in replacements:
        lines[start:end] = [replacement]

    updated = "".join(lines)
    changed = updated != original

    print(f"Project : {project_root}")
    print(f"Sources : {len(source_entries)} Application .c file(s)")
    print(f"Includes: {len(include_entries)} Application include path(s)")
    print("Check   : no duplicate entries, duplicate source basenames, "
          "double slashes, or unsupported paths")

    if not changed:
        print("Result  : Makefile already up to date")
        return 0
    if check_only:
        print("Result  : Makefile needs an update (--check mode, not written)")
        return 0

    write_atomic(makefile, updated)
    print("Result  : Makefile updated")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(
        description=(
            "Sync Application/*.c and Application directory includes into "
            "C_SOURCES and C_INCLUDES."
        )
    )
    parser.add_argument(
        "--project-root",
        type=Path,
        default=Path(__file__).resolve().parent,
        help="Project directory containing Makefile and Application (default: script directory)",
    )
    parser.add_argument(
        "--check",
        action="store_true",
        help="Validate and report whether Makefile needs changes without writing it",
    )
    args = parser.parse_args()

    try:
        return update_makefile(args.project_root.resolve(), args.check)
    except (OSError, ValueError) as error:
        print(f"Error: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
