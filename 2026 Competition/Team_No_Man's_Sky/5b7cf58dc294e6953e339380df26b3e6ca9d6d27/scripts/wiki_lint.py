#!/usr/bin/env python3
"""Lint local markdown links in the research wiki.

The script is intentionally read-only. It checks inline markdown links such as
`[label](target.md)` and reports local targets that do not exist.
"""

from __future__ import annotations

import argparse
import re
import sys
from dataclasses import dataclass
from pathlib import Path
from urllib.parse import unquote


LINK_RE = re.compile(r"(?<!!)\[[^\]]+\]\(([^)\s]+)(?:\s+\"[^\"]*\")?\)")
EXTERNAL_PREFIXES = (
    "http://",
    "https://",
    "mailto:",
    "app://",
    "file://",
    "#",
)


@dataclass(frozen=True)
class BrokenLink:
    source: Path
    line: int
    target: str
    resolved: Path


def strip_target(target: str) -> str:
    target = target.strip()
    if target.startswith("<") and target.endswith(">"):
        target = target[1:-1]
    target = target.split("#", 1)[0]
    target = unquote(target)
    return target


def strip_line_suffix(path_text: str) -> str:
    candidate = Path(path_text)
    if candidate.exists():
        return path_text

    match = re.match(r"^(.*):(\d+)(?:-\d+)?$", path_text)
    if match:
        return match.group(1)

    return path_text


def is_external(target: str) -> bool:
    return target.startswith(EXTERNAL_PREFIXES)


def iter_markdown_files(root: Path) -> list[Path]:
    return sorted(path for path in root.rglob("*.md") if ".git" not in path.parts)


def find_broken_links(root: Path) -> list[BrokenLink]:
    broken: list[BrokenLink] = []
    for markdown_file in iter_markdown_files(root):
        try:
            lines = markdown_file.read_text(encoding="utf-8").splitlines()
        except UnicodeDecodeError:
            lines = markdown_file.read_text(encoding="utf-8", errors="replace").splitlines()

        for line_number, line in enumerate(lines, start=1):
            for raw_target in LINK_RE.findall(line):
                if is_external(raw_target):
                    continue

                target = strip_target(raw_target)
                if not target:
                    continue
                if is_external(target):
                    continue

                target = strip_line_suffix(target)
                resolved = (markdown_file.parent / target).resolve()
                if not resolved.exists():
                    broken.append(
                        BrokenLink(
                            source=markdown_file,
                            line=line_number,
                            target=raw_target,
                            resolved=resolved,
                        )
                    )

    return broken


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "roots",
        nargs="*",
        default=None,
        help="Directories to scan. Defaults to wiki and existing legacy research roots.",
    )
    parser.add_argument(
        "--limit",
        type=int,
        default=200,
        help="Maximum broken links to print. Use 0 for no limit.",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if args.roots:
        roots = args.roots
    else:
        roots = ["wiki"]
        if Path("solution/research").exists():
            roots.append("solution/research")

    resolved_roots = [Path(root).resolve() for root in roots]
    missing_roots = [root for root in resolved_roots if not root.exists()]
    if missing_roots:
        for root in missing_roots:
            print(f"wiki_lint: root does not exist: {root}", file=sys.stderr)
        return 2

    broken: list[BrokenLink] = []
    for root in resolved_roots:
        broken.extend(find_broken_links(root))

    roots_text = ", ".join(str(root) for root in resolved_roots)
    if not broken:
        print(f"wiki_lint: OK ({roots_text})")
        return 0

    print(f"wiki_lint: {len(broken)} broken local markdown link(s) under {roots_text}")
    limit = len(broken) if args.limit == 0 else min(args.limit, len(broken))
    for item in broken[:limit]:
        source = item.source.relative_to(Path.cwd()) if item.source.is_relative_to(Path.cwd()) else item.source
        print(f"{source}:{item.line}: {item.target} -> {item.resolved}")

    if limit < len(broken):
        print(f"... {len(broken) - limit} more. Re-run with --limit 0 to print all.")

    return 1


if __name__ == "__main__":
    raise SystemExit(main())
