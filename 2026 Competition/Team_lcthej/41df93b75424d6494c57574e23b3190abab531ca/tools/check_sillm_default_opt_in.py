#!/usr/bin/env python3
"""Fail if the SILLM online path can default to enabled.

This is a lightweight static guard for baseline parity. It intentionally uses only
Python standard-library modules so it can run in restricted evaluation-like
containers.
"""

from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path


ENABLE_TRUE_RE = re.compile(
    r'envFlagEnabled\s*\(\s*"LORR_SILLM_ENABLE"\s*,\s*true\s*\)',
    re.MULTILINE,
)
ENABLE_FALSE_RE = re.compile(
    r'envFlagEnabled\s*\(\s*"LORR_SILLM_ENABLE"\s*,\s*false\s*\)',
    re.MULTILINE,
)
CFG_ENABLED_TRUE_RE = re.compile(r'cfg\.enabled\s*=\s*true\s*;', re.MULTILINE)
ONLINE_ENABLED_RE = re.compile(r'bool\s+onlineEnabled\s*\(\s*\)', re.MULTILINE)


def read(path: Path) -> str:
    try:
        return path.read_text(encoding="utf-8")
    except FileNotFoundError:
        raise SystemExit(f"missing required SILLM file: {path}")


def line_for(text: str, offset: int) -> int:
    return text.count("\n", 0, offset) + 1


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Verify that SILLM online mode is opt-in and not enabled by default."
    )
    parser.add_argument(
        "--repo-root",
        default=Path(__file__).resolve().parents[1],
        type=Path,
        help="Repository root to inspect (default: parent of tools/).",
    )
    args = parser.parse_args(argv)
    repo_root = args.repo_root.resolve()

    failures: list[str] = []
    checked: list[Path] = []

    lorr_online = repo_root / "sillm" / "lorr_online.cpp"
    online_config = repo_root / "sillm" / "online_config.cpp"

    for path in (lorr_online, online_config):
        text = read(path)
        checked.append(path)
        for match in ENABLE_TRUE_RE.finditer(text):
            failures.append(
                f"{path.relative_to(repo_root)}:{line_for(text, match.start())}: "
                "LORR_SILLM_ENABLE defaults to true"
            )

    lorr_text = read(lorr_online)
    if not ONLINE_ENABLED_RE.search(lorr_text):
        failures.append("sillm/lorr_online.cpp: onlineEnabled() was not found")
    if not ENABLE_FALSE_RE.search(lorr_text):
        failures.append(
            "sillm/lorr_online.cpp: onlineEnabled() must require "
            "envFlagEnabled(\"LORR_SILLM_ENABLE\", false)"
        )

    config_text = read(online_config)
    if not ENABLE_FALSE_RE.search(config_text):
        failures.append(
            "sillm/online_config.cpp: loadOnlineConfig() must use "
            "envFlagEnabled(\"LORR_SILLM_ENABLE\", false)"
        )

    # cfg.enabled=true is allowed in the explicit unit-test helper in lorr_online.cpp,
    # but not in the real runtime config loader.
    for match in CFG_ENABLED_TRUE_RE.finditer(config_text):
        failures.append(
            f"sillm/online_config.cpp:{line_for(config_text, match.start())}: "
            "cfg.enabled defaults to true"
        )

    if failures:
        print("SILLM default opt-in check FAILED", file=sys.stderr)
        for failure in failures:
            print(f"- {failure}", file=sys.stderr)
        return 1

    rels = ", ".join(str(path.relative_to(repo_root)) for path in checked)
    print(f"SILLM default opt-in check passed ({rels})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
