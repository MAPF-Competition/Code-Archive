#!/usr/bin/env python3
"""Convert LoRR 2023/2024 Benchmark-Archive instances to 2026 Start-Kit format.

The 2026 Start-Kit requires `delayConfig`, `agentCounter` and `agentSize`,
which older instances lack. This script writes a `<name>.2026.json` next to
each original instance (same directory, so relative map/agent/task paths keep
working) using the delay parameters from the official 2026 example problems.

Usage:
  python3 bench/convert.py                      # convert everything under Benchmarks/
  python3 bench/convert.py --pdelay 0           # also usable: no-delay variant
  python3 bench/convert.py --root <dir>         # restrict to a subtree
"""
import argparse
import json
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent

# Delay parameters copied from the official 2026 example
# (Start-Kit/example_problems/warehouse.domain/fulfill-example_2500.json).
DELAY_CONFIG = {
    "seed": 0,
    "minDelay": 2,
    "maxDelay": 8,
    "eventModel": "poisson",
    "pDelay": 0.003,
    "durationModel": "gaussian",
    "gaussMeanRatio": 0.5,
    "gaussStdRatio": 0.22,
}


def is_instance(data) -> bool:
    """An instance JSON has these keys; simulation_time.json etc. do not."""
    return isinstance(data, dict) and {"mapFile", "agentFile", "taskFile", "teamSize"} <= data.keys()


def convert(path: Path, pdelay: float, force: bool) -> bool:
    try:
        data = json.loads(path.read_text())
    except (json.JSONDecodeError, UnicodeDecodeError):
        return False
    if not is_instance(data):
        return False
    if data.get("version") == "2026 LoRR":
        return False  # already current format
    suffix = ".2026.json" if pdelay is None else f".2026.p{pdelay}.json"
    out = path.with_name(path.stem + suffix)
    if out.exists() and not force:
        return False
    data["version"] = "2026 LoRR"
    data.setdefault("agentCounter", 3)
    data.setdefault("agentSize", 1.0)
    cfg = dict(DELAY_CONFIG)
    if pdelay is not None:
        cfg["pDelay"] = pdelay
    data["delayConfig"] = cfg
    out.write_text(json.dumps(data, indent=4) + "\n")
    print(f"  {out.relative_to(REPO)}")
    return True


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--root", type=Path, default=REPO / "Benchmarks")
    ap.add_argument("--pdelay", type=float, default=None,
                    help="override pDelay (e.g. 0 for a no-delay variant); "
                         "changes output suffix to .2026.p<val>.json")
    ap.add_argument("--force", action="store_true", help="overwrite existing conversions")
    args = ap.parse_args()

    n = 0
    for path in sorted(args.root.rglob("*.json")):
        if ".2026" in path.name:
            continue
        n += convert(path, args.pdelay, args.force)
    print(f"converted {n} instance(s)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
