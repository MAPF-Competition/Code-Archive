#!/usr/bin/env python3
"""Build the iron Guidance Graph + RHPP architecture config assets.

This script keeps the new iron architecture inputs in one place.  The C++
submission still owns runtime decisions, while these assets provide a stable
contract for topology guidance and replay-derived later work.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "scripts"))

from build_guidance_graph import build_asset  # noqa: E402


DEFAULT_IRON_MAP = REPO_ROOT / "example_problems/iron_harvest.domain/maps/scene_mp_2p_01.map"


def stable_path(path: Path) -> str:
    try:
        return str(path.relative_to(REPO_ROOT))
    except ValueError:
        return str(path)


def write_config(output_root: Path, guidance_asset: Path, map_path: Path) -> Path:
    config_dir = output_root / "configs"
    config_dir.mkdir(parents=True, exist_ok=True)
    config_path = config_dir / "iron_guidance_rhpp_v0.json"
    payload = {
        "architecture": "iron_guidance_rhpp_v0",
        "map": stable_path(map_path),
        "guidance_asset": stable_path(guidance_asset),
        "planner": {
            "type": "rolling_horizon_pp",
            "window_env": "LORR_IRON_GUIDANCE_RHPP_ROLLING_HORIZON_WINDOW",
            "default_window": 50,
            "replan_interval_env": "LORR_IRON_GUIDANCE_RHPP_REPLAN_INTERVAL",
            "default_replan_interval": 1,
        },
        "assignment": {
            "type": "congestion_aware",
            "weight_env": "LORR_IRON_GUIDANCE_RHPP_ASSIGNMENT_CONGESTION_WEIGHT",
            "default_weight": 1,
            "completion_congestion_start_env": (
                "LORR_IRON_GUIDANCE_RHPP_COMPLETION_CONGESTION_START_TIMESTEP"
            ),
            "default_completion_congestion_start_timestep": 0,
        },
        "runtime_gate": {
            "enable_env": "LORR_IRON_GUIDANCE_RHPP_ARCHITECTURE_ENABLE",
            "default_for_iron": True,
        },
    }
    config_path.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return config_path


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--map",
        default=str(DEFAULT_IRON_MAP),
        help="Iron MovingAI .map path. Default: example iron map.",
    )
    parser.add_argument(
        "--output-root",
        default="local/architecture/iron_guidance_rhpp_v0",
        help="Output root for generated architecture assets.",
    )
    args = parser.parse_args()

    map_path = Path(args.map)
    if not map_path.is_absolute():
        map_path = REPO_ROOT / map_path
    if not map_path.exists():
        raise FileNotFoundError(map_path)

    output_root = Path(args.output_root)
    if not output_root.is_absolute():
        output_root = REPO_ROOT / output_root
    guidance_asset = build_asset(
        map_path,
        None,
        output_root / "guidance",
    )
    config_path = write_config(output_root, guidance_asset, map_path)
    print(guidance_asset)
    print(config_path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
