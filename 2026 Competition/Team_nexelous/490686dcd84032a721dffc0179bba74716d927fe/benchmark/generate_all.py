#!/usr/bin/env python3
"""Generate all benchmark instances from YAML config."""

import sys
import os

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "generators"))

import argparse
import yaml
from lifelong_generator import create_instance_set


def main():
    parser = argparse.ArgumentParser(
        description="Generate LORR 2026 benchmark instances"
    )
    parser.add_argument(
        "--config",
        "-c",
        default="benchmark/configs/instances.yaml",
        help="YAML config file",
    )
    parser.add_argument(
        "--out", "-o", default="benchmark/instances", help="Output directory"
    )
    parser.add_argument("--maps", "-m", default="benchmark/maps", help="Maps directory")
    parser.add_argument(
        "--limit", "-n", type=int, default=0, help="Only generate first N instances"
    )
    args = parser.parse_args()

    with open(args.config) as f:
        config = yaml.safe_load(f)
    instances = config["instances"]

    if args.limit > 0:
        instances = instances[: args.limit]

    os.makedirs(args.out, exist_ok=True)
    print(f"Generating {len(instances)} instances...\n")
    create_instance_set(args.out, instances, args.maps)
    print(f"\nAll instances generated in {args.out}/")


if __name__ == "__main__":
    main()
