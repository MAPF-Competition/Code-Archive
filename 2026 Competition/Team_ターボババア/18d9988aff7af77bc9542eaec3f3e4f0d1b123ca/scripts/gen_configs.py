#!/usr/bin/env python3
"""Generate bench/ instance variants from the shipped example problems.

Creates stress variants of delayConfig / agentCounter to cover the hidden
evaluation ranges (pDelay 0.0005-0.02, durations 1-200, agentCounter 3-10).
Paths inside the generated JSONs stay relative, so each variant is written
NEXT TO its source example json (same .domain dir), with a bench/ index file
listing them.

Usage: gen_configs.py --kit <startkit_root> --benchdir bench
"""
import argparse
import copy
import json
import os

# (suffix, delayConfig overrides, agentCounter or None)
VARIANTS = [
    ("stressBU", {"pDelay": 0.02, "minDelay": 1, "maxDelay": 200,
                  "eventModel": "bernoulli", "durationModel": "uniform"}, None),
    ("stressPG", {"pDelay": 0.02, "minDelay": 50, "maxDelay": 200,
                  "eventModel": "poisson", "durationModel": "gaussian"}, None),
    ("lowP",     {"pDelay": 0.0005, "minDelay": 15, "maxDelay": 40}, None),
    ("cnt10",    {}, 10),
    ("cnt6",     {}, 6),
]

SOURCES = [
    "example_problems/random.domain/random-example_400.json",
    "example_problems/room.domain/room-example_150.json",
    "example_problems/maze.domain/maze-example_40.json",
    "example_problems/city.domain/bos-example_600.json",
    "example_problems/warehouse.domain/fulfill-example_2500.json",
    "example_problems/game.domain/orz-example_1800.json",
    "example_problems/iron_harvest.domain/iron-example_10000.json",
]

# suggested sim ticks per source for quick iteration runs
QUICK_TICKS = {"maze": 1500, "random": 1500, "room": 1500, "bos": 1000,
               "fulfill": 800, "orz": 600, "iron": 400}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--kit", required=True)
    ap.add_argument("--benchdir", default="bench")
    ap.add_argument("--seeds", type=int, default=2)
    args = ap.parse_args()

    os.makedirs(os.path.join(args.kit, args.benchdir), exist_ok=True)
    quick, stress = [], []
    for src in SOURCES:
        srcp = os.path.join(args.kit, src)
        if not os.path.exists(srcp):
            print(f"skip missing {src}")
            continue
        with open(srcp) as f:
            base = json.load(f)
        name = os.path.splitext(os.path.basename(srcp))[0]
        family = name.split("-")[0]
        ticks = QUICK_TICKS.get(family, 1000)
        quick.append(f"{src} {ticks}")
        for suffix, dcfg, counter in VARIANTS:
            for seed in range(args.seeds):
                v = copy.deepcopy(base)
                v["delayConfig"].update(dcfg)
                v["delayConfig"]["seed"] = seed
                if counter is not None:
                    v["agentCounter"] = counter
                vname = f"{name}__{suffix}_s{seed}.json"
                vpath = os.path.join(os.path.dirname(srcp), vname)
                with open(vpath, "w") as f:
                    json.dump(v, f, indent=1)
                rel = os.path.join(os.path.dirname(src), vname)
                stress.append(f"{rel} {ticks}")
    with open(os.path.join(args.kit, args.benchdir, "list_quick.txt"), "w") as f:
        f.write("\n".join(quick) + "\n")
    with open(os.path.join(args.kit, args.benchdir, "list_stress.txt"), "w") as f:
        f.write("\n".join(stress) + "\n")
    print(f"wrote {len(quick)} quick + {len(stress)} stress entries under {args.benchdir}/")


if __name__ == "__main__":
    main()
