#!/usr/bin/env python3
"""Guess online-like instance delay params from online v1/v2 ratios, then ablate
delay/dep promote under init_map_policy defaults.

Modes:
  policy   - map defaults (delay/dep as init_map_policy)
  no_delay - LORR_DELAY_PROMOTE=0, dep as map policy
  no_dep   - LORR_DEP_PROMOTE=0, delay as map policy
  neither  - both off
"""

from __future__ import annotations

import json
import os
import subprocess
import time
from concurrent.futures import ThreadPoolExecutor, as_completed
from copy import deepcopy
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BIN = ROOT / "build" / "lifelong"
SIM = 5000
JOBS = 6
OUT = ROOT / "output" / f"online_guess_ablation_s{SIM}"
GUESS_DIR = OUT / "guessed_instances"

# Base example problems (map assets).
BASE = {
    "maze": ROOT / "example_problems/maze.domain/maze-example_40.json",
    "room": ROOT / "example_problems/room.domain/room-example_150.json",
    "random": ROOT / "example_problems/random.domain/random-example_400.json",
    "warehouse": ROOT / "example_problems/warehouse.domain/fulfill-example_2500.json",
    "bos": ROOT / "example_problems/city.domain/bos-example_600.json",
    "orz": ROOT / "example_problems/game.domain/orz-example_1800.json",
    "iron": ROOT / "example_problems/iron_harvest.domain/iron-example_10000.json",
}

# Online v1/v2 finished counts (user-provided) used to guess delay regimes.
ONLINE = {
    "maze-A": {"v1": 125, "v2": 137, "ratio": 1.10},
    "maze-B": {"v1": 139, "v2": 157, "ratio": 1.13},
    "room-A": {"v1": 417, "v2": 375, "ratio": 0.90},
    "room-B": {"v1": 497, "v2": 576, "ratio": 1.16},
    "rand-A": {"v1": 6295, "v2": 8174, "ratio": 1.30},
    "fulfill-A": {"v1": 13206, "v2": 8326, "ratio": 0.63},
    "fulfill-B": {"v1": 34974, "v2": 27558, "ratio": 0.79},
    "fulfill-C": {"v1": 8782, "v2": 9382, "ratio": 1.07},
    "bos": {"v1": 6970, "v2": 5829, "ratio": 0.84},
    "orz": {"v1": 3186, "v2": 1849, "ratio": 0.58},
    "iron": {"v1": 15138, "v2": 15102, "ratio": 1.00},
}

# Guessed delay overlays. Rationale in guess_notes below.
# Keep event/duration models close to offline examples per domain.
GUESSES = {
    "maze-A": {
        "base": "maze",
        "delay": {
            "minDelay": 5,
            "maxDelay": 12,
            "pDelay": 0.0008,
            "eventModel": "bernoulli",
            "durationModel": "gaussian",
        },
        "note": "v2 slightly better; mild delay like offline maze",
    },
    "maze-B": {
        "base": "maze",
        "delay": {
            "minDelay": 8,
            "maxDelay": 20,
            "pDelay": 0.0015,
            "eventModel": "bernoulli",
            "durationModel": "gaussian",
        },
        "note": "v2 still better; slightly longer delays than A",
    },
    "room-A": {
        "base": "room",
        "delay": {
            "minDelay": 10,
            "maxDelay": 30,
            "pDelay": 0.02,
            "eventModel": "poisson",
            "durationModel": "uniform",
        },
        "note": "v1 wins; matches calib p=0.02 flipping room to v1",
    },
    "room-B": {
        "base": "room",
        "delay": {
            "minDelay": 10,
            "maxDelay": 30,
            "pDelay": 0.01,
            "eventModel": "poisson",
            "durationModel": "uniform",
        },
        "note": "v2 wins; offline-like room delay",
    },
    "rand-A": {
        "base": "random",
        "delay": {
            "minDelay": 1,
            "maxDelay": 5,
            "pDelay": 0.008,
            "eventModel": "bernoulli",
            "durationModel": "uniform",
        },
        "note": "v2 strongly better; short delay magnitude",
    },
    "fulfill-A": {
        "base": "warehouse",
        "delay": {
            "minDelay": 20,
            "maxDelay": 100,
            "pDelay": 0.01,
            "eventModel": "poisson",
            "durationModel": "gaussian",
        },
        "note": "v2 collapses (0.63); harsh length + high p",
    },
    "fulfill-B": {
        "base": "warehouse",
        "delay": {
            "minDelay": 10,
            "maxDelay": 80,
            "pDelay": 0.008,
            "eventModel": "poisson",
            "durationModel": "gaussian",
        },
        "note": "v1 better but less extreme than A (0.79)",
    },
    "fulfill-C": {
        "base": "warehouse",
        "delay": {
            "minDelay": 2,
            "maxDelay": 10,
            "pDelay": 0.003,
            "eventModel": "poisson",
            "durationModel": "gaussian",
        },
        "note": "v2 slightly better; near offline warehouse",
    },
    "bos": {
        "base": "bos",
        "delay": {
            "minDelay": 15,
            "maxDelay": 60,
            "pDelay": 0.012,
            "eventModel": "poisson",
            "durationModel": "gaussian",
        },
        "note": "v1 better (0.84); mid-hard city delay",
    },
    "orz": {
        "base": "orz",
        "delay": {
            "minDelay": 20,
            "maxDelay": 100,
            "pDelay": 0.01,
            "eventModel": "bernoulli",
            "durationModel": "gaussian",
        },
        "note": "v2 collapses (0.58); harsh delay on large game map",
    },
    "iron": {
        "base": "iron",
        "delay": {
            "minDelay": 15,
            "maxDelay": 40,
            "pDelay": 0.001,
            "eventModel": "bernoulli",
            "durationModel": "uniform",
        },
        "note": "v1≈v2; keep offline iron delay",
    },
}

MODES = {
    "policy": {"LORR_DELAY_PROMOTE": None, "LORR_DEP_PROMOTE": None},
    "no_delay": {"LORR_DELAY_PROMOTE": "0", "LORR_DEP_PROMOTE": None},
    "no_dep": {"LORR_DELAY_PROMOTE": None, "LORR_DEP_PROMOTE": "0"},
    "neither": {"LORR_DELAY_PROMOTE": "0", "LORR_DEP_PROMOTE": "0"},
}


def write_guessed_instances() -> dict:
    GUESS_DIR.mkdir(parents=True, exist_ok=True)
    meta = {}
    for inst, spec in GUESSES.items():
        base_path = BASE[spec["base"]]
        base = json.load(open(base_path))
        cfg = deepcopy(base)
        cfg["delayConfig"].update(spec["delay"])
        domain = base_path.parent
        for key in ("mapFile", "agentFile", "taskFile"):
            abs_p = (domain / base[key]).resolve()
            cfg[key] = os.path.relpath(abs_p, GUESS_DIR.resolve())
        path = GUESS_DIR / f"{inst}.json"
        with path.open("w") as f:
            json.dump(cfg, f, indent=2)
            f.write("\n")
        meta[inst] = {
            "base": spec["base"],
            "delay": cfg["delayConfig"],
            "note": spec["note"],
            "online": ONLINE[inst],
            "path": str(path.relative_to(ROOT)),
        }
    json.dump(meta, open(OUT / "guess_meta.json", "w"), indent=2)
    return meta


def run_one(inst: str, mode: str):
    run_id = f"{inst}__{mode}"
    run_dir = OUT / "runs" / run_id
    run_dir.mkdir(parents=True, exist_ok=True)
    # Copy problem next to output so we keep a self-contained run record.
    src = GUESS_DIR / f"{inst}.json"
    cfg = json.load(open(src))
    # Re-resolve paths relative to run_dir
    for key in ("mapFile", "agentFile", "taskFile"):
        abs_t = (GUESS_DIR / cfg[key]).resolve()
        cfg[key] = os.path.relpath(abs_t, run_dir.resolve())
    prob = run_dir / "problem.json"
    json.dump(cfg, open(prob, "w"), indent=2)

    out = run_dir / "out.json"
    env = os.environ.copy()
    env.pop("LORR_FORCE_STRATEGY", None)
    env["LORR_ADAPT"] = "1"
    env["LORR_IRON_SHORT_PROMOTE"] = "0"
    # Clear then apply mode overrides (None => leave map policy default)
    env.pop("LORR_DELAY_PROMOTE", None)
    env.pop("LORR_DEP_PROMOTE", None)
    for k, v in MODES[mode].items():
        if v is not None:
            env[k] = v

    cmd = [
        str(BIN),
        "-i",
        str(prob),
        "-o",
        str(out),
        "-s",
        str(SIM),
        "-t",
        "200",
        "-a",
        "20",
        "-n",
        "200",
        "-c",
        "3",
        "-d",
        "3",
    ]
    t0 = time.time()
    with open(run_dir / "run.log", "w") as f:
        f.write(f"mode={mode} env_delay={env.get('LORR_DELAY_PROMOTE','map')} "
                f"env_dep={env.get('LORR_DEP_PROMOTE','map')}\n")
        f.write(f"delay={cfg['delayConfig']}\n")
        p = subprocess.run(cmd, cwd=str(ROOT), env=env, stdout=f, stderr=subprocess.STDOUT)
    fin = err = None
    if out.exists():
        data = json.load(open(out))
        fin = data.get("numTaskFinished")
        err = data.get("numPlannerErrors")
    return {
        "instance": inst,
        "mode": mode,
        "numTaskFinished": fin,
        "numPlannerErrors": err,
        "status": p.returncode,
        "elapsed_sec": round(time.time() - t0, 1),
        "minDelay": cfg["delayConfig"]["minDelay"],
        "maxDelay": cfg["delayConfig"]["maxDelay"],
        "pDelay": cfg["delayConfig"]["pDelay"],
    }


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    meta = write_guessed_instances()
    print("Guessed instances:")
    for inst, m in meta.items():
        d = m["delay"]
        print(
            f"  {inst}: delay={d['minDelay']}-{d['maxDelay']} p={d['pDelay']} "
            f"| online v2/v1={m['online']['ratio']:.2f} | {m['note']}"
        )

    jobs = [(inst, mode) for inst in GUESSES for mode in MODES]
    print(f"\nJobs: {len(jobs)} parallel={JOBS} sim={SIM}")
    rows = []
    with ThreadPoolExecutor(max_workers=JOBS) as pool:
        futs = [pool.submit(run_one, *j) for j in jobs]
        for i, fut in enumerate(as_completed(futs), 1):
            r = fut.result()
            rows.append(r)
            print(
                f"[{i}/{len(futs)}] {r['instance']}__{r['mode']} "
                f"fin={r['numTaskFinished']} {r['elapsed_sec']}s",
                flush=True,
            )

    rows.sort(key=lambda r: (r["instance"], list(MODES).index(r["mode"])))
    json.dump(rows, open(OUT / "results.json", "w"), indent=2)

    # Pivot table
    from collections import defaultdict

    by = defaultdict(dict)
    for r in rows:
        by[r["instance"]][r["mode"]] = r

    lines = []
    hdr = (
        f"{'instance':<12} {'min':>3} {'max':>3} {'p':>6} "
        f"{'policy':>7} {'noDelay':>7} {'noDep':>7} {'neither':>7} "
        f"{'best':>8} {'online_r':>8}"
    )
    lines.append(hdr)
    lines.append("-" * len(hdr))
    for inst in GUESSES:
        d = by[inst]
        vals = {m: (d[m]["numTaskFinished"] if m in d else None) for m in MODES}
        best_m = max(
            (m for m, v in vals.items() if v is not None),
            key=lambda m: vals[m],
            default="?",
        )
        sample = next(iter(d.values()))
        lines.append(
            f"{inst:<12} {sample['minDelay']:>3} {sample['maxDelay']:>3} "
            f"{sample['pDelay']:>6g} "
            f"{vals['policy'] if vals['policy'] is not None else -1:>7} "
            f"{vals['no_delay'] if vals['no_delay'] is not None else -1:>7} "
            f"{vals['no_dep'] if vals['no_dep'] is not None else -1:>7} "
            f"{vals['neither'] if vals['neither'] is not None else -1:>7} "
            f"{best_m:>8} {ONLINE[inst]['ratio']:>8.2f}"
        )

    # Aggregate: for each mode, sum finished across instances
    lines.append("")
    lines.append("Sum over instances:")
    for mode in MODES:
        total = sum(
            (by[inst][mode]["numTaskFinished"] or 0)
            for inst in GUESSES
            if mode in by[inst]
        )
        lines.append(f"  {mode:<10} {total}")

    summary = "\n".join(lines)
    (OUT / "summary.txt").write_text(summary + "\n")
    print("\n=== Ablation summary ===")
    print(summary)
    print(f"\nWrote {OUT}")


if __name__ == "__main__":
    main()
