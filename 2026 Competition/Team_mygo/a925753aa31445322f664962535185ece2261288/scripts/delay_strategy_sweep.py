#!/usr/bin/env python3
"""Sweep delay parameters × executor strategy (v1/v2) on example maps.

Usage examples:
  python3 scripts/delay_strategy_sweep.py --preset focused
  python3 scripts/delay_strategy_sweep.py --preset warehouse_grid --jobs 8
  python3 scripts/delay_strategy_sweep.py --maps warehouse,orz --jobs 4 --sim 3000
"""

from __future__ import annotations

import argparse
import csv
import json
import os
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor, as_completed
from copy import deepcopy
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Optional, Tuple


ROOT = Path(__file__).resolve().parents[1]
BIN = ROOT / "build" / "lifelong"

MAPS: Dict[str, Path] = {
    "maze": ROOT / "example_problems/maze.domain/maze-example_40.json",
    "room": ROOT / "example_problems/room.domain/room-example_150.json",
    "random": ROOT / "example_problems/random.domain/random-example_400.json",
    "warehouse": ROOT / "example_problems/warehouse.domain/fulfill-example_2500.json",
    "bos": ROOT / "example_problems/city.domain/bos-example_600.json",
    "orz": ROOT / "example_problems/game.domain/orz-example_1800.json",
    "iron": ROOT / "example_problems/iron_harvest.domain/iron-example_10000.json",
}


@dataclass(frozen=True)
class DelayOverride:
    name: str
    min_delay: Optional[int] = None
    max_delay: Optional[int] = None
    p_delay: Optional[float] = None


def load_base(map_key: str) -> dict:
    with MAPS[map_key].open() as f:
        return json.load(f)


def delay_tiers_for(map_key: str, base: dict) -> List[DelayOverride]:
    d = base["delayConfig"]
    bmin, bmax, bp = int(d["minDelay"]), int(d["maxDelay"]), float(d["pDelay"])
    return [
        DelayOverride("baseline", bmin, bmax, bp),
        DelayOverride("mid", max(1, bmin), min(200, max(40, bmax * 4)), 0.01),
        DelayOverride("harsh", 20, 100, 0.02),
        DelayOverride("extreme", 50, 200, 0.02),
    ]


def graduated_tiers(map_key: str, base: dict) -> List[DelayOverride]:
    """Non-saturating delay ladder aimed at online-like regimes."""
    d = base["delayConfig"]
    bmin, bmax, bp = int(d["minDelay"]), int(d["maxDelay"]), float(d["pDelay"])
    common = [
        DelayOverride("baseline", bmin, bmax, bp),
        DelayOverride("p_x3", bmin, bmax, min(0.02, bp * 3)),
        DelayOverride("p_hi", bmin, bmax, 0.01),
        DelayOverride("len_x2", bmin, min(200, bmax * 2), bp),
        DelayOverride("len_x2_p_hi", bmin, min(200, bmax * 2), 0.01),
        DelayOverride("len_x5", bmin, min(200, max(bmax * 5, 40)), bp),
        DelayOverride("len_x5_p_hi", bmin, min(200, max(bmax * 5, 40)), 0.01),
        DelayOverride("online_mid", max(1, bmin), min(200, 80), 0.005),
        DelayOverride("online_hard", 10, 100, 0.01),
    ]
    # De-duplicate identical (min,max,p) while keeping first name.
    seen = set()
    out: List[DelayOverride] = []
    for ov in common:
        key = (ov.min_delay, ov.max_delay, round(float(ov.p_delay), 6))
        if key in seen:
            continue
        seen.add(key)
        out.append(ov)
    return out


def warehouse_grid() -> List[DelayOverride]:
    out: List[DelayOverride] = []
    for max_d in (8, 20, 40, 80, 120):
        for p in (0.003, 0.006, 0.01, 0.015):
            min_d = 2 if max_d <= 8 else max(1, max_d // 5)
            out.append(DelayOverride(f"max{max_d}_p{p:g}", min_d, max_d, p))
    return out


def apply_delay(cfg: dict, ov: DelayOverride) -> dict:
    out = deepcopy(cfg)
    dc = out["delayConfig"]
    if ov.min_delay is not None:
        dc["minDelay"] = int(ov.min_delay)
    if ov.max_delay is not None:
        dc["maxDelay"] = int(ov.max_delay)
    if ov.p_delay is not None:
        dc["pDelay"] = float(ov.p_delay)
    return out


def rewrite_paths_for_run_dir(
    cfg: dict, source_json: Path, run_dir: Path
) -> dict:
    """lifelong resolves map/agent/task paths relative to the input JSON dir."""
    out = deepcopy(cfg)
    base = source_json.parent
    for key in ("mapFile", "agentFile", "taskFile"):
        abs_target = (base / out[key]).resolve()
        out[key] = os.path.relpath(abs_target, run_dir.resolve())
    return out


def build_jobs(
    map_keys: List[str],
    strategies: List[str],
    preset: str,
) -> List[Tuple[str, str, DelayOverride, dict, Path]]:
    jobs = []
    for mk in map_keys:
        source = MAPS[mk]
        base = load_base(mk)
        if preset == "warehouse_grid" and mk == "warehouse":
            tiers = warehouse_grid()
        elif preset == "baseline_only":
            d = base["delayConfig"]
            tiers = [
                DelayOverride(
                    "baseline",
                    int(d["minDelay"]),
                    int(d["maxDelay"]),
                    float(d["pDelay"]),
                )
            ]
        elif preset == "graduated":
            tiers = graduated_tiers(mk, base)
        else:
            tiers = delay_tiers_for(mk, base)

        for ov in tiers:
            cfg = apply_delay(base, ov)
            for strat in strategies:
                jobs.append((mk, strat, ov, cfg, source))
    return jobs


def run_one(
    out_root: Path,
    map_key: str,
    strategy: str,
    ov: DelayOverride,
    cfg: dict,
    source_json: Path,
    sim: int,
    plan_comm: int,
    action_ms: int,
    init_plan: int,
    preprocess: int,
) -> dict:
    run_id = f"{map_key}__{strategy}__{ov.name}"
    run_dir = out_root / run_id
    run_dir.mkdir(parents=True, exist_ok=True)
    problem_path = run_dir / "problem.json"
    output_path = run_dir / "out.json"
    log_path = run_dir / "run.log"
    trend_path = run_dir / "trend.txt"

    cfg_for_run = rewrite_paths_for_run_dir(cfg, source_json, run_dir)
    with problem_path.open("w") as f:
        json.dump(cfg_for_run, f, indent=2)
        f.write("\n")

    cmd = [
        str(BIN),
        "--inputFile",
        str(problem_path),
        "-o",
        str(output_path),
        "-s",
        str(sim),
        "-t",
        str(plan_comm),
        "-a",
        str(action_ms),
        "-n",
        str(init_plan),
        "-p",
        str(preprocess),
        "-c",
        "3",
        "-d",
        "3",
        "--taskTrendFile",
        str(trend_path),
    ]

    env = os.environ.copy()
    env["LORR_FORCE_STRATEGY"] = strategy

    t0 = time.time()
    with log_path.open("w") as log:
        log.write(f"CMD {' '.join(cmd)}\n")
        log.write(f"LORR_FORCE_STRATEGY={strategy}\n")
        log.write(f"delay={cfg['delayConfig']}\n\n")
        log.flush()
        proc = subprocess.run(
            cmd,
            cwd=str(ROOT),
            env=env,
            stdout=log,
            stderr=subprocess.STDOUT,
        )
    elapsed = time.time() - t0

    finished = None
    errors = None
    if output_path.exists():
        try:
            with output_path.open() as f:
                data = json.load(f)
            finished = data.get("numTaskFinished")
            errors = data.get("numPlannerErrors")
        except Exception as exc:  # noqa: BLE001
            log_path.write_text(log_path.read_text() + f"\nJSON parse error: {exc}\n")

    row = {
        "run_id": run_id,
        "map": map_key,
        "strategy": strategy,
        "delay_tier": ov.name,
        "minDelay": cfg["delayConfig"]["minDelay"],
        "maxDelay": cfg["delayConfig"]["maxDelay"],
        "pDelay": cfg["delayConfig"]["pDelay"],
        "eventModel": cfg["delayConfig"]["eventModel"],
        "durationModel": cfg["delayConfig"]["durationModel"],
        "teamSize": cfg["teamSize"],
        "sim": sim,
        "planComm": plan_comm,
        "actionMs": action_ms,
        "numTaskFinished": finished,
        "numPlannerErrors": errors,
        "status": proc.returncode,
        "elapsed_sec": round(elapsed, 1),
        "output": str(output_path.relative_to(ROOT)),
    }
    with (run_dir / "result.json").open("w") as f:
        json.dump(row, f, indent=2)
        f.write("\n")
    return row


def summarize(rows: List[dict]) -> str:
    lines = []
    lines.append(
        f"{'map':<10} {'tier':<16} {'min':>4} {'max':>4} {'p':>7} "
        f"{'v1':>6} {'v2':>6} {'v2/v1':>7} {'winner':>6}"
    )
    lines.append("-" * 80)

    keys = sorted({(r["map"], r["delay_tier"]) for r in rows})
    for map_key, tier in keys:
        pair = {
            r["strategy"]: r
            for r in rows
            if r["map"] == map_key and r["delay_tier"] == tier
        }
        if "v1" not in pair or "v2" not in pair:
            continue
        a, b = pair["v1"], pair["v2"]
        v1 = a["numTaskFinished"]
        v2 = b["numTaskFinished"]
        if v1 is None or v2 is None or v1 == 0:
            ratio = "n/a"
            winner = "?"
        else:
            ratio = f"{v2 / v1:.3f}"
            if v2 > v1 * 1.02:
                winner = "v2"
            elif v1 > v2 * 1.02:
                winner = "v1"
            else:
                winner = "tie"
        lines.append(
            f"{map_key:<10} {tier:<16} {a['minDelay']:>4} {a['maxDelay']:>4} "
            f"{a['pDelay']:>7g} {v1 if v1 is not None else -1:>6} "
            f"{v2 if v2 is not None else -1:>6} {ratio:>7} {winner:>6}"
        )
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--preset",
        choices=("focused", "warehouse_grid", "baseline_only", "graduated"),
        default="focused",
        help="focused: coarse 4-tier ladder; "
        "graduated: finer non-saturating delay ladder; "
        "warehouse_grid: dense maxDelay×pDelay on warehouse; "
        "baseline_only: example JSON delays only",
    )
    parser.add_argument(
        "--maps",
        default="",
        help="Comma list from: " + ",".join(MAPS.keys()),
    )
    parser.add_argument("--strategies", default="v1,v2")
    parser.add_argument("--jobs", type=int, default=8)
    parser.add_argument("--sim", type=int, default=3000)
    parser.add_argument(
        "--plan-comm",
        type=int,
        default=200,
        help="Planner min communication time (ms). Default 200 keeps "
        "window ratio with --action-ms 20 (same as 1000/100).",
    )
    parser.add_argument("--action-ms", type=int, default=20)
    parser.add_argument("--init-plan", type=int, default=200)
    parser.add_argument("--preprocess", type=int, default=30000)
    parser.add_argument(
        "--out",
        default="",
        help="Output root under output/. Default: delay_strategy_sweep_<timestamp>",
    )
    args = parser.parse_args()

    if not BIN.exists():
        print(f"Missing binary: {BIN}. Run ./compile.sh first.", file=sys.stderr)
        return 1

    if args.maps:
        map_keys = [m.strip() for m in args.maps.split(",") if m.strip()]
    elif args.preset == "warehouse_grid":
        map_keys = ["warehouse"]
    elif args.preset == "baseline_only":
        map_keys = ["maze", "room", "random", "warehouse", "bos", "orz"]
    elif args.preset == "graduated":
        map_keys = ["warehouse", "orz", "bos", "room"]
    else:
        # Maps that flipped or are most informative online vs offline.
        map_keys = ["warehouse", "orz", "bos", "room"]

    for mk in map_keys:
        if mk not in MAPS:
            print(f"Unknown map key: {mk}", file=sys.stderr)
            return 1

    strategies = [s.strip() for s in args.strategies.split(",") if s.strip()]
    for s in strategies:
        if s not in ("v1", "v2"):
            print(f"Unknown strategy: {s}", file=sys.stderr)
            return 1

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    out_name = args.out or f"delay_strategy_sweep_{stamp}"
    out_root = ROOT / "output" / out_name
    out_root.mkdir(parents=True, exist_ok=True)

    job_specs = build_jobs(map_keys, strategies, args.preset)
    meta = {
        "created": stamp,
        "preset": args.preset,
        "maps": map_keys,
        "strategies": strategies,
        "sim": args.sim,
        "planComm": args.plan_comm,
        "actionMs": args.action_ms,
        "initPlan": args.init_plan,
        "jobs": len(job_specs),
        "note": (
            "Accelerated wall-clock budgets keep planComm/actionMs ratio "
            "(default 200/20 == 1000/100) so executor window ticks match "
            "offline defaults; absolute planner CPU budget is reduced."
        ),
    }
    with (out_root / "meta.json").open("w") as f:
        json.dump(meta, f, indent=2)
        f.write("\n")

    print(f"Output: {out_root}")
    print(f"Jobs: {len(job_specs)}  parallel: {args.jobs}")
    print(json.dumps(meta, indent=2))
    sys.stdout.flush()

    rows: List[dict] = []
    with ThreadPoolExecutor(max_workers=max(1, args.jobs)) as pool:
        futs = [
            pool.submit(
                run_one,
                out_root,
                mk,
                strat,
                ov,
                cfg,
                src,
                args.sim,
                args.plan_comm,
                args.action_ms,
                args.init_plan,
                args.preprocess,
            )
            for mk, strat, ov, cfg, src in job_specs
        ]
        done = 0
        for fut in as_completed(futs):
            row = fut.result()
            rows.append(row)
            done += 1
            print(
                f"[{done}/{len(futs)}] {row['run_id']} "
                f"finished={row['numTaskFinished']} "
                f"status={row['status']} elapsed={row['elapsed_sec']}s"
            )
            sys.stdout.flush()

    rows.sort(key=lambda r: (r["map"], r["delay_tier"], r["strategy"]))
    csv_path = out_root / "results.csv"
    with csv_path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()) if rows else [])
        if rows:
            writer.writeheader()
            writer.writerows(rows)

    summary = summarize(rows)
    (out_root / "summary.txt").write_text(summary + "\n")
    print("\n=== Summary (v2/v1) ===")
    print(summary)
    print(f"\nWrote {csv_path}")
    return 0 if all(r["status"] == 0 for r in rows) else 2


if __name__ == "__main__":
    raise SystemExit(main())
