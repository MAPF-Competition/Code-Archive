#!/usr/bin/env python3
"""Strategy combination sweep: MCP base + (v1 wish-list | v2 formation) × dep-promote.

Always on: MCP, delay promote.
Toggle: LORR_FORCE_STRATEGY=v1|v2, LORR_DEP_PROMOTE=0|1
Off: LORR_ADAPT, LORR_IRON_SHORT_PROMOTE
"""

from __future__ import annotations

import json
import os
import subprocess
import time
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BIN = ROOT / "build" / "lifelong"
OUT = ROOT / "output" / "strategy_combo_sweep"

MAPS = {
    "warehouse": ROOT / "example_problems/warehouse.domain/fulfill-example_2500.json",
    "bos": ROOT / "example_problems/city.domain/bos-example_600.json",
    "iron": ROOT / "example_problems/iron_harvest.domain/iron-example_10000.json",
}

SIM = 3000
JOBS = 8


def make_problem(src: Path, run_dir: Path) -> Path:
    cfg = json.load(open(src))
    base = src.parent
    for key in ("mapFile", "agentFile", "taskFile"):
        abs_t = (base / cfg[key]).resolve()
        cfg[key] = os.path.relpath(abs_t, run_dir.resolve())
    prob = run_dir / "problem.json"
    json.dump(cfg, open(prob, "w"), indent=2)
    return prob


def run_one(map_key: str, strategy: str, dep: int):
    run_id = f"{map_key}__{strategy}__dep{dep}"
    run_dir = OUT / run_id
    run_dir.mkdir(parents=True, exist_ok=True)
    prob = make_problem(MAPS[map_key], run_dir)
    out = run_dir / "out.json"
    log = run_dir / "run.log"

    env = os.environ.copy()
    env["LORR_FORCE_STRATEGY"] = strategy
    env["LORR_DEP_PROMOTE"] = str(dep)
    env["LORR_ADAPT"] = "0"
    env["LORR_IRON_SHORT_PROMOTE"] = "0"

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
    with open(log, "w") as f:
        f.write(f"CMD {' '.join(cmd)}\n")
        f.write(f"FORCE={strategy} DEP={dep}\n\n")
        f.flush()
        p = subprocess.run(
            cmd, cwd=str(ROOT), env=env, stdout=f, stderr=subprocess.STDOUT
        )
    elapsed = time.time() - t0
    finished = None
    errors = None
    if out.exists():
        data = json.load(open(out))
        finished = data.get("numTaskFinished")
        errors = data.get("numPlannerErrors")
    return {
        "run_id": run_id,
        "map": map_key,
        "strategy": strategy,
        "dep": dep,
        "formation": "v2_formation" if strategy == "v2" else "v1_wishlist",
        "numTaskFinished": finished,
        "numPlannerErrors": errors,
        "status": p.returncode,
        "elapsed_sec": round(elapsed, 1),
    }


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    jobs = []
    for mk in MAPS:
        for strat in ("v1", "v2"):
            for dep in (0, 1):
                jobs.append((mk, strat, dep))

    print(f"Jobs: {len(jobs)} parallel={JOBS} sim={SIM}")
    rows = []
    with ThreadPoolExecutor(max_workers=JOBS) as pool:
        futs = [pool.submit(run_one, *j) for j in jobs]
        for i, fut in enumerate(as_completed(futs), 1):
            r = fut.result()
            rows.append(r)
            print(
                f"[{i}/{len(futs)}] {r['run_id']} finished={r['numTaskFinished']} "
                f"err={r['numPlannerErrors']} elapsed={r['elapsed_sec']}s",
                flush=True,
            )

    rows.sort(key=lambda r: (r["map"], r["strategy"], r["dep"]))
    json.dump(rows, open(OUT / "results.json", "w"), indent=2)

    # per-map table
    lines = [
        f"{'map':<10} {'combo':<22} {'finished':>8} {'errors':>6} {'vs_best':>8}",
        "-" * 60,
    ]
    from collections import defaultdict

    by_map = defaultdict(list)
    for r in rows:
        by_map[r["map"]].append(r)

    for mk in sorted(by_map):
        group = by_map[mk]
        best = max(
            (r["numTaskFinished"] or 0 for r in group),
            default=0,
        )
        for r in sorted(group, key=lambda x: -(x["numTaskFinished"] or 0)):
            combo = f"{r['strategy']}+dep{r['dep']}"
            fin = r["numTaskFinished"] if r["numTaskFinished"] is not None else -1
            err = r["numPlannerErrors"] if r["numPlannerErrors"] is not None else -1
            ratio = (fin / best) if best > 0 and fin >= 0 else 0
            mark = " <--best" if fin == best and fin >= 0 else ""
            lines.append(
                f"{mk:<10} {combo:<22} {fin:>8} {err:>6} {ratio:>7.3f}{mark}"
            )
        lines.append("")

    summary = "\n".join(lines)
    (OUT / "summary.txt").write_text(summary + "\n")
    print("\n=== Summary ===")
    print(summary)
    print(f"Wrote {OUT}")


if __name__ == "__main__":
    main()
