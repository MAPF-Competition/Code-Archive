#!/usr/bin/env python3
"""
Auto-optimizer for solution/guidance_graphs/guidance_map_<domain>.txt under the
project's benchmark setup (EPIBT + GREEDY + ENABLE + executor=DEFAULT).

The loop is a block-level hill-climb:

  1. Measure current guidance as baseline (N repeats of the scenario → mean
     `finished tasks`).
  2. Pick a random rectangle on the map and overwrite its free cells with one
     of the known templates (empty / snake_h / snake_v / circ_cw / circ_ccw /
     invert). Respect walls (`@`).
  3. Re-measure with N repeats. Accept if new_mean - best_mean ≥ accept-margin.
     Otherwise revert guidance.txt to the previous best.
  4. Log every trial to results/<csv> and keep best snapshot as
     guidance_map_<domain>.best.txt next to the live file.

The inner measurement is just a subprocess call to scripts/benchmark.py (or to
scripts/run_remote.sh bench for --remote). Benchmark parameters mirror the
prompt: --planners EPIBT × N, --schedulers GREEDY, --guidances ENABLE,
--executors DEFAULT, --steps 2000.

Example:
  python3 scripts/optimize_guidance.py --domain maze --scenario maze-120 \
      --repeats 5 --iterations 40 --seed 7 --remote
"""

from __future__ import annotations

import argparse
import csv
import json
import random
import shutil
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Callable


REPO_ROOT = Path(__file__).resolve().parents[1]


# Map the --domain flag to the map file and the guidance file paths. Scenario
# is provided separately so the user can pick maze-120/160/200/... for the same
# guidance_map_maze.txt.
DOMAINS: dict[str, dict[str, str]] = {
    "maze": {
        "map": "example_problems/maze.domain/maps/maze-32-32-2.map",
        "guidance": "solution/guidance_graphs/guidance_map_maze.txt",
    },
    "room": {
        "map": "example_problems/room.domain/maps/room-64-64-16.map",
        "guidance": "solution/guidance_graphs/guidance_map_room.txt",
    },
    "random64": {
        "map": "example_problems/random64.domain/maps/random-64-64-10.map",
        "guidance": "solution/guidance_graphs/guidance_map_random64.txt",
    },
}


TEMPLATES = ("empty", "snake_h", "snake_v", "circ_cw", "circ_ccw", "invert")


# --------------------------------------------------------------------------- #
# Map / guidance IO
# --------------------------------------------------------------------------- #


def load_map(path: Path) -> list[list[str]]:
    lines = path.read_text().splitlines()
    # Header "type ...", "height H", "width W", "map", then H rows.
    h = w = None
    body_start = 0
    for i, line in enumerate(lines):
        if line.startswith("height"):
            h = int(line.split()[1])
        elif line.startswith("width"):
            w = int(line.split()[1])
        elif line == "map":
            body_start = i + 1
            break
    assert h is not None and w is not None, f"bad map header in {path}"
    grid = [list(lines[body_start + r]) for r in range(h)]
    assert all(len(row) == w for row in grid), f"ragged map rows in {path}"
    return grid


def load_guidance(path: Path) -> tuple[int, int, list[list[str]]]:
    lines = path.read_text().splitlines()
    rows, cols = map(int, lines[0].split())
    grid = [list(lines[1 + r]) for r in range(rows)]
    assert all(len(row) == cols for row in grid), f"ragged guidance rows in {path}"
    return rows, cols, grid


def save_guidance(path: Path, grid: list[list[str]]) -> None:
    rows = len(grid)
    cols = len(grid[0])
    with path.open("w", encoding="utf-8") as f:
        f.write(f"{rows} {cols}\n")
        for row in grid:
            f.write("".join(row) + "\n")


def clone_grid(grid: list[list[str]]) -> list[list[str]]:
    return [row[:] for row in grid]


# --------------------------------------------------------------------------- #
# Templates. Each takes (r, c, map_char) → new guidance char, respecting walls.
# --------------------------------------------------------------------------- #


def apply_template(
    template: str,
    grid: list[list[str]],
    r0: int,
    c0: int,
    r1: int,
    c1: int,
    map_grid: list[list[str]],
) -> None:
    """Overwrite grid[r0:r1+1][c0:c1+1] according to template, keeping walls."""
    for r in range(r0, r1 + 1):
        for c in range(c0, c1 + 1):
            if map_grid[r][c] == "@":
                grid[r][c] = "@"
                continue
            if template == "empty":
                grid[r][c] = "."
            elif template == "snake_h":
                grid[r][c] = ">" if r % 2 == 0 else "<"
            elif template == "snake_v":
                grid[r][c] = "v" if c % 2 == 0 else "^"
            elif template == "circ_cw":
                # 2x2 circulation clockwise: (even,even)=> (even,odd)=v
                # (odd,odd)=< (odd,even)=^
                if r % 2 == 0:
                    grid[r][c] = ">" if c % 2 == 0 else "v"
                else:
                    grid[r][c] = "^" if c % 2 == 0 else "<"
            elif template == "circ_ccw":
                # Opposite direction 2x2.
                if r % 2 == 0:
                    grid[r][c] = "v" if c % 2 == 0 else "<"
                else:
                    grid[r][c] = ">" if c % 2 == 0 else "^"
            elif template == "invert":
                cur = grid[r][c]
                grid[r][c] = {"<": ">", ">": "<", "^": "v", "v": "^"}.get(cur, cur)
            else:
                raise ValueError(f"unknown template {template}")


# --------------------------------------------------------------------------- #
# Mutation
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class Mutation:
    template: str
    r0: int
    c0: int
    r1: int
    c1: int

    def shape(self) -> str:
        return f"[{self.r0}:{self.r1}, {self.c0}:{self.c1}]"


def propose_mutation(
    map_grid: list[list[str]],
    rng: random.Random,
    min_block: int,
    max_block: int,
) -> Mutation:
    rows = len(map_grid)
    cols = len(map_grid[0])
    h = rng.randint(min_block, max_block)
    w = rng.randint(min_block, max_block)
    h = min(h, rows)
    w = min(w, cols)
    r0 = rng.randint(0, rows - h)
    c0 = rng.randint(0, cols - w)
    template = rng.choice(TEMPLATES)
    return Mutation(template, r0, c0, r0 + h - 1, c0 + w - 1)


# --------------------------------------------------------------------------- #
# Benchmark invocation
# --------------------------------------------------------------------------- #


def benchmark_cmd(
    scenario: str,
    repeats: int,
    csv_rel: str,
    parallel: int,
    steps: int,
) -> list[str]:
    planners = ["EPIBT"] * repeats
    return [
        "python3",
        "scripts/benchmark.py",
        "--scenarios",
        scenario,
        "--planners",
        *planners,
        "--schedulers",
        "GREEDY",
        "--guidances",
        "ENABLE",
        "--executors",
        "DEFAULT",
        "--steps",
        str(steps),
        "--parallel",
        str(parallel),
        "--csv",
        csv_rel,
    ]


def remote_cmd(bench_args: list[str]) -> list[str]:
    # run_remote.sh bench <bench args without the `python3 scripts/benchmark.py` prefix>
    tail = bench_args[2:]
    return ["./scripts/run_remote.sh", "bench", *tail]


def run_measurement(
    scenario: str,
    repeats: int,
    parallel: int,
    steps: int,
    csv_rel: str,
    remote: bool,
) -> tuple[float, float, float, list[int]]:
    """Returns (mean, min, max, per-run finished-task values)."""
    bench = benchmark_cmd(scenario, repeats, csv_rel, parallel, steps)
    cmd = remote_cmd(bench) if remote else bench
    proc = subprocess.run(cmd, cwd=REPO_ROOT, capture_output=True, text=True)
    if proc.returncode != 0:
        sys.stderr.write(proc.stderr[-2000:])
        raise RuntimeError(f"benchmark failed (rc={proc.returncode})")
    csv_path = REPO_ROOT / csv_rel
    finished: list[int] = []
    with csv_path.open() as f:
        for row in csv.DictReader(f):
            try:
                finished.append(int(row["finished tasks"]))
            except (KeyError, ValueError):
                pass
    if not finished:
        raise RuntimeError(f"no finished-tasks rows in {csv_rel}")
    return (sum(finished) / len(finished), float(min(finished)), float(max(finished)), finished)


# --------------------------------------------------------------------------- #
# Main loop
# --------------------------------------------------------------------------- #


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--domain", required=True, choices=sorted(DOMAINS), help="Which guidance_map_<domain>.txt to optimize.")
    ap.add_argument("--scenario", required=True, help="Scenario name passed to benchmark.py (e.g. maze-120, random64-500).")
    ap.add_argument("--iterations", type=int, default=30, help="Hill-climb iterations.")
    ap.add_argument("--repeats", type=int, default=5, help="Benchmark repeats per measurement.")
    ap.add_argument("--parallel", type=int, default=None, help="Passed to benchmark.py --parallel (default: repeats).")
    ap.add_argument("--steps", type=int, default=2000)
    ap.add_argument("--min-block", type=int, default=4, help="Minimum mutation rectangle side.")
    ap.add_argument("--max-block", type=int, default=16, help="Maximum mutation rectangle side.")
    ap.add_argument("--accept-margin", type=float, default=0.0, help="Require new_mean - best_mean ≥ this to accept (in finished tasks).")
    ap.add_argument("--seed", type=int, default=None)
    ap.add_argument("--remote", action="store_true", help="Route each benchmark run via scripts/run_remote.sh.")
    ap.add_argument("--log-csv", default="optimize_runs/optimize_guidance_log.csv", help="Trial log CSV (overwritten). Keep out of results/ — benchmark.py wipes that dir.")
    ap.add_argument("--max-minutes", type=float, default=None, help="Stop early after this many minutes of wall time.")
    args = ap.parse_args()

    parallel = args.parallel if args.parallel is not None else args.repeats
    rng = random.Random(args.seed)
    domain_cfg = DOMAINS[args.domain]
    map_path = REPO_ROOT / domain_cfg["map"]
    guidance_path = REPO_ROOT / domain_cfg["guidance"]
    best_snapshot = guidance_path.with_suffix(".best.txt")
    prev_snapshot = guidance_path.with_suffix(".prev.txt")

    map_grid = load_map(map_path)
    rows, cols, guidance_grid = load_guidance(guidance_path)
    assert len(map_grid) == rows and len(map_grid[0]) == cols, (
        f"guidance dims {rows}x{cols} mismatch map dims "
        f"{len(map_grid)}x{len(map_grid[0])}"
    )

    log_path = REPO_ROOT / args.log_csv
    log_path.parent.mkdir(parents=True, exist_ok=True)
    log_fp = log_path.open("w", newline="", encoding="utf-8")
    log_writer = csv.writer(log_fp)
    log_writer.writerow(
        [
            "iter",
            "action",
            "template",
            "r0",
            "c0",
            "r1",
            "c1",
            "mean",
            "min",
            "max",
            "best_mean",
            "accepted",
            "elapsed_s",
            "raw",
        ]
    )

    # Baseline measurement on the live file.
    print(f"[optimize] domain={args.domain} scenario={args.scenario} repeats={args.repeats}")
    print(f"[optimize] measuring baseline (live guidance file)...")
    t_start = time.monotonic()
    base_mean, base_min, base_max, base_raw = run_measurement(
        args.scenario, args.repeats, parallel, args.steps, "results/optimize_baseline.csv", args.remote
    )
    elapsed = time.monotonic() - t_start
    print(f"[optimize] baseline: mean={base_mean:.2f} min={base_min:.0f} max={base_max:.0f} raw={base_raw} ({elapsed:.1f}s)")
    log_writer.writerow([0, "baseline", "-", -1, -1, -1, -1, f"{base_mean:.3f}", f"{base_min:.0f}", f"{base_max:.0f}", f"{base_mean:.3f}", "true", f"{elapsed:.1f}", json.dumps(base_raw)])
    log_fp.flush()

    best_mean = base_mean
    best_raw = base_raw
    shutil.copy(guidance_path, best_snapshot)
    shutil.copy(guidance_path, prev_snapshot)

    t0 = time.monotonic()
    for it in range(1, args.iterations + 1):
        if args.max_minutes is not None and (time.monotonic() - t0) / 60.0 >= args.max_minutes:
            print(f"[optimize] stopping: reached --max-minutes={args.max_minutes}")
            break

        # Propose.
        mutation = propose_mutation(map_grid, rng, args.min_block, args.max_block)

        # Load current guidance grid (always from best snapshot to keep state consistent).
        _, _, working_grid = load_guidance(best_snapshot)
        apply_template(mutation.template, working_grid, mutation.r0, mutation.c0, mutation.r1, mutation.c1, map_grid)
        save_guidance(guidance_path, working_grid)

        t_it = time.monotonic()
        try:
            m_mean, m_min, m_max, m_raw = run_measurement(
                args.scenario, args.repeats, parallel, args.steps,
                f"results/optimize_iter_{it:03d}.csv", args.remote,
            )
        except Exception as e:
            print(f"[optimize] iter={it} ERROR: {e}")
            shutil.copy(best_snapshot, guidance_path)
            log_writer.writerow([it, "error", mutation.template, mutation.r0, mutation.c0, mutation.r1, mutation.c1, "", "", "", f"{best_mean:.3f}", "false", f"{time.monotonic()-t_it:.1f}", str(e)])
            log_fp.flush()
            continue
        elapsed_it = time.monotonic() - t_it

        delta = m_mean - best_mean
        accepted = delta >= args.accept_margin
        if accepted:
            best_mean = m_mean
            best_raw = m_raw
            shutil.copy(guidance_path, best_snapshot)
            status = "ACCEPT"
        else:
            shutil.copy(best_snapshot, guidance_path)
            status = "reject"
        print(
            f"[optimize] iter={it:3d} {status:>6} tpl={mutation.template:<9} {mutation.shape():<16} "
            f"mean={m_mean:7.2f} min={m_min:3.0f} max={m_max:3.0f} "
            f"best={best_mean:7.2f} Δ={delta:+6.2f} ({elapsed_it:.1f}s)"
        )
        log_writer.writerow(
            [
                it,
                "accept" if accepted else "reject",
                mutation.template,
                mutation.r0,
                mutation.c0,
                mutation.r1,
                mutation.c1,
                f"{m_mean:.3f}",
                f"{m_min:.0f}",
                f"{m_max:.0f}",
                f"{best_mean:.3f}",
                "true" if accepted else "false",
                f"{elapsed_it:.1f}",
                json.dumps(m_raw),
            ]
        )
        log_fp.flush()

    log_fp.close()
    total = time.monotonic() - t_start
    print(f"[optimize] done in {total:.1f}s. best_mean={best_mean:.2f} raw={best_raw}")
    print(f"[optimize] best guidance snapshot: {best_snapshot.relative_to(REPO_ROOT)}")
    print(f"[optimize] live file (= best): {guidance_path.relative_to(REPO_ROOT)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
