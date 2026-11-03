"""
expert_collector.py — PRD Section 6.2: expert data generation.

Extracts (pair_features, expert_assignment) tuples from C++ default scheduler
output JSONs.  The C++ default (PIBT + guided task scheduler) acts as the oracle.

Pipeline:
  1. Run ./build/lifelong with C++ default scheduler (LORR_SCHED=gopt_guided or unset).
  2. Parse the output JSON:
       - actualSchedule[agent] -> list of (timestep, task_id) assignment events
       - actualPaths[agent]    -> per-tick (location, action) sequence
       - tasks                 -> release times and errand locations
  3. At each assignment timestep t, reconstruct the environment snapshot:
       - free agents = agents whose task was -1 just before t
       - open tasks  = tasks revealed before t that have not yet been assigned
       - agent locations = decoded from actualPaths at tick t
  4. Build PAIR_FEAT feature vectors for all (free_agent, task) pairs.
  5. Label: the expert chose (agent_i, task_j) — mark that pair as target (y=0),
     all other pairs for agent_i get y=1 (not preferred).
  6. Save to a .npz file for DAgger training.

Usage (CLI):
  python -m lrr_sched.expert_collector \
      --output   data/startkit_random.json \
      --input    example_problems/random.domain/random-example_400.json \
      --map      example_problems/random.domain/maps/random-64-64-10.map \
      --out      data/expert_random.npz

Usage (API):
  from lrr_sched.expert_collector import collect_expert_data
  X, y = collect_expert_data(output_json, input_json, map_file)
  np.savez(out_path, X=X, y=y)
"""
from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path

import numpy as np

from lrr_sched.congestion import ZONES, zone_of, occupancy_grid
from lrr_sched.distances  import DistanceOracle
from lrr_sched.policy_net import PAIR_FEAT

# ─── path parser (same logic as make_labels.py) ────────────────────────────────
SEG_RE = re.compile(r"\((\d+),(\d+),(\d+),(\d+),(\d+)\):\(([^)]*)\)")


def _load_map(path: str):
    rows = cols = 0
    grid_lines = []
    started = False
    for line in open(path):
        line = line.rstrip("\n")
        if line.startswith("height"):  rows = int(line.split()[1])
        elif line.startswith("width"): cols = int(line.split()[1])
        elif line.startswith("map"):   started = True
        elif started:                  grid_lines.append(line)
    flat = []
    for r in range(rows):
        row = grid_lines[r] if r < len(grid_lines) else ""
        for c in range(cols):
            ch = row[c] if c < len(row) else "@"
            flat.append(0 if ch in ".ES" else 1)
    return flat, rows, cols


def _replay_path(path_str: str, cols: int) -> list[tuple[int, int]]:
    """Returns per-tick list of (location, action_id) where action_id: F=0,R=1,C=2,W=3."""
    ACTION_MAP = {"F": 0, "R": 1, "C": 2, "W": 3}
    per_tick: list[tuple[int, int]] = []
    for m in SEG_RE.finditer(path_str):
        t0, r, c, ori, _ = (int(x) for x in m.groups()[:5])
        ops = m.group(6)
        loc = r * cols + c
        while len(per_tick) < t0:
            per_tick.append((loc, 3))   # fill gaps as Wait
        for tok in ops.split(","):
            tok = tok.strip()
            if not tok:
                continue
            a, dur_s = tok.split()
            dur = int(dur_s)
            act = ACTION_MAP.get(a, 3)
            for _ in range(dur):
                per_tick.append((loc, act))
            if a == "F":
                if ori == 0:   loc += 1
                elif ori == 1: loc += cols
                elif ori == 2: loc -= 1
                elif ori == 3: loc -= cols
            elif a == "R": ori = (ori + 1) % 4
            elif a == "C": ori = (ori + 3) % 4
    return per_tick


def _parse_schedule(sched_str: str) -> list[tuple[int, int]]:
    """
    Parse actualSchedule[agent] string to list of (timestep, task_id).
    Format: "seed:t1,task1:t2,task2:..." — first segment is the random seed.
    """
    events = []
    parts = sched_str.split(",")
    if not parts:
        return events
    # first part may contain "seed:first_task"
    # subsequent parts: "timestep:task_id"
    for part in parts:
        part = part.strip()
        if ":" not in part:
            continue
        segs = part.split(":")
        if len(segs) < 2:
            continue
        try:
            t    = int(segs[-2])
            task = int(segs[-1])
            if task >= 0:          # -1 means no task
                events.append((t, task))
        except ValueError:
            continue
    return events


# ─── environment snapshot helper ──────────────────────────────────────────────

class _EnvSnapshot:
    """Minimal env-like object for DistanceOracle and StateEncoder."""
    def __init__(self, map_flat, rows, cols):
        self.map  = map_flat
        self.rows = rows
        self.cols = cols


class _FakeState:
    def __init__(self, loc): self.location = loc


class _FakeTask:
    def __init__(self, locations): self.locations = locations


# ─── main collection logic ────────────────────────────────────────────────────

def collect_expert_data(
    output_json: str,
    input_json:  str,
    map_file:    str,
    stride:      int = 1,
    max_events:  int = 50_000,
    neg_ratio:   int = 9,
) -> tuple[np.ndarray, np.ndarray]:
    """
    neg_ratio: number of negative (non-expert) samples per positive (expert) sample.
    Default 9 gives a 10% positive class, which is tractable for the MLP.
    """
    """
    Returns:
      X : (N, PAIR_FEAT) float32 — pair feature vectors
      y : (N,)           float32 — 0 = expert chose this pair, 1 = not chosen
    """
    d      = json.load(open(output_json))
    inp    = json.load(open(input_json))
    flat, rows, cols = _load_map(map_file)
    n_agents = d["teamSize"]
    horizon  = d.get("makespan", 5000)

    env_snap = _EnvSnapshot(flat, rows, cols)
    oracle   = DistanceOracle(env_snap)
    denom    = max(1, rows + cols)
    Z        = ZONES

    # ── decode agent paths ─────────────────────────────────────────────────────
    print(f"  Decoding {n_agents} agent paths...", flush=True)
    agent_paths: list[list[tuple[int, int]]] = []
    for i in range(n_agents):
        ap = d["actualPaths"][i] if i < len(d["actualPaths"]) else ""
        agent_paths.append(_replay_path(ap, cols))

    # ── decode per-agent assignment timeline ──────────────────────────────────
    # agent_assignments[i] = sorted list of (timestep, task_id)
    agent_assignments: list[list[tuple[int, int]]] = []
    for i in range(n_agents):
        ag_sched = d["actualSchedule"][i] if i < len(d["actualSchedule"]) else ""
        agent_assignments.append(_parse_schedule(ag_sched))

    # ── decode tasks ──────────────────────────────────────────────────────────
    tasks_raw = d["tasks"]  # each: [id, release_time, [locations...]]
    task_release: dict[int, int]        = {}
    task_locs:    dict[int, list[int]]  = {}
    for entry in tasks_raw:
        tid, rel, locs = entry[0], entry[1], entry[2]
        task_release[tid] = rel
        # output JSON encodes errand locations as flattened (row, col) PAIRS, not
        # linear cell indices — convert to cells (row*cols + col).
        task_locs[tid]    = [locs[i] * cols + locs[i + 1] for i in range(0, len(locs) - 1, 2)]

    # ── build tracking: which task is assigned to which agent at each tick ────
    # assignment_at[t] = list of (agent_id, task_id) that were newly assigned at t
    from collections import defaultdict
    new_assignments: dict[int, list[tuple[int, int]]] = defaultdict(list)
    for aid, timeline in enumerate(agent_assignments):
        for t, tid in timeline:
            new_assignments[t].append((aid, tid))

    # tasks assigned so far: task_id -> (first_assigned_t, agent_id)
    task_first_assigned: dict[int, int] = {}

    # ── collect (X, y) samples ────────────────────────────────────────────────
    X_rows: list[np.ndarray] = []
    y_rows: list[float]      = []
    n_collected = 0

    sorted_times = sorted(new_assignments.keys())
    print(f"  Processing {len(sorted_times)} assignment timesteps...", flush=True)

    for t in sorted_times:
        if n_collected >= max_events:
            break
        pairs_at_t = new_assignments[t]   # [(agent_id, task_id), ...]
        if not pairs_at_t:
            continue

        # agent locations at tick t
        agent_locs = []
        for i in range(n_agents):
            path = agent_paths[i]
            loc  = path[min(t, len(path)-1)][0] if path else 0
            agent_locs.append(loc)

        # which agents became free at t (got new assignment after being free)
        free_agents_at_t  = [aid for aid, _ in pairs_at_t]
        chosen_tasks_at_t = {aid: tid for aid, tid in pairs_at_t}

        # open tasks at t = revealed before t, not yet first-assigned
        open_tasks_at_t = [
            tid for tid, rel in task_release.items()
            if rel <= t and tid not in task_first_assigned
        ]
        if not open_tasks_at_t:
            # record assignments
            for aid, tid in pairs_at_t:
                task_first_assigned[tid] = t
            continue

        # all-agent zone occupancy at t
        occ_grid   = occupancy_grid(agent_locs, cols, rows, Z)
        zone_task_cnt = np.zeros(Z * Z, dtype=np.float32)
        for tid in open_tasks_at_t:
            locs = task_locs.get(tid, [0])
            z = zone_of(locs[0], cols, rows, Z)
            zone_task_cnt[z] += 1.0
        ztask_norm = zone_task_cnt / max(1.0, zone_task_cnt.max())

        task_idx_map = {tid: ki for ki, tid in enumerate(open_tasks_at_t)}

        rng = np.random.default_rng(t)   # deterministic per timestep

        for aid in free_agents_at_t:
            a_loc  = agent_locs[aid]
            a_zone = zone_of(a_loc, cols, rows, Z)
            a_zr   = (a_zone // Z) / max(1, Z - 1)
            a_zc   = (a_zone  % Z) / max(1, Z - 1)

            expert_tid = chosen_tasks_at_t.get(aid, -1)
            expert_ki  = task_idx_map.get(expert_tid, -1)

            # Subsample non-expert tasks to limit class imbalance
            all_task_indices = list(range(0, len(open_tasks_at_t), max(1, stride)))
            if expert_ki >= 0:
                neg_indices = [ki for ki in all_task_indices if ki != expert_ki]
                n_neg = min(len(neg_indices), neg_ratio)
                if n_neg < len(neg_indices):
                    chosen_neg = list(rng.choice(len(neg_indices), n_neg, replace=False))
                    neg_indices = [neg_indices[i] for i in chosen_neg]
                candidate_indices = neg_indices + [expert_ki]
            else:
                # No expert assignment found — skip
                continue

            for ki in candidate_indices:
                tid     = open_tasks_at_t[ki]
                locs    = task_locs.get(tid, [0])
                pick    = locs[0]
                z       = zone_of(pick, cols, rows, Z)
                t_zr    = (z // Z) / max(1, Z - 1)
                t_zc    = (z  % Z) / max(1, Z - 1)
                d_pick  = oracle.h(a_loc, pick) / denom
                mk_segs = [oracle.h(locs[j], locs[j+1]) for j in range(len(locs)-1)]
                mk_est  = sum(mk_segs) / denom if mk_segs else d_pick
                age     = (t - task_release.get(tid, t)) / max(1, horizon)
                occ     = float(occ_grid[z])
                n_tasks = float(ztask_norm[z])

                feat = np.array([
                    min(1.0, d_pick),
                    min(1.0, mk_est),
                    0.0,            # agent wait_frac — not available from output JSON
                    a_zr,
                    a_zc,
                    t_zr,
                    t_zc,
                    occ,
                    min(1.0, max(0.0, age)),
                    n_tasks,
                ], dtype=np.float32)

                label = 0.0 if ki == expert_ki else 1.0
                X_rows.append(feat)
                y_rows.append(label)
                n_collected += 1

        # mark tasks as assigned
        for aid, tid in pairs_at_t:
            task_first_assigned[tid] = t

    if not X_rows:
        return np.empty((0, PAIR_FEAT), dtype=np.float32), np.empty(0, dtype=np.float32)

    X = np.stack(X_rows)
    y = np.array(y_rows, dtype=np.float32)
    pos = int((y == 0.0).sum())
    neg = int((y == 1.0).sum())
    print(f"  Collected {len(X)} pairs: {pos} expert (y=0) + {neg} non-expert (y=1)", flush=True)
    return X, y


# ─── CLI ──────────────────────────────────────────────────────────────────────

def main():
    ap = argparse.ArgumentParser(description="Extract expert data from output JSON")
    ap.add_argument("--output",  required=True, help="output JSON from ./build/lifelong")
    ap.add_argument("--input",   required=True, help="problem input JSON")
    ap.add_argument("--map",     required=True, help="map .map file")
    ap.add_argument("--out",     required=True, help="output .npz path")
    ap.add_argument("--stride",     type=int, default=1,  help="subsample open tasks (speed)")
    ap.add_argument("--max",        type=int, default=50_000, help="max label pairs")
    ap.add_argument("--neg_ratio",  type=int, default=9, help="non-expert per expert sample")
    args = ap.parse_args()

    print(f"Collecting expert data from {args.output} ...")
    X, y = collect_expert_data(args.output, args.input, args.map,
                                stride=args.stride, max_events=args.max,
                                neg_ratio=args.neg_ratio)
    np.savez(args.out, X=X, y=y)
    print(f"Saved {len(X)} samples -> {args.out}")


if __name__ == "__main__":
    main()
