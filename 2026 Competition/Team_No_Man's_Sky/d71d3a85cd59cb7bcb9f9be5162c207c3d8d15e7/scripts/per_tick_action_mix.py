#!/usr/bin/env python3
"""Per-tick распределение действий (F/W/R/C/T) по out_*.json.

Для каждого тика t считает:
  - motion_t   = # агентов с действием F
  - wait_t     = # агентов с действием W или T
  - rot_t      = # агентов с R или C

На выходе CSV: tick, motion, wait, rot, other
Плюс summary в stdout:
  - среднее / p05 / p95 motion_t/teamSize
  - waves: тики, где motion_t/teamSize < threshold
  - burst-mass-W: тики, где wait_t/teamSize > threshold

Использование:
    python3 per_tick_action_mix.py OUT_JSON [--csv OUT_CSV] [--threshold 0.1]
"""
from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path

CHUNK_RE = re.compile(r"\[\(([^)]+)\):\(([^)]*)\)\]")
ACTION_RE = re.compile(r"([FRCWT])\s+(\d+)")


def parse_agent_path(path_str: str):
    chunks = []
    for m in CHUNK_RE.finditer(path_str):
        parts = m.group(1).split(",")
        start_tick = int(parts[0])
        segs = [(ch, int(d)) for ch, d in ACTION_RE.findall(m.group(2))]
        chunks.append((start_tick, segs))
    return chunks


def expand_actions(chunks, makespan: int):
    actions = ["W"] * makespan
    for start_tick, segs in chunks:
        t = start_tick
        for action, dur in segs:
            for _ in range(dur):
                if 0 <= t < makespan:
                    actions[t] = action
                t += 1
                if t >= makespan:
                    break
            if t >= makespan:
                break
    return actions


def per_tick_mix(out_json_path: Path):
    data = json.loads(out_json_path.read_text(encoding="utf-8"))
    makespan = int(data.get("makespan", 0))
    team_size = int(data.get("teamSize", 0))
    actual_paths = data.get("actualPaths", []) or []

    motion = [0] * makespan
    wait = [0] * makespan
    rot = [0] * makespan
    other = [0] * makespan

    for agent_id, p in enumerate(actual_paths):
        if not isinstance(p, str) or not p:
            for t in range(makespan):
                wait[t] += 1
            continue
        acts = expand_actions(parse_agent_path(p), makespan)
        for t, a in enumerate(acts):
            if a == "F":
                motion[t] += 1
            elif a in ("W", "T"):
                wait[t] += 1
            elif a in ("R", "C"):
                rot[t] += 1
            else:
                other[t] += 1

    return {
        "makespan": makespan,
        "team_size": team_size,
        "motion": motion,
        "wait": wait,
        "rot": rot,
        "other": other,
        "num_finished": int(data.get("numTaskFinished", 0)),
    }


def summarize(name: str, mix: dict, mass_wait_threshold: float = 0.7,
              low_motion_threshold: float = 0.1) -> dict:
    makespan = mix["makespan"]
    team_size = mix["team_size"]
    motion = mix["motion"]
    wait = mix["wait"]
    rot = mix["rot"]

    def pct(vs):
        vs = sorted(vs)
        if not vs:
            return [0] * 5
        n = len(vs)
        return [vs[0], vs[int(n*0.05)], vs[int(n*0.5)], vs[int(n*0.95)], vs[-1]]

    motion_ratio = [m / team_size for m in motion]
    wait_ratio = [w / team_size for w in wait]

    mass_wait_ticks = [t for t, r in enumerate(wait_ratio) if r > mass_wait_threshold]
    low_motion_ticks = [t for t, r in enumerate(motion_ratio) if r < low_motion_threshold]

    def consecutive_runs(idxs):
        if not idxs:
            return []
        runs = []
        start = prev = idxs[0]
        for x in idxs[1:]:
            if x == prev + 1:
                prev = x
            else:
                runs.append((start, prev))
                start = prev = x
        runs.append((start, prev))
        return runs

    def run_lens(runs):
        return [b - a + 1 for a, b in runs]

    mw_runs = consecutive_runs(mass_wait_ticks)
    lm_runs = consecutive_runs(low_motion_ticks)

    def mean(vs):
        return sum(vs) / len(vs) if vs else 0.0

    return {
        "name": name,
        "makespan": makespan,
        "team_size": team_size,
        "num_finished": mix["num_finished"],
        "motion_mean": mean(motion_ratio),
        "wait_mean": mean(wait_ratio),
        "motion_p05_p50_p95": pct(motion_ratio)[1:4],
        "wait_p05_p50_p95": pct(wait_ratio)[1:4],
        "mass_wait_tick_count": len(mass_wait_ticks),
        "mass_wait_tick_frac": len(mass_wait_ticks) / max(makespan, 1),
        "mass_wait_bursts": len(mw_runs),
        "mass_wait_max_run": max(run_lens(mw_runs)) if mw_runs else 0,
        "low_motion_tick_count": len(low_motion_ticks),
        "low_motion_tick_frac": len(low_motion_ticks) / max(makespan, 1),
        "low_motion_bursts": len(lm_runs),
        "low_motion_max_run": max(run_lens(lm_runs)) if lm_runs else 0,
        "mw_first_ticks": mass_wait_ticks[:10],
        "lm_first_runs": mw_runs[:10],
    }


def write_csv(csv_path: Path, mix: dict) -> None:
    with open(csv_path, "w", encoding="utf-8") as f:
        f.write("tick,motion,wait,rot,other\n")
        for t in range(mix["makespan"]):
            f.write(f"{t},{mix['motion'][t]},{mix['wait'][t]},{mix['rot'][t]},{mix['other'][t]}\n")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("out_json", type=Path)
    ap.add_argument("--csv", type=Path, default=None)
    ap.add_argument("--mass-wait-threshold", type=float, default=0.7,
                    help="wait_t/team_size > this = mass-wait tick")
    ap.add_argument("--low-motion-threshold", type=float, default=0.1,
                    help="motion_t/team_size < this = low-motion tick")
    args = ap.parse_args()

    mix = per_tick_mix(args.out_json)
    summary = summarize(args.out_json.name, mix,
                        mass_wait_threshold=args.mass_wait_threshold,
                        low_motion_threshold=args.low_motion_threshold)
    for k, v in summary.items():
        print(f"{k:30s} {v}")

    if args.csv:
        write_csv(args.csv, mix)
        print(f"\nCSV: {args.csv}")

    return 0


if __name__ == "__main__":
    sys.exit(main())
