#!/usr/bin/env python3
"""Phase-2 (LORR_SCHEDULER_CONTINUOUS_HARD_COMMIT) A/B analyzer.

Reads logs/out/out_<scn>_{00,01}_..._scheduler_continuous_hard_commit={0,1}.json,
keyed OFF/ON off the trailing =0/=1 env tag (ground truth of the swept value),
cross-checked by metrics.world presence (ON auto-enables world.observe).

Reports per scenario:
  numTaskFinished OFF vs ON (delta, delta%)
  metrics.scheduler.reassign.{committed_switch_total, switch_before_open_total,
      switch_after_gone_total}  (both cells)
  derived switch_after_open = committed - before_open - after_gone
  metrics.world.hard_commit_total (ON only) + world-present sanity (OFF must be absent)

Usage:
  analyze_phase2.py fulfill            # fulfill-A, fulfill-B
  analyze_phase2.py dense              # simple/tunnel/maze/room/rand group sums
"""
import json
import glob
import os
import re
import sys

OUT_DIR = "logs/out"


def load(path):
    with open(path) as fh:
        return json.load(fh)


def dig(obj, dotted):
    cur = obj
    for key in dotted.split("."):
        if isinstance(cur, dict) and key in cur:
            cur = cur[key]
        else:
            return None
    return cur


def cell_env_value(path):
    """Return swept env value (0/1) from the trailing =N tag in the filename."""
    match = re.search(r"=(\d+)\.json$", os.path.basename(path))
    if match:
        return int(match.group(1))
    # fallback: cell index _00_/_01_
    match = re.search(r"_(\d\d)_", os.path.basename(path))
    return int(match.group(1)) if match else None


def find_pair(scenario_key):
    """Return {0: off_path, 1: on_path} for a scenario key like 'fulfill-A'."""
    paths = glob.glob(os.path.join(OUT_DIR, f"out_{scenario_key}_*.json"))
    pair = {}
    for path in paths:
        value = cell_env_value(path)
        if value in (0, 1):
            pair[value] = path
    return pair


def reassign_scalars(doc):
    base = "metrics.scheduler.reassign"
    committed = dig(doc, f"{base}.committed_switch_total")
    before = dig(doc, f"{base}.switch_before_open_total")
    gone = dig(doc, f"{base}.switch_after_gone_total")
    derived = None
    if None not in (committed, before, gone):
        derived = committed - before - gone
    return {
        "observed_ticks": dig(doc, f"{base}.observed_ticks"),
        "committed_switch_total": committed,
        "switch_before_open_total": before,
        "switch_after_gone_total": gone,
        "switch_after_open_derived": derived,
        "agents_ever_thrashed": dig(doc, f"{base}.agents_ever_thrashed"),
        "max_switches_before_open": dig(doc, f"{base}.max_switches_before_open"),
    }


def analyze_scenario(scenario_key):
    pair = find_pair(scenario_key)
    if 0 not in pair or 1 not in pair:
        print(f"[{scenario_key}] MISSING cell(s): have {sorted(pair)}")
        return None
    off = load(pair[0])
    on = load(pair[1])
    off_fin = off.get("numTaskFinished")
    on_fin = on.get("numTaskFinished")
    delta = on_fin - off_fin
    pct = 100.0 * delta / off_fin if off_fin else float("nan")
    off_world = dig(off, "metrics.world")
    on_world = dig(on, "metrics.world")
    row = {
        "scenario": scenario_key,
        "off_fin": off_fin,
        "on_fin": on_fin,
        "delta": delta,
        "pct": pct,
        "off_world_present": off_world is not None,
        "on_world_present": on_world is not None,
        "on_hard_commit_total": dig(on, "metrics.world.hard_commit_total"),
        "off_hard_commit_total": dig(off, "metrics.world.hard_commit_total"),
        "reassign_off": reassign_scalars(off),
        "reassign_on": reassign_scalars(on),
        "off_path": os.path.basename(pair[0]),
        "on_path": os.path.basename(pair[1]),
    }
    return row


def print_scenario(row):
    if row is None:
        return
    print(f"\n=== {row['scenario']} ===")
    print(f"  OFF json: {row['off_path']}")
    print(f"  ON  json: {row['on_path']}")
    print(f"  numTaskFinished  OFF={row['off_fin']}  ON={row['on_fin']}  "
          f"delta={row['delta']:+d}  delta%={row['pct']:+.3f}%")
    print(f"  world present    OFF={row['off_world_present']} (expect False)  "
          f"ON={row['on_world_present']} (expect True)")
    print(f"  hard_commit_total ON={row['on_hard_commit_total']}  "
          f"OFF={row['off_hard_commit_total']}")
    for label, key in (("OFF", "reassign_off"), ("ON", "reassign_on")):
        r = row[key]
        print(f"  reassign[{label}] committed={r['committed_switch_total']} "
              f"before_open={r['switch_before_open_total']} "
              f"after_gone={r['switch_after_gone_total']} "
              f"=> switch_after_open(derived)={r['switch_after_open_derived']} "
              f"| agents_ever_thrashed={r['agents_ever_thrashed']} "
              f"max_sw_before_open={r['max_switches_before_open']} "
              f"observed_ticks={r['observed_ticks']}")


GROUPS = {
    "simple": "simple",
    "tunnel": "tunnel",
    "maze": "maze",
    "room": "room",
    "rand": "rand",
}


def analyze_dense():
    """Sum numTaskFinished per map-group for OFF vs ON across all dense cells."""
    all_off = glob.glob(os.path.join(OUT_DIR, "out_*_00_*=0.json"))
    all_on = glob.glob(os.path.join(OUT_DIR, "out_*_01_*=1.json"))
    if not all_off:
        # broader fallback (cell index only)
        all_off = [p for p in glob.glob(os.path.join(OUT_DIR, "out_*_00_*.json"))]
        all_on = [p for p in glob.glob(os.path.join(OUT_DIR, "out_*_01_*.json"))]

    def group_of(path):
        name = os.path.basename(path)
        for prefix in GROUPS:
            if name.startswith(f"out_{prefix}"):
                return prefix
        return None

    def sum_by_group(paths):
        sums = {g: 0 for g in GROUPS}
        counts = {g: 0 for g in GROUPS}
        for path in paths:
            group = group_of(path)
            if group is None:
                continue
            fin = load(path).get("numTaskFinished", 0)
            sums[group] += fin
            counts[group] += 1
        return sums, counts

    off_sums, off_counts = sum_by_group(all_off)
    on_sums, on_counts = sum_by_group(all_on)
    print("\n=== dense group totals (numTaskFinished, OFF vs ON) ===")
    print(f"{'group':8} {'cells':>5} {'OFF':>9} {'ON':>9} {'delta':>7} {'delta%':>8}")
    tot_off = tot_on = 0
    for group in GROUPS:
        off_v = off_sums[group]
        on_v = on_sums[group]
        tot_off += off_v
        tot_on += on_v
        delta = on_v - off_v
        pct = 100.0 * delta / off_v if off_v else float("nan")
        print(f"{group:8} {off_counts[group]:>5} {off_v:>9} {on_v:>9} "
              f"{delta:>+7d} {pct:>+7.3f}%")
    delta = tot_on - tot_off
    pct = 100.0 * delta / tot_off if tot_off else float("nan")
    print(f"{'TOTAL':8} {'':>5} {tot_off:>9} {tot_on:>9} {delta:>+7d} {pct:>+7.3f}%")


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else "fulfill"
    if mode == "fulfill":
        for scn in ("fulfill-A", "fulfill-B"):
            print_scenario(analyze_scenario(scn))
    elif mode == "dense":
        analyze_dense()
        # also dump per-group reassign sanity on a couple cells if present
    else:
        print_scenario(analyze_scenario(mode))


if __name__ == "__main__":
    main()
