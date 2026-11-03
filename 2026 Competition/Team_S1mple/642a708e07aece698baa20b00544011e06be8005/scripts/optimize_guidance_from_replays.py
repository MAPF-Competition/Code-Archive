#!/usr/bin/env python3
"""Build replay-driven guidance assets from benchmark output JSON files."""

from __future__ import annotations

import argparse
import csv
import json
import math
import re
from collections import Counter, defaultdict
from pathlib import Path
from typing import Dict, Iterable, List, Tuple

from build_guidance_graph import build_penalties, load_map, neighbors


ACTION_BLOCK_RE = re.compile(r"\[\((\d+),(\d+),(\d+),(\d+),(\d+)\):\((.*?)\)\]")

ORIENTATION_TO_INT = {
    "E": 0,
    "S": 1,
    "W": 2,
    "N": 3,
}

MOVES = {
    0: 1,
    1: None,  # patched per-map with +cols
    2: -1,
    3: None,  # patched per-map with -cols
}


def parse_cases(path: Path) -> List[dict]:
    rows: List[dict] = []
    for raw_line in path.read_text(encoding="utf-8").splitlines():
        line = raw_line.strip()
        if not line or line.startswith("#"):
            continue
        case_id, input_file, simulation_time, *rest = raw_line.split("\t")
        rows.append(
            {
                "case_id": case_id,
                "input_file": input_file,
                "simulation_time": int(simulation_time),
                "note": rest[0] if rest else "",
            }
        )
    return rows


def percentile(values: List[int], q: float, default: int = 0) -> int:
    if not values:
        return default
    ordered = sorted(values)
    index = max(0, min(len(ordered) - 1, math.floor(q * (len(ordered) - 1))))
    return ordered[index]


def load_existing_asset(path: Path) -> dict | None:
    if not path.exists():
        return None
    return json.loads(path.read_text(encoding="utf-8"))


def find_asset_path(map_path: Path, output_root: Path) -> Path:
    domain = map_path.parent.parent.name if map_path.parent.name == "maps" else "manual"
    return output_root / domain / f"{map_path.name}.json"


def parse_action_runs(path_blob: str) -> List[Tuple[str, int]]:
    runs: List[Tuple[str, int]] = []
    for match in ACTION_BLOCK_RE.finditer(path_blob):
        inner = match.group(6).strip()
        if not inner:
            continue
        for token in inner.split(","):
            token = token.strip()
            if not token:
                continue
            action, duration = token.split()
            runs.append((action, int(duration)))
    return runs


def load_problem_json(input_file: Path) -> dict:
    return json.loads(input_file.read_text(encoding="utf-8"))


def load_replay_json(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


def traversable_neighbors(rows: int, cols: int, cells: List[int]) -> Dict[int, List[int]]:
    return {
        cell: neighbors(cell, rows, cols, cells)
        for cell in range(len(cells))
        if cells[cell] == 0
    }


def iter_replay_files(case_id: str, benchmark_roots: Iterable[Path]) -> List[Path]:
    files: List[Path] = []
    for root in benchmark_roots:
        candidate = root / "json" / f"{case_id}.json"
        if candidate.exists():
            files.append(candidate)
    return files


def edge_step(src: int, dst: int, cols: int) -> int:
    delta = dst - src
    if delta in (1, -1, cols, -cols):
        return delta
    raise ValueError(f"unsupported edge delta: {src} -> {dst}")


def build_straight_corridor_runs(
    candidate_scores: Dict[Tuple[int, int], Tuple[int, int, int]],
    cols: int,
) -> List[List[Tuple[int, int]]]:
    if not candidate_scores:
        return []

    steps = {
        edge: edge_step(edge[0], edge[1], cols)
        for edge in candidate_scores
    }
    edge_set = set(candidate_scores)
    runs: List[List[Tuple[int, int]]] = []
    seen: set[Tuple[int, int]] = set()

    for edge in candidate_scores:
        if edge in seen:
            continue
        step = steps[edge]
        predecessor = (edge[0] - step, edge[0])
        if predecessor in edge_set and steps.get(predecessor) == step:
            continue

        run: List[Tuple[int, int]] = []
        current = edge
        while current in edge_set and current not in seen and steps.get(current) == step:
            run.append(current)
            seen.add(current)
            current = (current[1], current[1] + step)
        runs.append(run)

    return runs


def simulate_replay(
    replay: dict,
    rows: int,
    cols: int,
    cells: List[int],
    edge_usage: Counter[Tuple[int, int]],
    wait_usage: Counter[int],
    arrival_usage: Counter[int],
) -> None:
    deltas = {
        0: 1,
        1: cols,
        2: -1,
        3: -cols,
    }
    valid_neighbors = traversable_neighbors(rows, cols, cells)
    max_counter = int(replay["agentMaxCounter"])

    starts = replay["start"]
    actual_paths = replay["actualPaths"]
    for agent_id, path_blob in enumerate(actual_paths):
        if agent_id >= len(starts):
            continue
        start_row, start_col, start_orientation = starts[agent_id]
        location = int(start_row) * cols + int(start_col)
        orientation = ORIENTATION_TO_INT[str(start_orientation)]
        counter = 0
        for action, duration in parse_action_runs(path_blob):
            for _ in range(duration):
                if action == "F":
                    counter += 1
                    if counter >= max_counter:
                        counter = 0
                        next_location = location + deltas[orientation]
                        if next_location in valid_neighbors.get(location, []):
                            edge_usage[(location, next_location)] += 1
                            arrival_usage[next_location] += 1
                            location = next_location
                elif action == "R":
                    counter += 1
                    if counter >= max_counter:
                        counter = 0
                        orientation = (orientation + 1) % 4
                elif action == "C":
                    counter += 1
                    if counter >= max_counter:
                        counter = 0
                        orientation = (orientation + 3) % 4
                else:
                    wait_usage[location] += 1


def compute_replay_adjustments(
    rows: int,
    cols: int,
    cells: List[int],
    edge_usage: Counter[Tuple[int, int]],
    wait_usage: Counter[int],
    arrival_usage: Counter[int],
    *,
    enable_hotspot_penalty: bool,
    pair_percentile: float,
    min_pair_threshold: int,
    wait_percentile_value: float,
    min_wait_threshold: int,
    arrival_percentile_value: float,
    min_arrival_threshold: int,
    reverse_flow_multiplier: float,
    reverse_flow_floor: int,
    max_directional_edges: int | None,
    corridor_min_run_length: int,
    max_corridor_groups: int | None,
) -> Tuple[Dict[Tuple[int, int], int], dict]:
    valid_neighbors = traversable_neighbors(rows, cols, cells)
    degrees = {cell: len(nbrs) for cell, nbrs in valid_neighbors.items()}

    undirected_totals: List[int] = []
    seen_pairs = set()
    for src, nbrs in valid_neighbors.items():
        for dst in nbrs:
            key = tuple(sorted((src, dst)))
            if key in seen_pairs:
                continue
            seen_pairs.add(key)
            undirected_totals.append(edge_usage[(src, dst)] + edge_usage[(dst, src)])

    positive_waits = [count for count in wait_usage.values() if count > 0]
    pair_threshold = max(
        min_pair_threshold,
        percentile([x for x in undirected_totals if x > 0], pair_percentile, default=0),
    )
    wait_threshold = max(
        min_wait_threshold,
        percentile(positive_waits, wait_percentile_value, default=0),
    )
    positive_arrivals = [count for count in arrival_usage.values() if count > 0]
    arrival_threshold = max(
        min_arrival_threshold,
        percentile(positive_arrivals, arrival_percentile_value, default=0),
    )

    adjustments: Dict[Tuple[int, int], int] = {}
    directional_candidates: List[Tuple[Tuple[int, int], Tuple[int, int, int]]] = []
    hotspot_edges = 0
    hotspot_cells = {
        cell for cell, count in wait_usage.items()
        if enable_hotspot_penalty and
        count >= wait_threshold and
        arrival_usage.get(cell, 0) >= arrival_threshold and
        degrees.get(cell, 0) >= 4
    }

    for src, nbrs in valid_neighbors.items():
        for dst in nbrs:
            adjustment = 0
            forward = edge_usage[(src, dst)]
            reverse = edge_usage[(dst, src)]
            total = forward + reverse
            if total >= pair_threshold and reverse >= max(reverse_flow_floor, forward * reverse_flow_multiplier):
                directional_candidates.append(
                    (
                        (src, dst),
                        (
                            reverse - forward,
                            reverse,
                            total,
                        ),
                    )
                )
                adjustment += 1
            if dst in hotspot_cells and total >= pair_threshold * 2:
                adjustment += 1
                hotspot_edges += 1
            if adjustment > 0:
                adjustments[(src, dst)] = adjustment

    candidate_score_map = {
        key: score for key, score in directional_candidates
    }

    corridor_runs_kept = 0
    corridor_runs_dropped = 0
    dropped_directional_edges = 0
    if corridor_min_run_length > 1 and directional_candidates:
        corridor_runs = build_straight_corridor_runs(candidate_score_map, cols)
        eligible_runs = [run for run in corridor_runs if len(run) >= corridor_min_run_length]
        corridor_runs_dropped = len(corridor_runs) - len(eligible_runs)
        if max_corridor_groups is not None and len(eligible_runs) > max_corridor_groups:
            eligible_runs = sorted(
                eligible_runs,
                key=lambda run: (
                    sum(candidate_score_map[edge][0] for edge in run),
                    sum(candidate_score_map[edge][1] for edge in run),
                    sum(candidate_score_map[edge][2] for edge in run),
                    len(run),
                ),
                reverse=True,
            )[:max_corridor_groups]

        keep_keys = {edge for run in eligible_runs for edge in run}
        corridor_runs_kept = len(eligible_runs)
        for key, _score in directional_candidates:
            if key in keep_keys:
                continue
            if adjustments.get(key, 0) > 0:
                adjustments[key] -= 1
                if adjustments[key] <= 0:
                    del adjustments[key]
                dropped_directional_edges += 1

    if max_directional_edges is not None and len(directional_candidates) > max_directional_edges:
        keep_keys = {
            key
            for key, _score in sorted(
                directional_candidates,
                key=lambda item: item[1],
                reverse=True,
            )[:max_directional_edges]
        }
        for key, _score in directional_candidates:
            if key in keep_keys:
                continue
            if adjustments.get(key, 0) > 0:
                adjustments[key] -= 1
                if adjustments[key] <= 0:
                    del adjustments[key]
                dropped_directional_edges += 1

    directional_bias_edges = len(directional_candidates) - dropped_directional_edges

    metadata = {
        "arrival_threshold": arrival_threshold,
        "pair_threshold": pair_threshold,
        "pair_percentile": pair_percentile,
        "max_directional_edges": max_directional_edges,
        "reverse_flow_floor": reverse_flow_floor,
        "reverse_flow_multiplier": reverse_flow_multiplier,
        "wait_threshold": wait_threshold,
        "wait_percentile": wait_percentile_value,
        "arrival_percentile": arrival_percentile_value,
        "directional_bias_edges": directional_bias_edges,
        "directional_candidates": len(directional_candidates),
        "dropped_directional_edges": dropped_directional_edges,
        "corridor_min_run_length": corridor_min_run_length,
        "max_corridor_groups": max_corridor_groups,
        "corridor_runs_kept": corridor_runs_kept,
        "corridor_runs_dropped": corridor_runs_dropped,
        "hotspot_edges": hotspot_edges,
        "hotspot_cells": len(hotspot_cells),
        "nonzero_directed_edges": sum(1 for count in edge_usage.values() if count > 0),
        "nonzero_wait_cells": sum(1 for count in wait_usage.values() if count > 0),
    }
    return adjustments, metadata


def optimize_case_assets(
    case: dict,
    benchmark_roots: Iterable[Path],
    output_root: Path,
    report_root: Path | None,
    max_penalty: int,
    *,
    base_asset_mode: str,
    enable_hotspot_penalty: bool,
    pair_percentile: float,
    min_pair_threshold: int,
    wait_percentile_value: float,
    min_wait_threshold: int,
    arrival_percentile_value: float,
    min_arrival_threshold: int,
    reverse_flow_multiplier: float,
    reverse_flow_floor: int,
    max_directional_edges: int | None,
    corridor_min_run_length: int,
    max_corridor_groups: int | None,
) -> Path | None:
    input_file = Path(case["input_file"])
    if not input_file.exists():
        raise FileNotFoundError(f"missing case input file: {input_file}")

    replay_files = iter_replay_files(case["case_id"], benchmark_roots)
    if not replay_files:
        return None

    problem = load_problem_json(input_file)
    map_path = input_file.parent / problem["mapFile"]
    rows, cols, cells = load_map(map_path)

    asset_path = find_asset_path(map_path, output_root)
    existing_asset = load_existing_asset(asset_path)
    use_existing_asset = (
        base_asset_mode == "existing" and
        existing_asset is not None and
        existing_asset.get("metadata", {}).get("strategy") == "topology-only-v0"
    )
    if use_existing_asset:
        base_edges = existing_asset["edges"]
        base_metadata = dict(existing_asset.get("metadata", {}))
    else:
        base_edges = build_penalties(rows, cols, cells)
        base_metadata = {
            "generator": "build_guidance_graph.py",
            "strategy": "topology-only-v0",
            "version": 1,
        }

    base_penalties = {(int(edge["from"]), int(edge["to"])): int(edge["penalty"]) for edge in base_edges}
    edge_usage: Counter[Tuple[int, int]] = Counter()
    wait_usage: Counter[int] = Counter()
    arrival_usage: Counter[int] = Counter()

    for replay_path in replay_files:
        simulate_replay(
            load_replay_json(replay_path),
            rows,
            cols,
            cells,
            edge_usage,
            wait_usage,
            arrival_usage,
        )

    adjustments, replay_metadata = compute_replay_adjustments(
        rows,
        cols,
        cells,
        edge_usage,
        wait_usage,
        arrival_usage,
        enable_hotspot_penalty=enable_hotspot_penalty,
        pair_percentile=pair_percentile,
        min_pair_threshold=min_pair_threshold,
        wait_percentile_value=wait_percentile_value,
        min_wait_threshold=min_wait_threshold,
        arrival_percentile_value=arrival_percentile_value,
        min_arrival_threshold=min_arrival_threshold,
        reverse_flow_multiplier=reverse_flow_multiplier,
        reverse_flow_floor=reverse_flow_floor,
        max_directional_edges=max_directional_edges,
        corridor_min_run_length=corridor_min_run_length,
        max_corridor_groups=max_corridor_groups,
    )
    optimized_edges = []
    changed_edges = 0
    for edge in base_edges:
        key = (int(edge["from"]), int(edge["to"]))
        penalty = min(max_penalty, base_penalties.get(key, 0) + adjustments.get(key, 0))
        if penalty != int(edge["penalty"]):
            changed_edges += 1
        optimized_edges.append({"from": key[0], "to": key[1], "penalty": penalty})

    payload = {
        "map_name": map_path.name,
        "rows": rows,
        "cols": cols,
        "default_penalty": 0,
        "edges": optimized_edges,
        "metadata": {
            "generator": "optimize_guidance_from_replays.py",
            "strategy": "replay-directional-hotspot-v1" if enable_hotspot_penalty else "replay-directional-v1",
            "version": 2,
            "base_strategy": base_metadata.get("strategy", "unknown"),
            "base_generator": base_metadata.get("generator", "unknown"),
            "base_asset_mode": base_asset_mode,
            "enable_hotspot_penalty": enable_hotspot_penalty,
            "source_case_id": case["case_id"],
            "source_replays": [str(path) for path in replay_files],
            "changed_edges": changed_edges,
            **replay_metadata,
        },
    }
    asset_path.parent.mkdir(parents=True, exist_ok=True)
    asset_path.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")

    if report_root is not None:
        report_root.mkdir(parents=True, exist_ok=True)
        report = {
            "case_id": case["case_id"],
            "map_path": str(map_path),
            "asset_path": str(asset_path),
            "replay_files": [str(path) for path in replay_files],
            "replay_metadata": replay_metadata,
            "top_wait_cells": wait_usage.most_common(25),
            "top_directed_edges": [
                [src, dst, count] for (src, dst), count in edge_usage.most_common(50)
            ],
            "top_arrival_cells": arrival_usage.most_common(25),
        }
        (report_root / f"{case['case_id']}.json").write_text(
            json.dumps(report, indent=2, sort_keys=True) + "\n",
            encoding="utf-8",
        )

    return asset_path


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--cases",
        default="scripts/benchmark_public_cases.tsv",
        help="Benchmark case TSV. Default: scripts/benchmark_public_cases.tsv",
    )
    parser.add_argument(
        "--benchmark-root",
        action="append",
        dest="benchmark_roots",
        required=True,
        help="Benchmark output root containing json/<case_id>.json. Can be passed multiple times.",
    )
    parser.add_argument(
        "--case-id",
        action="append",
        dest="case_ids",
        help="Restrict optimization to specific case id(s).",
    )
    parser.add_argument(
        "--output-root",
        default="assets/guidance",
        help="Guidance asset output root. Default: assets/guidance",
    )
    parser.add_argument(
        "--report-root",
        default="local/guidance/replay_reports",
        help="Optional report root for replay summaries. Default: local/guidance/replay_reports",
    )
    parser.add_argument(
        "--max-penalty",
        type=int,
        default=3,
        help="Maximum stored edge penalty. Default: 3",
    )
    parser.add_argument(
        "--base-asset-mode",
        choices=["topology", "existing"],
        default="topology",
        help="Use topology-only base or the existing topology-only asset. Default: topology",
    )
    parser.add_argument(
        "--enable-hotspot-penalty",
        action="store_true",
        help="Also penalize edges entering extreme wait hotspots. Default: off",
    )
    parser.add_argument(
        "--pair-percentile",
        type=float,
        default=0.80,
        help="Percentile for directional-flow pair threshold. Default: 0.80",
    )
    parser.add_argument(
        "--min-pair-threshold",
        type=int,
        default=6,
        help="Minimum directional-flow pair threshold. Default: 6",
    )
    parser.add_argument(
        "--wait-percentile",
        type=float,
        default=0.97,
        help="Percentile for hotspot wait threshold. Default: 0.97",
    )
    parser.add_argument(
        "--min-wait-threshold",
        type=int,
        default=96,
        help="Minimum hotspot wait threshold. Default: 96",
    )
    parser.add_argument(
        "--arrival-percentile",
        type=float,
        default=0.90,
        help="Percentile for hotspot arrival threshold. Default: 0.90",
    )
    parser.add_argument(
        "--min-arrival-threshold",
        type=int,
        default=8,
        help="Minimum hotspot arrival threshold. Default: 8",
    )
    parser.add_argument(
        "--reverse-flow-multiplier",
        type=float,
        default=3.0,
        help="Reverse-flow dominance multiplier for directional penalties. Default: 3.0",
    )
    parser.add_argument(
        "--reverse-flow-floor",
        type=int,
        default=6,
        help="Minimum reverse-flow count for directional penalties. Default: 6",
    )
    parser.add_argument(
        "--max-directional-edges",
        type=int,
        help="Optional cap on how many directional replay edges to keep, ranked by reverse-flow dominance.",
    )
    parser.add_argument(
        "--corridor-min-run-length",
        type=int,
        default=0,
        help="Keep directional penalties only when they belong to a straight run of at least this many edges. Default: 0",
    )
    parser.add_argument(
        "--max-corridor-groups",
        type=int,
        help="Optional cap on how many straight corridor runs to keep after run filtering.",
    )
    args = parser.parse_args()

    benchmark_roots = [Path(root) for root in args.benchmark_roots]
    output_root = Path(args.output_root)
    report_root = Path(args.report_root) if args.report_root else None

    cases = parse_cases(Path(args.cases))
    selected = set(args.case_ids or [])
    if selected:
        cases = [case for case in cases if case["case_id"] in selected]

    if not cases:
        raise SystemExit("no matching benchmark cases selected")

    generated = 0
    for case in cases:
        result = optimize_case_assets(
            case,
            benchmark_roots=benchmark_roots,
            output_root=output_root,
            report_root=report_root,
            max_penalty=args.max_penalty,
            base_asset_mode=args.base_asset_mode,
            enable_hotspot_penalty=args.enable_hotspot_penalty,
            pair_percentile=args.pair_percentile,
            min_pair_threshold=args.min_pair_threshold,
            wait_percentile_value=args.wait_percentile,
            min_wait_threshold=args.min_wait_threshold,
            arrival_percentile_value=args.arrival_percentile,
            min_arrival_threshold=args.min_arrival_threshold,
            reverse_flow_multiplier=args.reverse_flow_multiplier,
            reverse_flow_floor=args.reverse_flow_floor,
            max_directional_edges=args.max_directional_edges,
            corridor_min_run_length=args.corridor_min_run_length,
            max_corridor_groups=args.max_corridor_groups,
        )
        if result is None:
            print(f"skip {case['case_id']}: no replay JSON found")
            continue
        generated += 1
        print(result)

    if generated == 0:
        raise SystemExit("no assets generated")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
