#!/usr/bin/env python3
"""Render traffic heatmaps with absolute (non-percentile) continuous palette.

Usage: render_heatmaps.py <logs_dir1> [<logs_dir2> ...]

Each dir is expected to contain:
  out/out_<scenario>_*.json
  inputs/<scenario>/<scenario>.json  (problem JSON used at sim time)

Output: <logs_dir>/heatmaps/heatmap_<scenario>-{wait,visit,forward,rotate}.png

Palette: matplotlib 'turbo' colormap (continuous, smooth gradient).
Scale: linear, vmin=0, vmax=makespan (absolute, fraction-of-ticks interpretation).
Walls: black.
"""
from __future__ import annotations

import json
import re
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO / "scripts"))

from analyze_run import (
    build_traffic_heatmaps,
    load_map,
    HEATMAP_PNG_COLORS,
    TRAFFIC_HEATMAP_NAMES,
)
from benchmark import SCENARIOS, TEST_SYSTEM_PARAMS


def find_input_json(scenario: str) -> Path | None:
    if scenario in SCENARIOS:
        rel = SCENARIOS[scenario][0]
        return (REPO / rel).resolve()
    if scenario in TEST_SYSTEM_PARAMS:
        rel = TEST_SYSTEM_PARAMS[scenario]["input"]
        return (REPO / rel).resolve()
    return None


def parse_scenario(out_path: Path) -> str:
    name = out_path.stem
    m = re.match(r"out_(.+?)_\d{2}_", name)
    if m:
        return m.group(1)
    parts = name.split("_")
    return parts[1] if len(parts) > 1 else name


def render_one(out_json: Path, problem_json: Path, dest_dir: Path) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import LinearSegmentedColormap, PowerNorm
    import numpy as np

    data = json.loads(out_json.read_text(encoding="utf-8"))
    makespan = int(data.get("makespan", 0))
    action_cost = int(data.get("agentMaxCounter", 10)) or 10
    if makespan <= 0:
        print(f"  [skip] makespan=0 in {out_json.name}")
        return

    _, _, free = load_map(problem_json)
    if not free:
        print(f"  [skip] empty map for {problem_json}")
        return

    heatmaps, _ = build_traffic_heatmaps(out_json, problem_json, data=data, free=free)
    if not heatmaps:
        print(f"  [skip] empty heatmaps for {out_json.name}")
        return

    rows = len(free)
    cols = len(free[0])
    walls_np = np.array(free, dtype=bool) == False

    cmap = LinearSegmentedColormap.from_list("benchmark_grad", HEATMAP_PNG_COLORS, N=256)
    cmap.set_bad(color="black")

    scenario = parse_scenario(out_json)
    dest_dir.mkdir(parents=True, exist_ok=True)
    cell_px = 6

    fwd_rot_vmax = max(1, makespan // max(1, action_cost))

    for name in TRAFFIC_HEATMAP_NAMES:
        hmap = heatmaps[name]
        arr = np.array(hmap, dtype=float)
        if arr.shape != (rows, cols):
            print(f"  [skip] shape mismatch for {name}: {arr.shape} vs {(rows, cols)}")
            continue

        arr_masked = np.where(walls_np, np.nan, arr)
        nonwall = arr[~walls_np]
        actual_max = float(nonwall.max()) if nonwall.size else 0.0
        if name in ("forward", "rotate"):
            vmax = fwd_rot_vmax
            scale_note = f"makespan/action_cost={makespan}/{action_cost}"
        else:
            vmax = makespan
            scale_note = f"makespan={makespan}"
        norm = PowerNorm(gamma=0.5, vmin=0.0, vmax=float(vmax), clip=True)

        fig_w = max(4.0, cols * cell_px / 100.0)
        fig_h = max(3.0, rows * cell_px / 100.0)
        fig, ax = plt.subplots(figsize=(fig_w, fig_h), dpi=100)
        im = ax.imshow(arr_masked, cmap=cmap, norm=norm, interpolation="nearest", aspect="equal")
        ax.set_xticks([])
        ax.set_yticks([])
        ax.set_title(
            f"{scenario} — {name}  (vmax={vmax} [{scale_note}], actual_max={int(actual_max)})",
            fontsize=10,
        )
        cbar = fig.colorbar(im, ax=ax, fraction=0.035, pad=0.02)
        cbar.set_label(f"{name} count per cell (0..{vmax})")

        out_path = dest_dir / f"heatmap_{scenario}-{name}.png"
        fig.tight_layout()
        fig.savefig(out_path, dpi=100, bbox_inches="tight")
        plt.close(fig)
        print(f"  wrote {out_path}  (actual_max={int(actual_max)}, makespan={makespan})")


def process_dir(logs_dir: Path) -> int:
    out_dir = logs_dir / "out"
    dest_dir = logs_dir / "heatmaps"

    if not out_dir.is_dir():
        print(f"[skip] {logs_dir}: missing out/")
        return 0

    out_files = sorted(
        p for p in out_dir.glob("out_*.json")
        if not p.name.endswith(".plan_stats.json")
    )
    print(f"[{logs_dir}] processing {len(out_files)} runs")
    count = 0
    for out_json in out_files:
        scenario = parse_scenario(out_json)
        prob = find_input_json(scenario)
        if prob is None:
            print(f"  [skip] no input json for scenario={scenario}")
            continue
        print(f"  {out_json.name}  ←  {prob.relative_to(REPO)}")
        render_one(out_json, prob, dest_dir)
        count += 1
    return count


def main() -> int:
    if len(sys.argv) < 2:
        print(__doc__)
        return 1
    total = 0
    for d in sys.argv[1:]:
        total += process_dir(Path(d))
    print(f"\nDone: {total} runs rendered")
    return 0


if __name__ == "__main__":
    sys.exit(main())
