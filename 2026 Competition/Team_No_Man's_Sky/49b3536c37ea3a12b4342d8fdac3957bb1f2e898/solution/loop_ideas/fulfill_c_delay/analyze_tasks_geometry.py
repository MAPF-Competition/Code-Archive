#!/usr/bin/env python3
"""Geometry analysis of warehouse fulfill tasks: errand counts, spatial
distribution, BFS path lengths per task, and motor-budget model vs eval scores."""

import random
import sys
from collections import deque
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
DOMAIN = ROOT / "example_problems" / "warehouse.domain"
MAP_PATH = DOMAIN / "maps" / "warehouse_long_corridor_large.map"
TASKS_PATH = DOMAIN / "tasks" / (
    sys.argv[1] if len(sys.argv) > 1 else "fulfill-example_10000.tasks"
)
AGENTS_PATH = DOMAIN / "agents" / "fulfill-example_10000.agents"


def read_map(path):
    lines = path.read_text().splitlines()
    height = int(lines[1].split()[1])
    width = int(lines[2].split()[1])
    grid = []
    for row in lines[4:4 + height]:
        grid.append([cell == "." for cell in row])
    return grid, height, width


def read_int_lines(path):
    lines = path.read_text().splitlines()
    count = int(lines[1])
    rows = []
    for line in lines[2:2 + count]:
        rows.append([int(x) for x in line.split(",")])
    return rows


def bfs_distances(grid, height, width, start):
    dist = [[-1] * width for _ in range(height)]
    sr, sc = divmod(start, width)
    dist[sr][sc] = 0
    queue = deque([(sr, sc)])
    while queue:
        r, c = queue.popleft()
        d = dist[r][c] + 1
        for nr, nc in ((r - 1, c), (r + 1, c), (r, c - 1), (r, c + 1)):
            if 0 <= nr < height and 0 <= nc < width and grid[nr][nc] and dist[nr][nc] < 0:
                dist[nr][nc] = d
                queue.append((nr, nc))
    return dist


def main():
    random.seed(42)
    grid, height, width = read_map(MAP_PATH)
    free = [r * width + c for r in range(height) for c in range(width) if grid[r][c]]
    free_set = set(free)
    print(f"map {height}x{width}, free={len(free)}, walls={height * width - len(free)}")

    tasks = read_int_lines(TASKS_PATH)
    agents = [row[0] for row in read_int_lines(AGENTS_PATH)]
    errand_counts = {}
    for t in tasks:
        errand_counts[len(t)] = errand_counts.get(len(t), 0) + 1
    print(f"tasks={len(tasks)}, errand distribution: {sorted(errand_counts.items())}")

    bad = [t for t in tasks for loc in t if loc not in free_set]
    print(f"errands on non-free cells: {len(bad)}")

    cols = [0] * width
    rows = [0] * height
    for t in tasks[:20000]:
        for loc in t:
            r, c = divmod(loc, width)
            rows[r] += 1
            cols[c] += 1
    col_band = [sum(cols[i:i + 50]) for i in range(0, width, 50)]
    row_band = [sum(rows[i:i + 14]) for i in range(0, height, 14)]
    print(f"errands per 50-col band (first 20k tasks): {col_band}")
    print(f"errands per 14-row band: {row_band}")

    sample_tasks = random.sample(range(len(tasks)), 250)
    seg_lengths = []
    task_lengths = []
    approach_lengths = []
    for idx in sample_tasks:
        chain = tasks[idx]
        agent_start = agents[random.randrange(len(agents))]
        total = 0
        prev = agent_start
        for j, loc in enumerate(chain):
            dist = bfs_distances(grid, height, width, prev)
            r, c = divmod(loc, width)
            d = dist[r][c]
            if d < 0:
                print(f"unreachable errand in task {idx}")
                break
            if j == 0:
                approach_lengths.append(d)
            else:
                seg_lengths.append(d)
            total += d
            prev = loc
        else:
            task_lengths.append(total)

    def stats(name, xs):
        xs = sorted(xs)
        n = len(xs)
        mean = sum(xs) / n
        print(f"{name}: n={n} mean={mean:.1f} p25={xs[n // 4]} median={xs[n // 2]} p75={xs[3 * n // 4]} max={xs[-1]}")
        return mean

    mean_task = stats("task total cells (approach from random agent + all segments)", task_lengths)
    stats("approach cells (random agent -> errand1)", approach_lengths)
    mean_seg = stats("inter-errand segment cells", seg_lengths)

    mean_errands = sum(len(t) for t in tasks) / len(tasks)
    print(f"\nmean errands/task = {mean_errands:.3f}")
    turns_per_segment = 2.0
    mean_actions = mean_task + turns_per_segment * (mean_errands + 1)
    print(f"pure-path actions/task ~= {mean_actions:.0f} (cells + ~{turns_per_segment}/segment turns)")

    print("\n--- motor budget model ---")
    for label, ticks, action_cost, finished in [
        ("our fulfill-A eval (#55)", 30000, 5, 23539),
        ("our fulfill-C eval STEP (#71)", 25000, 10, 9678),
        ("our fulfill-C eval SYNC (#72)", 25000, 10, 11368),
        ("competitor fulfill-C eval", 25000, 10, 22235),
        ("competitor fulfill-A eval", 30000, 5, 20433),
    ]:
        motor = ticks / action_cost
        actions_per_task = motor * 10000 / finished
        eff = mean_actions / actions_per_task
        print(f"{label}: motor={motor:.0f} acts/agent, L={actions_per_task:.0f} acts/task, "
              f"pure-path efficiency={eff:.2%}")


if __name__ == "__main__":
    main()
