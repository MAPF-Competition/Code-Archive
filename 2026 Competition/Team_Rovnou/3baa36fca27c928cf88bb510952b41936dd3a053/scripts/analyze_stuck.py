#!/usr/bin/env python3
"""Analyze per-agent movement efficiency from tick dump logs."""
import json
import sys

# Dynamic agent count — determined from first tick dump line
NAGENTS = 0
go_ticks = []
stop_ticks = []
goal_away = []
completed = []
prev_dist = []
prev_task = []
long_stops = []
curr_streak = []
cols_detected = 0

def init_arrays(n, c):
    global NAGENTS, go_ticks, stop_ticks, goal_away, completed
    global prev_dist, prev_task, long_stops, curr_streak, cols_detected
    NAGENTS = n
    cols_detected = c
    go_ticks = [0]*n
    stop_ticks = [0]*n
    goal_away = [0]*n
    completed = [0]*n
    prev_dist = [-1]*n
    prev_task = [-1]*n
    long_stops = [0]*n
    curr_streak = [0]*n

for line in sys.stdin:
    # Handle interleaved text — extract JSON from line
    line = line.strip()
    if not line:
        continue
    # Find JSON object in the line
    start = line.find('{"_td":1')
    if start < 0:
        continue
    try:
        data = json.loads(line[start:])
    except json.JSONDecodeError:
        # Try to find closing brace
        for end in range(len(line), start, -1):
            try:
                data = json.loads(line[start:end])
                break
            except json.JSONDecodeError:
                continue
        else:
            continue

    t = data.get("t")
    agents = data.get("a")
    if t is None or agents is None:
        continue
    cols = data.get("c", 57)

    if NAGENTS == 0:
        init_arrays(len(agents), cols)

    for aid in range(min(NAGENTS, len(agents))):
        a = agents[aid]
        row, col, ori, moving = a[0], a[1], a[2], a[3]
        task_id = a[6] if len(a) > 6 else -1
        goal_cell = a[7] if len(a) > 7 else -1

        if task_id != prev_task[aid]:
            if prev_task[aid] >= 0:
                completed[aid] += 1
            prev_task[aid] = task_id
            prev_dist[aid] = -1

        if moving:
            go_ticks[aid] += 1
            if curr_streak[aid] > 20:
                long_stops[aid] += 1
            curr_streak[aid] = 0
        else:
            stop_ticks[aid] += 1
            curr_streak[aid] += 1

        if goal_cell >= 0:
            g_row = goal_cell // cols
            g_col = goal_cell % cols
            dist = abs(row - g_row) + abs(col - g_col)
            if prev_dist[aid] >= 0 and dist > prev_dist[aid]:
                goal_away[aid] += 1
            prev_dist[aid] = dist

if NAGENTS == 0:
    print("No tick dump data found.", file=sys.stderr)
    sys.exit(1)

# Print worst 20 agents by stop ratio
agents_info = []
for i in range(NAGENTS):
    total = go_ticks[i] + stop_ticks[i]
    if total == 0:
        continue
    stop_ratio = stop_ticks[i] / total
    agents_info.append((stop_ratio, i, go_ticks[i], stop_ticks[i], goal_away[i], completed[i], long_stops[i]))

agents_info.sort(reverse=True)
print(f"=== Top 20 worst agents (by stop ratio) === [N={NAGENTS}, cols={cols_detected}]")
print("agent  stop%  go  stop  away  tasks  long_stops")
for sr, aid, go, stop, away, comp, ls in agents_info[:20]:
    print(f"  a{aid:3d}  {sr*100:5.1f}%  {go:3d}  {stop:3d}  {away:3d}  {comp}  {ls}")

print()
print("=== Top 20 best agents ===")
for sr, aid, go, stop, away, comp, ls in agents_info[-20:]:
    print(f"  a{aid:3d}  {sr*100:5.1f}%  {go:3d}  {stop:3d}  {away:3d}  {comp}  {ls}")

print()
total_go = sum(go_ticks)
total_stop = sum(stop_ticks)
total_away = sum(goal_away)
total_comp = sum(completed)
print("=== Aggregate ===")
print(f"Total GO: {total_go}, STOP: {total_stop}, ratio: {total_stop/(total_go+total_stop)*100:.1f}%")
print(f"Total moved-away-from-goal ticks: {total_away}")
print(f"Total tasks completed: {total_comp}")
print(f"Avg tasks/agent: {total_comp/NAGENTS:.1f}")
print(f"Agents with 0 completions: {sum(1 for c in completed if c == 0)}")

# Distribution of stop ratios
buckets = [0]*11  # 0-10%, 10-20%, ..., 90-100%
for sr, *_ in agents_info:
    idx = min(10, int(sr * 10))
    buckets[idx] += 1
print()
print("=== Stop ratio distribution ===")
for i in range(11):
    lo = i * 10
    hi = (i + 1) * 10
    print(f"  {lo:2d}-{hi:2d}%: {buckets[i]} agents")
