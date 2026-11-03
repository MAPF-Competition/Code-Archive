#!/usr/bin/env python3
"""
Preprocess LoRR out.json into compact binary positions for lazy-load viewer.

Output layout (positions.bin), tick-major:
  for each tick in [0..makespan):
    for each agent in [0..teamSize):
      row:   uint16 LE
      col:   uint16 LE
      dir:   uint8  (0=E, 1=S, 2=W, 3=N)
      prim:  uint8  (0=W/free, 1=F, 2=R, 3=C)
      frac:  uint8  (0..255, scaled progress through primitive)

Total bytes per tick = teamSize * 7. Browser fetches ranges as needed.

meta.json:
  { agentCount, makespan, actionCost, rows, cols, bytesPerTick, mapName, map }

Usage:
  python3 scripts/precompute_positions.py <out.json> <map.map> <out_dir>
"""

from __future__ import annotations

import argparse
import json
import os
import re
import struct
import sys
import time


DIRNUM = {'E': 0, 'S': 1, 'W': 2, 'N': 3,
           '0': 0, '1': 1, '2': 2, '3': 3,
           0: 0, 1: 1, 2: 2, 3: 3}


def parse_dir(s):
    s = str(s).strip()
    return DIRNUM.get(s, DIRNUM.get(s.upper(), 0))


SEG_RE = re.compile(r"\[\(([^)]+)\):\(([^)]*)\)\]")
ACT_RE = re.compile(r"^([WFRC])\s*(\d+)$")


def parse_segments(s):
    segs = []
    if not s:
        return segs
    for m in SEG_RE.finditer(s):
        hdr = [x.strip() for x in m.group(1).split(',')]
        actions = []
        if m.group(2):
            for part in m.group(2).split(','):
                part = part.strip()
                am = ACT_RE.match(part)
                if am:
                    actions.append((am.group(1), int(am.group(2))))
        segs.append({
            'startTick': int(hdr[0]),
            'row': int(hdr[1]),
            'col': int(hdr[2]),
            'dir': parse_dir(hdr[3]),
            'actions': actions,
        })
    return segs


def dxdy(d):
    # PlanViz convention (LoRR canonical):
    # 0 = E (col+1), 1 = N (row-1), 2 = W (col-1), 3 = S (row+1)
    if d == 0: return (0, 1)
    if d == 1: return (-1, 0)
    if d == 2: return (0, -1)
    if d == 3: return (1, 0)
    return (0, 0)


PRIM_NUM = {'W': 0, 'F': 1, 'R': 2, 'C': 3}


def decode_action_per_tick(segs, makespan):
    """Return list of length makespan with per-tick action char ('W'/'F'/'R'/'C')."""
    out = ['W'] * makespan
    for seg in segs:
        tick = seg['startTick']
        for act, dur in seg['actions']:
            for _ in range(dur):
                if tick >= makespan: return out
                out[tick] = act
                tick += 1
    return out


def simulate_all_agents(per_agent_segs, makespan, action_cost, grid, rows, cols,
                         rejections=None):
    """PlanViz-faithful per-tick simulator. Each tick:
      F → position += (1/ac, 1/ac) along direction (continuous integration);
      R → direction -= 1/ac (clockwise smooth);
      C → direction += 1/ac (counter-clockwise smooth);
      W → no change.
    No primitive completion concept, no collision/wall checks. Mirrors PlanViz
    util.apply_motion_code(is_tick=True).
    Output format remains 7 bytes per agent for compat with viewer.
      row u16 (× 16 fixed-point, sub-cell precision)
      col u16 (× 16 fixed-point)
      dir_quarters u8 (× 16, 0..63)
      prim u8 (current motion type 0=W,1=F,2=R,3=C — for color)
      frac u8 (frac × 255 within current primitive cycle, for direction line smoothing)
    """
    _ = grid; _ = rows; _ = cols  # unused — PlanViz doesn't check walls
    import math
    n = len(per_agent_segs)
    delays_per_agent = (rejections or {}).get('_delays_per_agent', [None]*n)
    errors_per_agent = (rejections or {}).get('_errors_per_agent', [None]*n)
    # Per-agent float state (PlanViz semantics).
    R = [0.0]*n
    C = [0.0]*n
    D = [0.0]*n   # FLOAT direction in [0, 4)
    LAST_MOTION = ['W']*n
    # Pre-decode per-agent per-tick actions (actualPaths).
    actions = []
    for i, segs in enumerate(per_agent_segs):
        if segs:
            R[i] = float(segs[0]['row'])
            C[i] = float(segs[0]['col'])
            D[i] = float(segs[0]['dir'])
        actions.append(decode_action_per_tick(segs, makespan))
    # Planner intent per tick (plannerPaths). Same parser, optional input.
    planner_segs = (rejections or {}).get('_planner_segs')
    planner_actions = None
    if planner_segs is not None:
        planner_actions = [decode_action_per_tick(ps, makespan) for ps in planner_segs]

    bpa = 7
    bpt = n * bpa
    buf = bytearray(bpt * makespan)
    step = 1.0 / action_cost

    # State codes: 0=idle (planned W), 1=F, 2=R, 3=C, 4=W due to delay,
    #              5=W due to F rejected (blocked by another agent).
    for t in range(makespan):
        for i in range(n):
            act = actions[i][t]
            if act == 'F':
                ang = D[i] * (math.pi / 2.0)
                R[i] -= math.sin(ang) * step
                C[i] += math.cos(ang) * step
            elif act == 'R':
                D[i] = (D[i] - step) % 4.0
            elif act == 'C':
                D[i] = (D[i] + step) % 4.0
            LAST_MOTION[i] = act
        # Record state.
        off_base = t * bpt
        for i in range(n):
            o = off_base + i * bpa
            row_fx = int(round(R[i] * 16))
            col_fx = int(round(C[i] * 16))
            dir_fx = int(round(D[i] * 16)) & 0xFF
            m = LAST_MOTION[i]
            if m == 'F':
                state = 1
            elif m == 'R':
                state = 2
            elif m == 'C':
                state = 3
            else:
                # Disambiguate W: delay > blocked > idle.
                in_delay = (delays_per_agent[i] is not None and
                             t in delays_per_agent[i])
                if in_delay:
                    state = 4
                elif (errors_per_agent[i] is not None and
                       t in errors_per_agent[i]):
                    state = 5
                else:
                    state = 0
            # Planner intent byte: same encoding as state (0=W, 1=F, 2=R, 3=C).
            # If plannerPaths missing, default to 0xFF (unknown) so viewer skips.
            planner_byte = 0xFF
            if planner_actions is not None:
                pm = planner_actions[i][t] if t < len(planner_actions[i]) else 'W'
                if pm == 'F': planner_byte = 1
                elif pm == 'R': planner_byte = 2
                elif pm == 'C': planner_byte = 3
                else: planner_byte = 0
            struct.pack_into('<HHBBB', buf, o,
                              row_fx & 0xFFFF, col_fx & 0xFFFF,
                              dir_fx, state, planner_byte)
    return buf


def simulate_agent(segs, makespan, action_cost, grid=None, rows=0, cols=0):
    """Per-tick (row, col, dir, prim, frac_byte). If grid given, F into a wall
    is rejected (no movement on primitive completion)."""
    out = [None] * makespan
    if not segs:
        return out
    row, col, d = segs[0]['row'], segs[0]['col'], segs[0]['dir']
    prim_act = None
    prim_cnt = 0
    prim_rejected = False
    for seg in segs:
        tick = seg['startTick']
        for act, dur in seg['actions']:
            for _ in range(dur):
                if tick >= makespan:
                    break
                # ВАЖНО: 'W' в actualPaths = intent W (executed wait),
                # но если primitive (F/R/C) был запущен ранее, ActionModel
                # форсирует продолжение через primitive_lock — counter
                # растёт независимо от intent. Поэтому W НЕ резетит
                # prim_act/prim_cnt. Эмпирически с w-reset 17% агентов
                # проходят сквозь стены, без — 0%.
                started_new = False
                if act != 'W':
                    if prim_act != act:
                        prim_act = act
                        prim_cnt = 0
                        started_new = True
                    prim_cnt += 1
                elif prim_act is not None:
                    prim_cnt += 1
                # При запуске F primitive: если dest — стена/oog, primitive
                # будет rejected на completion → НЕ интерполируем агента
                # в стену во время mid-primitive. Помечаем primitive как
                # "stuck" (prim_visible = W), агент рендерится статично.
                if started_new and prim_act == 'F' and grid is not None:
                    drr, dcc = dxdy(d)
                    nr, nc = row + drr, col + dcc
                    if not (0 <= nr < rows and 0 <= nc < cols and grid[nr][nc] == '.'):
                        prim_rejected = True
                    else:
                        prim_rejected = False
                elif started_new:
                    prim_rejected = False
                # Note: prim_rejected persists across ticks within the
                # same primitive (until next started_new or completion).
                frac = 0.0
                if prim_act and action_cost > 0 and not prim_rejected:
                    frac = min(1.0, prim_cnt / action_cost)
                visible_prim = prim_act if (prim_act and not prim_rejected) else 'W'
                out[tick] = (row, col, d, PRIM_NUM.get(visible_prim, 0),
                              int(frac * 255))
                # discrete commit at primitive completion
                if prim_act and prim_cnt >= action_cost:
                    if prim_act == 'F':
                        dr, dc = dxdy(d)
                        nr, nc = row + dr, col + dc
                        # Reject F into wall / out-of-grid (ActionModel block).
                        if grid is not None:
                            if 0 <= nr < rows and 0 <= nc < cols and grid[nr][nc] == '.':
                                row, col = nr, nc
                            # else: F rejected, stay put.
                        else:
                            row, col = nr, nc
                    elif prim_act == 'R':
                        d = (d + 1) & 3
                    elif prim_act == 'C':
                        d = (d + 3) & 3
                    prim_act = None
                    prim_cnt = 0
                tick += 1
            if tick >= makespan:
                break
    # fill any None with last known (or first available)
    last = None
    for t in range(makespan):
        if out[t] is None:
            if last is None:
                out[t] = (row, col, d, 0, 0)
            else:
                out[t] = last
        else:
            last = out[t]
    return out


def load_map_grid(path):
    with open(path) as f:
        lines = f.read().splitlines()
    # LoRR .map: "type ...", "height N", "width M", "map", then grid lines.
    rows = cols = 0
    grid_lines = []
    i = 0
    while i < len(lines):
        line = lines[i].strip()
        low = line.lower()
        if low.startswith('height'):
            try: rows = int(line.split()[-1])
            except: pass
        elif low.startswith('width'):
            try: cols = int(line.split()[-1])
            except: pass
        elif low == 'map':
            grid_lines = lines[i + 1: i + 1 + rows] if rows else lines[i + 1:]
            break
        i += 1
    if not grid_lines:
        # fallback: use whole file ignoring header
        grid_lines = [l for l in lines if l and not any(l.lower().startswith(p) for p in ('type', 'height', 'width', 'map'))]
        rows = len(grid_lines)
    if cols == 0 and grid_lines:
        cols = max(len(l) for l in grid_lines)
    # normalise: '@'/'T' = wall, '.' = free
    grid = []
    for line in grid_lines:
        line = line.ljust(cols)[:cols]
        grid.append(line)
    return rows, cols, grid


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out_json')
    ap.add_argument('map_file')
    ap.add_argument('out_dir')
    ap.add_argument('--max-ticks', type=int, default=0,
                     help='Cap output makespan (0 = use full makespan from JSON)')
    args = ap.parse_args()

    os.makedirs(args.out_dir, exist_ok=True)

    t0 = time.time()
    print(f'[precompute] reading {args.out_json}', file=sys.stderr)
    with open(args.out_json) as f:
        data = json.load(f)
    print(f'[precompute] parsed JSON in {time.time()-t0:.1f}s', file=sys.stderr)

    team_size = int(data['teamSize'])
    full_makespan = int(data['makespan'])
    action_cost = int(data.get('agentMaxCounter', 1) or 1)
    makespan = full_makespan if args.max_ticks <= 0 else min(args.max_ticks, full_makespan)

    rows, cols, grid = load_map_grid(args.map_file)
    print(f'[precompute] map {rows}x{cols} (cells={rows*cols})', file=sys.stderr)

    actual_paths = data.get('actualPaths') or []
    if len(actual_paths) != team_size:
        print(f'[precompute] WARN: actualPaths len {len(actual_paths)} != teamSize {team_size}', file=sys.stderr)
    starts = data.get('start') or []

    bytes_per_agent = 7
    bytes_per_tick = team_size * bytes_per_agent
    total_bytes = bytes_per_tick * makespan
    print(f'[precompute] makespan={makespan} agents={team_size} '
          f'bytes_per_tick={bytes_per_tick} total={total_bytes/1024/1024:.1f} MB',
          file=sys.stderr)

    # Pre-decode segments for all agents.
    per_agent_segs = []
    for a in range(team_size):
        path = actual_paths[a] if a < len(actual_paths) else None
        segs = parse_segments(path)
        if not segs and a < len(starts):
            s = starts[a]
            segs = [{'startTick': 0, 'row': int(s[0]), 'col': int(s[1]),
                      'dir': parse_dir(s[2]), 'actions': []}]
        per_agent_segs.append(segs)
    print(f'[precompute] parsed segments for {team_size} agents', file=sys.stderr)

    # Build per-agent delay-tick set and error-tick set.
    delays_per_agent = [set() for _ in range(team_size)]
    intervals_data = data.get('delayIntervals') or []
    for i, intervals in enumerate(intervals_data):
        if i >= team_size: break
        for iv in intervals:
            try:
                a = int(iv[0]); b = int(iv[1])
                for tt in range(a, b + 1):
                    delays_per_agent[i].add(tt)
            except (TypeError, ValueError, IndexError):
                continue
    errors_per_agent = [set() for _ in range(team_size)]
    for e in (data.get('errors') or []):
        try:
            tick = int(e[0]); agent = int(e[2])
            if 0 <= agent < team_size:
                errors_per_agent[agent].add(tick)
        except (TypeError, ValueError, IndexError):
            continue
    total_delays = sum(len(s) for s in delays_per_agent)
    total_errors = sum(len(s) for s in errors_per_agent)
    print(f'[precompute] delay-ticks total={total_delays}, blocked-F-ticks total={total_errors}',
          file=sys.stderr)
    # Parse plannerPaths so simulator can record planner-intent per tick.
    planner_paths = data.get('plannerPaths') or []
    planner_segs_list = []
    for i in range(team_size):
        p = planner_paths[i] if i < len(planner_paths) else None
        planner_segs_list.append(parse_segments(p) if p else [])

    rejections = {
        '_delays_per_agent': delays_per_agent,
        '_errors_per_agent': errors_per_agent,
        '_planner_segs': planner_segs_list,
    }

    t_sim = time.time()
    buf = simulate_all_agents(per_agent_segs, makespan, action_cost, grid, rows, cols,
                                rejections=rejections)
    print(f'[precompute] simulated all agents simultaneously in {time.time()-t_sim:.1f}s',
          file=sys.stderr)

    bin_path = os.path.join(args.out_dir, 'positions.bin')
    with open(bin_path, 'wb') as f:
        f.write(buf)
    print(f'[precompute] wrote {bin_path} ({os.path.getsize(bin_path)/1024/1024:.1f} MB)',
          file=sys.stderr)

    meta = {
        'agentCount': team_size,
        'makespan': makespan,
        'actionCost': action_cost,
        'rows': rows,
        'cols': cols,
        'bytesPerAgent': bytes_per_agent,
        'bytesPerTick': bytes_per_tick,
        'positionScale': 16,  # row_u16 / 16.0 = actual row (PlanViz-faithful float positions)
        'dirScale': 16,       # dir_u8 / 16.0 = actual dir in [0, 4)
        'mapName': os.path.basename(args.map_file),
        'sourceJson': os.path.realpath(args.out_json),
        'sourceMap': os.path.realpath(args.map_file),
        'map': grid,
    }

    # Build per-agent task timeline + tasks-by-id (compact for viewer).
    tasks_by_id = {}
    for t in (data.get('tasks') or []):
        if isinstance(t, list) and len(t) >= 3:
            tid = int(t[0])
            locs = t[2]
            # locs is flat [row1, col1, row2, col2, ...]
            tasks_by_id[str(tid)] = list(locs)

    agent_tasks = [[] for _ in range(team_size)]
    sched_data = data.get('actualSchedule') or []
    for i in range(team_size):
        if i >= len(sched_data):
            continue
        sched_str = sched_data[i]
        if not isinstance(sched_str, str):
            continue
        for entry in sched_str.split(','):
            entry = entry.strip()
            if not entry: continue
            try:
                tick_s, tid_s = entry.split(':')
                agent_tasks[i].append([int(tick_s), int(tid_s)])
            except ValueError:
                continue
        agent_tasks[i].sort()

    # Events: list of [tick, agent, task_id, type]. Type N = waypoint index N-1
    # visited at this tick (so 2-wp task: types 1+2; 3-wp: 1+2+3 etc.).
    agent_events = [[] for _ in range(team_size)]
    for e in (data.get('events') or []):
        try:
            if len(e) < 4: continue
            tick = int(e[0]); agent = int(e[1])
            tid = int(e[2]); etype = int(e[3])
            if 0 <= agent < team_size:
                agent_events[agent].append([tick, tid, etype])
        except (TypeError, ValueError, IndexError):
            continue
    for evs in agent_events:
        evs.sort()

    tasks_path = os.path.join(args.out_dir, 'tasks.json')
    with open(tasks_path, 'w') as f:
        json.dump({
            'agentTasks': agent_tasks,
            'agentEvents': agent_events,
            'tasksById': tasks_by_id,
        }, f, separators=(',', ':'))
    print(f'[precompute] wrote {tasks_path} ('
          f'{len(tasks_by_id)} tasks, {sum(len(t) for t in agent_tasks)} schedule entries, '
          f'{sum(len(e) for e in agent_events)} events)', file=sys.stderr)
    meta_path = os.path.join(args.out_dir, 'meta.json')
    with open(meta_path, 'w') as f:
        json.dump(meta, f, separators=(',', ':'))
    print(f'[precompute] wrote {meta_path}', file=sys.stderr)
    print(f'[precompute] total time {time.time()-t0:.1f}s', file=sys.stderr)


if __name__ == '__main__':
    main()
