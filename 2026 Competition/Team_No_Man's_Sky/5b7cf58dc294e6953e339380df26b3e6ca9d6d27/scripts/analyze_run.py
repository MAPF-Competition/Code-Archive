#!/usr/bin/env python3
"""Planner-agnostic метрики качества движения для lifelong MAPF.

Считает метрики только по out_*.json (+ input-problem для карты), без
знания какой планировщик/scheduler/executor использовался. Цель — при
сравнении двух прогонов видно кто "лучше ходит", а не только кто больше
задач закрыл.

CLI:
    python3 analyze_run.py OUT_JSON [--problem INPUT_JSON] [--csv]

Если запускать из кода:
    from analyze_run import analyze_run
    metrics = analyze_run(out_json_path, problem_json_path)  # -> dict[str, float|int]
"""
from __future__ import annotations

import argparse
import json
import math
import re
import statistics
import sys
from pathlib import Path
from typing import Any, Optional


CHUNK_RE = re.compile(r"\[\(([^)]+)\):\(([^)]*)\)\]")
ACTION_RE = re.compile(r"([FRCWT])\s+(\d+)")

# orientation: 0=east, 1=south, 2=west, 3=north
DIR_DROW = (0, 1, 0, -1)
DIR_DCOL = (1, 0, -1, 0)


# ----------------------------- парсинг -----------------------------


def parse_agent_path(path_str: str) -> list[tuple[int, int, int, int, int, list[tuple[str, int]]]]:
    """Раскладывает строку actualPaths[agent] в список chunk'ов.

    Каждый chunk = (start_tick, row, col, orient, counter, segments).
    segments = [(action_char, duration), ...].
    """
    chunks: list = []
    for m in CHUNK_RE.finditer(path_str):
        parts = m.group(1).split(",")
        snap = (int(parts[0]), int(parts[1]), int(parts[2]), int(parts[3]), int(parts[4]))
        segs = [(ch, int(d)) for ch, d in ACTION_RE.findall(m.group(2))]
        chunks.append((*snap, segs))
    return chunks


def expand_actions(chunks: list, makespan: int) -> list[str]:
    """Разворачивает chunk'и в массив [makespan] посимвольных действий.

    Отсутствующие хвостовые тики заполняются 'W' (wait), чтобы длина = makespan.
    """
    actions = ["W"] * makespan
    for chunk in chunks:
        t = chunk[0]
        for action, dur in chunk[5]:
            for _ in range(dur):
                if 0 <= t < makespan:
                    actions[t] = action
                t += 1
                if t >= makespan:
                    break
            if t >= makespan:
                break
    return actions


_ORIENT_CHAR = {"E": 0, "S": 1, "W": 2, "N": 3}


def _parse_start(start_entry) -> tuple[int, int, int]:
    if not isinstance(start_entry, (list, tuple)) or len(start_entry) < 3:
        return 0, 0, 0
    r = int(start_entry[0])
    c = int(start_entry[1])
    o_raw = start_entry[2]
    if isinstance(o_raw, str):
        o = _ORIENT_CHAR.get(o_raw.upper(), 0)
    else:
        o = int(o_raw) % 4
    return r, c, o


def reconstruct_trajectory(
    chunks: list,
    start_row: int,
    start_col: int,
    start_orient: int,
    max_counter: int,
    makespan: int,
) -> dict[str, Any]:
    """Честная симуляция ActionModelWithRotate — воспроизводит позицию, ориентацию,
    counter и current_action на каждом тике симуляции.

    Возвращает:
      - cum_steps: [makespan+1] кумулятивное число завершённых F-шагов (= переходов клеток)
      - cell_visits: dict[(r,c) -> int] — сколько раз агент въезжал в клетку (+1 старт)
      - max_stuck_run: максимальная серия тиков без смены клетки
      - position_at_end: (r, c) позиция в конце симуляции
    """
    cum_steps = [0] * (makespan + 1)
    cell_visits: dict[tuple[int, int], int] = {}

    row, col, orient = start_row, start_col, start_orient
    counter = 0
    current = "NA"
    cell_visits[(row, col)] = 1
    stuck_run = 0
    max_stuck_run = 0

    t = 0
    steps_completed = 0
    for chunk in chunks:
        t = chunk[0]
        for action, dur in chunk[5]:
            for _ in range(dur):
                if t >= makespan:
                    break
                cum_steps[t] = steps_completed

                executed = action
                if counter > 0 and current != "NA":
                    if action == "W":
                        # pause: state unchanged, tick passes
                        t += 1
                        stuck_run += 1
                        if stuck_run > max_stuck_run:
                            max_stuck_run = stuck_run
                        continue
                    executed = current

                moved = False
                if executed == "F":
                    counter += 1
                    if counter >= max_counter:
                        counter = 0
                        row += DIR_DROW[orient]
                        col += DIR_DCOL[orient]
                        current = "NA"
                        cell_visits[(row, col)] = cell_visits.get((row, col), 0) + 1
                        steps_completed += 1
                        moved = True
                    else:
                        current = "F"
                elif executed == "R":
                    counter += 1
                    if counter >= max_counter:
                        counter = 0
                        orient = (orient + 1) % 4
                        current = "NA"
                    else:
                        current = "R"
                elif executed == "C":
                    counter += 1
                    if counter >= max_counter:
                        counter = 0
                        orient = (orient - 1) % 4
                        if orient < 0:
                            orient = 3
                        current = "NA"
                    else:
                        current = "C"
                else:  # W (counter==0), T, NA
                    current = "NA"
                t += 1
                if moved:
                    stuck_run = 0
                else:
                    stuck_run += 1
                    if stuck_run > max_stuck_run:
                        max_stuck_run = stuck_run
            if t >= makespan:
                break
        if t >= makespan:
            break

    for i in range(t, makespan + 1):
        cum_steps[i] = steps_completed

    return {
        "cum_steps": cum_steps,
        "cell_visits": cell_visits,
        "max_stuck_run": max_stuck_run,
        "position_at_end": (row, col),
    }


# ----------------------------- утилиты -----------------------------


def percentile(values: list[float], p: float) -> float:
    if not values:
        return float("nan")
    xs = sorted(values)
    if len(xs) == 1:
        return float(xs[0])
    k = (len(xs) - 1) * (p / 100.0)
    lo = math.floor(k)
    hi = math.ceil(k)
    if lo == hi:
        return float(xs[int(k)])
    return float(xs[lo] + (xs[hi] - xs[lo]) * (k - lo))


def mean_safe(values: list[float]) -> float:
    return float(statistics.mean(values)) if values else float("nan")


def stdev_safe(values: list[float]) -> float:
    return float(statistics.pstdev(values)) if len(values) >= 1 else float("nan")


def gini(values: list[float]) -> float:
    """Gini по неотрицательным значениям. 0 = равенство, 1 = монополия."""
    vs = [v for v in values if v is not None and v >= 0]
    if not vs or sum(vs) == 0:
        return 0.0
    n = len(vs)
    vs_sorted = sorted(vs)
    cumsum = sum((i + 1) * v for i, v in enumerate(vs_sorted))
    return float((2 * cumsum) / (n * sum(vs_sorted)) - (n + 1) / n)


def location_rowcol(loc: int, cols: int) -> tuple[int, int]:
    return loc // cols, loc % cols


# ----------------------------- карта -----------------------------


def load_map(problem_json_path: Path) -> tuple[int, int, list[list[bool]]]:
    """Возвращает (rows, cols, free) карты из problem-файла.

    `free[r][c] = True` ⇔ клетка (r,c) проходима. Препятствия в .map:
    '.' — свободно, '@'/'T' — непроходимо.
    """
    data = json.loads(problem_json_path.read_text(encoding="utf-8"))
    map_rel = data.get("mapFile")
    if not map_rel:
        return 0, 0, []
    map_path = problem_json_path.parent / map_rel
    try:
        raw = map_path.read_text(encoding="utf-8").splitlines()
    except OSError:
        return 0, 0, []
    rows = cols = 0
    body_start = 0
    for i, line in enumerate(raw):
        s = line.strip()
        if s.startswith("height"):
            rows = int(s.split()[1])
        elif s.startswith("width"):
            cols = int(s.split()[1])
        elif s == "map":
            body_start = i + 1
            break
    free: list[list[bool]] = []
    for r in range(rows):
        idx = body_start + r
        if idx >= len(raw):
            free.append([False] * cols)
            continue
        line = raw[idx]
        row_cells = [False] * cols
        for c in range(cols):
            ch = line[c] if c < len(line) else "@"
            row_cells[c] = (ch == ".")
        free.append(row_cells)
    return rows, cols, free


def bfs_shortest_cells(free: list[list[bool]], start: tuple[int, int],
                       goal: tuple[int, int]) -> int:
    """Число свободных клеток на кратчайшем пути start → goal (4-connected, no agents).

    Результат — количество **шагов F**, т.е. клеток пройдено (не считая start).
    Возвращает -1 если goal недостижим. Если start == goal → 0.
    """
    if start == goal:
        return 0
    rows = len(free)
    cols = len(free[0]) if rows else 0
    sr, sc = start
    gr, gc = goal
    if not (0 <= sr < rows and 0 <= sc < cols and 0 <= gr < rows and 0 <= gc < cols):
        return -1
    if not free[sr][sc] or not free[gr][gc]:
        return -1
    dist = [[-1] * cols for _ in range(rows)]
    dist[sr][sc] = 0
    queue = [(sr, sc)]
    head = 0
    while head < len(queue):
        r, c = queue[head]
        head += 1
        d = dist[r][c]
        for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            nr, nc = r + dr, c + dc
            if 0 <= nr < rows and 0 <= nc < cols and free[nr][nc] and dist[nr][nc] == -1:
                dist[nr][nc] = d + 1
                if (nr, nc) == (gr, gc):
                    return d + 1
                queue.append((nr, nc))
    return -1


# ----------------------------- метрики -----------------------------


def _task_locs_count(task_entry: list) -> int:
    """В JSON locations хранятся как плоский массив row0,col0,row1,col1,... —
    TaskManager::to_json делит каждую location на row и col."""
    arr = task_entry[2] if len(task_entry) >= 3 else []
    return len(arr) // 2


def _task_loc_rowcol(task_entry: list, seq_one_based: int) -> tuple[int, int]:
    arr = task_entry[2]
    idx = 2 * (seq_one_based - 1)
    return int(arr[idx]), int(arr[idx + 1])


def metrics_task_service_time(tasks: list, events: list) -> dict[str, float]:
    """Task service time = t_completed − t_revealed.

    Задача завершена ⇔ max seq_id в events для этой задачи == число локаций.
    """
    revealed: dict[int, int] = {}
    locs_len: dict[int, int] = {}
    for t in tasks:
        tid, t_rev = t[0], t[1]
        revealed[tid] = t_rev
        locs_len[tid] = _task_locs_count(t)

    last_seq: dict[int, int] = {}
    last_t: dict[int, int] = {}
    first_t: dict[int, int] = {}
    for ev in events:
        t, agent, tid, seq = ev[0], ev[1], ev[2], ev[3]
        if tid not in first_t:
            first_t[tid] = t
        if seq > last_seq.get(tid, -1):
            last_seq[tid] = seq
            last_t[tid] = t

    tst: list[float] = []
    tst_inflight: list[float] = []
    for tid, t_rev in revealed.items():
        expected = locs_len[tid]
        if last_seq.get(tid, 0) == expected and expected > 0:
            tst.append(float(last_t[tid] - t_rev))
            tst_inflight.append(float(last_t[tid] - first_t[tid]))

    return {
        "tst_p90": percentile(tst, 90),
        "tst_inflight_p90": percentile(tst_inflight, 90),
    }


def _metrics_queue_depth_unused(tasks: list, events: list, makespan: int) -> dict[str, float]:
    """Выпилено: на lifelong-сценарии `numTasksReveal × teamSize` держится
    константой в пуле, поэтому queue_depth_* не имеет разброса между
    прогонами. Оставлено для справки, из analyze_run больше не вызывается.
    """
    if makespan <= 0:
        return {"queue_depth_max": 0, "queue_depth_end": 0, "queue_depth_slope_q4": 0.0}

    revealed_per_tick = [0] * (makespan + 1)
    for t in tasks:
        t_rev = t[1]
        if 0 <= t_rev <= makespan:
            revealed_per_tick[t_rev] += 1

    locs_len = {t[0]: _task_locs_count(t) for t in tasks}
    last_seq: dict[int, int] = {}
    last_t: dict[int, int] = {}
    for ev in events:
        t, agent, tid, seq = ev[0], ev[1], ev[2], ev[3]
        if seq > last_seq.get(tid, -1):
            last_seq[tid] = seq
            last_t[tid] = t
    completed_per_tick = [0] * (makespan + 1)
    for tid, seq in last_seq.items():
        if seq == locs_len.get(tid, -1):
            ct = last_t[tid]
            if 0 <= ct <= makespan:
                completed_per_tick[ct] += 1

    queue: list[int] = []
    cum_r = cum_c = 0
    for t in range(makespan + 1):
        cum_r += revealed_per_tick[t]
        cum_c += completed_per_tick[t]
        queue.append(cum_r - cum_c)

    start_q4 = (3 * makespan) // 4
    xs = list(range(start_q4, makespan + 1))
    ys = queue[start_q4:makespan + 1]
    slope = 0.0
    if len(xs) > 1:
        mx = sum(xs) / len(xs)
        my = sum(ys) / len(ys)
        num = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
        den = sum((x - mx) ** 2 for x in xs)
        if den > 0:
            slope = num / den

    return {
        "queue_depth_max": float(max(queue)) if queue else 0.0,
        "queue_depth_end": float(queue[-1]) if queue else 0.0,
        "queue_depth_slope_q4": float(slope),
    }


def metrics_throughput_dynamics(tasks: list, events: list, makespan: int) -> dict[str, float]:
    """Thr по квартилям + CV по окнам 100 тиков."""
    if makespan <= 0:
        return {"thr_q4_q1": float("nan"), "thr_cv": float("nan")}

    locs_len = {t[0]: _task_locs_count(t) for t in tasks}
    last_seq: dict[int, int] = {}
    last_t: dict[int, int] = {}
    for ev in events:
        t, agent, tid, seq = ev[0], ev[1], ev[2], ev[3]
        if seq > last_seq.get(tid, -1):
            last_seq[tid] = seq
            last_t[tid] = t
    completions = [last_t[tid] for tid, seq in last_seq.items()
                   if seq == locs_len.get(tid, -1)]

    def count_in(lo: int, hi: int) -> int:
        return sum(1 for t in completions if lo <= t < hi)

    q = makespan // 4
    thr_q1 = count_in(0, q) / max(q, 1)
    thr_q4 = count_in(3 * q, makespan) / max(makespan - 3 * q, 1)
    ratio = (thr_q4 / thr_q1) if thr_q1 > 0 else float("nan")

    window = 100
    bins = [0] * ((makespan // window) + 1)
    for t in completions:
        idx = t // window
        if 0 <= idx < len(bins):
            bins[idx] += 1
    cv = float("nan")
    if len(bins) >= 2 and sum(bins) > 0:
        m = mean_safe([float(b) for b in bins])
        sd = stdev_safe([float(b) for b in bins])
        if m > 0:
            cv = sd / m

    return {
        "thr_q4_q1": float(ratio) if ratio == ratio else float("nan"),
        "thr_cv": float(cv),
    }


def metrics_path_suboptimality(
    tasks: list, events: list, cum_steps: dict[int, list[int]],
    free: list[list[bool]],
) -> dict[str, float]:
    """Для каждой пары последовательных подзадач (seq=k → k+1) в рамках одного task_id:
    prev_loc = locations[k-1], curr_loc = locations[k].
    Считаем число реально пройденных клеток (cum_steps) в интервале (t_prev, t_curr]
    и делим на **BFS shortest path** (настоящий минимум с учётом препятствий карты,
    без других агентов). Ratio >1.0 — агент сделал детур относительно одиночного
    оптимума. Ratio = 1.0 → агент ехал по shortest path.
    """
    tasks_by_id: dict[int, list] = {t[0]: t for t in tasks}
    by_task: dict[int, list[tuple[int, int, int]]] = {}
    for ev in events:
        t, agent, tid, seq = ev[0], ev[1], ev[2], ev[3]
        by_task.setdefault(tid, []).append((t, seq, agent))

    bfs_cache: dict[tuple[tuple[int, int], tuple[int, int]], int] = {}
    have_map = bool(free) and bool(free[0]) if free else False

    def shortest(a: tuple[int, int], b: tuple[int, int]) -> int:
        if not have_map:
            return abs(a[0] - b[0]) + abs(a[1] - b[1])
        key = (a, b) if a <= b else (b, a)
        cached = bfs_cache.get(key)
        if cached is not None:
            return cached
        d = bfs_shortest_cells(free, a, b)
        if d < 0:
            d = abs(a[0] - b[0]) + abs(a[1] - b[1])
        bfs_cache[key] = d
        return d

    ratios: list[float] = []
    detours_total = 0
    lower_bound_total = 0
    unreachable = 0
    for tid, evs in by_task.items():
        evs.sort()
        task_entry = tasks_by_id.get(tid)
        if task_entry is None:
            continue
        n_locs = _task_locs_count(task_entry)
        for i in range(1, len(evs)):
            t_prev, seq_prev, agent_prev = evs[i - 1]
            t_curr, seq_curr, agent_curr = evs[i]
            if agent_prev != agent_curr:
                continue
            if seq_curr != seq_prev + 1:
                continue
            if seq_prev < 1 or seq_curr > n_locs:
                continue
            prev_rc = _task_loc_rowcol(task_entry, seq_prev)
            curr_rc = _task_loc_rowcol(task_entry, seq_curr)
            lb = shortest(prev_rc, curr_rc)
            if lb <= 0:
                unreachable += 1
                continue
            steps_arr = cum_steps.get(agent_curr)
            if steps_arr is None:
                continue
            t_prev_idx = max(0, min(t_prev, len(steps_arr) - 1))
            t_curr_idx = max(0, min(t_curr, len(steps_arr) - 1))
            steps_used = steps_arr[t_curr_idx] - steps_arr[t_prev_idx]
            if steps_used <= 0:
                continue
            ratios.append(steps_used / lb)
            detours_total += max(0, steps_used - lb)
            lower_bound_total += lb

    return {
        "path_subopt_p90": percentile(ratios, 90),
        "detour_ratio_global": float(detours_total / lower_bound_total) if lower_bound_total > 0 else float("nan"),
    }


def metrics_action_mix(agent_paths: dict[int, list]) -> dict[str, float]:
    """Rotation overhead и общий F/R/C/W/T."""
    tot = {"F": 0, "R": 0, "C": 0, "W": 0, "T": 0}
    for _, chunks in agent_paths.items():
        for chunk in chunks:
            for action, dur in chunk[5]:
                if action in tot:
                    tot[action] += dur
    rot = tot["R"] + tot["C"]
    rot_over = (rot / tot["F"]) if tot["F"] > 0 else float("nan")
    total = sum(tot.values())
    return {
        "rotation_overhead": float(rot_over),
        "motion_ratio": float(tot["F"] / total) if total > 0 else 0.0,
    }


def metrics_dead_ticks(actions_by_agent: dict[int, list[str]], makespan: int) -> dict[str, float]:
    """dead_tick_fraction = доля тиков, где ни один агент не делает F (система встала)."""
    if not actions_by_agent or makespan <= 0:
        return {"dead_tick_fraction": 0.0}
    dead = 0
    for t in range(makespan):
        f_count = 0
        for acts in actions_by_agent.values():
            if t < len(acts) and acts[t] == "F":
                f_count += 1
                break
        if f_count == 0:
            dead += 1
    return {"dead_tick_fraction": float(dead / makespan)}


def metrics_agent_util(agent_paths: dict[int, list], makespan: int) -> dict[str, float]:
    """util_std = разброс утилизации (F+R+C)/makespan между агентами.

    Низко = все работают одинаково, высоко = кто-то пашет, кто-то стоит.
    """
    utils: list[float] = []
    for _, chunks in agent_paths.items():
        active = 0
        for chunk in chunks:
            for action, dur in chunk[5]:
                if action in ("F", "R", "C"):
                    active += dur
        utils.append(active / makespan if makespan > 0 else 0.0)
    return {
        "util_std": stdev_safe(utils),
    }


def metrics_fairness(events: list, tasks: list, team_size: int) -> dict[str, float]:
    """Gini по числу завершённых задач на агента + % агентов с 0 задач."""
    locs_len = {t[0]: _task_locs_count(t) for t in tasks}
    last_seq: dict[int, int] = {}
    last_agent: dict[int, int] = {}
    for ev in events:
        t, agent, tid, seq = ev[0], ev[1], ev[2], ev[3]
        if seq > last_seq.get(tid, -1):
            last_seq[tid] = seq
            last_agent[tid] = agent
    per_agent = [0] * team_size
    for tid, seq in last_seq.items():
        if seq == locs_len.get(tid, -1):
            a = last_agent[tid]
            if 0 <= a < team_size:
                per_agent[a] += 1
    zero = sum(1 for x in per_agent if x == 0)
    return {
        "zero_task_pct": float(zero / team_size * 100.0) if team_size > 0 else 0.0,
    }


def metrics_stuck(trajectories: dict[int, dict], makespan: int) -> dict[str, float]:
    """Stuck-run = максимальная серия тиков без перехода агента в новую клетку.

    max_stuck_p99 / max_stuck_max по агентам. Ловит soft-deadlock: агент долго
    крутится / ждёт / стоит в пробке.
    """
    if not trajectories or makespan <= 0:
        return {"stuck_agent_pct_500t": 0.0}
    per_agent = [float(tr.get("max_stuck_run", 0)) for tr in trajectories.values()]
    threshold = min(500.0, makespan * 0.25)
    stuck_pct = 100.0 * sum(1 for v in per_agent if v >= threshold) / len(per_agent)
    return {"stuck_agent_pct_500t": stuck_pct}


def metrics_hotspot(trajectories: dict[int, dict], map_cells: int) -> dict[str, float]:
    """По всем cell-entries из реконструированных траекторий считаем посещения клеток.

    Cell-entry = каждый раз, когда агент въезжает в новую клетку (+1 стартовая).
    Это "flow through cells" — показывает, насколько равномерно разведены потоки.
    """
    counts: dict[tuple[int, int], int] = {}
    for _, tr in trajectories.items():
        visits = tr.get("cell_visits", {})
        for cell, c in visits.items():
            counts[cell] = counts.get(cell, 0) + c
    vals = list(counts.values())
    if not vals:
        return {"hotspot_p95_ratio": float("nan")}
    mean_v = sum(vals) / len(vals)
    p95_v = percentile([float(v) for v in vals], 95)
    return {
        "hotspot_p95_ratio": float(p95_v / mean_v) if mean_v > 0 else float("nan"),
    }


def metrics_congestion_wait(actions_by_agent: dict[int, list[str]],
                             delay_intervals: list,
                             makespan: int) -> dict[str, float]:
    """Делим W-тики на: delay-induced (симулятор его форсит) и congestion-induced
    (алгоритм вынужден ждать). Последнее — чистая вина планировщика.
    """
    if not actions_by_agent or makespan <= 0:
        return {"congestion_share_of_wait": float("nan")}

    total_wait_ticks = 0
    delay_induced = 0
    for agent_id, acts in actions_by_agent.items():
        intervals = delay_intervals[agent_id] if agent_id < len(delay_intervals) else []
        delay_set = set()
        for iv in intervals:
            if len(iv) >= 2:
                for t in range(max(0, iv[0]), min(makespan, iv[1])):
                    delay_set.add(t)
        for t, a in enumerate(acts):
            if a in ("W", "T"):
                total_wait_ticks += 1
                if t in delay_set:
                    delay_induced += 1
    congestion = total_wait_ticks - delay_induced
    return {
        "congestion_share_of_wait": float(congestion / total_wait_ticks) if total_wait_ticks > 0 else float("nan"),
    }


# ----------------------------- wait-heatmap -----------------------------


def accumulate_traffic_heatmaps(
    chunks: list,
    start_row: int,
    start_col: int,
    start_orient: int,
    max_counter: int,
    makespan: int,
    heatmaps: dict[str, list[list[int]]],
) -> None:
    """Для одного агента обновляет 4 heatmap'а одновременно (один проход
    по chunks):

      - ``"wait"``    — тики с действием W или T (агент стоит без движения).
      - ``"visit"``   — все тики (где бы агент ни был; baseline для
        congestion-density).
      - ``"forward"`` — тики, где агент завершает F-сегмент (counter →
        max_counter), отметка в *исходной* клетке (откуда выехал).
      - ``"rotate"``  — тики, где агент завершает R или C сегмент.

    Все 4 grid'а должны иметь одинаковый размер rows × cols. Walls
    проставляются вызывающей стороной (см. ``build_traffic_heatmaps``).
    """
    row, col, orient = start_row, start_col, start_orient
    counter = 0
    current = "NA"
    rows = len(heatmaps["wait"])
    cols = len(heatmaps["wait"][0]) if rows else 0

    def inc(name: str, r: int, c: int) -> None:
        if 0 <= r < rows and 0 <= c < cols:
            heatmaps[name][r][c] += 1

    t = 0
    for chunk in chunks:
        t = chunk[0]
        for action, dur in chunk[5]:
            for _ in range(dur):
                if t >= makespan:
                    break

                # Visit heatmap: каждый тик считаем визитом текущей клетки.
                inc("visit", row, col)

                executed = action
                if counter > 0 and current != "NA":
                    if action == "W":
                        inc("wait", row, col)
                        t += 1
                        continue
                    executed = current

                if executed == "F":
                    counter += 1
                    if counter >= max_counter:
                        counter = 0
                        # Forward completion: отметка в исходной клетке (откуда
                        # выехал) — там и был наработан F-сегмент.
                        inc("forward", row, col)
                        row += DIR_DROW[orient]
                        col += DIR_DCOL[orient]
                        current = "NA"
                    else:
                        current = "F"
                elif executed == "R":
                    counter += 1
                    if counter >= max_counter:
                        counter = 0
                        inc("rotate", row, col)
                        orient = (orient + 1) % 4
                        current = "NA"
                    else:
                        current = "R"
                elif executed == "C":
                    counter += 1
                    if counter >= max_counter:
                        counter = 0
                        inc("rotate", row, col)
                        orient = (orient - 1) % 4
                        if orient < 0:
                            orient = 3
                        current = "NA"
                    else:
                        current = "C"
                else:  # W (counter==0), T, NA
                    inc("wait", row, col)
                    current = "NA"
                t += 1
            if t >= makespan:
                break
        if t >= makespan:
            break


TRAFFIC_HEATMAP_NAMES = ("wait", "visit", "forward", "rotate")


def build_traffic_heatmaps(
    out_json_path: Optional[Path],
    problem_json_path: Optional[Path] = None,
    *,
    data: Optional[dict] = None,
    free: Optional[list[list[bool]]] = None,
) -> tuple[dict[str, list[list[int]]], list[list[bool]]]:
    """Возвращает (heatmaps, free), где:
      - heatmaps — dict из 4 grid'ов: ``"wait"``, ``"visit"``, ``"forward"``,
        ``"rotate"``. Каждый — суммарный счётчик по всем агентам.
      - free[r][c] — свободна ли клетка по карте (True=free, False=wall).

    Если карту прочитать не удалось — free будет пустым, heatmaps тоже пустыми
    (пустой dict).

    ``data`` — уже распаршенный out_*.json (если передан, json.loads НЕ зовётся
    повторно — оптимизация для simulate_cell в benchmark.py, который уже
    распарсил тот же файл).

    ``free`` — уже загруженная map mask (если передана, load_map(problem_json_path)
    НЕ зовётся повторно).
    """
    if data is None:
        if out_json_path is None:
            return {}, []
        data = json.loads(Path(out_json_path).read_text(encoding="utf-8"))
    makespan = int(data.get("makespan", 0))
    max_counter = int(data.get("agentMaxCounter", 10)) or 10
    actual_paths = data.get("actualPaths", []) or []
    starts = data.get("start", []) or []

    if free is None:
        rows, cols, loaded_free = (0, 0, [])
        if problem_json_path is not None:
            rows, cols, loaded_free = load_map(Path(problem_json_path))
        free = loaded_free
    else:
        rows = len(free)
        cols = len(free[0]) if rows else 0
    if rows <= 0 or cols <= 0:
        return {}, []

    heatmaps: dict[str, list[list[int]]] = {
        name: [[0] * cols for _ in range(rows)]
        for name in TRAFFIC_HEATMAP_NAMES
    }
    for agent_id, path_str in enumerate(actual_paths):
        if not isinstance(path_str, str) or not path_str:
            continue
        chunks = parse_agent_path(path_str)
        start_entry = starts[agent_id] if agent_id < len(starts) else [0, 0, "E"]
        sr, sc, so = _parse_start(start_entry)
        accumulate_traffic_heatmaps(
            chunks, sr, sc, so, max_counter, makespan, heatmaps,
        )
    return heatmaps, free


# Градиент плотности для wait-heatmap: индекс 0..N-1 → визуально растущая
# "тяжесть" символа (где N = len(HEATMAP_CHARS)). Пустой символ в 0 делает
# холодные зоны фоном, горячие клетки (▓, █) сразу бросаются в глаза
# сплошной заливкой. @ намеренно не используем — он занят стенами.
# Требует monospace-шрифт с поддержкой Unicode block-elements
# (U+2591..U+2588) — есть во всех современных терминалах и редакторах.
HEATMAP_CHARS = " \u00b7+x\u2592\u2593\u2588"


def render_wait_heatmap(
    heatmap: list[list[int]],
    free: list[list[bool]],
    palette: str = HEATMAP_CHARS,
) -> list[str]:
    """Приводит heatmap к виду [rows строк по cols символов], где:
      - ``@`` — стена;
      - ``palette[0..N-1]`` — бакеты "стояния" по логарифмической шкале
        (N = len(palette)). Лог-шкала устойчива к одиночным выбросам: если
        одна клетка в разы горячее остальных, шкала всё равно показывает
        осмысленную картину.

    По умолчанию ``palette = " ·+x▒▓█"`` — 7 уровней Unicode-градиента от
    пустого (холодного) к сплошному блоку (пиковый затор).
    """
    if len(palette) < 2:
        raise ValueError(f"palette must have ≥2 chars, got {len(palette)}")
    max_bucket = len(palette) - 1
    rows = len(heatmap)
    cols = len(heatmap[0]) if rows else 0
    if rows == 0 or cols == 0:
        return []

    max_count = 0
    for r in range(rows):
        for c in range(cols):
            if free and r < len(free) and c < len(free[r]) and not free[r][c]:
                continue
            if heatmap[r][c] > max_count:
                max_count = heatmap[r][c]

    log_max = math.log1p(max_count) if max_count > 0 else 0.0

    out: list[str] = []
    for r in range(rows):
        row_chars = []
        for c in range(cols):
            is_wall = free and r < len(free) and c < len(free[r]) and not free[r][c]
            if is_wall:
                row_chars.append('@')
                continue
            count = heatmap[r][c]
            if count <= 0 or log_max <= 0.0:
                row_chars.append(palette[0])
                continue
            bucket = int(round(max_bucket * math.log1p(count) / log_max))
            if bucket < 0:
                bucket = 0
            elif bucket > max_bucket:
                bucket = max_bucket
            row_chars.append(palette[bucket])
        out.append("".join(row_chars))
    return out


# Палитра percentile-based heatmap-PNG. 5 уровней:
#   ≤P5 — green   (≤5% от ненулевого диапазона)
#   ≤P20 — yellow
#   ≤P50 — orange
#   ≤P80 — red
#   ≤max — purple (95-100%)
# Walls — чёрные. Используется в ``write_traffic_heatmap_pngs``.
#
# Перцентили считаются НАД положительными counts (cells с count==0 и walls
# в percentile-выборку не входят) — это даёт устойчивость к большому числу
# пустых клеток на разреженных картах. Cells с count==0 окрашиваются в
# самый "холодный" цвет (green).
HEATMAP_PNG_COLORS = ["#2ca02c", "#ffd700", "#ff7f0e", "#d62728", "#9467bd"]
HEATMAP_PNG_LABELS = ["≤P5", "P5–P20", "P20–P50", "P50–P80", "P80–P100"]
HEATMAP_PNG_PERCENTILES = (5, 20, 50, 80)  # boundaries between buckets


def _percentile_boundaries(values, percentiles) -> list[float]:
    """Возвращает [P_low, b1, b2, ..., P_max] для BoundaryNorm.

    values — flat numeric, percentiles — например (5, 20, 50, 80).
    Если values пустой / все нули — fallback на равномерные boundaries [0,1,2,3,4,5].
    """
    import numpy as np

    arr = np.asarray([v for v in values if v > 0], dtype=float)
    if arr.size == 0:
        return [float(i) for i in range(len(percentiles) + 2)]
    lo = 0.0
    hi = float(arr.max())
    bs = [float(np.percentile(arr, p)) for p in percentiles]
    # Гарантируем монотонность (perсентиль может совпасть с lo/hi на разреженных
    # данных). BoundaryNorm требует strict-increasing границ; если две соседних
    # совпадают — раздвигаем их на eps.
    pts = [lo] + bs + [hi]
    eps = max(hi * 1e-9, 1e-9)
    for i in range(1, len(pts)):
        if pts[i] <= pts[i - 1]:
            pts[i] = pts[i - 1] + eps
    return pts


def write_traffic_heatmap_pngs(
    out_json_path: Optional[Path],
    problem_json_path: Optional[Path],
    base_path: Path,
    *,
    data: Optional[dict] = None,
    free: Optional[list[list[bool]]] = None,
    cell_px: int = 6,
) -> dict[str, bool]:
    """Строит 4 traffic-heatmap'а (wait / visit / forward / rotate) и пишет
    каждый в PNG с цветовой шкалой percentile-based:

      - ``base_path-wait.png``
      - ``base_path-visit.png``
      - ``base_path-forward.png``
      - ``base_path-rotate.png``

    ``data`` / ``free`` — опциональные уже распаршенные out_json + map mask;
    если переданы, json.loads / load_map повторно НЕ вызываются. См.
    ``build_traffic_heatmaps``.

    Палитра: HEATMAP_PNG_COLORS на percentiles HEATMAP_PNG_PERCENTILES.
    Walls — чёрные, cells вне cells грида (0,0) — белые. PNG сразу годится для
    глаз; промежуточный .txt НЕ пишется.

    Возвращает dict[name → success].
    """
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib.colors import BoundaryNorm, ListedColormap
        import numpy as np
    except ImportError as ex:
        sys.stderr.write(f"matplotlib/numpy required for PNG heatmaps: {ex}\n")
        return {name: False for name in TRAFFIC_HEATMAP_NAMES}

    heatmaps, free = build_traffic_heatmaps(
        out_json_path, problem_json_path, data=data, free=free,
    )
    result: dict[str, bool] = {}
    if not heatmaps or not free:
        return {name: False for name in TRAFFIC_HEATMAP_NAMES}

    cmap = ListedColormap(HEATMAP_PNG_COLORS)
    cmap.set_bad(color="black")  # walls

    rows = len(free)
    cols = len(free[0]) if rows else 0
    walls_np = np.array(free, dtype=bool) == False  # True = wall

    base_path.parent.mkdir(parents=True, exist_ok=True)

    for name, hmap in heatmaps.items():
        arr = np.array(hmap, dtype=float)
        if arr.shape != (rows, cols):
            result[name] = False
            continue
        # Маскируем стены → cmap.set_bad → чёрные.
        arr_masked = np.where(walls_np, np.nan, arr)
        # Percentile boundaries по non-wall, positive counts.
        flat_pos = arr[~walls_np]
        boundaries = _percentile_boundaries(flat_pos, HEATMAP_PNG_PERCENTILES)
        norm = BoundaryNorm(boundaries, ncolors=len(HEATMAP_PNG_COLORS), clip=True)

        fig_w = max(4.0, cols * cell_px / 100.0)
        fig_h = max(3.0, rows * cell_px / 100.0)
        fig, ax = plt.subplots(figsize=(fig_w, fig_h), dpi=100)
        im = ax.imshow(
            arr_masked,
            cmap=cmap,
            norm=norm,
            interpolation="nearest",
            aspect="equal",
        )
        ax.set_title(f"{name}-heatmap: {base_path.name}", fontsize=10)
        ax.set_xticks([])
        ax.set_yticks([])
        cbar = fig.colorbar(im, ax=ax, fraction=0.046, pad=0.04)
        # Tick label по центру каждого bin'а с реальными границами.
        bin_centers = [
            (boundaries[i] + boundaries[i + 1]) / 2.0
            for i in range(len(HEATMAP_PNG_COLORS))
        ]
        cbar.set_ticks(bin_centers)
        tick_labels = []
        for i, lbl in enumerate(HEATMAP_PNG_LABELS):
            tick_labels.append(f"{lbl}\n[{int(round(boundaries[i]))}–{int(round(boundaries[i + 1]))}]")
        cbar.set_ticklabels(tick_labels)
        cbar.ax.tick_params(labelsize=7)
        cbar.set_label(f"{name} count (percentile bins)")

        out_path = base_path.parent / f"{base_path.name}-{name}.png"
        fig.tight_layout()
        fig.savefig(out_path, bbox_inches="tight")
        plt.close(fig)
        result[name] = True
    return result


# ----------------------------- верхнеуровневый вход -----------------------------


def analyze_run(
    out_json_path: Optional[Path],
    problem_json_path: Optional[Path] = None,
    *,
    data: Optional[dict] = None,
    free: Optional[list[list[bool]]] = None,
) -> dict[str, float]:
    """Считает 15 motion-метрик по out_*.json + карте.

    ``data`` / ``free`` — опциональные уже распаршенные out_json + map mask
    (если переданы, json.loads / load_map повторно НЕ вызывается). Это даёт
    оптимизацию для simulate_cell в benchmark.py, где тот же файл уже был
    распарсен.
    """
    if data is None:
        if out_json_path is None:
            raise ValueError("analyze_run: either out_json_path or data must be provided")
        data = json.loads(Path(out_json_path).read_text(encoding="utf-8"))

    team_size = int(data.get("teamSize", 0))
    makespan = int(data.get("makespan", 0))
    num_finished = int(data.get("numTaskFinished", 0))
    max_counter = int(data.get("agentMaxCounter", 10)) or 10
    tasks = data.get("tasks", []) or []
    events = data.get("events", []) or []
    actual_paths = data.get("actualPaths", []) or []
    delay_intervals = data.get("delayIntervals", []) or []
    starts = data.get("start", []) or []

    if free is None:
        rows, cols, free_loaded = (0, 0, [])
        if problem_json_path is not None:
            rows, cols, free_loaded = load_map(Path(problem_json_path))
        free = free_loaded
    else:
        rows = len(free)
        cols = len(free[0]) if rows else 0

    agent_paths: dict[int, list] = {}
    for agent_id, p in enumerate(actual_paths):
        if isinstance(p, str) and p:
            agent_paths[agent_id] = parse_agent_path(p)
        else:
            agent_paths[agent_id] = []

    actions_by_agent: dict[int, list[str]] = {
        aid: expand_actions(ch, makespan) for aid, ch in agent_paths.items()
    }

    trajectories: dict[int, dict] = {}
    for agent_id, chunks in agent_paths.items():
        start_entry = starts[agent_id] if agent_id < len(starts) else [0, 0, "E"]
        sr, sc, so = _parse_start(start_entry)
        trajectories[agent_id] = reconstruct_trajectory(
            chunks, sr, sc, so, max_counter, makespan,
        )
    cum_steps: dict[int, list[int]] = {
        aid: tr["cum_steps"] for aid, tr in trajectories.items()
    }
    map_cells = max(rows * cols, 1)

    metrics: dict[str, float] = {}
    metrics["throughput"] = float(num_finished / makespan) if makespan > 0 else float("nan")

    metrics.update(metrics_task_service_time(tasks, events))
    metrics.update(metrics_throughput_dynamics(tasks, events, makespan))
    metrics.update(metrics_path_suboptimality(tasks, events, cum_steps, free))
    metrics.update(metrics_action_mix(agent_paths))
    metrics.update(metrics_dead_ticks(actions_by_agent, makespan))
    metrics.update(metrics_agent_util(agent_paths, makespan))
    metrics.update(metrics_fairness(events, tasks, team_size))
    metrics.update(metrics_stuck(trajectories, makespan))
    metrics.update(metrics_hotspot(trajectories, map_cells))
    metrics.update(metrics_congestion_wait(actions_by_agent, delay_intervals, makespan))

    return metrics


# ----------------------------- CLI -----------------------------


def format_value(v: Any) -> str:
    if isinstance(v, float):
        if v != v:  # NaN
            return "nan"
        if abs(v) >= 100:
            return f"{v:.2f}"
        if abs(v) >= 1:
            return f"{v:.4f}"
        return f"{v:.6f}"
    return str(v)


def main() -> int:
    ap = argparse.ArgumentParser(description="Planner-agnostic metrics for a lifelong MAPF simulation output.")
    ap.add_argument("out_json", type=Path, help="Путь к out_*.json из lifelong.")
    ap.add_argument("--problem", type=Path, default=None,
                    help="Путь к input-JSON (для mapFile и размеров карты).")
    ap.add_argument("--json", action="store_true", help="Вывести как JSON, а не как таблицу.")
    args = ap.parse_args()

    if not args.out_json.is_file():
        print(f"Not a file: {args.out_json}", file=sys.stderr)
        return 1

    metrics = analyze_run(args.out_json, args.problem)
    if args.json:
        print(json.dumps(metrics, indent=2, sort_keys=True))
    else:
        for k, v in metrics.items():
            print(f"{k:32s} {format_value(v)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
