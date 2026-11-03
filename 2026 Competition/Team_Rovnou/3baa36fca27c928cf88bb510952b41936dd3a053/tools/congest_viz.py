#!/usr/bin/env python3
"""Immediate congestion visualizer + code-based root-cause classifier.

PRIMARY input = stall-probe log (LORR_STALL_WIN, src/dp_fork/stall_probe.h).
Those lines carry the EXACT live positions (env->curr_states), so there is no
path-decode ambiguity:
  [STALL]    t=.. a=.. loc=(x,y) cell=C stuck=K door=0|1 goal=(gx,gy)
  [TICKACT]  t=.. agents=N moving=M waiting=W stalled=S assigned=As unassigned=U
  [STALLTOP] cell=.. stall_ticks=.. door=.. xy=(x,y)
loc=(x,y): x=col, y=row, cell=y*cols+x.

Outputs (over the probe window):
  <out>.png  congestion heatmap (where robots stop) over the room walls
  <out>.gif  per-tick stopped-robot animation (color = stuck duration)
  <out>.json + stdout: a CODE-DETERMINED root-cause verdict

Usage:
  PlanViz/venv/bin/python tools/congest_viz.py \
      --stall-log results/congest/room.stalllog.txt \
      --map example_problems/room.domain/maps/room-64-64-16.map \
      --out /tmp/congest_room
"""
import argparse
import json
import re

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import animation
from matplotlib.colors import ListedColormap

STALL_RE = re.compile(
    r"\[STALL\]\s+t=(\d+)\s+a=(\d+)\s+loc=\((\d+),(\d+)\)\s+cell=(\d+)\s+stuck=(\d+)\s+door=(\d+)\s+goal=\((-?\d+),(-?\d+)\)")
TICKACT_RE = re.compile(
    r"\[TICKACT\]\s+t=(\d+)\s+agents=(\d+)\s+moving=(\d+)\s+waiting=(\d+)\s+stalled=(\d+)\s+assigned=(\d+)\s+unassigned=(\d+)")


def parse_map(path):
    h = w = 0
    grid_rows = []
    with open(path) as f:
        in_map = False
        for line in f:
            s = line.rstrip("\n")
            if s.startswith("height"):
                h = int(s.split()[1])
            elif s.startswith("width"):
                w = int(s.split()[1])
            elif s.startswith("map"):
                in_map = True
            elif in_map:
                grid_rows.append(s)
    wall = np.zeros((h, w), dtype=bool)
    for r, row in enumerate(grid_rows[:h]):
        for c, ch in enumerate(row[:w]):
            if ch in "@T":
                wall[r][c] = True
    return wall, h, w


def parse_stall_log(path):
    stalls = {}   # t -> list of (row,col,stuck,door,assigned)
    tickact = {}  # t -> dict
    for line in open(path):
        m = STALL_RE.search(line)
        if m:
            t, a, x, y, cell, stuck, door, gx, gy = (int(v) for v in m.groups())
            stalls.setdefault(t, []).append(
                {"row": y, "col": x, "stuck": stuck, "door": door,
                 "assigned": gx >= 0})
            continue
        m = TICKACT_RE.search(line)
        if m:
            t, n, mv, wt, st, asg, un = (int(v) for v in m.groups())
            tickact[t] = {"agents": n, "moving": mv, "waiting": wt,
                          "stalled": st, "assigned": asg, "unassigned": un}
    return stalls, tickact


def is_door(wall, r, c, h, w):
    if r < 0 or r >= h or c < 0 or c >= w or wall[r][c]:
        return False

    def W(rr, cc):
        return rr < 0 or rr >= h or cc < 0 or cc >= w or wall[rr][cc]
    return (W(r, c - 1) and W(r, c + 1)) or (W(r - 1, c) and W(r + 1, c))


def free_degree(wall, r, c, h, w):
    return sum(
        1 for dr, dc in ((0, 1), (0, -1), (1, 0), (-1, 0))
        if 0 <= r + dr < h and 0 <= c + dc < w and not wall[r + dr][c + dc])


def door_distance_field(wall, h, w):
    """BFS shortest free-cell distance from every cell to the nearest 1-wide
    door. A wait deep in the open but only a few cells from a door is a
    DOOR-APPROACH QUEUE, not interior contention — the key fix to the classifier
    (a wait is rarely ON the 1-wide door cell; it queues in the open approach)."""
    from collections import deque
    dist = np.full((h, w), -1, dtype=int)
    q = deque()
    for r in range(h):
        for c in range(w):
            if is_door(wall, r, c, h, w):
                dist[r][c] = 0
                q.append((r, c))
    while q:
        r, c = q.popleft()
        for dr, dc in ((0, 1), (0, -1), (1, 0), (-1, 0)):
            rr, cc = r + dr, c + dc
            if 0 <= rr < h and 0 <= cc < w and not wall[rr][cc] and dist[rr][cc] < 0:
                dist[rr][cc] = dist[r][c] + 1
                q.append((rr, cc))
    return dist


def analyze(stalls, tickact, wall, h, w):
    ticks = sorted(stalls)
    t0, t1 = (ticks[0], ticks[-1]) if ticks else (0, 0)
    stall_heat = np.zeros((h, w))            # stall agent-ticks per cell
    door_ticks = open_ticks = 0
    assigned_stall = unassigned_stall = 0
    for t, lst in stalls.items():
        for e in lst:
            stall_heat[e["row"]][e["col"]] += 1
            if e["door"]:
                door_ticks += 1
            else:
                open_ticks += 1
            if e["assigned"]:
                assigned_stall += 1
            else:
                unassigned_stall += 1
    total_stall = assigned_stall + unassigned_stall

    # fleet aggregate from TICKACT (averages over the window)
    n = len(tickact) or 1
    agg = {k: sum(d[k] for d in tickact.values()) / n
           for k in ("agents", "moving", "waiting", "stalled", "assigned", "unassigned")}
    A = agg["agents"] or 1
    active = agg["assigned"] or 1

    # hottest stall cells
    flat = sorted(((stall_heat[r][c], r, c) for r in range(h) for c in range(w)
                   if stall_heat[r][c] > 0), reverse=True)
    hot = [{"row": r, "col": c, "stall_ticks": int(v),
            "is_door": bool(is_door(wall, r, c, h, w)),
            "free_degree": free_degree(wall, r, c, h, w)} for (v, r, c) in flat[:20]]

    door_frac = door_ticks / total_stall if total_stall else 0.0
    unassigned_frac = unassigned_stall / total_stall if total_stall else 0.0
    moving_of_active = agg["moving"] / active
    verdict = classify(door_frac, unassigned_frac, moving_of_active,
                       agg["moving"] / A, hot)
    return {
        "window": [t0, t1],
        "fleet_avg": {k: round(v, 1) for k, v in agg.items()},
        "fleet_moving_pct_of_total": round(100 * agg["moving"] / A, 1),
        "fleet_moving_pct_of_active": round(100 * moving_of_active, 1),
        "stall_ticks_total": total_stall,
        "stall_unassigned_frac": round(unassigned_frac, 3),
        "stall_at_door_frac": round(door_frac, 3),
        "active_stall_at_door_frac": round(
            sum(1 for t in stalls for e in stalls[t] if e["assigned"] and e["door"]) /
            max(1, assigned_stall), 3),
        "hottest_stall_cells": hot,
        "verdict": verdict,
    }, stall_heat, (t0, t1)


def classify(door_frac, unassigned_frac, mv_active, mv_total, hot):
    parts = []
    if unassigned_frac >= 0.5:
        parts.append(
            f"CAP-IDLE DOMINATES: {unassigned_frac*100:.0f}% of stall-ticks are "
            f"UNASSIGNED agents (goal=-1) parked by the per-map cap — NOT congestion.")
    if mv_active < 0.7:
        parts.append(
            f"ACTIVE-FLEET CONGESTION: assigned agents move only "
            f"{mv_active*100:.0f}% of ticks (the rest wait/jam).")
    else:
        parts.append(
            f"ACTIVE FLEET FLOWS ({mv_active*100:.0f}% of assigned agents moving) "
            f"— throughput is cap/travel-bound, not congestion.")
    door_hot = sum(1 for hc in hot if hc["is_door"])
    parts.append(
        f"Stall hot-cells at 1-wide doors: {door_hot}/{len(hot)}; "
        f"door-stall fraction {door_frac*100:.0f}%.")
    return " ".join(parts)


def render_png(wall, heat, t01, out, verdict):
    h, w = wall.shape
    fig, ax = plt.subplots(figsize=(w / 8 + 1, h / 8 + 1.4), dpi=120)
    base = np.where(wall, 0.0, 1.0)
    ax.imshow(base, cmap=ListedColormap(["#1a1a1a", "#f0f0f0"]), interpolation="nearest")
    m = heat.max() or 1
    ax.imshow(np.ma.masked_where(heat <= 0, heat), cmap="hot_r", alpha=0.9,
              interpolation="nearest", vmin=0, vmax=m)
    ax.set_xticks([]); ax.set_yticks([])
    ax.set_title(f"where robots WAIT/STOP, t={t01[0]}..{t01[1]} (wait agent-ticks per cell)\n"
                 + "\n".join(_wrap(verdict, 64)), fontsize=7)
    fig.tight_layout()
    fig.savefig(out, bbox_inches="tight")
    plt.close(fig)


def _wrap(s, n):
    words, line, out = s.split(), "", []
    for wd in words:
        if len(line) + len(wd) + 1 > n:
            out.append(line); line = wd
        else:
            line = (line + " " + wd).strip()
    if line:
        out.append(line)
    return out[:4]


def render_gif(wall, stalls, t01, out):
    h, w = wall.shape
    t0, t1 = t01
    base = np.where(wall, 0.0, 1.0)
    fig, ax = plt.subplots(figsize=(w / 9 + 1, h / 9 + 1), dpi=110)
    ax.imshow(base, cmap=ListedColormap(["#1a1a1a", "#f0f0f0"]), interpolation="nearest")
    ax.set_xticks([]); ax.set_yticks([])
    scat = ax.scatter([], [], s=14)
    title = ax.set_title("", fontsize=8)
    ticks = [t for t in range(t0, t1 + 1)]

    def frame(t):
        lst = stalls.get(t, [])
        xs = [e["col"] for e in lst]
        ys = [e["row"] for e in lst]
        cols = []
        nd = 0
        for e in lst:
            if e["door"]:
                nd += 1
            # color: long-stuck = dark red, short = orange; unassigned = blue
            if not e["assigned"]:
                cols.append("#1f77b4")          # cap-idle parked
            elif e["stuck"] >= 20:
                cols.append("#7f0000")
            elif e["stuck"] >= 10:
                cols.append("#d62728")
            else:
                cols.append("#ff7f0e")
        scat.set_offsets(np.c_[xs, ys] if xs else np.empty((0, 2)))
        scat.set_color(cols if cols else "none")
        title.set_text(f"t={t}  stalled={len(lst)} (at-door={nd}, "
                       f"blue=cap-idle/unassigned, orange→red=active stuck)")
        return scat, title

    anim = animation.FuncAnimation(fig, frame, frames=ticks, interval=200, blit=False)
    anim.save(out, writer=animation.PillowWriter(fps=5))
    plt.close(fig)


FLEET_RE = re.compile(
    r"\[FLEET\]\s+t=(\d+)\s+a=(\d+)\s+x=(\d+)\s+y=(\d+)\s+moved=(\d+)\s+assigned=(\d+)\s+stuck=(\d+)"
    r"(?:\s+gx=(-?\d+)\s+gy=(-?\d+))?")
EXEC_RE = re.compile(
    r"\[EXEC\]\s+t=(\d+)\s+a=(\d+)\s+x=(\d+)\s+y=(\d+)\s+cmd=(-?\d+)\s+indelay=(\d+)\s+counter=(\d+)\s+maxc=(\d+)")


def parse_fleet_log(path):
    fleet = {}  # t -> list of {row,col,moved,assigned,stuck,grow,gcol}
    for line in open(path):
        m = FLEET_RE.search(line)
        if m:
            g = m.groups()
            t, a, x, y, mv, asg, stk = (int(v) for v in g[:7])
            gx = int(g[7]) if g[7] is not None else -1
            gy = int(g[8]) if g[8] is not None else -1
            fleet.setdefault(t, []).append(
                {"row": y, "col": x, "moved": mv, "assigned": asg, "stuck": stk,
                 "grow": gy, "gcol": gx})
    return fleet


def parse_exec_log(path):
    ex = {}  # t -> list of {row,col,cmd(0=GO,1=STOP),indelay,counter,maxc}
    for line in open(path):
        m = EXEC_RE.search(line)
        if m:
            t, a, x, y, cmd, idl, cnt, mx = (int(v) for v in m.groups())
            ex.setdefault(t, []).append(
                {"row": y, "col": x, "cmd": cmd, "indelay": idl,
                 "counter": cnt, "maxc": mx})
    return ex


DOOR_Q = 5  # a wait <= this many free cells from a door is a DOOR-APPROACH QUEUE


def analyze_fleet(fleet, wall, h, w):
    ticks = sorted(fleet)
    t0, t1 = (ticks[0], ticks[-1]) if ticks else (0, 0)
    ddist = door_distance_field(wall, h, w)  # free-cell distance to nearest door
    occ = np.zeros((h, w))
    wait = np.zeros((h, w))      # ACTIVE-agent wait agent-ticks (the real jam)
    mv = wt = stk = 0
    act = act_mv = 0
    door_wait = dq_wait = 0      # waits ON a door / waits within DOOR_Q of a door
    for t in ticks:
        for e in fleet[t]:
            r, c = e["row"], e["col"]
            occ[r][c] += 1
            if e["moved"]:
                mv += 1
            else:
                wt += 1
            if e["stuck"] >= 5:
                stk += 1
            if e["assigned"]:
                act += 1
                if e["moved"]:
                    act_mv += 1
                else:
                    wait[r][c] += 1
                    if is_door(wall, r, c, h, w):
                        door_wait += 1
                    dq = ddist[r][c]
                    if 0 <= dq <= DOOR_Q:
                        dq_wait += 1
    tot = mv + wt or 1
    tw = wait.sum() or 1
    flat = sorted(((wait[r][c], r, c) for r in range(h) for c in range(w)
                   if wait[r][c] > 0), reverse=True)
    hot = [{"row": r, "col": c, "active_wait_ticks": int(v),
            "door_dist": int(ddist[r][c]),
            "is_door": bool(is_door(wall, r, c, h, w)),
            "free_degree": free_degree(wall, r, c, h, w)} for (v, r, c) in flat[:20]]
    door_frac = door_wait / tw                  # waits exactly ON a 1-wide door
    door_queue_frac = dq_wait / tw              # waits within DOOR_Q of a door
    moving_of_active = act_mv / (act or 1)
    hot_dd = sorted(hc["door_dist"] for hc in hot)
    med_dd = hot_dd[len(hot_dd) // 2] if hot_dd else -1
    near = sum(1 for hc in hot if 0 <= hc["door_dist"] <= DOOR_Q)
    if moving_of_active >= 0.85:
        verdict = (f"ACTIVE FLEET FLOWS ({moving_of_active*100:.0f}% of assigned "
                   f"agents move each tick) — not congestion-bound.")
    elif door_queue_frac >= 0.5:
        verdict = (f"DOOR-APPROACH MERGE QUEUE (door-throughput-limited): active "
                   f"agents move {moving_of_active*100:.0f}%; {door_queue_frac*100:.0f}% "
                   f"of their wait-ticks are within {DOOR_Q} cells of a 1-wide door "
                   f"(median hot-cell door-dist {med_dd}, {near}/{len(hot)} hot cells "
                   f"near doors) — they QUEUE in the open approach to doors, only "
                   f"{door_frac*100:.0f}% sit exactly on a door. NOT interior contention.")
    else:
        verdict = (f"OPEN-CELL / INTERIOR CONGESTION: active agents move only "
                   f"{moving_of_active*100:.0f}%; their waits are NOT door-proximate "
                   f"(door-queue {door_queue_frac*100:.0f}%, median hot door-dist "
                   f"{med_dd}) — genuine interior/junction contention, not a door pinch.")
    res = {
        "window": [t0, t1],
        "fleet_moving_pct": round(100 * mv / tot, 1),
        "fleet_waiting_pct": round(100 * wt / tot, 1),
        "fleet_stuck_ge5_pct": round(100 * stk / tot, 1),
        "active_moving_pct": round(100 * moving_of_active, 1),
        "active_wait_on_door_frac": round(door_frac, 3),
        "active_wait_door_queue_frac": round(door_queue_frac, 3),
        "hot_cell_door_dist_median": med_dd,
        "hottest_active_wait_cells": hot,
        "verdict": verdict,
    }
    return res, wait, (t0, t1)


def render_fleet_gif(wall, fleet, t01, out):
    h, w = wall.shape
    t0, t1 = t01
    base = np.where(wall, 0.0, 1.0)
    fig, ax = plt.subplots(figsize=(w / 9 + 1, h / 9 + 1), dpi=110)
    ax.imshow(base, cmap=ListedColormap(["#1a1a1a", "#f0f0f0"]), interpolation="nearest")
    ax.set_xticks([]); ax.set_yticks([])
    scat = ax.scatter([], [], s=12)
    title = ax.set_title("", fontsize=8)

    def frame(t):
        lst = fleet.get(t, [])
        xs = [e["col"] for e in lst]
        ys = [e["row"] for e in lst]
        cols = []
        nm = nw = ns = ni = 0
        for e in lst:
            if not e["assigned"]:
                cols.append("#1f77b4"); ni += 1            # idle/cap-parked
            elif e["moved"]:
                cols.append("#2ca02c"); nm += 1            # moving
            elif e["stuck"] >= 5:
                cols.append("#d62728"); ns += 1            # jammed
            else:
                cols.append("#ff7f0e"); nw += 1            # short wait
        scat.set_offsets(np.c_[xs, ys] if xs else np.empty((0, 2)))
        scat.set_color(cols if cols else "none")
        title.set_text(f"t={t}  move={nm} wait={nw} jam={ns} idle={ni}  "
                       f"(green=move orange=wait red=jam blue=cap-idle)")
        return scat, title

    anim = animation.FuncAnimation(fig, frame, frames=range(t0, t1 + 1),
                                   interval=160, blit=False)
    anim.save(out, writer=animation.PillowWriter(fps=6))
    plt.close(fig)


# ---------------- SCHEDULER view (task assignment, L1) ----------------
def analyze_scheduler(fleet, wall, h, w):
    import statistics as st
    ticks = sorted(fleet)
    t0, t1 = ticks[0], ticks[-1]
    snap = fleet[t1]
    assigned = [e for e in snap if e["assigned"] and e["gcol"] >= 0]
    idle = [e for e in snap if not e["assigned"]]
    dists = [abs(e["row"] - e["grow"]) + abs(e["col"] - e["gcol"]) for e in assigned]
    mean_d = st.mean(dists) if dists else 0
    med_d = st.median(dists) if dists else 0
    near = sum(1 for d in dists if d <= 10)
    far = sum(1 for d in dists if d > 30)
    cap_idle_frac = len(idle) / (len(snap) or 1)
    verdict = (
        f"SCHEDULER: {len(assigned)}/{len(snap)} agents hold a task, {len(idle)} "
        f"are cap-idle ({cap_idle_frac*100:.0f}%, parked by the per-map cap, not "
        f"a supply shortage). agent->task Manhattan distance: mean {mean_d:.0f}, "
        f"median {med_d:.0f}, max {max(dists) if dists else 0}; {near} near(<=10) / "
        f"{far} far(>30). "
        + ("Mostly short hauls (greedy-nearest assignment)."
           if med_d <= 15 else "Long-haul assignment dominates."))
    res = {"window": [t0, t1], "snapshot_tick": t1, "assigned": len(assigned),
           "cap_idle": len(idle), "cap_idle_frac": round(cap_idle_frac, 3),
           "assign_dist_mean": round(mean_d, 1), "assign_dist_median": med_d,
           "assign_dist_max": max(dists) if dists else 0,
           "near_le10": near, "far_gt30": far, "verdict": verdict}
    return res, snap, (t0, t1)


def render_scheduler(wall, snap, h, w, out, res):
    fig, (ax, axh) = plt.subplots(
        1, 2, figsize=(w / 7 + 3, h / 8 + 1.6), dpi=110,
        gridspec_kw={"width_ratios": [3, 1]})
    ax.imshow(np.where(wall, 0.0, 1.0),
              cmap=ListedColormap(["#1a1a1a", "#f0f0f0"]), interpolation="nearest")
    ax.set_xticks([]); ax.set_yticks([])
    dists = []
    for e in snap:
        if e["assigned"] and e["gcol"] >= 0:
            d = abs(e["row"] - e["grow"]) + abs(e["col"] - e["gcol"])
            dists.append(d)
            ax.plot([e["col"], e["gcol"]], [e["row"], e["grow"]], "-",
                    color="#1f77b4", alpha=0.22, lw=0.5)
            ax.plot(e["col"], e["row"], "o",
                    color=plt.cm.viridis(min(d, 40) / 40), ms=3)
            ax.plot(e["gcol"], e["grow"], "x", color="#d62728", ms=3, mew=0.6)
        else:
            ax.plot(e["col"], e["row"], "s", color="#999999", ms=2)
    ax.set_title(f"SCHEDULER assignment, t={res['snapshot_tick']}\n"
                 "o=agent(color=dist) x=task line=assignment grey=cap-idle\n"
                 + "\n".join(_wrap(res["verdict"], 58)), fontsize=6)
    axh.hist(dists, bins=20, color="#1f77b4")
    axh.set_title("agent->task dist", fontsize=7)
    axh.tick_params(labelsize=6)
    fig.tight_layout(); fig.savefig(out, bbox_inches="tight"); plt.close(fig)


# ---------------- EXECUTOR view (per-tick GO/STOP + delays) ----------------
def analyze_executor(ex, wall, h, w):
    ticks = sorted(ex)
    t0, t1 = ticks[0], ticks[-1]
    delay_heat = np.zeros((h, w))
    cong_heat = np.zeros((h, w))
    go = stop_delay = stop_cong = indelay = total = 0
    for t in ticks:
        for e in ex[t]:
            total += 1
            if e["indelay"]:
                indelay += 1
                delay_heat[e["row"]][e["col"]] += 1
            if e["cmd"] == 0:
                go += 1
            else:
                if e["indelay"]:
                    stop_delay += 1
                else:
                    stop_cong += 1
                    cong_heat[e["row"]][e["col"]] += 1
    tt = total or 1
    delay_cells = int((delay_heat > 0).sum())
    cong_cells = int((cong_heat > 0).sum())
    cong_total = cong_heat.sum() or 1
    door_cong = sum(cong_heat[r][c] for r in range(h) for c in range(w)
                    if is_door(wall, r, c, h, w))
    verdict = (
        f"EXECUTOR (per-tick GO/STOP under the competition delay model): "
        f"GO {go/tt*100:.0f}%, STOP {(stop_delay+stop_cong)/tt*100:.0f}% = "
        f"delay-forced {stop_delay/tt*100:.0f}% + collision/congestion-hold "
        f"{stop_cong/tt*100:.0f}%. {indelay/tt*100:.0f}% of agent-ticks are in a "
        f"PROBABILISTIC DELAY spread over {delay_cells} cells (spatially DIFFUSE = "
        f"execution uncertainty, hits everywhere); congestion-holds concentrate in "
        f"{cong_cells} cells, {door_cong/cong_total*100:.0f}% at 1-wide doors "
        f"(LOCALIZED = the executor stopping robots to avoid collisions at the door "
        f"merge queues).")
    res = {"window": [t0, t1], "go_pct": round(go/tt*100, 1),
           "stop_delay_pct": round(stop_delay/tt*100, 1),
           "stop_congestion_pct": round(stop_cong/tt*100, 1),
           "indelay_pct": round(indelay/tt*100, 1),
           "delay_cells": delay_cells, "congestion_hold_cells": cong_cells,
           "congestion_hold_at_door_frac": round(door_cong/cong_total, 3),
           "verdict": verdict}
    return res, delay_heat, cong_heat, (t0, t1)


def render_executor(wall, delay_heat, cong_heat, t01, out, verdict):
    h, w = wall.shape
    fig, axes = plt.subplots(1, 2, figsize=(2 * w / 8 + 2, h / 8 + 1.8), dpi=110)
    base = np.where(wall, 0.0, 1.0)
    for ax, field, title in (
        (axes[0], delay_heat, "PROBABILISTIC DELAY events (diffuse)"),
        (axes[1], cong_heat, "congestion-HOLD STOPs (localized at doors)")):
        ax.imshow(base, cmap=ListedColormap(["#1a1a1a", "#f0f0f0"]), interpolation="nearest")
        m = field.max() or 1
        ax.imshow(np.ma.masked_where(field <= 0, field), cmap="hot_r",
                  alpha=0.9, interpolation="nearest", vmin=0, vmax=m)
        ax.set_title(title, fontsize=7); ax.set_xticks([]); ax.set_yticks([])
    fig.suptitle(f"EXECUTOR t={t01[0]}..{t01[1]}\n" + "\n".join(_wrap(verdict, 78)), fontsize=6)
    fig.tight_layout(); fig.savefig(out, bbox_inches="tight"); plt.close(fig)


def render_executor_gif(wall, ex, t01, out):
    h, w = wall.shape
    t0, t1 = t01
    base = np.where(wall, 0.0, 1.0)
    fig, ax = plt.subplots(figsize=(w / 9 + 1, h / 9 + 1), dpi=110)
    ax.imshow(base, cmap=ListedColormap(["#1a1a1a", "#f0f0f0"]), interpolation="nearest")
    ax.set_xticks([]); ax.set_yticks([])
    scat = ax.scatter([], [], s=12)
    title = ax.set_title("", fontsize=8)

    def frame(t):
        lst = ex.get(t, [])
        xs = [e["col"] for e in lst]; ys = [e["row"] for e in lst]
        cols = []; ngo = nd = nc = 0
        for e in lst:
            if e["cmd"] == 0:
                cols.append("#2ca02c"); ngo += 1                 # GO
            elif e["indelay"]:
                cols.append("#d62728"); nd += 1                  # STOP: delay
            else:
                cols.append("#ff7f0e"); nc += 1                  # STOP: congestion-hold
        scat.set_offsets(np.c_[xs, ys] if xs else np.empty((0, 2)))
        scat.set_color(cols if cols else "none")
        title.set_text(f"t={t}  GO={ngo} STOP-delay={nd} STOP-congestion={nc}  "
                       f"(green=GO red=delay orange=congestion-hold)")
        return scat, title

    anim = animation.FuncAnimation(fig, frame, frames=range(t0, t1 + 1),
                                   interval=140, blit=False)
    anim.save(out, writer=animation.PillowWriter(fps=7))
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stall-log")
    ap.add_argument("--fleet-log")
    ap.add_argument("--exec-log")
    ap.add_argument("--view", choices=["congest", "scheduler", "executor"], default="congest")
    ap.add_argument("--map", required=True)
    ap.add_argument("--out", default="/tmp/congest")
    args = ap.parse_args()
    wall, h, w = parse_map(args.map)

    if args.view == "executor" or args.exec_log:
        ex = parse_exec_log(args.exec_log)
        if not ex:
            raise SystemExit("no [EXEC] lines parsed (run with LORR_EXEC_DUMP)")
        res, dh, ch, t01 = analyze_executor(ex, wall, h, w)
        render_executor(wall, dh, ch, t01, args.out + ".png", res["verdict"])
        render_executor_gif(wall, ex, t01, args.out + ".gif")
    elif args.view == "scheduler":
        fleet = parse_fleet_log(args.fleet_log)
        if not fleet:
            raise SystemExit("no [FLEET] lines parsed")
        res, snap, t01 = analyze_scheduler(fleet, wall, h, w)
        render_scheduler(wall, snap, h, w, args.out + ".png", res)
        render_fleet_gif(wall, fleet, t01, args.out + ".gif")
    elif args.fleet_log:
        fleet = parse_fleet_log(args.fleet_log)
        if not fleet:
            raise SystemExit("no [FLEET] lines parsed")
        res, heat, t01 = analyze_fleet(fleet, wall, h, w)
        render_png(wall, heat, t01, args.out + ".png", res["verdict"])
        render_fleet_gif(wall, fleet, t01, args.out + ".gif")
    elif args.stall_log:
        stalls, tickact = parse_stall_log(args.stall_log)
        if not stalls:
            raise SystemExit("no [STALL] lines parsed")
        res, heat, t01 = analyze(stalls, tickact, wall, h, w)
        render_png(wall, heat, t01, args.out + ".png", res["verdict"])
        render_gif(wall, stalls, t01, args.out + ".gif")
    else:
        raise SystemExit("provide --fleet-log/--stall-log/--exec-log (+ --view)")

    print(json.dumps(res, indent=2, ensure_ascii=False))
    with open(args.out + ".json", "w") as f:
        json.dump(res, f, indent=2, ensure_ascii=False)
    print(f"\nwrote {args.out}.png  {args.out}.gif  {args.out}.json")
    print("VERDICT:", res["verdict"])


if __name__ == "__main__":
    main()
