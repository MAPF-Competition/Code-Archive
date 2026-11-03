#!/usr/bin/env python3
"""
analyze_run.py — bottleneck decomposition for a LoRR (v3) simulation run.

Consumes a single output.json produced at outputScreen<=1 (the default), and
optionally the per-round CSVs emitted by LORR_PLAN_LOG / LORR_SCHED_LOG. It does
NOT need the simulator re-run; everything below is post-processing of data the
run already emits.

Core idea — agent-tick accounting. Total capacity = teamSize * makespan. Every
tick of every agent lands in exactly one bucket. The split between the wait
buckets is the whole point:

  move            agent stepped forward (FW)                 -> productive
  rotate          agent turned (CR/CCR)                      -> orientation overhead
  forced_delay    WAIT while inside a Bernoulli delay        -> environment (floor)
  idle_unassigned WAIT with task == -1                       -> SCHEDULER / pool starvation
  blocked_wait    WAIT, has a task, not delayed              -> CONGESTION / planner / executor

idle_unassigned and blocked_wait have completely different fixes; by eye in the
raw JSON you cannot tell them apart. That separation is the headline output.

Units: actualPaths durations, actualSchedule timestamps, delayIntervals, events,
t_revealed and makespan are ALL in simulator-tick units (verified in
Simulator.cpp / DelayGenerator.cpp), so no unit conversion is needed.

Usage:
  python3 utils/analyze_run.py output.json
  python3 utils/analyze_run.py output.json --plan-log plan.csv --sched-log sched.csv
  python3 utils/analyze_run.py output.json --json summary.json   # machine-readable dump
"""
import argparse
import json
import re
import sys
from collections import Counter, defaultdict

# actualPaths chunk: [(startstep,row,col,orient,counter):(F 10,W 3,...)]
_CHUNK = re.compile(r"\[\((\d+),(\d+),(\d+),(-?\d+),(\d+)\):\(([^)]*)\)\]")
# action letters -> bucket (F=FW move, R=CR, C=CCR turns, W=wait, T=NA)
_MOVE = {"F"}
_ROTATE = {"R", "C"}
_WAIT = {"W", "T"}


def parse_actions(path_str):
    """Return list of (action_char, duration) runs for one agent, in order."""
    runs = []
    for m in _CHUNK.finditer(path_str):
        body = m.group(6).strip()
        if not body:
            continue
        for tok in body.split(","):
            tok = tok.strip()
            if not tok:
                continue
            parts = tok.split()
            act = parts[0]
            dur = int(parts[1]) if len(parts) > 1 else 1
            runs.append((act, dur))
    return runs


def parse_schedule(sched_str):
    """Return sorted list of (timestep, task_id) change points (task -1 = idle)."""
    pts = []
    if not sched_str:
        return pts
    for tok in sched_str.split(","):
        t, tid = tok.split(":")
        pts.append((int(t), int(tid)))
    pts.sort()
    return pts


import bisect


def task_at(tick, sched_starts, sched_vals):
    """Assigned task at `tick` from the step function; -1 (idle) before the
    first change point."""
    if not sched_starts:
        return -1
    i = bisect.bisect_right(sched_starts, tick) - 1
    return sched_vals[i] if i >= 0 else -1


def in_delay(tick, dstarts, dends):
    """True if `tick` lies in any [start,end) delay interval."""
    if not dstarts:
        return False
    i = bisect.bisect_right(dstarts, tick) - 1
    return i >= 0 and tick < dends[i]


def analyze(data, plan_rows=None, sched_rows=None):
    team = data.get("teamSize", 0)
    makespan = data.get("makespan", 0)
    finished = data.get("numTaskFinished", 0)
    max_counter = data.get("agentMaxCounter", 0)
    apaths = data.get("actualPaths", [])
    asched = data.get("actualSchedule", [])
    delays = data.get("delayIntervals", [])
    events = data.get("events", [])
    tasks = data.get("tasks", [])
    errors = data.get("errors", [])

    capacity = team * makespan
    trend = {"move": [0]*10, "rotate": [0]*10, "wait": [0]*10}
    buckets = Counter()
    na_ticks = 0
    per_agent_ticks = []      # total ticks seen per agent (sanity)
    per_agent_wait = []       # wait ticks per agent (for fairness of idling)

    have_sched = len(asched) == team and team > 0
    have_delay = len(delays) == team and team > 0

    for i in range(len(apaths)):
        runs = parse_actions(apaths[i])
        sched_pts = parse_schedule(asched[i]) if have_sched else []
        # start-kit bug: the INITIAL set_task_assignment stamps actual_schedule
        # with an uninitialized TaskManager::curr_timestep (garbage ~9e8);
        # those are the t=0 initial assignments. Clamp anything outside
        # [0, makespan] to 0 or the whole first task counts as 'unassigned'.
        if sched_pts:
            sched_pts = sorted((0 if (t < 0 or t > makespan) else t, v)
                               for t, v in sched_pts)
        sched_starts = [t for t, _ in sched_pts]
        sched_vals = [v for _, v in sched_pts]
        dints = sorted(delays[i]) if have_delay else []
        dstarts = [iv[0] for iv in dints]
        dends = [iv[1] for iv in dints]

        # build contiguous action segments [lo,hi) with a kind
        segs = []
        cursor = 0
        for (act, dur) in runs:
            if makespan:
                trend["move" if act in _MOVE else
                      "rotate" if act in _ROTATE else "wait"][
                          min(cursor*10//makespan, 9)] += dur
            kind = "move" if act in _MOVE else "rotate" if act in _ROTATE else "wait"
            segs.append((cursor, cursor + dur, kind, act))
            cursor += dur
        agent_total = cursor
        agent_wait = 0

        # Each WAIT tick is classified exactly once with priority
        # forced_delay > idle_unassigned > blocked_wait. We do this by a
        # boundary sweep so an interval that is e.g. both unassigned AND in a
        # delay counts only as forced_delay (the earlier double-count bug).
        for (lo, hi, kind, act) in segs:
            if kind == "move":
                buckets["move"] += hi - lo
                continue
            if kind == "rotate":
                buckets["rotate"] += hi - lo
                continue
            # wait segment: subdivide at every delay/sched boundary inside it
            if act == "T":
                na_ticks += hi - lo
            agent_wait += hi - lo
            bounds = {lo, hi}
            lo_i = bisect.bisect_left(sched_starts, lo)
            hi_i = bisect.bisect_left(sched_starts, hi)
            bounds.update(sched_starts[lo_i:hi_i])
            for s, e in dints:
                if e > lo and s < hi:
                    bounds.add(max(lo, s))
                    bounds.add(min(hi, e))
            bs = sorted(bounds)
            for k in range(len(bs) - 1):
                a, bnd = bs[k], bs[k + 1]
                if bnd <= a:
                    continue
                if in_delay(a, dstarts, dends):
                    buckets["forced_delay"] += bnd - a
                elif not have_sched or task_at(a, sched_starts, sched_vals) == -1:
                    buckets["idle_unassigned"] += bnd - a
                else:
                    buckets["blocked_wait"] += bnd - a
        per_agent_ticks.append(agent_total)
        per_agent_wait.append(agent_wait)

    # ---- task latency (t_completed - t_revealed) ----
    revealed = {t[0]: t[1] for t in tasks} if tasks else {}
    completed = {}
    for ev in events:  # [tick, agent, task_id, idx_next_loc]
        tick, _ag, tid, _idx = ev[0], ev[1], ev[2], ev[3]
        completed[tid] = max(completed.get(tid, -1), tick)
    latencies = []
    for tid, ctick in completed.items():
        if tid in revealed:
            latencies.append(ctick - revealed[tid])

    # ---- per-agent completion counts (fairness) ----
    # a completion is the final waypoint event of a finished task, credited to
    # the agent that closed it.
    comp_agent = {}
    for ev in events:
        tick, ag, tid = ev[0], ev[1], ev[2]
        if tid in completed and completed[tid] == tick:
            comp_agent[tid] = ag
    per_agent_done = Counter(comp_agent.values())
    done_dist = sorted(per_agent_done.get(a, 0) for a in range(team)) if team else []

    # ---- collisions / errors ----
    err_by_msg = Counter()
    err_by_tick = Counter()
    err_pairs = Counter()
    for e in errors:  # [agent1, agent2, tick, msg]
        if len(e) >= 4:
            a1, a2, tk, msg = e[0], e[1], e[2], e[3]
            err_by_msg[msg] += 1
            err_by_tick[tk] += 1
            if a1 >= 0 and a2 >= 0:
                err_pairs[tuple(sorted((a1, a2)))] += 1

    # ---- task pipeline (CORRECT formats, verified in source) ----
    # events rows: [timestep, agent_id, task_id, seq_id] (CompetitionSystem
    # ~l.370): one event per ERRAND completion; seq_id==1 = task OPENED
    # (first errand reached), seq_id==num_errands = task COMPLETED.
    # tasks rows: [task_id, t_revealed, [r1,c1,r2,c2,...]] (TaskManager::
    # to_json). So pickup/deadhead/processing come straight from data:
    #   pickup     = t_assign  - t_revealed   (scheduler + pool overhang)
    #   deadhead   = t_open    - t_assign     (travel to first errand)
    #   processing = t_complete- t_open       (errand legs)
    t_reveal, errand_count = {}, {}
    for row in tasks:
        if len(row) >= 3:
            t_reveal[row[0]] = row[1]
            errand_count[row[0]] = max(1, len(row[2]) // 2)
    t_open, t_complete = {}, {}
    for r in events:
        if len(r) >= 4:
            ts, _ag, tid, seq = r[0], r[1], r[2], r[3]
            if seq == 1 and tid not in t_open:
                t_open[tid] = ts
            if seq == errand_count.get(tid, 2):
                t_complete[tid] = ts
    t_assign = {}
    for i in range(len(asched)):
        for tok in (asched[i].split(",") if asched[i] else []):
            if not tok: continue
            tt, tid = tok.split(":"); tt, tid = int(tt), int(tid)
            if tid < 0: continue
            if tt < 0 or tt > makespan: tt = 0  # initial-assignment garbage stamp
            if tid not in t_assign or tt < t_assign[tid]: t_assign[tid] = tt
    pickup = [(t_reveal[tid], t_assign[tid] - t_reveal[tid])
              for tid in t_assign if tid in t_reveal and t_assign[tid] >= t_reveal[tid]]
    deadheads = [(t_assign[tid], t_open[tid] - t_assign[tid], -1)
                 for tid in t_open if tid in t_assign and t_open[tid] >= t_assign[tid]]
    dh_censored = sum(1 for tid in t_assign if tid not in t_open)
    service = [(t_assign[tid], t_complete[tid] - t_assign[tid])
               for tid in t_complete
               if tid in t_assign and t_complete[tid] >= t_assign[tid]]
    processing = [(t_open[tid], t_complete[tid] - t_open[tid])
                  for tid in t_complete
                  if tid in t_open and t_complete[tid] >= t_open[tid]]
    never_assigned = sum(1 for tid in t_reveal if tid not in t_assign)

    comp_b = [0]*10; rev_b = [0]*10
    for tid, tc in t_complete.items():
        if makespan: comp_b[min(tc*10//makespan, 9)] += 1
    for tid, tr in t_reveal.items():
        if makespan: rev_b[min(tr*10//makespan, 9)] += 1
    pool_b = []; pool_c = 0
    for k in range(10):
        pool_c += rev_b[k] - comp_b[k]; pool_b.append(pool_c)

    return {
        "pickup": pickup, "service": service, "processing": processing,
        "deadheads": deadheads, "dh_censored": dh_censored,
        "never_assigned": never_assigned, "n_revealed": len(t_reveal),
        "comp_b": comp_b, "pool_b": pool_b, "trend": trend,
        "team": team, "makespan": makespan, "finished": finished,
        "max_counter": max_counter, "capacity": capacity,
        "buckets": dict(buckets), "na_ticks": na_ticks,
        "have_sched": have_sched, "have_delay": have_delay,
        "per_agent_ticks": per_agent_ticks, "per_agent_wait": per_agent_wait,
        "latencies": latencies, "done_dist": done_dist,
        "num_planner_errors": data.get("numPlannerErrors", 0),
        "num_schedule_errors": data.get("numScheduleErrors", 0),
        "err_by_msg": err_by_msg, "err_by_tick": err_by_tick, "err_pairs": err_pairs,
        "n_tasks_seen": len(tasks),
        "plan_rows": plan_rows, "sched_rows": sched_rows,
    }


def pct(x, tot):
    return f"{100.0*x/tot:5.1f}%" if tot else "  n/a"


def stats(xs):
    if not xs:
        return None
    s = sorted(xs)
    n = len(s)
    return {
        "n": n, "min": s[0], "max": s[-1],
        "mean": sum(s) / n,
        "p50": s[n // 2], "p90": s[min(n - 1, int(0.9 * n))],
    }


def gini(xs):
    if not xs or sum(xs) == 0:
        return 0.0
    s = sorted(xs)
    n = len(s)
    cum = sum((i + 1) * v for i, v in enumerate(s))
    return (2 * cum) / (n * sum(s)) - (n + 1) / n


def read_csv(path):
    rows = []
    with open(path) as f:
        header = f.readline().strip().split(",")
        for line in f:
            line = line.strip()
            if not line:
                continue
            vals = line.split(",")
            row = {}
            for k, v in zip(header, vals):
                try:
                    row[k] = float(v) if "." in v else int(v)
                except ValueError:
                    row[k] = v
            rows.append(row)
    return rows


def _q(v, q):
    return sorted(v)[int(q * (len(v) - 1))] if v else 0


def pipeline_section(R, w):
    mk = R["makespan"] or 1
    waits = [x for _, x in R["pickup"]]
    servs = [x for _, x in R["service"]]
    w("\nTASK PIPELINE  (reveal -> assign -> complete; ticks)")
    if waits:
        inst = 100.0 * sum(1 for x in waits if x <= 1) / len(waits)
        w(f"  pickup wait (reveal->assign)  n={len(waits)}  mean={sum(waits)/len(waits):.0f}"
          f"  p50={_q(waits,.5)}  p90={_q(waits,.9)}  max={max(waits)}")
        w(f"    assigned within 1 tick: {inst:.1f}%   never assigned: {R['never_assigned']} of {R['n_revealed']} revealed")
    if servs:
        w(f"  service (assign->complete)    n={len(servs)}  mean={sum(servs)/len(servs):.0f}"
          f"  p50={_q(servs,.5)}  p90={_q(servs,.9)}")
    if waits and servs and _q(waits,.5) * 10 < _q(servs,.5):
        w("  >> pickup wait << service: assignment speed is NOT the bottleneck; paths/congestion are.")
    def fifths(pairs):
        out=[]
        for k in range(5):
            lo,hi=k*mk//5,(k+1)*mk//5
            vals=[v for t,v in pairs if lo<=t<hi]
            out.append(_q(vals,.5) if vals else -1)
        return out
    dhs = [d for _, d, _ in R.get("deadheads", [])]
    if dhs:
        w(f"  deadhead (assign->open)       n={len(dhs)}  mean={sum(dhs)/len(dhs):.0f}"
          f"  p50={_q(dhs,.5)}  p90={_q(dhs,.9)}   assigned-but-never-opened={R['dh_censored']}")
        pr = [x for _, x in R.get("processing", [])]
        if pr:
            w(f"  processing (open->complete)   n={len(pr)}  mean={sum(pr)/len(pr):.0f}"
              f"  p50={_q(pr,.5)}  p90={_q(pr,.9)}")
        w(f"  deadhead p50 by run-fifth: {fifths([(t, d) for t, d, _ in R['deadheads']])}")
    w(f"  pickup p50 by run-fifth : {fifths(R['pickup'])}   (-1 = none)")
    w(f"  service p50 by run-fifth: {fifths(R['service'])}")
    w("\nRUN-PHASE TRENDS  (10 equal time bins)")
    w(f"  completions : {R['comp_b']}")
    w(f"  pool depth  : {R['pool_b']}   (rising pool + completions->0 tail = CLIFF / service collapse)")
    t=R["trend"]; tots=[max(t['move'][k]+t['rotate'][k]+t['wait'][k],1) for k in range(10)]
    w(f"  move %      : {[round(100*t['move'][k]/tots[k]) for k in range(10)]}")
    w(f"  rotate %    : {[round(100*t['rotate'][k]/tots[k]) for k in range(10)]}")
    w(f"  wait %      : {[round(100*t['wait'][k]/tots[k]) for k in range(10)]}")


def report(R):
    out = []
    w = out.append
    cap = R["capacity"]
    b = R["buckets"]
    w("=" * 64)
    w(f"  RUN SUMMARY   team={R['team']}  makespan={R['makespan']}  "
      f"max_counter={R['max_counter']}")
    w(f"  tasks finished      : {R['finished']}")
    if R["team"] and R["makespan"]:
        w(f"  throughput          : {R['finished']/R['makespan']:.3f} tasks/tick"
          f"   ({1000.0*R['finished']/cap:.3f} tasks / 1000 agent-ticks)")
    w("=" * 64)

    # ---- agent-tick budget ----
    w("\nAGENT-TICK BUDGET  (where all capacity goes; % of team*makespan)")
    order = ["move", "rotate", "forced_delay", "idle_unassigned",
             "blocked_wait"]
    accounted = sum(b.get(k, 0) for k in order)
    labels = {
        "move": "move (FW)                productive",
        "rotate": "rotate (CR/CCR)          orientation overhead",
        "forced_delay": "forced_delay             ENVIRONMENT (unavoidable)",
        "idle_unassigned": "idle_unassigned          SCHEDULER / pool starvation",
        "blocked_wait": "blocked_wait             CONGESTION / planner / executor",
    }
    for k in order:
        v = b.get(k, 0)
        w(f"  {labels[k]:50s} {v:>14,d}  {pct(v, cap)}")
    leftover = cap - accounted
    if abs(leftover) > 0:
        w(f"  {'(unaccounted: path<->makespan rounding)':50s} {leftover:>14,d}  {pct(leftover, cap)}")
    if R["na_ticks"]:
        w(f"  note: {R['na_ticks']:,d} of the wait ticks were NA('T') actions")
    if not R["have_sched"]:
        w("  WARNING: actualSchedule missing/!=teamSize -> idle split unavailable")
        w("           (rerun with outputScreen<=1). blocked_wait folds in idle.")
    if not R["have_delay"]:
        w("  WARNING: delayIntervals missing -> forced_delay folded into waits.")

    # ---- idle decomposition (the headline) ----
    wait_tot = b.get("forced_delay", 0) + b.get("idle_unassigned", 0) + b.get("blocked_wait", 0)
    pipeline_section(R, w)
    w(f"\nIDLE DECOMPOSITION  (total non-productive wait = {wait_tot:,d}, "
      f"{pct(wait_tot, cap)} of capacity)")
    if wait_tot:
        for k in ["forced_delay", "idle_unassigned", "blocked_wait"]:
            v = b.get(k, 0)
            w(f"  {k:18s} {v:>14,d}   {pct(v, wait_tot)} of idle")
        w("  >> idle_unassigned high  => scheduler not feeding agents (tau-gate / pool).")
        w("  >> blocked_wait   high  => congestion: planner guide paths / executor / chokepoints.")

    # ---- task latency ----
    lat = stats(R["latencies"])
    if lat:
        w(f"\nTASK LATENCY  (completed - revealed, ticks; n={lat['n']})")
        w(f"  mean={lat['mean']:.0f}  p50={lat['p50']}  p90={lat['p90']}  max={lat['max']}")
        w("  rising p90/max over a run => task pool backing up (reveal faster than service).")

    # ---- fairness ----
    dd = R["done_dist"]
    if dd:
        st = stats(dd)
        zero = sum(1 for x in dd if x == 0)
        w(f"\nPER-AGENT TASKS DONE  (fairness; n={st['n']})")
        w(f"  min={st['min']}  p50={st['p50']}  mean={st['mean']:.1f}  "
          f"max={st['max']}  gini={gini(dd):.2f}")
        w(f"  agents that finished ZERO tasks: {zero}  ({pct(zero, st['n'])})")
        w("  many zero-task agents + high idle_unassigned => starved by tau-gate / active_cap.")

    # ---- collisions / errors ----
    w(f"\nERRORS  numPlannerErrors={R['num_planner_errors']}  "
      f"numScheduleErrors={R['num_schedule_errors']}")
    if R["err_by_msg"]:
        w("  by type:")
        for msg, c in R["err_by_msg"].most_common(6):
            w(f"    {c:>8,d}  {msg[:60]}")
    if R["err_pairs"]:
        w("  top recurring agent pairs (repeated conflicts = a chokepoint):")
        for (a1, a2), c in R["err_pairs"].most_common(5):
            w(f"    {c:>5,d}x  agents {a1} <-> {a2}")
    if R["err_by_tick"]:
        peak = R["err_by_tick"].most_common(3)
        w("  busiest ticks: " + ", ".join(f"t={t}({c})" for t, c in peak))

    # ---- planner timing (optional) ----
    if R["plan_rows"]:
        pr = R["plan_rows"]
        ms = stats([r["plan_ms"] for r in pr])
        aw = stats([r["all_wait"] for r in pr if "all_wait" in r])
        np_ = stats([r["no_plan"] for r in pr if "no_plan" in r])
        w(f"\nPLANNER TIMING  (LORR_PLAN_LOG, {len(pr)} rounds)")
        w(f"  plan_ms: mean={ms['mean']:.0f}  p90={ms['p90']:.0f}  max={ms['max']:.0f}"
          + (f"  limit~{pr[-1].get('limit')}" if pr and 'limit' in pr[-1] else ""))
        if aw:
            w(f"  all_wait agents/round: mean={aw['mean']:.0f}  max={aw['max']:.0f}"
              "   (high => planner not producing live steps = effective timeout)")
        if np_:
            w(f"  no_plan agents/round : mean={np_['mean']:.0f}  max={np_['max']:.0f}")

    # ---- scheduler timing (optional) ----
    if R["sched_rows"]:
        sr = R["sched_rows"]
        pool = stats([r["free_tasks_pooled"] for r in sr if "free_tasks_pooled" in r])
        dh = stats([r["mean_dh"] for r in sr if "mean_dh" in r and r["mean_dh"]])
        ms = stats([r["sched_ms"] for r in sr if "sched_ms" in r])
        w(f"\nSCHEDULER  (LORR_SCHED_LOG, {len(sr)} rounds)")
        if ms:
            w(f"  sched_ms: mean={ms['mean']:.1f}  p90={ms['p90']:.1f}  max={ms['max']:.1f}")
        if pool:
            w(f"  pooled (unassigned) tasks: mean={pool['mean']:.0f}  min={pool['min']}  max={pool['max']}")
            w("    pool near 0 => draining (every free agent forced to a far task);")
            w("    pool large & growing => reveal outpaces service (scheduler throughput cap).")
        if dh:
            w(f"  mean deadhead of matches : mean={dh['mean']:.0f}  max={dh['max']:.0f}")

    w("")
    return "\n".join(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("output_json")
    ap.add_argument("--plan-log", help="CSV from LORR_PLAN_LOG")
    ap.add_argument("--sched-log", help="CSV from LORR_SCHED_LOG")
    ap.add_argument("--json", help="write machine-readable summary to this path")
    args = ap.parse_args()

    with open(args.output_json) as f:
        data = json.load(f)
    plan_rows = read_csv(args.plan_log) if args.plan_log else None
    sched_rows = read_csv(args.sched_log) if args.sched_log else None

    R = analyze(data, plan_rows, sched_rows)
    print(report(R))

    if args.json:
        skip = ("per_agent_ticks", "per_agent_wait", "latencies", "done_dist",
                "plan_rows", "sched_rows", "err_by_msg", "err_by_tick", "err_pairs")
        dump = {k: v for k, v in R.items() if k not in skip}
        dump["err_by_msg"] = dict(R["err_by_msg"])
        dump["err_top_pairs"] = [{"agents": list(p), "count": c}
                                 for p, c in R["err_pairs"].most_common(10)]
        dump["err_peak_ticks"] = [{"tick": t, "count": c}
                                  for t, c in R["err_by_tick"].most_common(10)]
        dump["latency_stats"] = stats(R["latencies"])
        dump["done_stats"] = stats(R["done_dist"])
        dump["gini_done"] = gini(R["done_dist"])
        with open(args.json, "w") as f:
            json.dump(dump, f, indent=2)


if __name__ == "__main__":
    main()
