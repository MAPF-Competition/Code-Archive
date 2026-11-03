#!/usr/bin/env python3
"""Phase-1 failure-diagnosis KPIs for LORR26 benchmarks.

Pure, side-effect-free parsers that turn the simulator's output JSON + log
into the KPIs that actually explain a low score. Kept separate from
analyze_run.py so each function is small, independently testable
(`python3 scripts/kpi_extra.py --self-test`), and grounded in the real
data contract (verified against results/latest/*.json + *.log, HEAD code):

  - events[] = (tick, agent, task_id, idx_next_loc). It is logged on EVERY
    waypoint reach (TaskManager.cpp:155), so idx_next_loc is the waypoint
    index reached, NOT an event-type enum. A task FINISHES when
    idx_next_loc == its leg count (TaskManager.cpp:140-142). A task's legs =
    len(locs)//2 (locs is a flat [x0,y0,x1,y1,...] list). There is NO
    'assigned' event here — assignment timing comes from actualSchedule.
  - actualSchedule[i] = 't0:tid0,t1:tid1,...'; tid==-1 marks an unassigned
    span (CompetitionSystem.cpp:415-433). The leading entry uses a HUGE
    sentinel tick (uninitialized timestep) for the INITIAL (t0) assignment;
    it is mapped to tick 0, NOT dropped -- on iron it holds a real task (the
    scheduler assigns the full cap at t0), so dropping it undercounts the
    working fleet (the false 'slow ramp' / 'starvation' reading).
  - A 'planner timeout' log line = the planner blew the per-tick planning
    budget and the framework discarded the late plan (CompetitionSystem.cpp
    :198, winner_gate.h:309). Counting them is the authoritative
    deadline-overrun signal.
  - actualPaths[i] = RLE segments '[(tick,x,y,o,?):(W d,F d,...)]'. A W tick
    is an IDLE wait when the agent is unassigned (cap/starvation, e.g. iron's
    parked fleet) and an ACTIVE wait when assigned (congestion, e.g.
    warehouse corridors). Separating them stops conflating iron's cap problem
    with warehouse's traffic jam.

None of these KPIs use raw cross-map task COUNT as a success metric, and none
optimize a per-window progress proxy (block_score) -- both are proven
misleading here. The normalized proxy below is an explicit LOCAL heuristic,
not the official [0,1] competition score (which needs eval-server best-known
references the repo does not carry).
"""

import json
import math
import re

SEG_RE = re.compile(r"\[\((\d+),\d+,\d+,\d+,\d+\):\(([^)]*)\)\]")
ACT_RE = re.compile(r"([FRCW])\s+(\d+)")


def percentile(sorted_vals, p):
    """Linear-interpolated percentile of an already-sorted list."""
    if not sorted_vals:
        return 0.0
    if len(sorted_vals) == 1:
        return float(sorted_vals[0])
    k = (len(sorted_vals) - 1) * p / 100.0
    f = int(k)
    c = min(f + 1, len(sorted_vals) - 1)
    return float(sorted_vals[f] + (sorted_vals[c] - sorted_vals[f]) * (k - f))


def gini(values):
    """Gini coefficient of a non-negative distribution (0 = perfectly even)."""
    v = sorted(values)
    n = len(v)
    s = sum(v)
    if n == 0 or s == 0:
        return 0.0
    cum = sum((i + 1) * x for i, x in enumerate(v))
    return (2.0 * cum) / (n * s) - (n + 1.0) / n


# ---- Tasks --------------------------------------------------------------------

def task_leg_counts(tasks):
    """task_id -> waypoint (leg) count = len(locs)//2. A task finishes when its
    idx_next_loc reaches this value."""
    out = {}
    for t in tasks:
        if len(t) > 2 and isinstance(t[2], list):
            out[t[0]] = len(t[2]) // 2
    return out


def reveal_ticks(tasks):
    """task_id -> reveal tick."""
    return {t[0]: t[1] for t in tasks if len(t) > 1}


def count_finishes(events, leg_counts):
    """True task completions: events whose idx_next_loc == the task's leg count.
    Returns (finish_events=[(tick, agent, task_id)], finishes_per_agent)."""
    finishes = []
    per_agent = {}
    for e in events:
        if len(e) < 4:
            continue
        tick, ag, tid, idx = e[0], e[1], e[2], e[3]
        if leg_counts.get(tid) == idx:
            finishes.append((tick, ag, tid))
            per_agent[ag] = per_agent.get(ag, 0) + 1
    return finishes, per_agent


def throughput_windows(finish_events, window=100):
    """Completions binned per `window` ticks (keyed by window start)."""
    win = {}
    for tick, _ag, _tid in finish_events:
        w = (tick // window) * window
        win[w] = win.get(w, 0) + 1
    return win


def throughput_decay(windows, makespan, window=100):
    """Peak vs late-run sustained throughput. A large drop = gridlock onset
    that a single mean (and any per-window proxy) cannot see."""
    if not windows or makespan <= 0:
        return {"thpt_peak_win": 0, "thpt_late_win": 0.0, "thpt_decay_pct": 0.0}
    peak = max(windows.values())
    last_start = max(0, makespan - 3 * window)
    late = [v for w, v in windows.items() if w >= last_start]
    late_mean = sum(late) / len(late) if late else 0.0
    decay = (1.0 - late_mean / peak) * 100.0 if peak > 0 else 0.0
    return {"thpt_peak_win": peak, "thpt_late_win": late_mean,
            "thpt_decay_pct": decay}


# ---- Schedule (assignment timeline) ------------------------------------------

def parse_schedule_str(s, makespan):
    """actualSchedule[i] -> sorted [(tick, tid)] change-points within
    [0, makespan]. The leading entry carries a HUGE sentinel tick (an
    uninitialized timestep, e.g. 959198009 / 741880117) that encodes the
    INITIAL (t0) assignment state -- it is NOT garbage. It is mapped to tick 0,
    not dropped: on iron the sentinel holds a real task id (the scheduler
    assigns the full cap at t0), so dropping it undercounts the working fleet
    (the 'slow ramp' / 'starvation' artifact). When the sentinel tid is -1 the
    agent simply starts unassigned (warehouse), so mapping to 0 is harmless."""
    pts = []
    for tok in s.split(","):
        if ":" not in tok:
            continue
        k, v = tok.rsplit(":", 1)
        try:
            k = int(k)
            v = int(v)
        except ValueError:
            continue
        if k < 0:
            continue
        if k > makespan:
            k = 0  # initial-assignment sentinel = the t0 schedule state
        pts.append((k, v))
    pts.sort()
    return pts


def assignment_intervals(points, makespan):
    """Change-points -> [start, end) spans where the agent is assigned
    (tid != -1)."""
    iv = []
    for i, (t, tid) in enumerate(points):
        end = points[i + 1][0] if i + 1 < len(points) else makespan
        if tid != -1 and end > t:
            iv.append((t, end))
    return iv


def assignment_events(points):
    """Change-points -> [(tick, tid)] where a NEW task becomes assigned."""
    evs = []
    prev = None
    for t, tid in points:
        if tid != -1 and tid != prev:
            evs.append((t, tid))
        prev = tid
    return evs


def fleet_utilization(schedules, team_size, makespan):
    """Peak/mean assigned-agent count over time and as a fraction of the fleet.
    The decisive iron KPI: a low util_peak with errors==0 = fleet starvation
    (cap), not a compute limit."""
    delta = [0] * (makespan + 2)
    ever = 0
    for s in schedules:
        ivs = assignment_intervals(parse_schedule_str(s, makespan), makespan)
        if ivs:
            ever += 1
        for a, b in ivs:
            if 0 <= a <= makespan:
                delta[a] += 1
            if 0 <= b <= makespan:
                delta[b] -= 1
    cur = peak = total = 0
    for t in range(makespan + 1):
        cur += delta[t]
        peak = max(peak, cur)
        total += cur
    mean = total / (makespan + 1) if makespan >= 0 else 0.0
    ts = team_size or 1
    return {
        "assigned_peak": peak,
        "assigned_mean": mean,
        "fleet_util_peak_pct": peak / ts * 100.0,
        "fleet_util_mean_pct": mean / ts * 100.0,
        "agents_ever_assigned": ever,
        "agents_never_assigned": (team_size - ever) if team_size else 0,
    }


def assign_latencies(schedules, reveal, makespan):
    """Reveal->assign latency percentiles, from actualSchedule (NOT events --
    there is no assign event)."""
    lats = []
    for s in schedules:
        pts = parse_schedule_str(s, makespan)
        for t, tid in assignment_events(pts):
            r = reveal.get(tid)
            if r is not None and t >= r:
                lats.append(t - r)
    if not lats:
        return {"assign_lat_p50": -1, "assign_lat_p95": -1,
                "assign_lat_p99": -1, "assign_lat_mean": -1}
    ds = sorted(lats)
    return {
        "assign_lat_p50": percentile(ds, 50),
        "assign_lat_p95": percentile(ds, 95),
        "assign_lat_p99": percentile(ds, 99),
        "assign_lat_mean": sum(lats) / len(lats),
    }


# ---- Action mix + wait classification ----------------------------------------

def agent_action_runs(path):
    """Yield (action, start_tick, duration) absolute-tick runs from one agent's
    actualPaths RLE."""
    for seg in SEG_RE.finditer(path):
        t = int(seg.group(1))
        for am in ACT_RE.finditer(seg.group(2)):
            act = am.group(1)
            dur = int(am.group(2))
            yield act, t, dur
            t += dur


def _overlap_ticks(a, b, intervals):
    """Ticks of [a, b) covered by [start, end) intervals."""
    cov = 0
    for s, e in intervals:
        lo = max(a, s)
        hi = min(b, e)
        if hi > lo:
            cov += hi - lo
    return cov


def action_mix(actual_paths, schedules, makespan):
    """F/R/C/W split, with W classified into idle (unassigned = cap/starvation)
    vs active (assigned = congestion). SolverStats v3 provides the cleaner
    post-delay stall split when tickdump instrumentation is enabled."""
    tot = {"F": 0, "R": 0, "C": 0, "W": 0}
    idle_wait = 0
    active_wait = 0
    total = 0
    for i, path in enumerate(actual_paths):
        iv = []
        if i < len(schedules):
            iv = assignment_intervals(
                parse_schedule_str(schedules[i], makespan), makespan)
        for act, t0, dur in agent_action_runs(path):
            tot[act] = tot.get(act, 0) + dur
            total += dur
            if act == "W":
                aw = _overlap_ticks(t0, t0 + dur, iv)
                active_wait += aw
                idle_wait += dur - aw
    go = tot["F"] + tot["R"] + tot["C"]
    pct = (lambda x: x / total * 100.0 if total else 0.0)
    return {
        "act_F": tot["F"], "act_R": tot["R"], "act_C": tot["C"], "act_W": tot["W"],
        "total_action_ticks": total,
        "go_pct": pct(go),
        "wait_pct": pct(tot["W"]),
        "rot_pct": pct(tot["R"]),
        "idle_wait_pct": pct(idle_wait),
        "active_wait_pct": pct(active_wait),
    }


def path_shape(paths, prefix):
    """Straightness / rotation-overhead proxy from RLE action streams.

    This is intentionally derived from the standard output JSON so normal
    score-binary bench runs get the KPI without TickDump. F ticks are the
    realized forward-action ticks; R/C are turn ticks. `*_tortuosity_proxy`
    is action work per forward tick (1.0 = all forward, higher = more turn/wait
    overhead), and `*_straight_run_*` summarizes consecutive F-run lengths.
    """
    f_ticks = 0
    turn_ticks = 0
    wait_ticks = 0
    straight_runs = []
    for path in paths:
        for act, _t0, dur in agent_action_runs(path):
            if act == "F":
                f_ticks += dur
                straight_runs.append(dur)
            elif act in ("R", "C"):
                turn_ticks += dur
            elif act == "W":
                wait_ticks += dur
    moving = f_ticks + turn_ticks
    total = moving + wait_ticks
    runs = sorted(straight_runs)
    return {
        f"{prefix}_forward_ticks": f_ticks,
        f"{prefix}_turn_ticks": turn_ticks,
        f"{prefix}_wait_ticks": wait_ticks,
        f"{prefix}_turns_per_forward": turn_ticks / f_ticks if f_ticks else 0.0,
        f"{prefix}_turn_pct_moving": turn_ticks / moving * 100.0 if moving else 0.0,
        f"{prefix}_tortuosity_proxy": total / f_ticks if f_ticks else 0.0,
        f"{prefix}_straight_run_p50": percentile(runs, 50),
        f"{prefix}_straight_run_p95": percentile(runs, 95),
    }


# ---- Deadline (planner budget health) ----------------------------------------

_DEADLINE_RE = re.compile(
    r"\[(\d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2}\.\d+)\].*"
    r"\[timetick=(-?\d+)\] planner (returns|timeout)")
_ROVNOU_DEADLINE_RE = re.compile(r"\[ROVNOU:DEADLINE\]\s+(.*)")


def parse_deadline_log(log_path, opener=open):
    """Planner deadline health. planner_timeout_count is the AUTHORITATIVE
    over-budget signal (late plan discarded). wall_ms_* are a COARSE
    inter-cycle proxy from consecutive timestamp deltas (they include the
    execution gap, so they over-state pure planner time -- prefer PROF_TICK
    planner ms when --profile is on). `opener` is injectable for testing."""
    from datetime import datetime
    res = {
        "planner_returns_count": 0,
        "planner_timeout_count": 0,
        "over_budget_ticks": 0,
        "wall_ms_p50": 0.0,
        "wall_ms_p95": 0.0,
        "wall_ms_p99": 0.0,
        "wall_ms_coarse": True,
        "rovnou_deadline_samples": 0,
        "rovnou_deadline_cuts": 0,
        "rovnou_deadline_fires": 0,
        "rovnou_deadline_used_max": 0,
        "rovnou_deadline_work_limit_min": 0,
    }
    rows = []
    try:
        f = opener(log_path)
    except (OSError, TypeError):
        return res
    with f:
        for line in f:
            rm = _ROVNOU_DEADLINE_RE.search(line)
            if rm:
                fields = dict(re.findall(
                    r"([A-Za-z0-9_]+)=(-?\d+)", rm.group(1)))
                res["rovnou_deadline_samples"] += 1
                res["rovnou_deadline_cuts"] += _int_field(
                    fields, "deadline_cut")
                res["rovnou_deadline_fires"] += _int_field(
                    fields, "deadline_fires")
                res["rovnou_deadline_used_max"] = max(
                    res["rovnou_deadline_used_max"], _int_field(fields, "used"))
                work_limit = _int_field(fields, "work_limit")
                if (res["rovnou_deadline_work_limit_min"] == 0 or
                        work_limit < res["rovnou_deadline_work_limit_min"]):
                    res["rovnou_deadline_work_limit_min"] = work_limit
            m = _DEADLINE_RE.search(line)
            if not m:
                continue
            try:
                ts = datetime.strptime(m.group(1)[:26], "%Y-%m-%d %H:%M:%S.%f")
            except ValueError:
                continue
            kind = m.group(3)
            rows.append(ts)
            if kind == "timeout":
                res["planner_timeout_count"] += 1
            else:
                res["planner_returns_count"] += 1
    res["over_budget_ticks"] = res["planner_timeout_count"]
    deltas = []
    for i in range(1, len(rows)):
        dt = (rows[i] - rows[i - 1]).total_seconds() * 1000.0
        if dt >= 0:
            deltas.append(dt)
    if deltas:
        ds = sorted(deltas)
        res["wall_ms_p50"] = percentile(ds, 50)
        res["wall_ms_p95"] = percentile(ds, 95)
        res["wall_ms_p99"] = percentile(ds, 99)
    return res


# ---- Route supply (S1-M0 guide demand / unique-goal visibility) --------------

_ROUTE_SUPPLY_RE = re.compile(r"\[ROUTE_SUPPLY\]\s+(.*)")
_PROGRESS_RE = re.compile(r"\[PROG\]\s+(.*)")
_ALTQ_RE = re.compile(r"\[ALTQ\]\s+(.*)")
_ROVNOU_FLOW_RE = re.compile(r"\[ROVNOU:FLOW\]\s+(.*)")
_ROVNOU_PPRICE_RE = re.compile(r"\[ROVNOU:PPRICE\]\s+(.*)")


def _int_field(fields, name, default=0):
    try:
        return int(fields.get(name, default))
    except (TypeError, ValueError):
        return default


def parse_route_supply_log(log_path, opener=open):
    """Aggregate [ROUTE_SUPPLY] planner lines.

    required measures routing demand, unique_goal estimates shared-field
    amortization, and processed/required is the actual guide supply rate.
    """
    res = {
        "route_supply_samples": 0,
        "route_supply_required_sum": 0,
        "route_supply_unique_goal_sum": 0,
        "route_supply_duplicate_sum": 0,
        "route_supply_processed_sum": 0,
        "route_supply_admitted_stuck_sum": 0,
        "route_supply_admitted_backlog_sum": 0,
        "route_supply_gradient_carried_sum": 0,
        "route_supply_h0_samples": 0,
        "route_supply_deadline_samples": 0,
        "route_supply_completion_pct": 0.0,
        "route_supply_dedup_savings_pct": 0.0,
        "route_supply_reuse_ratio": 0.0,
    }
    try:
        f = opener(log_path)
    except (OSError, TypeError):
        return res
    with f:
        for line in f:
            m = _ROUTE_SUPPLY_RE.search(line)
            if not m:
                continue
            fields = dict(re.findall(r"([A-Za-z0-9_]+)=(-?\d+)", m.group(1)))
            required = _int_field(fields, "required")
            unique_goal = _int_field(fields, "unique_goal")
            duplicate = _int_field(fields, "duplicate")
            processed = _int_field(fields, "processed")
            res["route_supply_samples"] += 1
            res["route_supply_required_sum"] += required
            res["route_supply_unique_goal_sum"] += unique_goal
            res["route_supply_duplicate_sum"] += duplicate
            res["route_supply_processed_sum"] += processed
            res["route_supply_admitted_stuck_sum"] += _int_field(
                fields, "admitted_stuck")
            res["route_supply_admitted_backlog_sum"] += _int_field(
                fields, "admitted_backlog")
            res["route_supply_gradient_carried_sum"] += _int_field(
                fields, "gradient_carried")
            res["route_supply_h0_samples"] += _int_field(fields, "h0")
            res["route_supply_deadline_samples"] += _int_field(fields, "deadline")

    required_sum = res["route_supply_required_sum"]
    unique_sum = res["route_supply_unique_goal_sum"]
    if required_sum > 0:
        res["route_supply_completion_pct"] = (
            res["route_supply_processed_sum"] / required_sum * 100.0)
        res["route_supply_dedup_savings_pct"] = (
            res["route_supply_duplicate_sum"] / required_sum * 100.0)
    if unique_sum > 0:
        res["route_supply_reuse_ratio"] = required_sum / unique_sum
    return res


def parse_altq_log(log_path, opener=open):
    """Aggregate [ALTQ] ALT-gradient quality lines."""
    res = {
        "altq_samples": 0,
        "altq_queries_sum": 0,
        "altq_subset_selects_sum": 0,
        "altq_plateau_samples_sum": 0,
        "altq_plateau_hits_sum": 0,
        "altq_init_ms_max": 0,
        "altq_plateau_pct": 0.0,
    }
    try:
        f = opener(log_path)
    except (OSError, TypeError):
        return res
    with f:
        for line in f:
            m = _ALTQ_RE.search(line)
            if not m:
                continue
            fields = dict(re.findall(r"([A-Za-z0-9_]+)=(-?\d+)", m.group(1)))
            res["altq_samples"] += 1
            res["altq_queries_sum"] += _int_field(fields, "queries")
            res["altq_subset_selects_sum"] += _int_field(
                fields, "subset_selects")
            res["altq_plateau_samples_sum"] += _int_field(
                fields, "plateau_samples")
            res["altq_plateau_hits_sum"] += _int_field(
                fields, "plateau_hits")
            res["altq_init_ms_max"] = max(
                res["altq_init_ms_max"], _int_field(fields, "init_ms"))
    samples = res["altq_plateau_samples_sum"]
    if samples > 0:
        res["altq_plateau_pct"] = (
            res["altq_plateau_hits_sum"] / samples * 100.0)
    return res


def parse_progress_log(log_path, opener=open):
    """Aggregate [PROG] planner lines.

    fleet_progress is the signed ALT-distance reduction over sampled agents;
    gradient_carried counts agents that actually moved closer; plateau_agents
    counts samples that did not make positive progress.
    """
    res = {
        "progress_samples": 0,
        "progress_fleet_sum": 0,
        "progress_gradient_carried_sum": 0,
        "progress_plateau_agents_sum": 0,
        "progress_agent_samples": 0,
        "progress_avg_per_sample": 0.0,
        "progress_gradient_carried_pct": 0.0,
        "progress_plateau_pct": 0.0,
    }
    try:
        f = opener(log_path)
    except (OSError, TypeError):
        return res
    with f:
        for line in f:
            m = _PROGRESS_RE.search(line)
            if not m:
                continue
            fields = dict(re.findall(r"([A-Za-z0-9_]+)=(-?\d+)", m.group(1)))
            fleet_progress = _int_field(fields, "fleet_progress")
            gradient_carried = _int_field(fields, "gradient_carried")
            plateau_agents = _int_field(fields, "plateau_agents")
            samples = _int_field(fields, "samples")
            res["progress_samples"] += 1
            res["progress_fleet_sum"] += fleet_progress
            res["progress_gradient_carried_sum"] += gradient_carried
            res["progress_plateau_agents_sum"] += plateau_agents
            res["progress_agent_samples"] += samples

    if res["progress_samples"] > 0:
        res["progress_avg_per_sample"] = (
            res["progress_fleet_sum"] / res["progress_samples"])
    if res["progress_agent_samples"] > 0:
        res["progress_gradient_carried_pct"] = (
            res["progress_gradient_carried_sum"] /
            res["progress_agent_samples"] * 100.0)
        res["progress_plateau_pct"] = (
            res["progress_plateau_agents_sum"] /
            res["progress_agent_samples"] * 100.0)
    return res


def parse_rovnou_c1_log(log_path, opener=open):
    """Aggregate C-1 flow/portal-price engagement lines."""
    res = {
        "rovnou_flow_samples": 0,
        "rovnou_flow_rebuilds": 0,
        "rovnou_flow_threads_max": 0,
        "rovnou_flow_period_max": 0,
        "rovnou_flow_prewarm_requested_sum": 0,
        "rovnou_flow_prewarm_unique_sum": 0,
        "rovnou_flow_prewarm_built_sum": 0,
        "rovnou_flow_prewarm_cached_sum": 0,
        "rovnou_pprice_samples": 0,
        "rovnou_pprice_nonzero_max": 0,
        "rovnou_pprice_occ_p95_pm_max": 0,
        "rovnou_pprice_price_p95_max": 0,
    }
    try:
        f = opener(log_path)
    except (OSError, TypeError):
        return res
    with f:
        for line in f:
            fm = _ROVNOU_FLOW_RE.search(line)
            if fm:
                fields = dict(re.findall(
                    r"([A-Za-z0-9_]+)=(-?\d+)", fm.group(1)))
                res["rovnou_flow_samples"] += 1
                res["rovnou_flow_rebuilds"] += _int_field(fields, "rebuild")
                res["rovnou_flow_threads_max"] = max(
                    res["rovnou_flow_threads_max"], _int_field(fields, "threads"))
                res["rovnou_flow_period_max"] = max(
                    res["rovnou_flow_period_max"], _int_field(fields, "period"))
                res["rovnou_flow_prewarm_requested_sum"] += _int_field(
                    fields, "prewarm_requested")
                res["rovnou_flow_prewarm_unique_sum"] += _int_field(
                    fields, "prewarm_unique")
                res["rovnou_flow_prewarm_built_sum"] += _int_field(
                    fields, "prewarm_built")
                res["rovnou_flow_prewarm_cached_sum"] += _int_field(
                    fields, "prewarm_cached")
            pm = _ROVNOU_PPRICE_RE.search(line)
            if pm:
                fields = dict(re.findall(
                    r"([A-Za-z0-9_]+)=(-?\d+)", pm.group(1)))
                res["rovnou_pprice_samples"] += 1
                res["rovnou_pprice_nonzero_max"] = max(
                    res["rovnou_pprice_nonzero_max"],
                    _int_field(fields, "nonzero"))
                res["rovnou_pprice_occ_p95_pm_max"] = max(
                    res["rovnou_pprice_occ_p95_pm_max"],
                    _int_field(fields, "occ_p95_pm"))
                res["rovnou_pprice_price_p95_max"] = max(
                    res["rovnou_pprice_price_p95_max"],
                    _int_field(fields, "price_p95"))
    return res


# ---- Validity gating + normalized proxy + fairness ---------------------------

def validity_gate(data, process_exit_status=0):
    """A 'good' throughput on an INVALID run is never a win. Surfaces the error
    counters (incl. the dead numEntryTimeouts passthrough) before any
    comparison."""
    errs = data.get("errors", [])
    planner_errs = data.get("numPlannerErrors", 0)
    sched_errs = data.get("numScheduleErrors", 0)
    entry_to = data.get("numEntryTimeouts", 0)
    n_errors = len(errs) if isinstance(errs, list) else 0
    valid = (planner_errs == 0 and sched_errs == 0 and entry_to == 0
             and n_errors == 0 and process_exit_status == 0)
    return {
        "planner_errors": planner_errs,
        "schedule_errors": sched_errs,
        "entry_timeouts": entry_to,
        "error_records": n_errors,
        "exit_status": process_exit_status,
        "valid_run": valid,
    }


def normalized_proxy(tasks_finished, team_size, makespan, avg_task_dist,
                     amc=1, overhead=10):
    """LOCAL heuristic score proxy in [0,1] and its gap (=1-proxy). NOT the
    official competition score -- that is an eval-server [0,1] normalization
    against best-known references the repo does not carry. `overhead` (the old
    hardcoded +10) is a parameter, not a magic constant."""
    denom = avg_task_dist * amc + overhead
    theo = (team_size * makespan) / denom if denom > 0 else 0.0
    proxy = 0.0
    if theo > 0:
        proxy = min(1.0, max(0.0, tasks_finished / theo))
    return {
        "theoretical_max_tasks": theo,
        "normalized_proxy": proxy,
        "score_gap": 1.0 - proxy,
    }


def fairness(finishes_per_agent, team_size):
    """Per-agent starvation: zero-completion agents and the Gini of completions
    per agent (high Gini = a few agents do all the work)."""
    counts = [finishes_per_agent.get(a, 0) for a in range(team_size)]
    zero = sum(1 for c in counts if c == 0)
    ts = team_size or 1
    return {
        "agents_zero_finish": zero,
        "zero_finish_pct": zero / ts * 100.0,
        "finish_gini": gini(counts),
        "max_finish_per_agent": max(counts) if counts else 0,
    }


# ---- Phase-2: plan divergence, delay tail, stalls, edge concentration --------

def _expand_actions(path):
    """RLE -> {abs_tick: action} for one agent."""
    out = {}
    for act, t0, dur in agent_action_runs(path):
        for t in range(t0, t0 + dur):
            out[t] = act
    return out


def path_divergence(planner_paths, actual_paths):
    """Plan-vs-execution divergence: fraction of agent-ticks where the executed
    action differs from the planned one (delay-injection / collision-avoidance
    deviation). Zero when plannerPaths == actualPaths (no-delay runs); only
    informative under delay. Identical-string agents take an O(1) fast path."""
    total = 0
    diff = 0
    agents_div = 0
    n = min(len(planner_paths), len(actual_paths))
    for i in range(n):
        if planner_paths[i] == actual_paths[i]:
            for _act, _t0, dur in agent_action_runs(actual_paths[i]):
                total += dur
            continue
        pe = _expand_actions(planner_paths[i])
        ae = _expand_actions(actual_paths[i])
        agent_diff = 0
        for t, a in ae.items():
            total += 1
            if pe.get(t) != a:
                diff += 1
                agent_diff += 1
        if agent_diff:
            agents_div += 1
    return {
        "path_divergence_pct": diff / total * 100.0 if total else 0.0,
        "agents_diverged": agents_div,
        "divergence_ticks": diff,
    }


def delay_tail(delay_intervals, makespan):
    """Per-agent delay distribution tail (the mean delay_rate hides WHICH agents
    gridlock). delayIntervals[i] = [[start, end], ...]."""
    per_agent = []
    max_single = 0
    episodes = 0
    delayed = 0
    for ivs in delay_intervals:
        tot = 0
        for iv in ivs:
            if len(iv) >= 2:
                d = iv[1] - iv[0]
                tot += d
                episodes += 1
                max_single = max(max_single, d)
        if tot > 0:
            delayed += 1
        per_agent.append(tot)
    ds = sorted(per_agent)
    return {
        "delay_agents": delayed,
        "delay_episodes": episodes,
        "delay_max_single": max_single,
        "delay_per_agent_p50": percentile(ds, 50),
        "delay_per_agent_p95": percentile(ds, 95),
        "delay_per_agent_p99": percentile(ds, 99),
    }


def stall_ticks(actual_paths, makespan, n_agents, frac=0.99):
    """Ticks where >= frac of the fleet is waiting at once -- a proxy for
    forced-wait (executor/planner overrun forces every agent to W,
    Simulator.cpp:148-167) OR total gridlock. It is NOT a clean split (a clean
    one needs a framework log line, which is off-limits), so it is reported as a
    candidate / total-stall count."""
    if makespan <= 0 or n_agents <= 0:
        return {"stall_ticks": 0, "stall_pct": 0.0}
    wait = [0] * (makespan + 2)
    for path in actual_paths:
        for act, t0, dur in agent_action_runs(path):
            if act == "W":
                a = max(0, t0)
                b = min(makespan, t0 + dur)
                if b > a:
                    wait[a] += 1
                    wait[b] -= 1
    cur = 0
    stall = 0
    thr = frac * n_agents
    for t in range(makespan):
        cur += wait[t]
        if cur >= thr:
            stall += 1
    return {"stall_ticks": stall, "stall_pct": stall / makespan * 100.0}


SOLVER_STATS_NAMES_V2 = [
    "bypass_fired", "bypass_rejected", "frozen_sim_agents", "predict_resync",
    "plan_tail_truncated", "sched_frozen_skips", "reassign_swaps",
    "fw_passes", "fw_paths_changed", "fw_cap_exits", "guide_invalidations",
    "astar_no_path", "pibt_frozen_holds", "pibt_push_fails",
    "restarts_run", "restarts_improved",
]

# Keep these names in the same order as inc/SolverStats.h. The `_ss` schema
# version is the compatibility guard: add a new entry only with a C++ version
# bump and a self-test fixture that exercises the new index.
SOLVER_STATS_NAMES_V3 = SOLVER_STATS_NAMES_V2 + [
    "stall_ticks", "congestion_stall_ticks", "exogenous_freeze_ticks",
    "executor_overrun_wait_ticks",
]

SOLVER_STATS_NAMES_V5 = SOLVER_STATS_NAMES_V3 + [
    "empty_queue_stop_ticks",
    "planned_forward_ticks", "planned_turn_ticks", "planned_wait_ticks",
    "actual_forward_ticks", "actual_turn_ticks", "actual_wait_ticks",
    "safety_blocked_ticks", "adg_blocked_ticks", "delay_blocked_ticks",
    "guide_paths_required", "guide_paths_processed",
]

SOLVER_STATS_NAMES_V6 = SOLVER_STATS_NAMES_V5 + [
    "candidate_ops_generated", "candidate_ops_accepted",
    "candidate_ops_rejected", "candidate_score_before",
    "candidate_score_after", "candidate_score_gain",
    "candidate_turn_penalty", "candidate_flow_penalty",
    "lns_candidates", "lns_accepted", "lns_rejected", "lns_cost_gain",
]

SOLVER_STATS_NAMES_V7 = SOLVER_STATS_NAMES_V6 + [
    "pibt_candidates_generated", "pibt_candidates_tried",
    "pibt_candidates_selected", "pibt_selected_rank_sum",
    "pibt_selected_h_gap",
]

SOLVER_STATS_NAMES = {
    2: SOLVER_STATS_NAMES_V2,
    3: SOLVER_STATS_NAMES_V3,
    4: SOLVER_STATS_NAMES_V3 + ["empty_queue_stop_ticks"],
    5: SOLVER_STATS_NAMES_V5,
    6: SOLVER_STATS_NAMES_V6,
    7: SOLVER_STATS_NAMES_V7,
}


def parse_solver_stats_dump(path, opener=open):
    """Read cumulative SolverStats `_ss` NDJSON records and expose final totals.

    The stream shares stderr/TICKDUMP_PATH with TickDump. Old v2 records remain
    valid but naturally report zero for the v3 stall split.
    """
    res = {
        "solverstat_samples": 0,
        "ss_stall_ticks": 0,
        "ss_congestion_stall_ticks": 0,
        "ss_exogenous_freeze_ticks": 0,
        "ss_executor_overrun_wait_ticks": 0,
        "ss_empty_queue_stop_ticks": 0,
        "ss_planned_forward_ticks": 0,
        "ss_planned_turn_ticks": 0,
        "ss_planned_wait_ticks": 0,
        "ss_actual_forward_ticks": 0,
        "ss_actual_turn_ticks": 0,
        "ss_actual_wait_ticks": 0,
        "ss_safety_blocked_ticks": 0,
        "ss_adg_blocked_ticks": 0,
        "ss_delay_blocked_ticks": 0,
        "ss_guide_paths_required": 0,
        "ss_guide_paths_processed": 0,
        "ss_candidate_ops_generated": 0,
        "ss_candidate_ops_accepted": 0,
        "ss_candidate_ops_rejected": 0,
        "ss_candidate_score_before": 0,
        "ss_candidate_score_after": 0,
        "ss_candidate_score_gain": 0,
        "ss_candidate_turn_penalty": 0,
        "ss_candidate_flow_penalty": 0,
        "ss_lns_candidates": 0,
        "ss_lns_accepted": 0,
        "ss_lns_rejected": 0,
        "ss_lns_cost_gain": 0,
        "ss_pibt_candidates_generated": 0,
        "ss_pibt_candidates_tried": 0,
        "ss_pibt_candidates_selected": 0,
        "ss_pibt_selected_rank_sum": 0,
        "ss_pibt_selected_h_gap": 0,
    }
    try:
        f = opener(path)
    except (OSError, TypeError):
        return res
    latest = {}
    with f:
        for line in f:
            if '"_ss":1' not in line:
                continue
            try:
                rec = json.loads(line)
            except (TypeError, ValueError):
                continue
            names = SOLVER_STATS_NAMES.get(rec.get("v"))
            counters = rec.get("c", [])
            if not names or not isinstance(counters, list):
                continue
            for idx, name in enumerate(names[:len(counters)]):
                latest[name] = counters[idx]
            res["solverstat_samples"] += 1
    res["ss_stall_ticks"] = int(latest.get("stall_ticks", 0) or 0)
    res["ss_congestion_stall_ticks"] = int(
        latest.get("congestion_stall_ticks", 0) or 0)
    res["ss_exogenous_freeze_ticks"] = int(
        latest.get("exogenous_freeze_ticks", 0) or 0)
    res["ss_executor_overrun_wait_ticks"] = int(
        latest.get("executor_overrun_wait_ticks", 0) or 0)
    res["ss_empty_queue_stop_ticks"] = int(
        latest.get("empty_queue_stop_ticks", 0) or 0)
    for name in (
        "planned_forward_ticks", "planned_turn_ticks", "planned_wait_ticks",
        "actual_forward_ticks", "actual_turn_ticks", "actual_wait_ticks",
        "safety_blocked_ticks", "adg_blocked_ticks", "delay_blocked_ticks",
        "guide_paths_required", "guide_paths_processed",
        "candidate_ops_generated", "candidate_ops_accepted",
        "candidate_ops_rejected", "candidate_score_before",
        "candidate_score_after", "candidate_score_gain",
        "candidate_turn_penalty", "candidate_flow_penalty",
        "lns_candidates", "lns_accepted", "lns_rejected", "lns_cost_gain",
        "pibt_candidates_generated", "pibt_candidates_tried",
        "pibt_candidates_selected", "pibt_selected_rank_sum",
        "pibt_selected_h_gap",
    ):
        res[f"ss_{name}"] = int(latest.get(name, 0) or 0)
    return res


def _solver_stats_counter_map(rec):
    names = SOLVER_STATS_NAMES.get(rec.get("v"))
    counters = rec.get("c", [])
    if not names or not isinstance(counters, list):
        return {}
    out = {}
    for idx, name in enumerate(names[:len(counters)]):
        try:
            out[name] = int(counters[idx])
        except (TypeError, ValueError):
            out[name] = 0
    return out


def _endpoint_entropy_bits(counts):
    total = sum(counts.values())
    if total <= 0:
        return 0.0
    ent = 0.0
    for c in counts.values():
        if c <= 0:
            continue
        p = c / total
        ent -= p * math.log2(p)
    return ent


def tickdump_focus_window(path, start=1000, end=1200, opener=open,
                          max_agents=8, max_cells=10):
    """Native TickDump window diagnostics for path diversity and stalls.

    This intentionally uses `_td` rows emitted from real simulator states
    instead of reconstructing positions from compressed actualPaths. The window
    is half-open [start, end). `_ss` counters are cumulative, so this returns
    per-window deltas by subtracting the latest SolverStats row before `start`
    from the latest row inside the window.
    """
    res = {
        "focus_start": start,
        "focus_end": end,
        "focus_td_samples": 0,
        "focus_agent_ticks": 0,
        "focus_transition_ticks": 0,
        "focus_invalid_position_ticks": 0,
        "focus_cell_move_ticks": 0,
        "focus_turn_in_place_ticks": 0,
        "focus_same_heading_wait_ticks": 0,
        "focus_stationary_ticks": 0,
        "focus_stationary_pct": 0.0,
        "focus_delay_ticks": 0,
        "focus_delay_pct": 0.0,
        "focus_unique_start_cells": 0,
        "focus_unique_end_cells": 0,
        "focus_endpoint_entropy_bits": 0.0,
        "focus_unique_cells_p50": 0.0,
        "focus_unique_cells_p95": 0.0,
        "focus_agents_no_move": 0,
        "focus_agents_lt5_moves": 0,
        "focus_top_agents": [],
        "focus_top_cells": [],
        "focus_candidate_accept_rate_pct": 0.0,
        "focus_h_gain_per_accept": 0.0,
        "focus_turn_flow_ratio": 0.0,
        "focus_guide_completion_pct": 0.0,
        "focus_pibt_avg_selected_rank": 0.0,
        "focus_pibt_h_gap_per_select": 0.0,
        "focus_pibt_try_per_select": 0.0,
    }
    for name in SOLVER_STATS_NAMES_V7:
        res[f"focus_ss_{name}"] = 0

    try:
        f = opener(path)
    except (OSError, TypeError):
        return res

    agents = {}
    cells = {}
    ss_before = {}
    ss_latest = {}

    def cell_key(row, col):
        return f"{row},{col}"

    def cell_value(key):
        r, c = key.split(",", 1)
        return [int(r), int(c)]

    with f:
        for line in f:
            if '"_ss":1' in line:
                try:
                    rec = json.loads(line)
                except (TypeError, ValueError):
                    continue
                counters = _solver_stats_counter_map(rec)
                if not counters:
                    continue
                tick = rec.get("t")
                if tick is None:
                    continue
                if tick < start:
                    ss_before = counters
                elif start <= tick < end:
                    ss_latest = counters
                continue

            if '"_td":1' not in line:
                continue
            try:
                rec = json.loads(line)
            except (TypeError, ValueError):
                continue
            tick = rec.get("t")
            if tick is None or tick < start or tick >= end:
                continue
            rows = int(rec.get("r", 0) or 0)
            cols = int(rec.get("c", 0) or 0)
            arr = rec.get("a", [])
            if not isinstance(arr, list):
                continue
            res["focus_td_samples"] += 1
            for agent_id, row in enumerate(arr):
                if not isinstance(row, list) or len(row) < 6:
                    continue
                try:
                    r = int(row[0])
                    c = int(row[1])
                    ori = int(row[2])
                    delayed = int(row[5])
                except (TypeError, ValueError):
                    continue
                valid = (0 <= r < rows and 0 <= c < cols)
                if not valid:
                    res["focus_invalid_position_ticks"] += 1
                    continue
                key = cell_key(r, c)
                state = agents.setdefault(agent_id, {
                    "agent": agent_id,
                    "samples": 0,
                    "start_cell": [r, c],
                    "end_cell": [r, c],
                    "prev_cell": key,
                    "prev_ori": ori,
                    "unique_cells": set(),
                    "moves": 0,
                    "turns": 0,
                    "waits": 0,
                    "delay": 0,
                })
                if state["samples"] == 0:
                    state["start_cell"] = [r, c]
                else:
                    res["focus_transition_ticks"] += 1
                    if key != state["prev_cell"]:
                        state["moves"] += 1
                        res["focus_cell_move_ticks"] += 1
                    elif ori != state["prev_ori"]:
                        state["turns"] += 1
                        res["focus_turn_in_place_ticks"] += 1
                        cell = cells.setdefault(key, {
                            "cell": [r, c], "stationary": 0, "wait": 0,
                            "turn": 0, "agents": set(), "occupancy": 0,
                        })
                        cell["stationary"] += 1
                        cell["turn"] += 1
                        cell["agents"].add(agent_id)
                    else:
                        state["waits"] += 1
                        res["focus_same_heading_wait_ticks"] += 1
                        cell = cells.setdefault(key, {
                            "cell": [r, c], "stationary": 0, "wait": 0,
                            "turn": 0, "agents": set(), "occupancy": 0,
                        })
                        cell["stationary"] += 1
                        cell["wait"] += 1
                        cell["agents"].add(agent_id)
                cell = cells.setdefault(key, {
                    "cell": [r, c], "stationary": 0, "wait": 0,
                    "turn": 0, "agents": set(), "occupancy": 0,
                })
                cell["occupancy"] += 1
                state["samples"] += 1
                state["end_cell"] = [r, c]
                state["prev_cell"] = key
                state["prev_ori"] = ori
                state["unique_cells"].add(key)
                if delayed:
                    state["delay"] += 1
                    res["focus_delay_ticks"] += 1
                res["focus_agent_ticks"] += 1

    start_cells = {}
    end_cells = {}
    unique_counts = []
    agent_rows = []
    no_move = 0
    lt5 = 0
    for state in agents.values():
        sk = cell_key(state["start_cell"][0], state["start_cell"][1])
        ek = cell_key(state["end_cell"][0], state["end_cell"][1])
        start_cells[sk] = start_cells.get(sk, 0) + 1
        end_cells[ek] = end_cells.get(ek, 0) + 1
        unique_counts.append(len(state["unique_cells"]))
        if state["moves"] == 0:
            no_move += 1
        if state["moves"] < 5:
            lt5 += 1
        stationary = state["turns"] + state["waits"]
        agent_rows.append({
            "agent": state["agent"],
            "cell_moves": state["moves"],
            "turn_in_place": state["turns"],
            "same_heading_wait": state["waits"],
            "stationary": stationary,
            "delay": state["delay"],
            "unique_cells": len(state["unique_cells"]),
            "start_cell": state["start_cell"],
            "end_cell": state["end_cell"],
        })

    res["focus_stationary_ticks"] = (
        res["focus_turn_in_place_ticks"] + res["focus_same_heading_wait_ticks"])
    if res["focus_transition_ticks"] > 0:
        res["focus_stationary_pct"] = (
            res["focus_stationary_ticks"] /
            res["focus_transition_ticks"] * 100.0)
    if res["focus_agent_ticks"] > 0:
        res["focus_delay_pct"] = (
            res["focus_delay_ticks"] / res["focus_agent_ticks"] * 100.0)
    res["focus_unique_start_cells"] = len(start_cells)
    res["focus_unique_end_cells"] = len(end_cells)
    res["focus_endpoint_entropy_bits"] = _endpoint_entropy_bits(end_cells)
    counts = sorted(unique_counts)
    res["focus_unique_cells_p50"] = percentile(counts, 50)
    res["focus_unique_cells_p95"] = percentile(counts, 95)
    res["focus_agents_no_move"] = no_move
    res["focus_agents_lt5_moves"] = lt5

    agent_rows.sort(
        key=lambda r: (-r["stationary"], -r["delay"], r["agent"]))
    res["focus_top_agents"] = agent_rows[:max_agents]

    cell_rows = []
    for key, cell in cells.items():
        if cell["stationary"] <= 0:
            continue
        cell_rows.append({
            "cell": cell_value(key),
            "stationary": cell["stationary"],
            "wait": cell["wait"],
            "turn": cell["turn"],
            "agents": len(cell["agents"]),
            "occupancy": cell["occupancy"],
        })
    cell_rows.sort(
        key=lambda r: (-r["stationary"], -r["occupancy"], r["cell"]))
    res["focus_top_cells"] = cell_rows[:max_cells]

    if ss_latest:
        for name in SOLVER_STATS_NAMES_V7:
            delta = ss_latest.get(name, 0) - ss_before.get(name, 0)
            res[f"focus_ss_{name}"] = int(delta)

    gen = res["focus_ss_candidate_ops_generated"]
    acc = res["focus_ss_candidate_ops_accepted"]
    flow = res["focus_ss_candidate_flow_penalty"]
    gp_req = res["focus_ss_guide_paths_required"]
    gp_proc = res["focus_ss_guide_paths_processed"]
    if gen > 0:
        res["focus_candidate_accept_rate_pct"] = acc / gen * 100.0
    if acc > 0:
        res["focus_h_gain_per_accept"] = (
            res["focus_ss_candidate_score_gain"] / acc)
    if flow > 0:
        res["focus_turn_flow_ratio"] = (
            res["focus_ss_candidate_turn_penalty"] / flow)
    if gp_req > 0:
        res["focus_guide_completion_pct"] = gp_proc / gp_req * 100.0
    pibt_sel = res["focus_ss_pibt_candidates_selected"]
    if pibt_sel > 0:
        res["focus_pibt_avg_selected_rank"] = (
            res["focus_ss_pibt_selected_rank_sum"] / pibt_sel)
        res["focus_pibt_h_gap_per_select"] = (
            res["focus_ss_pibt_selected_h_gap"] / pibt_sel)
        res["focus_pibt_try_per_select"] = (
            res["focus_ss_pibt_candidates_tried"] / pibt_sel)
    return res


def tickdump_window_bins(path, start=1000, end=1200, bin_size=50,
                         opener=open):
    """Return per-bin native TickDump diagnostics for an arbitrary window.

    The result separates assigned robots from free/parked robots. This avoids
    treating deliberately idle parking as execution congestion on large maps.
    """
    res = {
        "window_start": start,
        "window_end": end,
        "window_bin_size": bin_size,
        "bins": [],
    }
    if end <= start or bin_size <= 0:
        return res

    bin_starts = list(range(start, end, bin_size))
    bins = {b: {
        "start": b,
        "end": min(end, b + bin_size),
        "samples": 0,
        "assigned_ticks": 0,
        "free_ticks": 0,
        "assigned_transitions": 0,
        "free_transitions": 0,
        "assigned_move_ticks": 0,
        "assigned_turn_ticks": 0,
        "assigned_wait_ticks": 0,
        "free_move_ticks": 0,
        "free_turn_ticks": 0,
        "free_wait_ticks": 0,
        "assigned_go_ticks": 0,
        "assigned_stop_ticks": 0,
        "free_go_ticks": 0,
        "free_stop_ticks": 0,
        "assigned_delay_ticks": 0,
        "free_delay_ticks": 0,
        "assigned_dist_sum": 0,
        "assigned_dist_samples": 0,
        "assigned_same_leg_delta_sum": 0,
        "assigned_same_leg_delta_samples": 0,
        "assigned_closer_ticks": 0,
        "assigned_farther_ticks": 0,
        "task_queue_sum": 0,
        "task_assigned_sum": 0,
        "task_dist_sum": 0,
    } for b in bin_starts}

    try:
        f = opener(path)
    except (OSError, TypeError):
        return res

    prev = {}
    ss_by_tick = {}

    def pct(num, den):
        return 100.0 * num / den if den > 0 else 0.0

    with f:
        for line in f:
            if '"_ss":1' in line:
                try:
                    rec = json.loads(line)
                except (TypeError, ValueError):
                    continue
                tick = rec.get("t")
                if tick is None:
                    continue
                ss_by_tick[int(tick)] = _solver_stats_counter_map(rec)
                continue
            if '"_td":1' not in line:
                continue
            try:
                rec = json.loads(line)
            except (TypeError, ValueError):
                continue
            tick = rec.get("t")
            if tick is None or tick < start or tick >= end:
                continue
            bin_start = start + ((tick - start) // bin_size) * bin_size
            b = bins.get(bin_start)
            if b is None:
                continue
            arr = rec.get("a", [])
            if not isinstance(arr, list):
                continue
            b["samples"] += 1
            b["task_queue_sum"] += int(rec.get("tq", 0) or 0)
            b["task_assigned_sum"] += int(rec.get("ta", 0) or 0)
            b["task_dist_sum"] += int(rec.get("td", 0) or 0)
            for agent_id, row in enumerate(arr):
                if not isinstance(row, list) or len(row) < 11:
                    continue
                try:
                    r = int(row[0])
                    c = int(row[1])
                    ori = int(row[2])
                    cmd = int(row[3])
                    delayed = int(row[5])
                    tid = int(row[7])
                    dist = int(row[8])
                    phase = int(row[10])
                except (TypeError, ValueError):
                    continue
                assigned = tid >= 0
                prefix = "assigned" if assigned else "free"
                cell = (r, c)
                b[f"{prefix}_ticks"] += 1
                b[f"{prefix}_go_ticks"] += 1 if cmd == 1 else 0
                b[f"{prefix}_stop_ticks"] += 1 if cmd != 1 else 0
                b[f"{prefix}_delay_ticks"] += 1 if delayed else 0
                if assigned and dist >= 0:
                    b["assigned_dist_sum"] += dist
                    b["assigned_dist_samples"] += 1
                p = prev.get(agent_id)
                if p is not None:
                    b[f"{prefix}_transitions"] += 1
                    if cell != p["cell"]:
                        b[f"{prefix}_move_ticks"] += 1
                    elif ori != p["ori"]:
                        b[f"{prefix}_turn_ticks"] += 1
                    else:
                        b[f"{prefix}_wait_ticks"] += 1
                    if (assigned and p["assigned"] and p["tid"] == tid and
                            p["phase"] == phase and p["dist"] >= 0 and
                            dist >= 0):
                        delta = p["dist"] - dist
                        b["assigned_same_leg_delta_sum"] += delta
                        b["assigned_same_leg_delta_samples"] += 1
                        if delta > 0:
                            b["assigned_closer_ticks"] += 1
                        elif delta < 0:
                            b["assigned_farther_ticks"] += 1
                prev[agent_id] = {
                    "cell": cell,
                    "ori": ori,
                    "assigned": assigned,
                    "tid": tid,
                    "phase": phase,
                    "dist": dist,
                }

    ss_ticks = sorted(ss_by_tick)

    def latest_stats_at_or_before(tick):
        latest = {}
        for ss_tick in ss_ticks:
            if ss_tick > tick:
                break
            latest = ss_by_tick[ss_tick]
        return latest

    ss_names = (
        "empty_queue_stop_ticks",
        "safety_blocked_ticks",
        "adg_blocked_ticks",
        "delay_blocked_ticks",
        "exogenous_freeze_ticks",
        "guide_paths_required",
        "guide_paths_processed",
        "pibt_candidates_tried",
        "pibt_candidates_selected",
    )

    rows = []
    for b in bin_starts:
        row = bins[b]
        samples = row["samples"]
        assigned_ticks = row["assigned_ticks"]
        free_ticks = row["free_ticks"]
        assigned_trans = row["assigned_transitions"]
        free_trans = row["free_transitions"]
        dist_samples = row["assigned_dist_samples"]
        delta_samples = row["assigned_same_leg_delta_samples"]
        out = dict(row)
        ss_before = latest_stats_at_or_before(b - 1)
        ss_after = latest_stats_at_or_before(row["end"] - 1)
        for name in ss_names:
            out[f"ss_{name}"] = (
                ss_after.get(name, 0) - ss_before.get(name, 0))
        out.update({
            "avg_task_queue": (
                row["task_queue_sum"] / samples if samples > 0 else 0.0),
            "avg_task_assigned": (
                row["task_assigned_sum"] / samples if samples > 0 else 0.0),
            "avg_task_dist_sum": (
                row["task_dist_sum"] / samples if samples > 0 else 0.0),
            "assigned_move_pct": pct(row["assigned_move_ticks"], assigned_trans),
            "assigned_turn_pct": pct(row["assigned_turn_ticks"], assigned_trans),
            "assigned_wait_pct": pct(row["assigned_wait_ticks"], assigned_trans),
            "assigned_go_pct": pct(row["assigned_go_ticks"], assigned_ticks),
            "assigned_stop_pct": pct(row["assigned_stop_ticks"], assigned_ticks),
            "assigned_delay_pct": pct(row["assigned_delay_ticks"], assigned_ticks),
            "free_wait_pct": pct(row["free_wait_ticks"], free_trans),
            "free_delay_pct": pct(row["free_delay_ticks"], free_ticks),
            "assigned_avg_dist": (
                row["assigned_dist_sum"] / dist_samples
                if dist_samples > 0 else 0.0),
            "assigned_dist_delta_per_tick": (
                row["assigned_same_leg_delta_sum"] / delta_samples
                if delta_samples > 0 else 0.0),
            "assigned_closer_pct": pct(
                row["assigned_closer_ticks"], delta_samples),
            "assigned_farther_pct": pct(
                row["assigned_farther_ticks"], delta_samples),
        })
        rows.append(out)
    res["bins"] = rows
    return res


def parse_edge_usage_dump(path, opener=open):
    """Read an OccDump edge-usage file (LORR_EDGE_USAGE_V1, the edge_usage.h dump
    format: header, 'sumSquares N', then 'cell dir count' lines for c>0) and
    compute TRUE flow concentration: Gini, participation ratio (effective number
    of used directed edges), and top-1% share. This is the RELIABLE concentration
    metric -- the standard output JSON exposes only sum_squares, whose
    normalization denominator (Sigma counts) is NOT recoverable, so raw
    ggUsageSumSquares is comparable only within an identical map+fleet A/B.
    Returns None when the file is absent/unreadable."""
    counts = []
    try:
        f = opener(path)
    except (OSError, TypeError):
        return None
    with f:
        header = f.readline()
        if not header.startswith("LORR_EDGE_USAGE_V1"):
            return None
        for line in f:
            parts = line.split()
            if len(parts) == 3:
                try:
                    counts.append(int(parts[2]))
                except ValueError:
                    pass
    if not counts:
        return {"edge_used_bins": 0, "edge_gini": 0.0,
                "edge_participation": 0.0, "edge_top1pct_share": 0.0}
    total = sum(counts)
    sq = sum(c * c for c in counts)
    cs = sorted(counts, reverse=True)
    top1 = cs[:max(1, len(cs) // 100)]
    return {
        "edge_used_bins": len(counts),
        "edge_gini": gini(counts),
        "edge_participation": (total * total) / sq if sq else 0.0,
        "edge_top1pct_share": sum(top1) / total * 100.0 if total else 0.0,
    }


# ---- Self test ----------------------------------------------------------------

def self_test():
    import io
    # leg counts + finishes: a 2-leg task (locs len 4) finishes at idx 2; a
    # 3-leg task (locs len 6) finishes at idx 3.
    tasks = [
        [10, 0, [1, 2, 3, 4]],          # 2 legs
        [20, 5, [1, 2, 3, 4, 5, 6]],    # 3 legs
    ]
    legs = task_leg_counts(tasks)
    assert legs == {10: 2, 20: 3}, legs
    assert reveal_ticks(tasks) == {10: 0, 20: 5}
    events = [
        [3, 0, 10, 1],   # task10 reached leg1 (not finished)
        [7, 0, 10, 2],   # task10 finished (2==2)
        [8, 1, 20, 1],   # task20 leg1
        [9, 1, 20, 2],   # task20 leg2 (idx2 != 3 -> NOT a finish)
        [12, 1, 20, 3],  # task20 finished (3==3)
    ]
    fins, per_agent = count_finishes(events, legs)
    assert [f[2] for f in fins] == [10, 20], fins
    assert per_agent == {0: 1, 1: 1}, per_agent
    win = throughput_windows(fins, window=10)
    assert win == {0: 1, 10: 1}, win
    # makespan 500 -> late = last 3 windows (w >= 200): only {400: 2}.
    dec = throughput_decay({0: 10, 400: 2}, makespan=500, window=100)
    assert dec["thpt_peak_win"] == 10
    assert round(dec["thpt_decay_pct"], 1) == 80.0, dec

    # schedule parse maps the huge sentinel tick to t0 (NOT dropped). When the
    # sentinel tid is -1 the agent starts unassigned (warehouse case).
    sched = "741880117:-1,70:1434,1140:-1,1150:2983"
    pts = parse_schedule_str(sched, makespan=3000)
    assert pts == [(0, -1), (70, 1434), (1140, -1), (1150, 2983)], pts
    iv = assignment_intervals(pts, makespan=3000)
    assert iv == [(70, 1140), (1150, 3000)], iv
    # iron case: sentinel holds a REAL task = assigned from t0 (the bug this
    # fixes -- dropping it undercounted the working fleet 800 -> 628).
    pts_iron = parse_schedule_str("959198009:1889,1660:-1,1670:1589", makespan=3000)
    assert pts_iron == [(0, 1889), (1660, -1), (1670, 1589)], pts_iron
    assert assignment_intervals(pts_iron, 3000) == [(0, 1660), (1670, 3000)]
    aev = assignment_events(pts)
    assert aev == [(70, 1434), (1150, 2983)], aev

    # makespan large enough that agent0's real ticks (70/1140/1150) are valid
    # (only the ~1e9 sentinel exceeds it). agent0 assigned [70,1140)+[1150,end),
    # agent1 [10,20) -> both ever-assigned, never concurrent so peak=1.
    util = fleet_utilization([sched, "0:-1,10:5,20:-1"], team_size=4, makespan=3000)
    assert util["agents_ever_assigned"] == 2, util
    assert util["agents_never_assigned"] == 2, util
    assert util["assigned_peak"] == 1, util

    lat = assign_latencies(["0:-1,5:100,9:-1"], {100: 2}, makespan=30)
    assert lat["assign_lat_p50"] == 3, lat                  # assigned at 5, revealed 2

    # action mix: agent assigned [0,5); waits 0-2 (active) then 5-7 (idle).
    paths = ["[(0,1,1,0,0):(W 2,F 3,W 2)]"]
    scheds = ["0:7,5:-1"]
    mix = action_mix(paths, scheds, makespan=7)
    assert mix["act_W"] == 4 and mix["act_F"] == 3, mix
    assert mix["active_wait_pct"] == 2 / 7 * 100, mix       # ticks 0,1 assigned
    assert mix["idle_wait_pct"] == 2 / 7 * 100, mix         # ticks 5,6 unassigned

    shape = path_shape(["[(0,1,1,0,0):(F 4,R 1,F 2,C 1,W 2)]"], "actual")
    assert shape["actual_forward_ticks"] == 6, shape
    assert shape["actual_turn_ticks"] == 2, shape
    assert abs(shape["actual_turns_per_forward"] - (2 / 6)) < 1e-9, shape
    assert abs(shape["actual_tortuosity_proxy"] - (10 / 6)) < 1e-9, shape
    assert shape["actual_straight_run_p50"] == 3.0, shape

    # deadline log: 1 timeout + 2 returns; coarse deltas computed.
    log = io.StringIO(
        "[2026-06-23 04:19:25.000000] [x] [info]    [timetick=0] planner timeout\n"
        "[ROVNOU:DEADLINE] budget_ms=250 base_work=4000 work_limit=1000 "
        "used=1000 deadline_cut=1 deadline_fires=1 failed_roots=2 active=10\n"
        "[2026-06-23 04:19:25.500000] [x] [info]    [timetick=70] planner returns\n"
        "[ROVNOU:DEADLINE] budget_ms=1000 base_work=4000 work_limit=4000 "
        "used=220 deadline_cut=0 deadline_fires=0 failed_roots=0 active=10\n"
        "[2026-06-23 04:19:26.000000] [x] [info]    [timetick=80] planner returns\n"
    )
    dl = parse_deadline_log("ignored", opener=lambda _p: log)
    assert dl["planner_timeout_count"] == 1, dl
    assert dl["planner_returns_count"] == 2, dl
    assert dl["over_budget_ticks"] == 1, dl
    assert dl["wall_ms_p50"] == 500.0, dl
    assert dl["rovnou_deadline_samples"] == 2, dl
    assert dl["rovnou_deadline_cuts"] == 1, dl
    assert dl["rovnou_deadline_fires"] == 1, dl
    assert dl["rovnou_deadline_used_max"] == 1000, dl
    assert dl["rovnou_deadline_work_limit_min"] == 1000, dl

    # validity gate: starvation (all counters 0) is a VALID run.
    vg = validity_gate({"numPlannerErrors": 0, "numScheduleErrors": 0,
                         "numEntryTimeouts": 0, "errors": []})
    assert vg["valid_run"] is True, vg
    vg2 = validity_gate({"numPlannerErrors": 2, "errors": ["x"]})
    assert vg2["valid_run"] is False and vg2["planner_errors"] == 2, vg2

    npx = normalized_proxy(100, team_size=10, makespan=100, avg_task_dist=20,
                           amc=1, overhead=10)
    assert 0.0 <= npx["normalized_proxy"] <= 1.0
    assert abs(npx["score_gap"] - (1 - npx["normalized_proxy"])) < 1e-9

    fz = fairness({0: 5, 1: 0, 2: 0}, team_size=4)
    assert fz["agents_zero_finish"] == 3, fz                # agents 1,2,3
    assert fz["max_finish_per_agent"] == 5

    assert gini([5, 5, 5]) == 0.0
    assert gini([0, 0, 10]) > 0.5
    assert percentile([1, 2, 3, 4], 50) == 2.5

    # --- Phase-2 ---
    # path divergence: identical = 0; one differing tick out of plan.
    pp = ["[(0,1,1,0,0):(F 2,W 2)]"]
    ap_same = ["[(0,1,1,0,0):(F 2,W 2)]"]
    assert path_divergence(pp, ap_same)["path_divergence_pct"] == 0.0
    ap_diff = ["[(0,1,1,0,0):(F 1,W 3)]"]  # tick1 planned F, actual W
    pd = path_divergence(pp, ap_diff)
    assert pd["divergence_ticks"] == 1 and pd["agents_diverged"] == 1, pd
    assert abs(pd["path_divergence_pct"] - 25.0) < 1e-9, pd

    dt = delay_tail([[[10, 14], [20, 22]], [], [[5, 6]]], makespan=30)
    assert dt["delay_agents"] == 2 and dt["delay_episodes"] == 3, dt
    assert dt["delay_max_single"] == 4, dt          # the [10,14] episode
    # per-agent totals = [6, 0, 1] -> p99 ~ 6
    assert dt["delay_per_agent_p99"] >= 5.9, dt

    # stall: at tick 0 both agents wait (>=99% of 2) -> 1 stall tick; tick1 one
    # moves so no stall.
    st = stall_ticks(["[(0,0,0,0,0):(W 2)]", "[(0,0,0,0,0):(W 1,F 1)]"],
                     makespan=2, n_agents=2)
    assert st["stall_ticks"] == 1, st

    ss_dump = io.StringIO(
        '{"_td":1,"v":2,"t":0,"a":[]}\n'
        '{"_ss":1,"v":3,"t":0,"c":[1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20]}\n'
        '{"_ss":1,"v":3,"t":1,"c":[2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,21,22,23,24]}\n'
    )
    ss = parse_solver_stats_dump("ignored", opener=lambda _p: ss_dump)
    assert ss["solverstat_samples"] == 2, ss
    assert ss["ss_stall_ticks"] == 21, ss
    assert ss["ss_congestion_stall_ticks"] == 22, ss
    assert ss["ss_exogenous_freeze_ticks"] == 23, ss
    assert ss["ss_executor_overrun_wait_ticks"] == 24, ss

    # v4 adds empty_queue_stop_ticks at index 20 (the fleet-utilization /
    # supply-starvation STOP reason). Old indices are unchanged.
    ss4 = io.StringIO(
        '{"_ss":1,"v":4,"t":0,'
        '"c":[1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21]}\n'
    )
    r4 = parse_solver_stats_dump("ignored", opener=lambda _p: ss4)
    assert r4["ss_empty_queue_stop_ticks"] == 21, r4    # v4 index 20
    assert r4["ss_stall_ticks"] == 17, r4               # index 16 unchanged
    assert r4["ss_executor_overrun_wait_ticks"] == 20, r4  # index 19

    # v5 appends straightness/block counters; old indices remain pinned.
    ss5 = io.StringIO(
        '{"_ss":1,"v":5,"t":0,'
        '"c":[1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,'
        '22,23,24,25,26,27,28,29,30,31,32]}\n'
    )
    r5 = parse_solver_stats_dump("ignored", opener=lambda _p: ss5)
    assert r5["ss_empty_queue_stop_ticks"] == 21, r5
    assert r5["ss_planned_turn_ticks"] == 23, r5
    assert r5["ss_actual_forward_ticks"] == 25, r5
    assert r5["ss_adg_blocked_ticks"] == 29, r5
    assert r5["ss_guide_paths_processed"] == 32, r5

    # v6 appends candidate-generation and LNS accept/reject counters. This is
    # the bench-only split between "the planner did not create useful options"
    # and "the selector rejected or mis-ranked available options".
    ss6 = io.StringIO(
        '{"_ss":1,"v":6,"t":0,'
        '"c":[1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,'
        '22,23,24,25,26,27,28,29,30,31,32,'
        '33,34,35,36,37,38,39,40,41,42,43,44]}\n'
    )
    r6 = parse_solver_stats_dump("ignored", opener=lambda _p: ss6)
    assert r6["ss_guide_paths_processed"] == 32, r6
    assert r6["ss_candidate_ops_generated"] == 33, r6
    assert r6["ss_candidate_ops_accepted"] == 34, r6
    assert r6["ss_candidate_ops_rejected"] == 35, r6
    assert r6["ss_candidate_score_before"] == 36, r6
    assert r6["ss_candidate_score_after"] == 37, r6
    assert r6["ss_candidate_score_gain"] == 38, r6
    assert r6["ss_candidate_turn_penalty"] == 39, r6
    assert r6["ss_candidate_flow_penalty"] == 40, r6
    assert r6["ss_lns_candidates"] == 41, r6
    assert r6["ss_lns_accepted"] == 42, r6
    assert r6["ss_lns_rejected"] == 43, r6
    assert r6["ss_lns_cost_gain"] == 44, r6

    # v7 appends vanilla PIBT candidate-choice counters, so EPIBT-off runs
    # still explain whether local options existed and whether PIBT selected
    # the best local option or a worse fallback because of reservations.
    ss7 = io.StringIO(
        '{"_ss":1,"v":7,"t":0,'
        '"c":[1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,'
        '22,23,24,25,26,27,28,29,30,31,32,'
        '33,34,35,36,37,38,39,40,41,42,43,44,'
        '45,46,47,48,49]}\n'
    )
    r7 = parse_solver_stats_dump("ignored", opener=lambda _p: ss7)
    assert r7["ss_lns_cost_gain"] == 44, r7
    assert r7["ss_pibt_candidates_generated"] == 45, r7
    assert r7["ss_pibt_candidates_tried"] == 46, r7
    assert r7["ss_pibt_candidates_selected"] == 47, r7
    assert r7["ss_pibt_selected_rank_sum"] == 48, r7
    assert r7["ss_pibt_selected_h_gap"] == 49, r7

    # TickDump focus window: use native per-tick positions instead of
    # reconstructing cells from compressed actualPaths. The window below has two
    # agents over ticks [1000,1003): agent0 moves once then waits, agent1 rotates
    # in place once then moves. SolverStats records are cumulative, so the
    # window delta must subtract the last record before the window start.
    focus_dump = io.StringIO(
        '{"_ss":1,"v":6,"t":999,'
        '"c":[0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,'
        '0,0,0,0,0,0,0,0,0,0,0,'
        '10,1,2,20,15,5,6,7,0,0,0,0]}\n'
        '{"_td":1,"v":2,"t":1000,"r":4,"c":4,'
        '"a":[[0,0,0,1,0,0,3,7,3,10,0],[1,1,0,0,0,0,4,8,2,11,0]]}\n'
        '{"_ss":1,"v":6,"t":1000,'
        '"c":[0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,'
        '0,0,0,0,0,0,0,0,0,1,1,'
        '14,2,3,28,21,7,10,11,0,0,0,0]}\n'
        '{"_td":1,"v":2,"t":1001,"r":4,"c":4,'
        '"a":[[0,1,0,1,0,0,3,7,2,10,0],[1,1,1,1,0,0,4,8,2,11,0]]}\n'
        '{"_ss":1,"v":6,"t":1001,'
        '"c":[0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,'
        '0,0,0,0,0,0,0,0,0,2,2,'
        '18,3,4,36,27,9,14,15,0,0,0,0]}\n'
        '{"_td":1,"v":2,"t":1002,"r":4,"c":4,'
        '"a":[[0,1,0,0,0,0,3,7,2,10,0],[1,2,1,1,0,1,4,8,1,11,0]]}\n'
        '{"_ss":1,"v":6,"t":1002,'
        '"c":[0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,'
        '0,0,0,0,0,0,0,0,0,3,3,'
        '22,4,5,44,33,11,18,19,0,0,0,0]}\n'
    )
    fw = tickdump_focus_window(
        "ignored", start=1000, end=1003, opener=lambda _p: focus_dump)
    assert fw["focus_td_samples"] == 3, fw
    assert fw["focus_agent_ticks"] == 6, fw
    assert fw["focus_cell_move_ticks"] == 2, fw
    assert fw["focus_turn_in_place_ticks"] == 1, fw
    assert fw["focus_same_heading_wait_ticks"] == 1, fw
    assert fw["focus_delay_ticks"] == 1, fw
    assert fw["focus_unique_start_cells"] == 2, fw
    assert fw["focus_unique_end_cells"] == 2, fw
    assert fw["focus_agents_no_move"] == 0, fw
    assert fw["focus_agents_lt5_moves"] == 2, fw
    assert fw["focus_ss_candidate_ops_generated"] == 12, fw
    assert fw["focus_ss_candidate_ops_accepted"] == 3, fw
    assert fw["focus_ss_candidate_score_gain"] == 6, fw
    assert fw["focus_ss_candidate_turn_penalty"] == 12, fw
    assert fw["focus_ss_candidate_flow_penalty"] == 12, fw
    assert fw["focus_top_agents"][0]["agent"] == 1, fw
    assert fw["focus_top_cells"][0]["cell"] == [0, 1], fw

    bin_dump = io.StringIO(
        '{"_td":1,"v":2,"t":1000,"r":4,"c":4,"tq":2,"ta":1,"td":9,'
        '"a":[[0,0,0,1,0,0,3,7,3,10,0],'
        '[1,1,0,0,0,0,-1,-1,-1,-1,-1]]}\n'
        '{"_td":1,"v":2,"t":1001,"r":4,"c":4,"tq":2,"ta":1,"td":8,'
        '"a":[[0,1,0,1,0,0,3,7,2,10,0],'
        '[1,1,0,0,0,0,-1,-1,-1,-1,-1]]}\n'
        '{"_td":1,"v":2,"t":1002,"r":4,"c":4,"tq":3,"ta":1,"td":8,'
        '"a":[[0,1,0,0,0,0,3,7,2,10,0],'
        '[1,1,1,0,0,0,-1,-1,-1,-1,-1]]}\n'
    )
    bw = tickdump_window_bins(
        "ignored", start=1000, end=1003, bin_size=2,
        opener=lambda _p: bin_dump)
    assert len(bw["bins"]) == 2, bw
    assert bw["bins"][0]["samples"] == 2, bw
    assert bw["bins"][0]["assigned_ticks"] == 2, bw
    assert bw["bins"][0]["free_ticks"] == 2, bw
    assert bw["bins"][0]["assigned_move_ticks"] == 1, bw
    assert bw["bins"][0]["assigned_move_pct"] == 100.0, bw
    assert bw["bins"][0]["free_wait_ticks"] == 1, bw
    assert bw["bins"][0]["assigned_dist_delta_per_tick"] == 1.0, bw
    assert bw["bins"][1]["samples"] == 1, bw
    assert bw["bins"][1]["assigned_wait_ticks"] == 1, bw
    assert bw["bins"][1]["free_turn_ticks"] == 1, bw
    assert bw["bins"][1]["avg_task_queue"] == 3.0, bw

    # edge-usage dump: 3 used bins, concentrated.
    dump = io.StringIO(
        "LORR_EDGE_USAGE_V1 4 4 16\n"
        "sumSquares 10100\n"
        "0 0 100\n"
        "1 1 10\n"
        "2 2 0\n"   # zero is skipped by the writer but tolerate it
        "3 3 0\n"
    )
    eu = parse_edge_usage_dump("ignored", opener=lambda _p: dump)
    assert eu["edge_used_bins"] == 4, eu
    assert eu["edge_gini"] > 0.4, eu                # 100 vs 10 vs 0 vs 0 = peaked
    assert parse_edge_usage_dump("x", opener=lambda _p: io.StringIO("junk")) is None

    # route supply: S1-M0 demand/unique-goal visibility from planner logs.
    rs_dump = io.StringIO(
        "[ROUTE_SUPPLY] tick=0 required=400 unique_goal=382 duplicate=18 "
        "reuse_pm=1047 dedup_save_pm=45 processed=0 supply_pm=0 "
        "valid=0 admitted_stuck=0 admitted_backlog=0 gradient_carried=7 "
        "cap_active=0 deadline=0 h0=1\n"
        "[ROUTE_SUPPLY] tick=10 required=200 unique_goal=100 duplicate=100 "
        "reuse_pm=2000 dedup_save_pm=500 processed=50 supply_pm=250 "
        "valid=200 admitted_stuck=12 admitted_backlog=38 gradient_carried=9 "
        "cap_active=1 deadline=1 h0=0\n"
    )
    rs = parse_route_supply_log("ignored", opener=lambda _p: rs_dump)
    assert rs["route_supply_samples"] == 2, rs
    assert rs["route_supply_required_sum"] == 600, rs
    assert rs["route_supply_unique_goal_sum"] == 482, rs
    assert rs["route_supply_processed_sum"] == 50, rs
    assert rs["route_supply_h0_samples"] == 1, rs
    assert rs["route_supply_admitted_stuck_sum"] == 12, rs
    assert rs["route_supply_admitted_backlog_sum"] == 38, rs
    assert rs["route_supply_gradient_carried_sum"] == 16, rs
    assert abs(rs["route_supply_completion_pct"] - (50 / 600 * 100.0)) < 1e-9, rs
    assert abs(rs["route_supply_dedup_savings_pct"] - (118 / 600 * 100.0)) < 1e-9, rs

    prog_dump = io.StringIO(
        "[PROG] tick=0 fleet_progress=10 gradient_carried=3 "
        "plateau_agents=5 samples=100\n"
        "[PROG] tick=10 fleet_progress=25 gradient_carried=6 "
        "plateau_agents=4 samples=100\n"
    )
    prog = parse_progress_log("ignored", opener=lambda _p: prog_dump)
    assert prog["progress_samples"] == 2, prog
    assert prog["progress_fleet_sum"] == 35, prog
    assert prog["progress_gradient_carried_sum"] == 9, prog
    assert prog["progress_plateau_agents_sum"] == 9, prog
    assert prog["progress_avg_per_sample"] == 17.5, prog
    assert prog["progress_plateau_pct"] == 4.5, prog

    altq_dump = io.StringIO(
        "[ALTQ] tick=0 queries=100 subset_selects=20 "
        "plateau_samples=50 plateau_hits=10 init_ms=0\n"
        "[ALTQ] tick=10 queries=80 subset_selects=5 "
        "plateau_samples=40 plateau_hits=12 init_ms=0\n"
    )
    altq = parse_altq_log("ignored", opener=lambda _p: altq_dump)
    assert altq["altq_samples"] == 2, altq
    assert altq["altq_queries_sum"] == 180, altq
    assert altq["altq_subset_selects_sum"] == 25, altq
    assert altq["altq_plateau_samples_sum"] == 90, altq
    assert altq["altq_plateau_hits_sum"] == 22, altq
    assert abs(altq["altq_plateau_pct"] - (22 / 90 * 100.0)) < 1e-9, altq

    c1_dump = io.StringIO(
        "[ROVNOU:FLOW] lambda=4 period=2 rebuild=1 threads=8 "
        "prewarm_requested=400 prewarm_unique=350 prewarm_built=300 "
        "prewarm_cached=50 cache_entries=350\n"
        "[ROVNOU:PPRICE] lambda=4 max=8 period=8 nonzero=5 of=100 "
        "price_p50=0 price_p95=3 occ_p95_pm=240 goal_builds=12 "
        "dijkstra_us_p50=20 dijkstra_us_p95=80 calls=2\n"
    )
    c1 = parse_rovnou_c1_log("ignored", opener=lambda _p: c1_dump)
    assert c1["rovnou_flow_samples"] == 1, c1
    assert c1["rovnou_flow_rebuilds"] == 1, c1
    assert c1["rovnou_flow_threads_max"] == 8, c1
    assert c1["rovnou_flow_prewarm_built_sum"] == 300, c1
    assert c1["rovnou_pprice_samples"] == 1, c1
    assert c1["rovnou_pprice_nonzero_max"] == 5, c1
    assert c1["rovnou_pprice_occ_p95_pm_max"] == 240, c1
    assert c1["rovnou_pprice_price_p95_max"] == 3, c1

    print("kpi_extra self-test: ok")


if __name__ == "__main__":
    import sys
    if "--self-test" in sys.argv:
        self_test()
    else:
        print(__doc__)
