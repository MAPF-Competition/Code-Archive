#!/usr/bin/env python3
"""Post-run KPI analysis for LORR26 benchmarks.

Extracts planner/executor/scheduler KPIs from output JSON + log files,
prints a structured report, and optionally compares against a baseline.

Usage:
  python3 scripts/analyze_run.py results/runs/abc_123/
  python3 scripts/analyze_run.py results/runs/abc_123/ --baseline results/baseline
  python3 scripts/analyze_run.py results/latest/
"""

import argparse
import json
import os
import re
import sys
import tempfile
from datetime import datetime

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import kpi_extra  # noqa: E402  (Phase-1 failure-diagnosis KPIs)


# NOTE: the old parse_events / parse_tasks_latency were removed. They read the
# per-waypoint event field e[3] (= idx_next_loc, TaskManager.cpp:155) as an
# event-type enum (assign=1, complete in {2,3}), which is a misread: an event is
# logged on EVERY waypoint reach and there is no 'assigned' event at all. The
# correct finish / assignment / latency / throughput-timeline KPIs now come from
# kpi_extra (finish = idx_next_loc == leg count; assignment from actualSchedule).


def parse_delay_rate(delay_intervals, n_agents, makespan):
    """Compute delay rate from delayIntervals."""
    total_delay = 0
    for agent_delays in delay_intervals:
        for interval in agent_delays:
            if len(interval) >= 2:
                total_delay += interval[1] - interval[0]

    total_ticks = n_agents * makespan
    return total_delay / total_ticks * 100 if total_ticks > 0 else 0, total_delay


def parse_log_planner(log_path):
    """Extract planner timing from log file."""
    kpi = {
        "plan_cycles": 0,
        "plan_time_avg_ms": 0,
        "plan_time_max_ms": 0,
        "wall_time_s": 0,
    }

    if not os.path.exists(log_path):
        return kpi

    ts_re = re.compile(r"\[(\d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2}\.\d+)\]")
    planner_re = re.compile(r"planner returns")

    timestamps = []
    planner_times = []
    last_ts = None

    with open(log_path) as f:
        for line in f:
            m = ts_re.search(line)
            if not m:
                continue
            try:
                ts = datetime.strptime(m.group(1)[:26], "%Y-%m-%d %H:%M:%S.%f")
            except ValueError:
                continue

            if not timestamps:
                timestamps.append(ts)

            if planner_re.search(line):
                if last_ts is not None:
                    dt_ms = (ts - last_ts).total_seconds() * 1000
                    planner_times.append(dt_ms)
                kpi["plan_cycles"] += 1

            last_ts = ts
            timestamps.append(ts)

    if timestamps:
        kpi["wall_time_s"] = (timestamps[-1] - timestamps[0]).total_seconds()

    if planner_times:
        kpi["plan_time_avg_ms"] = sum(planner_times) / len(planner_times)
        kpi["plan_time_max_ms"] = max(planner_times)

    return kpi


def _parse_elapsed_time(value):
    parts = value.strip().split(":")
    try:
        if len(parts) == 3:
            return int(parts[0]) * 3600 + int(parts[1]) * 60 + float(parts[2])
        if len(parts) == 2:
            return int(parts[0]) * 60 + float(parts[1])
        return float(parts[0])
    except (ValueError, IndexError):
        return 0


def parse_process_time(time_path):
    """Extract GNU time -v process CPU diagnostics."""
    kpi = {
        "process_samples": 0,
        "process_user_s": 0,
        "process_sys_s": 0,
        "process_cpu_pct": 0,
        "process_cores_avg": 0,
        "process_wall_time_s": 0,
        "process_rss_max_mb": 0,
        "process_exit_status": 0,
    }
    if not time_path or not os.path.exists(time_path):
        return kpi
    found = False
    with open(time_path, errors="ignore") as f:
        for line in f:
            line = line.strip()
            if line.startswith("User time (seconds):"):
                kpi["process_user_s"] = float(line.split(":", 1)[1].strip())
                found = True
            elif line.startswith("System time (seconds):"):
                kpi["process_sys_s"] = float(line.split(":", 1)[1].strip())
                found = True
            elif line.startswith("Percent of CPU this job got:"):
                value = line.split(":", 1)[1].strip().rstrip("%")
                kpi["process_cpu_pct"] = float(value)
                kpi["process_cores_avg"] = kpi["process_cpu_pct"] / 100.0
                found = True
            elif line.startswith("Elapsed (wall clock) time"):
                value = line.split("):", 1)[1].strip()
                kpi["process_wall_time_s"] = _parse_elapsed_time(value)
                found = True
            elif line.startswith("Maximum resident set size (kbytes):"):
                kb = int(line.split(":", 1)[1].strip())
                kpi["process_rss_max_mb"] = int(round(kb / 1024))
                found = True
            elif line.startswith("Exit status:"):
                kpi["process_exit_status"] = int(line.split(":", 1)[1].strip())
                found = True
    kpi["process_samples"] = 1 if found else 0
    return kpi


def _avg(values):
    return sum(values) / len(values) if values else 0


def parse_prace_log(log_path):
    """Extract restart-racing path diversity and selection diagnostics."""
    kpi = {
        "prace_episodes": 0,
        "prace_threads_max": 0,
        "prace_distinct_paths_avg": 0,
        "prace_distinct_scores_avg": 0,
        "prace_score_resolution": 0,
        "prace_score_spread_avg": 0,
        "prace_rollouts_avg": 0,
        "prace_valid_rollouts_avg": 0,
        "prace_adopted_pct": 0,
        "prace_gain_avg": 0,
        "prace_cpu_pct_avg": 0,
        "prace_cores_avg": 0,
        "prace_resmon_threads_max": 0,
    }
    if not log_path or not os.path.exists(log_path):
        return kpi

    prace_re = re.compile(r"\[PRACE ep=(\d+)\s+(.*)\]")
    stats_re = re.compile(r"\[PRACE_STATS ep=(\d+)\s+(.*)\]")
    resmon_re = re.compile(r"\[RESMON tick=.*?\bcpu_pct=(\d+).*?\bthreads=(\d+)")
    paths = []
    scores = []
    spreads = []
    adopted = []
    gains = []
    rollouts = []
    valid_rollouts = []
    cpus = []
    resmon_threads = []

    def fields(payload):
        return dict(re.findall(r"([A-Za-z0-9_]+)=(-?\d+(?:\.\d+)?)", payload))

    with open(log_path, errors="ignore") as f:
        for line in f:
            m = prace_re.search(line)
            if m:
                fs = fields(m.group(2))
                kpi["prace_threads_max"] = max(
                    kpi["prace_threads_max"], int(fs.get("threads", 0)))
                paths.append(int(fs.get("distinct_paths", 0)))
                scores.append(int(fs.get("distinct_scores", 0)))
                spreads.append(int(fs.get("smax", 0)) - int(fs.get("smin", 0)))
                adopted.append(int(fs.get("adopted", 0)))
                gains.append(int(fs.get("gain", 0)))
                continue
            s = stats_re.search(line)
            if s:
                fs = fields(s.group(2))
                rollouts.append(int(fs.get("rollouts", 0)))
                valid_rollouts.append(int(fs.get("valid", 0)))
                continue
            r = resmon_re.search(line)
            if r:
                cpus.append(int(r.group(1)))
                resmon_threads.append(int(r.group(2)))

    if not paths:
        return kpi
    kpi.update({
        "prace_episodes": len(paths),
        "prace_distinct_paths_avg": _avg(paths),
        "prace_distinct_scores_avg": _avg(scores),
        "prace_score_spread_avg": _avg(spreads),
        "prace_rollouts_avg": _avg(rollouts),
        "prace_valid_rollouts_avg": _avg(valid_rollouts),
        "prace_adopted_pct": 100.0 * _avg(adopted),
        "prace_gain_avg": _avg(gains),
        "prace_cpu_pct_avg": _avg(cpus),
        "prace_cores_avg": _avg(cpus) / 100.0 if cpus else 0,
        "prace_resmon_threads_max": max(resmon_threads) if resmon_threads else 0,
    })
    if kpi["prace_distinct_paths_avg"] > 0:
        kpi["prace_score_resolution"] = (
            kpi["prace_distinct_scores_avg"] /
            kpi["prace_distinct_paths_avg"])
    return kpi


def parse_restarts_log(log_path):
    """Extract legacy EPIBT restart-racing diversity diagnostics."""
    kpi = {
        "restart_episodes": 0,
        "restart_candidates_avg": 0,
        "restart_improved_avg": 0,
        "restart_improved_pct": 0,
        "restart_score_spread_avg": 0,
        "restart_gain_avg": 0,
        "restart_last_candidates": 0,
        "restart_last_improved": 0,
        "restart_last_score_spread": 0,
        "restart_last_gain": 0,
    }
    if not log_path or not os.path.exists(log_path):
        return kpi

    restart_re = re.compile(r"\[Restarts\]\s+ep=(\d+)\s+(.*)")
    runs = []
    improved = []
    spreads = []
    gains = []

    def fields(payload):
        return dict(re.findall(r"([A-Za-z0-9_]+)=(-?\d+(?:\.\d+)?)", payload))

    with open(log_path, errors="ignore") as f:
        for line in f:
            m = restart_re.search(line)
            if not m:
                continue
            fs = fields(m.group(2))
            run = float(fs.get("run", 0))
            imp = float(fs.get("improved", 0))
            spread = float(fs.get("spread_avg", fs.get("spread", 0)))
            gain = float(fs.get("gain_avg", fs.get("gain", 0)))
            runs.append(run)
            improved.append(imp)
            spreads.append(spread)
            gains.append(gain)

    if not runs:
        return kpi

    total_runs = sum(runs)
    total_improved = sum(improved)
    kpi.update({
        "restart_episodes": len(runs),
        "restart_candidates_avg": _avg(runs),
        "restart_improved_avg": _avg(improved),
        "restart_improved_pct": (
            100.0 * total_improved / total_runs if total_runs > 0 else 0),
        "restart_score_spread_avg": _avg(spreads),
        "restart_gain_avg": _avg(gains),
        "restart_last_candidates": runs[-1],
        "restart_last_improved": improved[-1],
        "restart_last_score_spread": spreads[-1],
        "restart_last_gain": gains[-1],
    })
    return kpi


# Top-level (non-overlapping) phases: scheduler + planner + executor make up the
# per-tick wall. Every OTHER phase (planner_setup, guide_path, seal,
# pibt_rollout, restart_racing, epibt, parsa, nbhd_lns, hotspot, lns, wlns,
# env_restore) is nested INSIDE planner, so summing all phases double-counts.
# Per-tick wall and parent-share % use PARENT_PHASES only; child %s are taken
# relative to their planner parent.
PARENT_PHASES = ("scheduler", "planner", "executor")

DEFAULT_FOCUS_WINDOWS = ((1000, 1200), (2500, 3000))
DEFAULT_FOCUS_BIN_SIZE = 50


def parse_focus_windows(values):
    """Parse start:end focus windows from CLI values or LORR_FOCUS_WINDOWS."""
    if not values:
        return list(DEFAULT_FOCUS_WINDOWS)
    windows = []
    for value in values:
        for part in value.split(","):
            part = part.strip()
            if not part:
                continue
            if ":" not in part:
                raise ValueError(f"bad focus window '{part}', expected start:end")
            left, right = part.split(":", 1)
            start = int(left)
            end = int(right)
            if end <= start:
                raise ValueError(f"bad focus window '{part}', end <= start")
            windows.append((start, end))
    return windows or list(DEFAULT_FOCUS_WINDOWS)


def add_finish_counts_to_bins(bins, finishes, start, end, bin_size):
    counts = {}
    for tick, _agent, _task in finishes:
        if start <= tick < end:
            b = start + ((tick - start) // bin_size) * bin_size
            counts[b] = counts.get(b, 0) + 1
    for row in bins:
        row["finish_events"] = counts.get(row["start"], 0)


def prof_focus_window(result, start, end):
    """Summarize LORR_PROF phase timing inside a focus window."""
    by_tick = result.get("prof_tick_phase_ms", {})
    out = {
        "samples": 0,
        "phase_ms": {},
        "planner_ms_total": 0.0,
        "guide_path_ms_total": 0.0,
        "pibt_rollout_ms_total": 0.0,
        "executor_ms_total": 0.0,
        "slow_ticks": [],
    }
    slow = []
    for tick_s, phases in by_tick.items():
        try:
            tick = int(tick_s)
        except (TypeError, ValueError):
            continue
        if tick < start or tick >= end:
            continue
        out["samples"] += 1
        total = 0.0
        for phase, ms in phases.items():
            out["phase_ms"][phase] = out["phase_ms"].get(phase, 0.0) + ms
            if phase in PARENT_PHASES:
                total += ms
        slow.append({
            "tick": tick,
            "total_ms": total,
            "planner_ms": phases.get("planner", 0.0),
            "guide_path_ms": phases.get("guide_path", 0.0),
            "pibt_rollout_ms": phases.get("pibt_rollout", 0.0),
            "executor_ms": phases.get("executor", 0.0),
        })
    out["planner_ms_total"] = out["phase_ms"].get("planner", 0.0)
    out["guide_path_ms_total"] = out["phase_ms"].get("guide_path", 0.0)
    out["pibt_rollout_ms_total"] = out["phase_ms"].get("pibt_rollout", 0.0)
    out["executor_ms_total"] = out["phase_ms"].get("executor", 0.0)
    slow.sort(key=lambda row: row["total_ms"], reverse=True)
    out["slow_ticks"] = slow[:5]
    return out


def parse_prof_log(log_path):
    """Extract LORR_PROF per-tick phase timings from log files."""
    kpi = {
        "prof_samples": 0,
        "prof_tick_count": 0,
        "prof_tick_ms_avg": 0,
        "prof_tick_ms_max": 0,
        "prof_phase_ms": {},
        "prof_phase_calls": {},
        "prof_phase_avg_ms": {},
        "prof_tick_total_ms": {},
        "prof_tick_phase_ms": {},
        "prof_process_hw_threads": 0,
        "prof_process_threads": 0,
        "prof_process_user_ms": 0,
        "prof_process_sys_ms": 0,
        "prof_process_rss_mb": 0,
        "prof_counters": {},
    }
    if not log_path or not os.path.exists(log_path):
        return kpi
    prof_re = re.compile(
        r"\[PROF_TICK\]\s+tick=(-?\d+)\s+phase=([A-Za-z0-9_]+)"
        r"\s+us=(\d+)\s+ms=([0-9.]+)"
    )
    process_re = re.compile(r"\[PROF_PROCESS\]\s+(.*)")
    counter_re = re.compile(r"\[PROF_COUNTER\]\s+name=([A-Za-z0-9_]+)\s+value=(-?\d+)")
    by_tick = {}
    by_phase = {}
    calls = {}
    with open(log_path, errors="ignore") as f:
        for line in f:
            m = prof_re.search(line)
            if m:
                tick = m.group(1)
                phase = m.group(2)
                ms = int(m.group(3)) / 1000.0
                by_tick.setdefault(tick, {})
                by_tick[tick][phase] = by_tick[tick].get(phase, 0) + ms
                by_phase[phase] = by_phase.get(phase, 0) + ms
                calls[phase] = calls.get(phase, 0) + 1
                continue
            p = process_re.search(line)
            if p:
                fields = dict(re.findall(r"([A-Za-z_]+)=([^\s]+)", p.group(1)))
                kpi["prof_process_hw_threads"] = int(fields.get("hw_threads", 0))
                kpi["prof_process_threads"] = int(fields.get("threads", 0))
                kpi["prof_process_user_ms"] = int(fields.get("user_ms", 0))
                kpi["prof_process_sys_ms"] = int(fields.get("sys_ms", 0))
                kpi["prof_process_rss_mb"] = int(
                    round(int(fields.get("rss_kb", 0)) / 1024))
                continue
            c = counter_re.search(line)
            if c:
                kpi["prof_counters"][c.group(1)] = int(c.group(2))

    if not by_tick:
        return kpi
    # Per-tick wall = sum of PARENT phases only (children are nested in planner,
    # so summing every phase would double-count and inflate the tick total).
    tick_totals = {
        tick: sum(ms for phase, ms in phases.items() if phase in PARENT_PHASES)
        for tick, phases in by_tick.items()
    }
    total_samples = sum(calls.values())
    kpi.update({
        "prof_samples": total_samples,
        "prof_tick_count": len(by_tick),
        "prof_tick_ms_avg": sum(tick_totals.values()) / len(tick_totals),
        "prof_tick_ms_max": max(tick_totals.values()),
        "prof_phase_ms": by_phase,
        "prof_phase_calls": calls,
        "prof_phase_avg_ms": {
            phase: by_phase[phase] / calls[phase] for phase in by_phase
        },
        "prof_tick_total_ms": tick_totals,
        "prof_tick_phase_ms": by_tick,
    })
    return kpi


def analyze_problem(json_path, log_path=None, focus_windows=None,
                    focus_bin_size=DEFAULT_FOCUS_BIN_SIZE):
    """Analyze a single problem's output JSON + log."""
    if focus_windows is None:
        focus_windows = list(DEFAULT_FOCUS_WINDOWS)

    with open(json_path) as f:
        data = json.load(f)

    n_agents = data.get("teamSize", 0)
    makespan = data.get("makespan", 0)
    amc = data.get("agentMaxCounter", 1)

    result = {
        "tasks_finished": data.get("numTaskFinished", 0),
        "makespan": makespan,
        "team_size": n_agents,
        "throughput": data.get("numTaskFinished", 0) / makespan if makespan > 0 else 0,
        "planner_errors": data.get("numPlannerErrors", 0),
        "schedule_errors": data.get("numScheduleErrors", 0),
        "entry_timeouts": data.get("numEntryTimeouts", 0),
    }

    events = data.get("events", [])
    tasks = data.get("tasks", [])

    # Executor KPIs (go_rate_avg is filled from the kpi_extra action-mix below).
    actual_paths = data.get("actualPaths", [])

    delay_intervals = data.get("delayIntervals", [])
    delay_rate, delay_total = parse_delay_rate(delay_intervals, n_agents, makespan)
    result["delay_rate"] = delay_rate
    result["delay_ticks_total"] = delay_total

    # Task distance statistics
    task_dists = []
    for t in tasks:
        locs = t[2] if len(t) > 2 else []
        cost = 0
        for j in range(0, len(locs) - 3, 2):
            cost += abs(locs[j] - locs[j+2]) + abs(locs[j+1] - locs[j+3])
        task_dists.append(cost)

    if task_dists:
        task_dists_sorted = sorted(task_dists)
        result["task_dist_avg"] = sum(task_dists) / len(task_dists)
        result["task_dist_p25"] = task_dists_sorted[len(task_dists_sorted) // 4]
        result["task_dist_p50"] = task_dists_sorted[len(task_dists_sorted) // 2]
        result["task_dist_p75"] = task_dists_sorted[3 * len(task_dists_sorted) // 4]
        result["theoretical_max_tasks"] = (n_agents * makespan) / max(1, result["task_dist_avg"] * amc + 10)
        result["efficiency"] = result["tasks_finished"] / max(1, result["theoretical_max_tasks"]) * 100

    # Agent productivity (correct, finish-based) is provided by kpi_extra.fairness
    # and kpi_extra.fleet_utilization below (agents_zero_finish, max_finish_per_agent,
    # agents_ever_assigned) -- the old event-code Counter was the same idx_next_loc
    # misread and has been removed.

    # Planner KPIs from log
    if log_path and os.path.exists(log_path):
        planner = parse_log_planner(log_path)
        result.update(planner)
        result.update(parse_prof_log(log_path))
        result.update(parse_prace_log(log_path))
        result.update(parse_restarts_log(log_path))
        time_path = os.path.splitext(log_path)[0] + ".time"
        result.update(parse_process_time(time_path))

    # --- Phase-1 failure-diagnosis KPIs (corrected event semantics) ---
    # events[] logs a (tick, agent, task, idx_next_loc) on EVERY waypoint reach,
    # so a true completion is idx_next_loc == the task's leg count -- NOT the old
    # e[3] in {2,3} misread. The finish count matches numTaskFinished exactly.
    legs = kpi_extra.task_leg_counts(tasks)
    reveal = kpi_extra.reveal_ticks(tasks)
    finishes, finishes_per_agent = kpi_extra.count_finishes(events, legs)
    result["finish_events"] = len(finishes)
    # Correct the throughput timeline: bin TRUE completions, not leg-reaches.
    result["throughput_per_100t"] = kpi_extra.throughput_windows(finishes)
    result.update(kpi_extra.throughput_decay(
        result["throughput_per_100t"], makespan))

    schedules = data.get("actualSchedule", [])
    result.update(kpi_extra.fleet_utilization(schedules, n_agents, makespan))
    result.update(kpi_extra.assign_latencies(schedules, reveal, makespan))
    mix = kpi_extra.action_mix(actual_paths, schedules, makespan)
    result.update(mix)
    result["go_rate_avg"] = mix["go_pct"]  # back-compat alias for the table
    result.update(kpi_extra.path_shape(
        data.get("plannerPaths", []), "planned"))
    result.update(kpi_extra.path_shape(actual_paths, "actual"))
    result.update(kpi_extra.fairness(finishes_per_agent, n_agents))
    if log_path and os.path.exists(log_path):
        result.update(kpi_extra.parse_deadline_log(log_path))
        result.update(kpi_extra.parse_route_supply_log(log_path))
        result.update(kpi_extra.parse_altq_log(log_path))
        result.update(kpi_extra.parse_progress_log(log_path))
        result.update(kpi_extra.parse_rovnou_c1_log(log_path))
    result.update(kpi_extra.validity_gate(
        data, result.get("process_exit_status", 0)))
    result.update(kpi_extra.normalized_proxy(
        result["tasks_finished"], n_agents, makespan,
        result.get("task_dist_avg", 0), amc))

    # --- Phase-2 diagnosis: plan divergence, delay tail, stalls, flow conc. ---
    result.update(kpi_extra.delay_tail(delay_intervals, makespan))
    result.update(kpi_extra.path_divergence(
        data.get("plannerPaths", []), actual_paths))
    result.update(kpi_extra.stall_ticks(actual_paths, makespan, n_agents))
    # SolverStats shares the TickDump stream. This reads `_ss` only when
    # log_path is that same stream (stderr by default, or TICKDUMP_PATH if the
    # caller passes it here); otherwise it returns zero samples by design.
    if log_path:
        result.update(kpi_extra.parse_solver_stats_dump(log_path))
        focus_reports = []
        for idx, (start, end) in enumerate(focus_windows):
            focus = kpi_extra.tickdump_focus_window(
                log_path, start=start, end=end)
            if focus.get("focus_td_samples", 0) <= 0:
                continue
            bins = kpi_extra.tickdump_window_bins(
                log_path, start=start, end=end, bin_size=focus_bin_size)
            add_finish_counts_to_bins(
                bins.get("bins", []), finishes, start, end, focus_bin_size)
            focus["focus_bins"] = bins.get("bins", [])
            focus["focus_bin_size"] = focus_bin_size
            focus["focus_prof"] = prof_focus_window(result, start, end)
            focus_reports.append(focus)
            if idx == 0:
                # Backward-compatible fields consumed by the existing summary
                # table and downstream analysis.json readers.
                result.update(focus)
        result["focus_windows"] = focus_reports
    # Raw Σcount² of forward-moves. Its normalization denominator (Σcounts) is
    # NOT in the JSON, so this is comparable ONLY within an identical map+fleet
    # A/B (lower = more spread). True concentration (Gini/participation) comes
    # from an OccDump file (LORR_GG_USAGE_FILE) when present beside the log.
    result["edge_flow_sumsq"] = data.get("ggUsageSumSquares")
    if log_path:
        eu = kpi_extra.parse_edge_usage_dump(
            os.path.splitext(log_path)[0] + ".edgeusage")
        if eu:
            result.update(eu)

    return result


def print_diagnosis(results):
    """Phase-1 failure-diagnosis table: the KPIs that explain a low score.

    Reads, per problem: validity gate, peak fleet utilization (low+valid =
    cap/fleet starvation, e.g. iron), the idle-vs-active wait split (idle =
    unassigned/cap, active = congestion), rotation share, throughput decay,
    planner-timeout (deadline-overrun) ticks, coarse planner wall ms, and the
    heuristic score gap.
    """
    print("\n  ── Failure Diagnosis (Phase-1 KPIs) ──")
    print(f"  {'Problem':<14} {'valid':>5} {'util%pk':>8} {'idleW%':>7} "
          f"{'actW%':>6} {'rot%':>5} {'decay%':>7} {'p_to':>5} "
          f"{'wallms50/99':>13} {'gap':>5}")
    print(f"  {'-' * 86}")
    for name, r in sorted(results.items()):
        valid = "ok" if r.get("valid_run") else "BAD"
        wp50 = r.get("wall_ms_p50", 0)
        wp99 = r.get("wall_ms_p99", 0)
        print(
            f"  {name:<14} {valid:>5} {r.get('fleet_util_peak_pct', 0):>7.1f}% "
            f"{r.get('idle_wait_pct', 0):>6.1f}% {r.get('active_wait_pct', 0):>5.1f}% "
            f"{r.get('rot_pct', 0):>4.1f}% {r.get('thpt_decay_pct', 0):>6.1f}% "
            f"{r.get('over_budget_ticks', 0):>5} "
            f"{wp50:>5.0f}/{wp99:<6.0f} {r.get('score_gap', 0):>5.2f}"
        )
    print("  util%pk=peak assigned/fleet (low+valid=cap starvation) | "
          "idleW=unassigned-wait actW=congestion-wait | "
          "p_to=planner-timeout ticks | wallms COARSE (incl exec) | "
          "gap=1-heuristic_proxy (NOT the official score)")

    # Phase-2: plan/execution divergence, stalls, delay tail, flow spread.
    print(f"\n  {'Problem':<14} {'stall_t':>7} {'div%':>6} "
          f"{'delayP50/95/99':>15} {'dlyMax':>6} {'flow_sumsq':>13}")
    print(f"  {'-' * 70}")
    for name, r in sorted(results.items()):
        d3 = (f"{r.get('delay_per_agent_p50', 0):.0f}/"
              f"{r.get('delay_per_agent_p95', 0):.0f}/"
              f"{r.get('delay_per_agent_p99', 0):.0f}")
        sumsq = r.get("edge_flow_sumsq")
        sumsq_s = f"{sumsq:.3e}" if isinstance(sumsq, (int, float)) else "n/a"
        print(
            f"  {name:<14} {r.get('stall_ticks', 0):>7} "
            f"{r.get('path_divergence_pct', 0):>5.1f}% {d3:>15} "
            f"{r.get('delay_max_single', 0):>6} {sumsq_s:>13}"
        )
    print("  stall_t=ticks >=99% fleet waits (forced-wait/gridlock proxy) | "
          "div%=plan-vs-exec divergence (0 if no delay) | delayP*=per-agent "
          "delay-tick tail | flow_sumsq=raw edge Σc² (same-map A/B only)")


def print_detailed_focus_windows(results):
    rows = []
    for name, result in sorted(results.items()):
        for focus in result.get("focus_windows", []):
            if focus.get("focus_td_samples", 0) > 0:
                rows.append((name, focus))
    if not rows:
        return

    print("\n  Detailed Focus Windows -- Native TickDump Bins:")
    print("  These rows separate assigned robots from free/parked robots; "
          "free waiting is not congestion.")
    for name, focus in rows:
        start = focus.get("focus_start", 0)
        end = focus.get("focus_end", 0)
        print(f"\n  {name} {start}-{end}t, bin={focus.get('focus_bin_size', 0)}t")
        print(
            f"  {'bin':>5} {'fin':>4} {'asgTick':>7} {'move%':>6} "
            f"{'turn%':>6} {'wait%':>6} {'GO%':>6} {'dly%':>6} "
            f"{'avgD':>7} {'dD/t':>6} {'gp':>9} {'empty':>7} "
            f"{'dep':>6} {'delay':>7} {'freeW%':>7}"
        )
        print(f"  {'-' * 107}")
        for b in focus.get("focus_bins", []):
            gp = (f"{b.get('ss_guide_paths_required', 0)}/"
                  f"{b.get('ss_guide_paths_processed', 0)}")
            dep = (b.get("ss_safety_blocked_ticks", 0) +
                   b.get("ss_adg_blocked_ticks", 0))
            print(
                f"  {b.get('start', 0):>5} {b.get('finish_events', 0):>4} "
                f"{b.get('assigned_ticks', 0):>7} "
                f"{b.get('assigned_move_pct', 0):>5.1f}% "
                f"{b.get('assigned_turn_pct', 0):>5.2f}% "
                f"{b.get('assigned_wait_pct', 0):>5.1f}% "
                f"{b.get('assigned_go_pct', 0):>5.1f}% "
                f"{b.get('assigned_delay_pct', 0):>5.1f}% "
                f"{b.get('assigned_avg_dist', 0):>7.1f} "
                f"{b.get('assigned_dist_delta_per_tick', 0):>6.3f} "
                f"{gp:>9} {b.get('ss_empty_queue_stop_ticks', 0):>7} "
                f"{dep:>6} {b.get('ss_delay_blocked_ticks', 0):>7} "
                f"{b.get('free_wait_pct', 0):>6.1f}%"
            )

        prof = focus.get("focus_prof", {})
        if prof.get("samples", 0) > 0:
            planner = prof.get("planner_ms_total", 0.0)
            guide = prof.get("guide_path_ms_total", 0.0)
            guide_pct = 100.0 * guide / planner if planner > 0 else 0.0
            print(
                f"  phase: planner={planner:.1f}ms "
                f"guide_path={guide:.1f}ms ({guide_pct:.1f}% planner) "
                f"pibt={prof.get('pibt_rollout_ms_total', 0.0):.1f}ms "
                f"executor={prof.get('executor_ms_total', 0.0):.1f}ms"
            )
            slow = prof.get("slow_ticks", [])
            if slow:
                parts = [
                    (f"t{r['tick']} total={r['total_ms']:.1f} "
                     f"guide={r['guide_path_ms']:.1f}")
                    for r in slow[:3]
                ]
                print("  slow ticks: " + " | ".join(parts))


def print_report(run_dir, results, meta=None, baseline_results=None):
    """Print formatted KPI report."""
    suite = meta.get("suite", "?") if meta else "?"
    git = meta.get("git_hash_short", "?") if meta else "?"
    dirty = " (dirty)" if meta and meta.get("git_dirty") else ""

    print()
    print(f"{'=' * 72}")
    print(f"  LORR26 Benchmark Report — {suite} @ {git}{dirty}")
    print(f"  {run_dir}")
    print(f"{'=' * 72}")

    # Per-problem table. Tasks = numTaskFinished (authoritative). Wait%/Gap
    # replace the old Assign/Compl columns, which were derived from a misread of
    # the per-waypoint event code as an event-type enum.
    hdr = (f"  {'Problem':<20} {'Tasks':>6} {'Thpt':>7} {'GO%':>5} "
           f"{'Wait%':>6} {'Gap':>5} {'ΔBase':>7}")
    print(hdr)
    print(f"  {'-' * 66}")

    total_tasks = 0
    total_baseline = 0

    for name, r in sorted(results.items()):
        tasks = r["tasks_finished"]
        total_tasks += tasks
        thpt = f"{r['throughput']:.3f}"
        go = f"{r['go_rate_avg']:.0f}%"
        wait = f"{r.get('wait_pct', 0):.0f}%"
        gap = f"{r.get('score_gap', 0):.2f}"

        if baseline_results and name in baseline_results:
            bt = baseline_results[name]["tasks_finished"]
            total_baseline += bt
            delta = f"{(tasks - bt) / bt * 100:+.1f}%" if bt > 0 else "N/A"
        else:
            delta = "-"

        print(f"  {name:<20} {tasks:>6} {thpt:>7} {go:>5} "
              f"{wait:>6} {gap:>5} {delta:>7}")

    print(f"  {'-' * 66}")
    if baseline_results and total_baseline > 0:
        td = f"{(total_tasks - total_baseline) / total_baseline * 100:+.1f}%"
    else:
        td = "-"
    print(f"  {'TOTAL':<20} {total_tasks:>6} {'':>7} {'':>5} "
          f"{'':>6} {'':>5} {td:>7}")

    print_diagnosis(results)
    print_detailed_focus_windows(results)

    # Aggregate KPIs across problems
    all_r = list(results.values())

    # Scheduler summary -- assignment latency from actualSchedule (there is no
    # 'assigned' event; the old event-code-based line was a misread).
    p50s = [r.get("assign_lat_p50", -1) for r in all_r
            if r.get("assign_lat_p50", -1) >= 0]
    lat_s = f"{sum(p50s)/len(p50s):.0f}t" if p50s else "N/A"
    print(f"\n  Scheduler: assign_lat_p50={lat_s} (from actualSchedule)")

    # Executor summary
    avg_go = [r["go_rate_avg"] for r in all_r]
    avg_delay = [r["delay_rate"] for r in all_r]
    go_s = f"{sum(avg_go)/len(avg_go):.0f}%" if avg_go else "N/A"
    delay_s = f"{sum(avg_delay)/len(avg_delay):.1f}%" if avg_delay else "N/A"

    print(f"  Executor:  go_rate={go_s}  delay={delay_s}")

    # Executor STOP-reason split from SolverStats v4 (tickdump builds only;
    # zero in score builds). Surfaces fleet-utilization (empty_queue) vs
    # congestion (dependency) vs exogenous delay vs executor overrun. The
    # empty_queue share is the iron cap-utilization discriminator.
    for name, r in results.items():
        if r.get("solverstat_samples", 0) <= 0:
            continue
        print(
            f"  STOP-reasons[{name}]: "
            f"empty_queue={r.get('ss_empty_queue_stop_ticks', 0)} "
            f"dependency={r.get('ss_congestion_stall_ticks', 0)} "
            f"delay={r.get('ss_exogenous_freeze_ticks', 0)} "
            f"overrun={r.get('ss_executor_overrun_wait_ticks', 0)}  (agent-ticks)")

    # Path shape / block counters. Shape is available from normal output JSON;
    # block counters are populated by bench-only LORR_PROF counters or TickDump
    # SolverStats v5 when present.
    print("\n  Path Shape / Block KPIs:")
    print(
        f"  {'Problem':<14} {'turn/F act':>10} {'turn/F plan':>11} "
        f"{'F-run95':>8} {'tort':>6} {'safe_blk':>9} "
        f"{'delay_blk':>9} {'gp req/proc':>12}"
    )
    print(f"  {'-' * 86}")
    for name, r in sorted(results.items()):
        counters = r.get("prof_counters", {})
        safe_blk = counters.get(
            "safety_blocked_ticks", r.get("ss_safety_blocked_ticks", 0))
        delay_blk = counters.get(
            "delay_blocked_ticks", r.get("ss_delay_blocked_ticks", 0))
        gp_req = counters.get(
            "guide_paths_required", r.get("ss_guide_paths_required", 0))
        gp_proc = counters.get(
            "guide_paths_processed", r.get("ss_guide_paths_processed", 0))
        print(
            f"  {name:<14} {r.get('actual_turns_per_forward', 0):>10.3f} "
            f"{r.get('planned_turns_per_forward', 0):>11.3f} "
            f"{r.get('actual_straight_run_p95', 0):>8.0f} "
            f"{r.get('actual_tortuosity_proxy', 0):>6.2f} "
            f"{safe_blk:>9} {delay_blk:>9} {gp_req:>5}/{gp_proc:<5}"
        )
    print("  turn/F=rotation ticks per forward tick | F-run95=long straight-run "
          "tail | tort=(F+turn+wait)/F from JSON | block counters come from "
          "bench-only LORR_PROF or TickDump SolverStats")

    candidate_rows = [
        (name, r) for name, r in sorted(results.items())
        if r.get("solverstat_samples", 0) > 0 and (
            r.get("ss_candidate_ops_generated", 0) > 0 or
            r.get("ss_lns_candidates", 0) > 0)
    ]
    if candidate_rows:
        print("\n  Candidate Generation / Selection KPIs:")
        print(
            f"  {'Problem':<14} {'op_gen':>8} {'op_acc':>8} {'op_rej':>8} "
            f"{'h_gain':>8} {'turn_pen':>9} {'flow_pen':>9} "
            f"{'lns c/a/r':>13} {'lns_gain':>9}"
        )
        print(f"  {'-' * 94}")
        for name, r in candidate_rows:
            lns_car = (
                f"{r.get('ss_lns_candidates', 0)}/"
                f"{r.get('ss_lns_accepted', 0)}/"
                f"{r.get('ss_lns_rejected', 0)}"
            )
            print(
                f"  {name:<14} {r.get('ss_candidate_ops_generated', 0):>8} "
                f"{r.get('ss_candidate_ops_accepted', 0):>8} "
                f"{r.get('ss_candidate_ops_rejected', 0):>8} "
                f"{r.get('ss_candidate_score_gain', 0):>8} "
                f"{r.get('ss_candidate_turn_penalty', 0):>9} "
                f"{r.get('ss_candidate_flow_penalty', 0):>9} "
                f"{lns_car:>13} {r.get('ss_lns_cost_gain', 0):>9}"
            )
        print("  op_gen/acc/rej=EPIBT operation candidates generated, finally "
              "adopted, or skipped/rolled back | h_gain=raw endpoint h "
              "reduction | lns c/a/r=destroy-repair candidates/accepts/rejects")

    focus_rows = [
        (name, r) for name, r in sorted(results.items())
        if r.get("focus_td_samples", 0) > 0
    ]
    if focus_rows:
        focus_start = focus_rows[0][1].get("focus_start", 1000)
        focus_end = focus_rows[0][1].get("focus_end", 1200)
        focus_label = f"{focus_start}-{focus_end}t"
        print(f"\n  Focus Window {focus_label} -- Native TickDump Path KPIs:")
        print(
            f"  {'Problem':<14} {'samp':>5} {'stat%':>6} {'move':>7} "
            f"{'turn':>7} {'wait':>7} {'dly%':>6} {'endU':>5} "
            f"{'Hbits':>6} {'uniq50/95':>10} {'no/<5':>7}"
        )
        print(f"  {'-' * 92}")
        for name, r in focus_rows:
            uniq = (f"{r.get('focus_unique_cells_p50', 0):.0f}/"
                    f"{r.get('focus_unique_cells_p95', 0):.0f}")
            no_lt = (f"{r.get('focus_agents_no_move', 0)}/"
                     f"{r.get('focus_agents_lt5_moves', 0)}")
            print(
                f"  {name:<14} {r.get('focus_td_samples', 0):>5} "
                f"{r.get('focus_stationary_pct', 0):>5.1f}% "
                f"{r.get('focus_cell_move_ticks', 0):>7} "
                f"{r.get('focus_turn_in_place_ticks', 0):>7} "
                f"{r.get('focus_same_heading_wait_ticks', 0):>7} "
                f"{r.get('focus_delay_pct', 0):>5.1f}% "
                f"{r.get('focus_unique_end_cells', 0):>5} "
                f"{r.get('focus_endpoint_entropy_bits', 0):>6.2f} "
                f"{uniq:>10} {no_lt:>7}"
            )
        print("  stat%=same-cell transitions (turn-in-place + same-heading wait) "
              "from native positions | endU/Hbits=endpoint diversity | "
              "no/<5=agents with 0 / <5 cell moves in the focus window")

        print(f"\n  Focus Window {focus_label} -- Candidate Selection Delta:")
        print(
            f"  {'Problem':<14} {'op_gen':>8} {'op_acc':>8} {'acc%':>7} "
            f"{'h/acc':>7} {'turn_pen':>9} {'flow_pen':>9} "
            f"{'t/f':>6} {'gp%':>6}"
        )
        print(f"  {'-' * 86}")
        for name, r in focus_rows:
            print(
                f"  {name:<14} {r.get('focus_ss_candidate_ops_generated', 0):>8} "
                f"{r.get('focus_ss_candidate_ops_accepted', 0):>8} "
                f"{r.get('focus_candidate_accept_rate_pct', 0):>6.2f}% "
                f"{r.get('focus_h_gain_per_accept', 0):>7.2f} "
                f"{r.get('focus_ss_candidate_turn_penalty', 0):>9} "
                f"{r.get('focus_ss_candidate_flow_penalty', 0):>9} "
                f"{r.get('focus_turn_flow_ratio', 0):>6.2f} "
                f"{r.get('focus_guide_completion_pct', 0):>5.1f}%"
            )
        print("  This separates option supply (op_gen), selector adoption "
              "(op_acc/acc%), score signal (h/acc), straightness pressure "
              "(turn_pen), and congestion pressure (flow_pen).")

        print(f"\n  Focus Window {focus_label} -- Vanilla PIBT Choice Quality:")
        print(
            f"  {'Problem':<14} {'cand':>9} {'tried':>9} {'sel':>9} "
            f"{'try/sel':>8} {'rank':>7} {'hgap':>7}"
        )
        print(f"  {'-' * 70}")
        for name, r in focus_rows:
            print(
                f"  {name:<14} {r.get('focus_ss_pibt_candidates_generated', 0):>9} "
                f"{r.get('focus_ss_pibt_candidates_tried', 0):>9} "
                f"{r.get('focus_ss_pibt_candidates_selected', 0):>9} "
                f"{r.get('focus_pibt_try_per_select', 0):>8.2f} "
                f"{r.get('focus_pibt_avg_selected_rank', 0):>7.2f} "
                f"{r.get('focus_pibt_h_gap_per_select', 0):>7.2f}"
            )
        print("  cand/tried/sel come from standard PIBT successor ranking even when "
              "EPIBT is off. rank=1 means the best local successor survived; "
              "hgap>0 means reservations forced a worse local h choice.")

        for name, r in focus_rows:
            agents = r.get("focus_top_agents", [])
            cells = r.get("focus_top_cells", [])
            if agents:
                print(f"\n  Focus stalled agents[{name}] "
                      "(stationary, delay, moves, start->end):")
                for a in agents[:6]:
                    print(
                        f"    a{a['agent']}: st={a['stationary']} "
                        f"dly={a['delay']} mv={a['cell_moves']} "
                        f"turn={a['turn_in_place']} wait={a['same_heading_wait']} "
                        f"{a['start_cell']}->{a['end_cell']}"
                    )
            if cells:
                print(f"  Focus hotspot cells[{name}] "
                      "(stationary wait/turn, agents, occupancy):")
                for c in cells[:6]:
                    print(
                        f"    {c['cell']}: st={c['stationary']} "
                        f"w/t={c['wait']}/{c['turn']} "
                        f"agents={c['agents']} occ={c['occupancy']}"
                    )

    prace_rows = [
        (name, r) for name, r in sorted(results.items())
        if r.get("prace_episodes", 0) > 0
    ]
    if prace_rows:
        print("\n  PRACE Path Diversity / Selection KPIs:")
        print(
            f"  {'Problem':<14} {'eps':>5} {'paths':>7} {'scores':>7} "
            f"{'res':>5} {'roll':>8} {'adopt%':>7} {'gain':>9} "
            f"{'cpu':>6} {'cores':>6}"
        )
        print(f"  {'-' * 84}")
        for name, r in prace_rows:
            print(
                f"  {name:<14} {r.get('prace_episodes', 0):>5} "
                f"{r.get('prace_distinct_paths_avg', 0):>7.2f} "
                f"{r.get('prace_distinct_scores_avg', 0):>7.2f} "
                f"{r.get('prace_score_resolution', 0):>5.2f} "
                f"{r.get('prace_rollouts_avg', 0):>8.0f} "
                f"{r.get('prace_adopted_pct', 0):>6.1f}% "
                f"{r.get('prace_gain_avg', 0):>9.0f} "
                f"{r.get('prace_cpu_pct_avg', 0):>5.0f}% "
                f"{r.get('prace_cores_avg', 0):>6.2f}"
            )
        print("  paths=mean distinct candidate paths per race | scores=mean "
              "distinct objective scores | res=scores/paths (low means the "
              "selector cannot distinguish generated alternatives) | "
              "cpu/cores come from legacy RESMON when present")

    restart_rows = [
        (name, r) for name, r in sorted(results.items())
        if r.get("restart_episodes", 0) > 0
    ]
    if restart_rows:
        print("\n  Restart Racing Candidate / Selection KPIs:")
        print(
            f"  {'Problem':<14} {'eps':>5} {'cand':>8} {'imp':>8} "
            f"{'imp%':>7} {'spread':>9} {'gain':>9} {'last c/i':>12}"
        )
        print(f"  {'-' * 82}")
        for name, r in restart_rows:
            last_ci = (
                f"{r.get('restart_last_candidates', 0):.0f}/"
                f"{r.get('restart_last_improved', 0):.0f}"
            )
            print(
                f"  {name:<14} {r.get('restart_episodes', 0):>5} "
                f"{r.get('restart_candidates_avg', 0):>8.1f} "
                f"{r.get('restart_improved_avg', 0):>8.1f} "
                f"{r.get('restart_improved_pct', 0):>6.1f}% "
                f"{r.get('restart_score_spread_avg', 0):>9.1f} "
                f"{r.get('restart_gain_avg', 0):>9.1f} "
                f"{last_ci:>12}"
            )
        print("  cand/run and imp measure whether alternatives are generated "
              "and ever beat the incumbent objective; spread/gain measure "
              "whether the selector has a meaningful score signal.")

    # Planner summary
    cycles = [r.get("plan_cycles", 0) for r in all_r]
    avg_ms = [r.get("plan_time_avg_ms", 0) for r in all_r if r.get("plan_cycles", 0) > 0]
    max_ms = [r.get("plan_time_max_ms", 0) for r in all_r if r.get("plan_cycles", 0) > 0]
    errs = sum(r["planner_errors"] + r["schedule_errors"] for r in all_r)
    cycles_s = f"{sum(cycles)}"
    avg_ms_s = f"{sum(avg_ms)/len(avg_ms):.0f}ms" if avg_ms else "N/A"
    max_ms_s = f"{max(max_ms):.0f}ms" if max_ms else "N/A"

    print(f"  Planner:   cycles={cycles_s}  avg={avg_ms_s}  max={max_ms_s}  errs={errs}")

    process_rows = [(name, r) for name, r in sorted(results.items())
                    if r.get("process_samples", 0) > 0]
    if process_rows:
        print("\n  Process Diagnostics:")
        print(
            f"  {'Problem':<20} {'CPU%':>6} {'Cores':>7} "
            f"{'HW':>4} {'Thr':>4} {'Wall':>8} {'RSSmax':>7} {'Exit':>5}"
        )
        print(f"  {'-' * 72}")
        for name, r in process_rows:
            print(
                f"  {name:<20} {r['process_cpu_pct']:>5.0f}% "
                f"{r['process_cores_avg']:>7.2f} "
                f"{r.get('prof_process_hw_threads', 0):>4} "
                f"{r.get('prof_process_threads', 0):>4} "
                f"{r['process_wall_time_s']:>7.1f}s "
                f"{r['process_rss_max_mb']:>6}M "
                f"{r['process_exit_status']:>5}"
            )

    prof_rows = [(name, r) for name, r in sorted(results.items())
                 if r.get("prof_samples", 0) > 0]
    if prof_rows:
        # Per-run resource + per-tick budget summary (CPU parallel degree,
        # peak threads, peak RSS, and how much wall-time each tick used).
        print("\n  Phase Timing (LORR_PROF) -- per-run resource summary:")
        print(
            f"  {'Problem':<14} {'Ticks':>6} {'tick ms avg/max':>16} "
            f"{'cores':>6} {'threads':>8} {'rss MB':>8}"
        )
        print(f"  {'-' * 62}")
        for name, r in prof_rows:
            tick = f"{r['prof_tick_ms_avg']:.1f}/{r['prof_tick_ms_max']:.1f}"
            cores = r.get("process_cores_avg", 0.0)
            threads = r.get("prof_process_threads", 0)
            rss = r.get("prof_process_rss_mb",
                        r.get("process_rss_max_mb", 0))
            print(
                f"  {name:<14} {r['prof_tick_count']:>6} {tick:>16} "
                f"{cores:>6.2f} {threads:>8} {rss:>8}"
            )
        # Per-algorithm-step breakdown. Parents (scheduler/planner/executor) and
        # children (everything nested inside planner) are shown SEPARATELY so the
        # % is never double-counted: parent % is over the parent wall, each
        # child % is over its planner parent.
        for name, r in prof_rows:
            phase_ms = r.get("prof_phase_ms", {})
            calls = r.get("prof_phase_calls", {})
            ticks = max(1, r.get("prof_tick_count", 1))
            parent_total = sum(phase_ms.get(p, 0) for p in PARENT_PHASES) or 1.0
            planner_total = phase_ms.get("planner", 0) or 1.0

            def _row(phase, ms, base):
                print(
                    f"    {phase:<16} {ms:>11.1f} {ms / ticks:>9.3f} "
                    f"{calls.get(phase, 0):>8} {100.0 * ms / base:>6.1f}%"
                )

            print(f"\n  {name} -- parent phases "
                  f"(total ms | ms/tick | calls | % of wall):")
            for phase in PARENT_PHASES:
                if phase in phase_ms:
                    _row(phase, phase_ms[phase], parent_total)
            children = sorted(
                ((p, ms) for p, ms in phase_ms.items()
                 if p not in PARENT_PHASES),
                key=lambda item: item[1], reverse=True)
            if children:
                print(f"  {name} -- planner sub-phases "
                      f"(total ms | ms/tick | calls | % of planner):")
                for phase, ms in children:
                    _row(phase, ms, planner_total)

        # Slowest ticks: where did the per-tick wall budget actually go? Uses the
        # parent-only tick total (no double-count) and shows the parent split.
        for name, r in prof_rows:
            tick_totals = r.get("prof_tick_total_ms", {})
            by_tick = r.get("prof_tick_phase_ms", {})
            if not tick_totals:
                continue
            slowest = sorted(tick_totals.items(),
                             key=lambda item: item[1], reverse=True)[:5]
            print(f"\n  {name} -- slowest 5 ticks (tick: total ms | parents):")
            for tick, total_ms in slowest:
                phases = by_tick.get(tick, {})
                split = " ".join(
                    f"{p}={phases[p]:.1f}" for p in PARENT_PHASES
                    if p in phases)
                print(f"    tick {tick:>6}: {total_ms:>8.1f} ms   {split}")

    # Throughput timeline
    print(f"\n  Task completions per 100-tick window:")
    for name, r in sorted(results.items()):
        windows = r.get("throughput_per_100t", {})
        if windows:
            bars = []
            max_w = max(windows.values()) if windows else 1
            for w in range(0, r["makespan"], 100):
                v = windows.get(w, 0)
                bar_len = int(v / max(max_w, 1) * 20) if max_w > 0 else 0
                bars.append(f"{w:4d}:{v:3d} {'█' * bar_len}")
            print(f"    {name}:")
            for b in bars:
                print(f"      {b}")

    print(f"{'=' * 72}")
    print()


def save_json_report(run_dir, results, meta):
    """Save analysis as JSON alongside the run."""
    report = {"meta": meta, "problems": {}}
    for name, r in results.items():
        clean = dict(r.items())
        report["problems"][name] = clean

    path = os.path.join(run_dir, "analysis.json")
    with open(path, "w") as f:
        json.dump(report, f, indent=2)


def self_test():
    with tempfile.TemporaryDirectory() as td:
        log_path = os.path.join(td, "p.log")
        with open(log_path, "w") as f:
            f.write("[PROF_TICK] tick=0 phase=scheduler us=1000 ms=1.000\n")
            f.write("[PROF_TICK] tick=0 phase=planner us=2000 ms=2.000\n")
            f.write("[PROF_TICK] tick=1 phase=executor us=3000 ms=3.000\n")
            f.write("[PROF_COUNTER] name=planned_turn_ticks value=7\n")
            f.write("[PROF_COUNTER] name=safety_blocked_ticks value=11\n")
            f.write(
                "[PROF_PROCESS] hw_threads=24 threads=3 user_ms=5000 "
                "sys_ms=1000 rss_kb=1048576\n"
            )
        got = parse_prof_log(log_path)
        assert got["prof_samples"] == 3
        assert got["prof_tick_count"] == 2
        assert got["prof_tick_ms_avg"] == 3
        assert got["prof_tick_ms_max"] == 3
        assert got["prof_phase_ms"]["scheduler"] == 1
        assert got["prof_phase_ms"]["planner"] == 2
        assert got["prof_phase_ms"]["executor"] == 3
        assert got["prof_phase_calls"]["planner"] == 1
        assert got["prof_tick_phase_ms"]["0"]["scheduler"] == 1
        assert got["prof_tick_total_ms"]["1"] == 3
        assert got["prof_process_hw_threads"] == 24
        assert got["prof_process_threads"] == 3
        assert got["prof_process_user_ms"] == 5000
        assert got["prof_process_sys_ms"] == 1000
        assert got["prof_process_rss_mb"] == 1024
        assert got["prof_counters"]["planned_turn_ticks"] == 7
        assert got["prof_counters"]["safety_blocked_ticks"] == 11
        assert parse_focus_windows(["1000:1200,2500:3000"]) == [
            (1000, 1200), (2500, 3000)]
        try:
            parse_focus_windows(["1200:1000"])
            assert False, "bad focus window should fail"
        except ValueError:
            pass
        pf = prof_focus_window(got, 0, 2)
        assert pf["samples"] == 2, pf
        assert pf["planner_ms_total"] == 2.0, pf
        assert pf["executor_ms_total"] == 3.0, pf
        assert {r["tick"] for r in pf["slow_ticks"]} == {0, 1}, pf

        time_path = os.path.join(td, "p.time")
        with open(time_path, "w") as f:
            f.write("\tUser time (seconds): 2.00\n")
            f.write("\tSystem time (seconds): 1.00\n")
            f.write("\tPercent of CPU this job got: 250%\n")
            f.write(
                "\tElapsed (wall clock) time (h:mm:ss or m:ss): 0:01.50\n"
            )
            f.write("\tMaximum resident set size (kbytes): 1048576\n")
            f.write("\tExit status: 0\n")
        got = parse_process_time(time_path)
        assert got["process_samples"] == 1
        assert got["process_user_s"] == 2.0
        assert got["process_sys_s"] == 1.0
        assert got["process_cpu_pct"] == 250
        assert got["process_cores_avg"] == 2.5
        assert got["process_wall_time_s"] == 1.5
        assert got["process_rss_max_mb"] == 1024
        assert got["process_exit_status"] == 0

        prace_path = os.path.join(td, "prace.log")
        with open(prace_path, "w") as f:
            f.write(
                "[PRACE ep=0 threads=16 valid=16 distinct_paths=12 "
                "distinct_scores=9 smin=100 smax=130 incumbent=90 "
                "winner=3 wscore=130 adopted=1 gain=40]\n"
            )
            f.write(
                "[PRACE_STATS ep=0 threads=16 rollouts=200 valid=198 "
                "elapsed_ms=970.5 deadline_cut=1 minw=30 maxw=80 "
                "winner=3 best=130 adopted=1 gain=40]\n"
            )
            f.write(
                "[PRACE ep=1 threads=16 valid=15 distinct_paths=4 "
                "distinct_scores=1 smin=120 smax=120 incumbent=130 "
                "winner=0 wscore=120 adopted=0 gain=0]\n"
            )
            f.write(
                "[PRACE_STATS ep=1 threads=16 rollouts=100 valid=99 "
                "elapsed_ms=900.0 deadline_cut=0 minw=20 maxw=60 "
                "winner=0 best=120 adopted=0 gain=0]\n"
            )
            f.write("[RESMON tick=0 wall_ms=998.0 cpu_ms=12000.0 "
                    "cpu_pct=1200 rss_mb=512 peak_rss_mb=512 threads=3]\n")
            f.write("[RESMON tick=1 wall_ms=998.0 cpu_ms=6000.0 "
                    "cpu_pct=600 rss_mb=512 peak_rss_mb=512 threads=2]\n")
        got = parse_prace_log(prace_path)
        assert got["prace_episodes"] == 2
        assert got["prace_threads_max"] == 16
        assert got["prace_distinct_paths_avg"] == 8.0
        assert got["prace_distinct_scores_avg"] == 5.0
        assert got["prace_rollouts_avg"] == 150.0
        assert got["prace_valid_rollouts_avg"] == 148.5
        assert got["prace_adopted_pct"] == 50.0
        assert got["prace_gain_avg"] == 20.0
        assert got["prace_score_spread_avg"] == 15.0
        assert got["prace_score_resolution"] == 0.625
        assert got["prace_cpu_pct_avg"] == 900.0
        assert got["prace_cores_avg"] == 9.0
        assert got["prace_resmon_threads_max"] == 3

        restarts_path = os.path.join(td, "restarts.log")
        with open(restarts_path, "w") as f:
            f.write(
                "[Restarts] ep=0 run=100 improved=25 "
                "spread_avg=40 gain_avg=12\n"
            )
            f.write(
                "[Restarts] ep=1 run=200 improved=50 "
                "spread_avg=80 gain_avg=24\n"
            )
        got = parse_restarts_log(restarts_path)
        assert got["restart_episodes"] == 2
        assert got["restart_candidates_avg"] == 150.0
        assert got["restart_improved_avg"] == 37.5
        assert got["restart_improved_pct"] == 25.0
        assert got["restart_score_spread_avg"] == 60.0
        assert got["restart_gain_avg"] == 18.0
        assert got["restart_last_candidates"] == 200.0
        assert got["restart_last_improved"] == 50.0
        assert got["restart_last_score_spread"] == 80.0
        assert got["restart_last_gain"] == 24.0
    print("analyze_run self-test: ok")


def main():
    parser = argparse.ArgumentParser(description="LORR26 post-run KPI analysis")
    parser.add_argument("run_dir", nargs="?", help="Path to run directory")
    parser.add_argument("--baseline", help="Baseline directory for comparison")
    parser.add_argument("--json", action="store_true", help="Output JSON instead of table")
    parser.add_argument("--self-test", action="store_true", help="Run parser self-test")
    parser.add_argument(
        "--focus-window", action="append",
        help="Native TickDump focus window start:end; repeat or comma-separate")
    parser.add_argument(
        "--focus-bin", type=int,
        default=int(os.environ.get("LORR_FOCUS_BIN", DEFAULT_FOCUS_BIN_SIZE)),
        help="Tick width for detailed focus-window bins")
    args = parser.parse_args()

    if args.self_test:
        self_test()
        return

    if not args.run_dir:
        parser.error("run_dir is required unless --self-test is used")

    run_dir = args.run_dir
    focus_specs = args.focus_window
    if focus_specs is None and os.environ.get("LORR_FOCUS_WINDOWS"):
        focus_specs = [os.environ["LORR_FOCUS_WINDOWS"]]
    try:
        focus_windows = parse_focus_windows(focus_specs)
    except ValueError as exc:
        parser.error(str(exc))
    if args.focus_bin <= 0:
        parser.error("--focus-bin must be positive")

    # Load meta.json if available
    meta_path = os.path.join(run_dir, "meta.json")
    meta = {}
    if os.path.exists(meta_path):
        try:
            meta = json.load(open(meta_path))
        except (json.JSONDecodeError, OSError):
            pass

    # Also try summary.txt
    if not meta:
        summary_path = os.path.join(run_dir, "summary.txt")
        if os.path.exists(summary_path):
            with open(summary_path) as f:
                for line in f:
                    if "=" in line:
                        k, v = line.strip().split("=", 1)
                        meta[k.strip()] = v.strip()

    # Find output JSONs
    results = {}
    for f in sorted(os.listdir(run_dir)):
        if not f.endswith(".json") or f in ("meta.json", "analysis.json", "metrics.json", "comments.json"):
            continue
        name = f.replace(".json", "")
        json_path = os.path.join(run_dir, f)
        log_path = os.path.join(run_dir, f"{name}.log")
        try:
            results[name] = analyze_problem(
                json_path, log_path, focus_windows, args.focus_bin)
        except Exception as e:
            print(f"WARNING: Failed to analyze {name}: {e}", file=sys.stderr)

    if not results:
        print("No output JSON files found.", file=sys.stderr)
        sys.exit(1)

    # Load baseline
    baseline_results = None
    if args.baseline and os.path.isdir(args.baseline):
        baseline_results = {}
        for f in sorted(os.listdir(args.baseline)):
            if not f.endswith(".json") or f in ("meta.json", "analysis.json", "metrics.json"):
                continue
            name = f.replace(".json", "")
            try:
                baseline_results[name] = analyze_problem(os.path.join(args.baseline, f))
            except Exception:
                pass

    if args.json:
        report = {"meta": meta, "problems": {}}
        for name, r in results.items():
            clean = dict(r.items())
            report["problems"][name] = clean
        print(json.dumps(report, indent=2))
    else:
        print_report(run_dir, results, meta, baseline_results)

    # Save analysis.json alongside run
    save_json_report(run_dir, results, meta)


if __name__ == "__main__":
    main()
