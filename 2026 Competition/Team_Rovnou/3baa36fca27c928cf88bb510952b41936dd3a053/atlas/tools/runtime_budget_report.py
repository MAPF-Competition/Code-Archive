#!/usr/bin/env python3
"""Read-only runtime budget report over one Atlas run log. Diagnostic only: it reports what the
bridge already printed, never runs a benchmark, and never calls wall headroom recoverable score.
Four invariants this file defends:
  1. The executor is NOT a term in the planning budget. Scheduler and planner share the one
     planning-call deadline; the executor runs on the fast execution tick (see ExecutorTick).
     THIS IS NOW STRUCTURAL, NOT A CONVENTION. exec_ms_* / exec_ticks used to be printed on
     [ATLAS:WALL] beside the planner's window times -- written by a different thread (main, inside
     controller_next_command) on a different clock, and read live by the planner while main
     incremented them. The bridge gives them their own record, [ATLAS:EXECWALL], with their own
     owner; WallRecord has no exec_* member at all, so no future edit can sum the two by reaching
     for a field that happens to resolve.
  2. An ABSENT key is UNKNOWN, never 0; an UNREADABLE key (nan, a duplicate, a fractional count)
     is a malformed record, not an UNKNOWN -- a stated overrun must not vanish in silence.
     A record that is absent ENTIRELY obeys the same rule: a log with no [ATLAS:EXECWALL] reports
     the executor as UNKNOWN and does not borrow a zero from the record next to it.
  3. CPU parallelism is read ONLY from Atlas-owned engagement counters -- never from host vCPUs,
     process thread counts, or a constructed-but-idle worker pool.
  4. A cumulative counter proves only the COHORT it covers: busy_after_deadline=0 at cycle 288 says
     nothing about cycles 289..300. A clean deadline is therefore read only from the record whose
     cohort matches the authoritative window count, while a violation in ANY cohort is honoured.
"""

import argparse
import json
import math
import os
import re
import sys
from typing import Any, Dict, NamedTuple, Optional, Tuple

SCHEMA_VERSION = 1

# THE ONE NAMED TOLERANCE. A derived comparison may drift by at most this many units of the field's
# OWN printed precision. The bridge prints ms at %.1f and util at %.3f, so three rounded inputs can
# each be off by half a unit: 1.5 units is the arithmetic floor. Real logs drift at most 1.0 unit
# (sched 13.0 + plan 381.5 = 394.5 against window 394.6). 4.0 leaves headroom without hiding a real
# mismatch: it still rejects any ms discrepancy above 0.4 ms.
TOLERANCE_PRINT_UNITS = 4.0

# Printed precision of each family of fields, taken from the bridge's format strings. MS_TOLERANCE
# is DERIVED from the one constant above (0.4 ms); it is not a second knob.
MS_PRECISION, UTIL_PRECISION = 0.1, 0.001
MS_TOLERANCE = TOLERANCE_PRINT_UNITS * MS_PRECISION
MS_FORMAT, SHARE_FORMAT, FRACTION_FORMAT = ".1f", ".3f", ".3f"
EXEC_MEAN_FORMAT, EXEC_MAX_FORMAT = ".4f", ".3f"

WALL_TAG, PLAN_TAG = "ATLAS:WALL", "ATLAS:PLAN"
PERF_TAG, PARALLEL_TAG = "ATLAS:PERF", "ATLAS:PARALLEL"
# THE EXECUTOR'S CLOCK NOW HAS ITS OWN RECORD, AND THAT IS THIS FILE'S FIRST INVARIANT MADE
# STRUCTURAL. exec_ms_mean / exec_ms_max / exec_ticks used to be printed on [ATLAS:WALL], beside the
# planner's window times -- and they are written by a DIFFERENT THREAD (main, in the ScopeTimer at
# the top of controller_next_command) on a DIFFERENT CLOCK (the execution tick, which never enters
# the planning deadline). One line, two owners: the planner was reading them live while main
# incremented them. The bridge splits them onto [ATLAS:EXECWALL] now. Invariant 1 used to be a
# convention this parser upheld by refusing to add the fields together; it is now a fact about which
# record they arrive on.
EXECWALL_TAG = "ATLAS:EXECWALL"
RECORD_TAGS = (WALL_TAG, EXECWALL_TAG, PLAN_TAG, PERF_TAG, PARALLEL_TAG)
EXECUTION_CLOCK, UNKNOWN = "execution_tick", "UNKNOWN"

# Slugs here force RESULT=INVALID (exit 1). Every other reason is informational.
HARD_SLUGS = frozenset({
    "no_wall_record", "nonmonotonic_windows", "conflicting_final_records", "ordering_violation",
    "budget_conservation_mismatch", "headroom_mismatch", "util_mismatch", "deadline_violation",
    "deadline_disagreement", "final_coverage_mismatch", "parallel_counters_contradict",
    "malformed_record"})

# Slugs that fail the deadline VERDICT. late_windows is real scheduler pressure, not a corrupt log,
# so it fails the verdict without being a HARD_SLUG. deadline_disagreement is here because two
# copies of one counter can only disagree if at least one of them recorded an overrun.
DEADLINE_FAILING_SLUGS = ("deadline_violation", "deadline_error_field", "late_windows",
                          "deadline_disagreement")

# The record schemas. Parsing is key-driven, never positional, so an older log with a shorter field
# set loses nothing but the keys it never printed; absent keys stay None.
WALL_FLOATS = ("budget_ms", "sched_ms_mean", "sched_ms_max", "plan_ms_mean", "plan_ms_max",
               "window_ms_mean", "window_ms_max", "util_mean", "util_max", "headroom_ms_mean")
WALL_INTS = ("windows", "threads")
EXECWALL_FLOATS = ("exec_ms_mean", "exec_ms_max")
EXECWALL_INTS = ("exec_ticks",)
DEADLINE_INTS = ("cycles", "busy_after_deadline", "late_windows", "latency_ms_max",
                 "ledger_cycles", "plan_calls")
PARALLEL_INTS = ("configured_workers", "parallel_regions_started", "jobs_submitted",
                 "jobs_completed", "peak_active_workers")

# What each record type PROMISES to print, and in what number domain. A promised field that arrives
# unreadable (nan, 3.7 windows, the same key stated twice) is a malformed record, not an UNKNOWN:
# silently dropping it to None would let a stated deadline overrun vanish without a word.
#
# EXECWALL_TAG MUST HAVE A SCHEMA ENTRY, AND HERE IS THE TRAP IT CLOSES. `_record_faults` only
# inspects keys that a schema PROMISES. Move exec_ms_max to a new tag and forget this line, and an
# `exec_ms_max=inf` produces NO fault: `_coerce` keeps it as the string "inf", `_number` returns
# None, the field reads as UNKNOWN, and an assertion that the executor max "is not a number" passes
# BECAUSE THE VALUE IS ABSENT. The suite stays green while its executor half quietly stops being
# checked. The non_finite_field fixture states both an `inf` exec max and a `nan` window max for
# exactly this reason: it must fault on each one independently, or it is only testing the other.
FINAL_KEY = ("final",)
SCHEMA_INTS = {WALL_TAG: WALL_INTS + FINAL_KEY, EXECWALL_TAG: EXECWALL_INTS + FINAL_KEY,
               PLAN_TAG: DEADLINE_INTS + FINAL_KEY, PERF_TAG: DEADLINE_INTS + FINAL_KEY,
               PARALLEL_TAG: PARALLEL_INTS}
SCHEMA_FLOATS = {WALL_TAG: WALL_FLOATS, EXECWALL_TAG: EXECWALL_FLOATS}

# headroom_ms_mean is deliberately excluded: a negative headroom is a real budget overrun, not a
# corrupt log, and it is already caught as deadline_violation.
#
# AND THE EXECUTOR HAS ITS OWN LIST, for the same reason the schema does. This tuple was DERIVED
# from WALL_FLOATS + WALL_INTS; taking the exec fields out of those tuples would have silently taken
# them out of this guard too, so a negative exec_ms_mean would stop being an ordering_violation
# without one line of this file appearing to change. Deriving a check from a schema is only safe
# while the schema is the whole story.
NON_NEGATIVE_FIELDS = tuple(f for f in WALL_FLOATS + WALL_INTS if f != "headroom_ms_mean")
NON_NEGATIVE_EXEC_FIELDS = EXECWALL_FLOATS + EXECWALL_INTS

# Two records both claiming final=1 must agree on every one of these or the log contradicts itself.
FINAL_IDENTITY_FIELDS = ("windows", "budget_ms", "sched_ms_mean", "sched_ms_max", "plan_ms_mean",
                         "window_ms_mean", "window_ms_max", "util_mean", "util_max",
                         "headroom_ms_mean")

_TAG_RE = re.compile(r"^\s*\[([A-Za-z0-9_:]+)\]\s*(.*)$")
_KV_RE = re.compile(r"([A-Za-z_][A-Za-z0-9_]*)=(\S+)")
_INT_RE = re.compile(r"^[+-]?\d+$")

# A key stated twice with two different values has no value. The record is poisoned rather than
# resolved last-wins, so `windows=32 windows=300` can never quietly become 300.
_CONTRADICTED = object()

OptF, OptI = Optional[float], Optional[int]


class UsageError(Exception):
    """A caller error (missing log, empty log, bad flag). Always exit 2."""


Reason = NamedTuple("Reason", [("slug", str), ("message", str)])

WallRecord = NamedTuple("WallRecord", [
    ("budget_ms", OptF), ("sched_ms_mean", OptF), ("sched_ms_max", OptF), ("plan_ms_mean", OptF),
    ("plan_ms_max", OptF), ("window_ms_mean", OptF), ("window_ms_max", OptF), ("util_mean", OptF),
    ("util_max", OptF), ("headroom_ms_mean", OptF),
    ("windows", OptI), ("threads", OptI), ("final", bool)])

# The executor's clock, carried on its own record by its own owner. WallRecord no longer has an
# exec_* member AT ALL, so the executor can never again be summed into a planning-window identity by
# a `getattr(wall, ...)` that happens to resolve.
ExecWallRecord = NamedTuple("ExecWallRecord", [
    ("exec_ms_mean", OptF), ("exec_ms_max", OptF), ("exec_ticks", OptI), ("final", bool)])

# `cohort` is the window count this record's CUMULATIVE counters cover: cycles for [ATLAS:PLAN],
# ledger_cycles (else plan_calls) for [ATLAS:PERF]. Two records at different cohorts may differ
# without disagreeing, and neither proves a cohort it does not cover.
DeadlineRecord = NamedTuple("DeadlineRecord", [
    ("tag", str), ("cohort", OptI), ("cycles", OptI), ("busy_after_deadline", OptI),
    ("late_windows", OptI), ("latency_ms_max", OptI), ("ledger_cycles", OptI), ("plan_calls", OptI),
    ("final", bool), ("fields", Tuple[Tuple[str, Any], ...])])

ParallelRecord = NamedTuple("ParallelRecord", [
    ("configured_workers", OptI), ("parallel_regions_started", OptI), ("jobs_submitted", OptI),
    ("jobs_completed", OptI), ("peak_active_workers", OptI)])

Coverage = NamedTuple("Coverage", [
    ("observed_windows", OptI), ("expected_windows", OptI), ("fraction", OptF), ("final", bool)])

Component = NamedTuple("Component", [
    ("mean_ms", OptF), ("max_ms", OptF), ("budget_share_mean", OptF)])

CombinedWindow = NamedTuple("CombinedWindow", [
    ("mean_ms", OptF), ("max_ms", OptF), ("headroom_mean_ms", OptF), ("util_mean", OptF),
    ("util_max", OptF)])

# ExecutorTick carries NO budget/share/util member, by construction. Adding one would let executor
# time be summed into the planning window, which is the error this tool exists to make impossible.
ExecutorTick = NamedTuple("ExecutorTick", [
    ("clock", str), ("mean_ms", OptF), ("max_ms", OptF), ("ticks", OptI)])

Deadline = NamedTuple("Deadline", [
    ("status", str), ("busy_after_deadline", OptI), ("late_windows", OptI),
    ("plan_latency_ms_max", OptI), ("reasons", Tuple[Reason, ...])])

ParallelVerdict = NamedTuple("ParallelVerdict", [
    ("atlas_workers_declared", OptI), ("peak_active", OptI), ("regions", OptI),
    ("jobs_submitted", OptI), ("jobs_completed", OptI), ("verdict", str),
    ("reasons", Tuple[Reason, ...])])

Report = NamedTuple("Report", [
    ("source", str), ("coverage", Coverage), ("budget_ms", OptF), ("scheduler", Component),
    ("planner", Component), ("combined", CombinedWindow), ("executor", ExecutorTick),
    ("parallel", ParallelVerdict), ("deadline", Deadline), ("result", str),
    ("reasons", Tuple[Reason, ...])])


def close_enough(lhs: float, rhs: float, precision: float) -> bool:
    """The single tolerance gate: every fuzzy comparison in this file goes through here."""
    return abs(lhs - rhs) <= TOLERANCE_PRINT_UNITS * precision


def _coerce(raw: str) -> Any:
    """nan and inf are kept as STRINGS. Every budget and deadline guard is a `>` comparison, and
    NaN compares False against everything, so one nan would silently disarm all of them."""
    if _INT_RE.match(raw):
        return int(raw)
    try:
        value = float(raw)
    except ValueError:
        return raw
    return value if math.isfinite(value) else raw


def _number(fields: Dict[str, Any], key: str) -> OptF:
    value = fields.get(key)
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    return float(value)


def _integer(fields: Dict[str, Any], key: str) -> OptI:
    value = _number(fields, key)
    return int(value) if value is not None and value.is_integer() else None


def read_log(path: str) -> Tuple[str, ...]:
    if not os.path.isfile(path):
        raise UsageError("log does not exist: %s" % os.path.abspath(path))
    with open(path, "r", errors="replace") as handle:
        lines = tuple(line.rstrip("\n") for line in handle)
    if not any(line.strip() for line in lines):
        raise UsageError("log is empty: %s" % os.path.abspath(path))
    return lines


def _raw_pairs(line: str) -> Tuple[str, Tuple[Tuple[str, str], ...]]:
    """Read k=v ONLY from a `[TAG] ...` body, so noise (`Threads: 24`, `nproc=32`) is invisible."""
    match = _TAG_RE.match(line)
    if not match:
        return ("", ())
    return (match.group(1), tuple(_KV_RE.findall(match.group(2))))


def parse_key_values(line: str) -> Tuple[str, Dict[str, Any]]:
    tag, pairs = _raw_pairs(line)
    return (tag, _fields(pairs))


def _fields(pairs: Tuple[Tuple[str, str], ...]) -> Dict[str, Any]:
    """Last-wins would let a record contradict itself in silence, so a key stated twice with two
    different values is poisoned: it reads as UNKNOWN and is reported as a malformed record."""
    fields = {}
    for key, raw in pairs:
        value = _coerce(raw)
        fields[key] = _CONTRADICTED if key in fields and fields[key] != value else value
    return fields


def _record_faults(tag: str, pairs: Tuple[Tuple[str, str], ...]) -> Tuple[str, ...]:
    """The ways a record lies BEFORE a single number is compared, named field by field."""
    fields, raw = _fields(pairs), dict(pairs)
    ints, floats = SCHEMA_INTS.get(tag, ()), SCHEMA_FLOATS.get(tag, ())
    faults = ()
    for key in sorted(set(fields) & set(ints + floats)):
        value = fields[key]
        if value is _CONTRADICTED:
            faults += ("%s is stated more than once with conflicting values" % key,)
        elif not isinstance(value, (int, float)) or isinstance(value, bool):
            faults += ("%s=%s is not a finite number" % (key, raw[key]),)
        elif key in ints and not float(value).is_integer():
            faults += ("%s=%s is not an integer" % (key, raw[key]),)
    if tag == WALL_TAG and not fields:
        faults += ("the record carries no key=value field at all",)
    return faults


def find_record_defects(lines: Tuple[str, ...]) -> Tuple[Reason, ...]:
    return tuple(Reason("malformed_record", "[%s] %s" % (tag, "; ".join(faults)))
                 for tag, faults in ((t, _record_faults(t, p))
                                     for t, p in map(_raw_pairs, lines) if t in RECORD_TAGS)
                 if faults)


def _tagged(lines: Tuple[str, ...], *tags: str) -> Tuple[Tuple[str, Dict[str, Any]], ...]:
    parsed = (parse_key_values(line) for line in lines)
    return tuple((tag, fields) for tag, fields in parsed if tag in tags)


def parse_wall_records(lines: Tuple[str, ...]) -> Tuple[WallRecord, ...]:
    return tuple(
        WallRecord(final=_integer(f, "final") == 1,
                   **{k: _number(f, k) for k in WALL_FLOATS},
                   **{k: _integer(f, k) for k in WALL_INTS})
        for _, f in _tagged(lines, WALL_TAG))


def parse_exec_wall_records(lines: Tuple[str, ...]) -> Tuple[ExecWallRecord, ...]:
    return tuple(
        ExecWallRecord(final=_integer(f, "final") == 1,
                       **{k: _number(f, k) for k in EXECWALL_FLOATS},
                       **{k: _integer(f, k) for k in EXECWALL_INTS})
        for _, f in _tagged(lines, EXECWALL_TAG))


def _authoritative_exec(records: Tuple[ExecWallRecord, ...]) -> Optional[ExecWallRecord]:
    """Same rule as the planning window: the final record if the run printed one, else the last
    heartbeat. A log with NO [ATLAS:EXECWALL] record at all returns None, and every executor field
    then renders as UNKNOWN -- never as a plausible 0. An unmeasured executor and an executor that
    cost nothing are different facts, and this tool is not allowed to confuse them."""
    finals = tuple(record for record in records if record.final)
    if finals:
        return finals[-1]
    return records[-1] if records else None


def validate_exec_wall(record: Optional[ExecWallRecord]) -> Tuple[Reason, ...]:
    """The executor's OWN guards, on the executor's OWN record. Nothing here is ever compared to the
    planning budget, and there is nothing on ExecWallRecord to compare it WITH -- that is the point.
    mean <= max, and no negative durations."""
    if record is None:
        return ()
    reasons = ()
    for field in NON_NEGATIVE_EXEC_FIELDS:
        value = getattr(record, field)
        if value is not None and value < 0:
            reasons += (Reason("ordering_violation",
                               "[%s] %s=%s is negative" % (EXECWALL_TAG, field, value)),)
    mean, peak = record.exec_ms_mean, record.exec_ms_max
    if mean is not None and peak is not None and mean > peak + MS_TOLERANCE:
        reasons += (Reason("ordering_violation",
                           "[%s] exec_ms_mean=%s exceeds exec_ms_max=%s"
                           % (EXECWALL_TAG, mean, peak)),)
    return reasons


def _cohort(tag: str, fields: Dict[str, Any]) -> OptI:
    """[ATLAS:PLAN] counts planning cycles; [ATLAS:PERF] counts ledger cycles (else plan calls)."""
    if tag == PLAN_TAG:
        return _integer(fields, "cycles")
    ledger = _integer(fields, "ledger_cycles")
    return ledger if ledger is not None else _integer(fields, "plan_calls")


def parse_deadline_records(lines: Tuple[str, ...]) -> Tuple[DeadlineRecord, ...]:
    return tuple(
        DeadlineRecord(tag=tag, cohort=_cohort(tag, f), final=_integer(f, "final") == 1,
                       fields=tuple(sorted(f.items())),
                       **{k: _integer(f, k) for k in DEADLINE_INTS})
        for tag, f in _tagged(lines, PLAN_TAG, PERF_TAG))


def parse_parallel_records(lines: Tuple[str, ...]) -> Tuple[ParallelRecord, ...]:
    return tuple(ParallelRecord(**{k: _integer(f, k) for k in PARALLEL_INTS})
                 for _, f in _tagged(lines, PARALLEL_TAG))


def derive_coverage(wall_records: Tuple[WallRecord, ...], expected: OptI) -> Coverage:
    """Records are cumulative, so the LAST one in file order carries the observed window count. A
    heartbeat is never relabelled a final aggregate: `final` is true only if a record says so."""
    if not wall_records:
        return Coverage(None, expected, None, False)
    observed = wall_records[-1].windows
    fraction = observed / float(expected) if (observed is not None and expected) else None
    return Coverage(observed, expected, fraction, any(r.final for r in wall_records))


def _authoritative(wall_records: Tuple[WallRecord, ...]) -> Optional[WallRecord]:
    """Judged on the final record if one exists, else the last heartbeat."""
    finals = tuple(record for record in wall_records if record.final)
    if finals:
        return finals[-1]
    return wall_records[-1] if wall_records else None


def _coverage_reasons(source: str, walls: Tuple[WallRecord, ...], coverage: Coverage,
                      expected: OptI) -> Tuple[Reason, ...]:
    if not walls:
        return (Reason("no_wall_record", "no [ATLAS:WALL] record found in %s" % source),)
    reasons = ()
    seen = [r.windows for r in walls if r.windows is not None]
    for previous, current in zip(seen, seen[1:]):
        if current < previous:
            reasons += (Reason("nonmonotonic_windows",
                               "[ATLAS:WALL] windows fell from %d to %d; records are cumulative"
                               % (previous, current)),)
            break
    finals = [r for r in walls if r.final]
    for other in finals[1:]:
        clash = [f for f in FINAL_IDENTITY_FIELDS if getattr(finals[0], f) != getattr(other, f)]
        if clash:
            reasons += (Reason("conflicting_final_records",
                               "two [ATLAS:WALL] records are tagged final=1 but disagree on %s"
                               % ", ".join(clash)),)
            break
    record = _authoritative(walls)
    if coverage.final and expected is not None and record.windows != expected:
        reasons += (Reason("final_coverage_mismatch",
                           "[ATLAS:WALL] final=1 record has windows=%s but --expect-windows %d "
                           "was given" % (record.windows, expected)),)
    if not coverage.final:
        reasons += (Reason("heartbeat_only",
                           "the last [ATLAS:WALL] record is not tagged final=1"),)
    return reasons


def validate_budget(wall_record: Optional[WallRecord]) -> Tuple[Reason, ...]:
    """combined ~= scheduler + planner, headroom ~= budget - combined, util ~= combined / budget,
    mean <= max, nothing negative. The executor is NEVER a term in any of these identities."""
    wall = wall_record
    if wall is None:
        return ()
    reasons = ()
    combined, sched, plan = wall.window_ms_mean, wall.sched_ms_mean, wall.plan_ms_mean
    if None not in (combined, sched, plan):
        if not close_enough(combined, sched + plan, MS_PRECISION):
            reasons += (Reason("budget_conservation_mismatch",
                               "[ATLAS:WALL] window_ms_mean=%s but sched_ms_mean+plan_ms_mean=%s"
                               % (combined, sched + plan)),)
    if wall.budget_ms and combined is not None and wall.headroom_ms_mean is not None:
        headroom = wall.budget_ms - combined
        if not close_enough(wall.headroom_ms_mean, headroom, MS_PRECISION):
            reasons += (Reason("headroom_mismatch",
                               "[ATLAS:WALL] headroom_ms_mean=%s but budget_ms-window_ms_mean=%s"
                               % (wall.headroom_ms_mean, headroom)),)
    for key, printed, measured in (("util_mean", wall.util_mean, combined),
                                   ("util_max", wall.util_max, wall.window_ms_max)):
        if not wall.budget_ms or printed is None or measured is None:
            continue
        if not close_enough(printed, measured / wall.budget_ms, UTIL_PRECISION):
            reasons += (Reason("util_mismatch",
                               "[ATLAS:WALL] %s=%s but the window/budget ratio is %s"
                               % (key, printed, measured / wall.budget_ms)),)
    if combined is not None and wall.window_ms_max is not None:
        if combined > wall.window_ms_max + MS_TOLERANCE:
            reasons += (Reason("ordering_violation",
                               "[ATLAS:WALL] window_ms_mean=%s exceeds window_ms_max=%s"
                               % (combined, wall.window_ms_max)),)
    for field in NON_NEGATIVE_FIELDS:
        value = getattr(wall, field)
        if value is not None and value < 0:
            reasons += (Reason("ordering_violation",
                               "[ATLAS:WALL] %s=%s is negative" % (field, value)),)
    return reasons


def _deadline_status(reasons: Tuple[Reason, ...], busy: OptI, late: OptI,
                     wall: Optional[WallRecord], coverage: Coverage) -> str:
    """PASS demands a PROVEN final record: a heartbeat can never prove the WHOLE run met its
    budget. busy/late reach here ONLY from the cohort-matched record (derive_deadline), so a stale
    heartbeat's zero cannot satisfy `busy == 0` -- it arrives as None, exactly like no evidence."""
    if any(reason.slug in DEADLINE_FAILING_SLUGS for reason in reasons):
        return "FAIL"
    clean = (busy == 0 and late == 0 and wall is not None
             and wall.window_ms_max is not None and bool(wall.budget_ms))
    return "PASS" if (clean and coverage.final) else "UNPROVEN"


def _counter_reasons(records: Tuple[DeadlineRecord, ...]) -> Tuple[Reason, ...]:
    """A cumulative counter that ever went nonzero stays nonzero, so a violation recorded in ANY
    cohort -- [ATLAS:PLAN] or its independent [ATLAS:PERF] copy -- is a violation of the run. The
    error/timeout sweep reads the newest record of each tag: those counters are cumulative too."""
    reasons = ()
    for slug, field, sentence in (
            ("deadline_violation", "busy_after_deadline", "the planner overran its budget"),
            ("late_windows", "late_windows", "the shared window was already spent")):
        seen = [r for r in records if getattr(r, field) is not None]
        worst = max(seen, key=lambda r: getattr(r, field)) if seen else None
        if worst is not None and getattr(worst, field) > 0:
            reasons += (Reason(slug, "[%s] %s=%d at cohort %s; %s"
                               % (worst.tag, field, getattr(worst, field), _fmt(worst.cohort),
                                  sentence)),)
    newest = (next((r for r in reversed(records) if r.tag == tag), None)
              for tag in (PLAN_TAG, PERF_TAG))
    for record in (r for r in newest if r is not None):
        for key, value in record.fields:
            if ("error" in key or "timeout" in key) and isinstance(value, (int, float)) and value:
                reasons += (Reason("deadline_error_field",
                                   "[%s] %s=%s is nonzero" % (record.tag, key, value)),)
    return reasons


def _cohort_reasons(plan: Optional[DeadlineRecord], plans: Tuple[DeadlineRecord, ...],
                    records: Tuple[DeadlineRecord, ...], cohort: OptI) -> Tuple[Reason, ...]:
    """Two cohort failures. (a) The authoritative [ATLAS:WALL] cohort has no [ATLAS:PLAN] record at
    all: the deadline is then UNPROVEN, exactly as it is when no PLAN record exists -- stale
    evidence must not be treated more generously than no evidence. (b) [ATLAS:PLAN] and
    [ATLAS:PERF] disagree WITHIN one cohort; across cohorts they may differ without disagreeing."""
    reasons = ()
    if plan is None and plans:
        reasons += (Reason("deadline_cohort_unproven",
                           "the last [ATLAS:PLAN] record covers cycles=%s but the authoritative "
                           "[ATLAS:WALL] record covers windows=%s; no deadline record proves this "
                           "cohort" % (_fmt(plans[-1].cohort), _fmt(cohort))),)
    if plan is None or plan.cohort is None:
        return reasons
    peer = next((r for r in reversed(records)
                 if r.tag == PERF_TAG and r.cohort == plan.cohort
                 and r.busy_after_deadline is not None), None)
    if peer is not None and peer.busy_after_deadline != plan.busy_after_deadline:
        reasons += (Reason("deadline_disagreement",
                           "[ATLAS:PLAN] busy_after_deadline=%s but [ATLAS:PERF] reports %s for "
                           "the same cohort (%d)" % (_fmt(plan.busy_after_deadline),
                                                     peer.busy_after_deadline, plan.cohort)),)
    return reasons


def derive_deadline(deadline_records: Tuple[DeadlineRecord, ...],
                    wall_record: Optional[WallRecord], coverage: Coverage) -> Deadline:
    """busy_after_deadline/late_windows are reported ONLY from the [ATLAS:PLAN] record whose cohort
    matches the authoritative [ATLAS:WALL] window count -- a cycles=288 record cannot certify a
    windows=300 run. No arithmetic is ever done with [ATLAS:PERF] percentiles: they saturate."""
    wall = wall_record
    cohort = wall.windows if wall is not None else None
    plans = tuple(r for r in deadline_records if r.tag == PLAN_TAG)
    plan = next((r for r in reversed(plans) if r.cohort is not None and r.cohort == cohort), None)
    busy = plan.busy_after_deadline if plan else None
    late = plan.late_windows if plan else None
    reasons = _counter_reasons(deadline_records) + _cohort_reasons(plan, plans, deadline_records,
                                                                   cohort)
    if (wall is not None and wall.window_ms_max is not None and wall.budget_ms
            and wall.window_ms_max > wall.budget_ms + MS_TOLERANCE):
        reasons += (Reason("deadline_violation", "[ATLAS:WALL] window_ms_max=%s exceeds budget_ms=%s"
                           % (wall.window_ms_max, wall.budget_ms)),)
    status = _deadline_status(reasons, busy, late, wall, coverage)
    return Deadline(status, busy, late, plan.latency_ms_max if plan else None, reasons)


def _parallel_contradictions(declared: OptI, rec: ParallelRecord) -> Tuple[Reason, ...]:
    regions, peak = rec.parallel_regions_started, rec.peak_active_workers
    submitted, completed, configured = rec.jobs_submitted, rec.jobs_completed, rec.configured_workers
    checks = (
        (declared == 1 and regions is not None and regions > 0,
         "[ATLAS:WALL] threads=1 but [ATLAS:PARALLEL] parallel_regions_started=%s" % regions),
        (peak is not None and configured is not None and peak > configured,
         "[ATLAS:PARALLEL] peak_active_workers=%s exceeds configured_workers=%s"
         % (peak, configured)),
        (completed is not None and submitted is not None and completed > submitted,
         "[ATLAS:PARALLEL] jobs_completed=%s exceeds jobs_submitted=%s" % (completed, submitted)),
        (regions == 0 and ((submitted or 0) > 0 or (peak or 0) > 1),
         "[ATLAS:PARALLEL] parallel_regions_started=0 but work or active workers were reported"),
        (declared is not None and configured is not None and declared != configured,
         "[ATLAS:WALL] threads=%s disagrees with [ATLAS:PARALLEL] configured_workers=%s"
         % (declared, configured)))
    return tuple(Reason("parallel_counters_contradict", m) for failed, m in checks if failed)


def derive_parallel_verdict(wall_record: Optional[WallRecord],
                            parallel_records: Tuple[ParallelRecord, ...]) -> ParallelVerdict:
    """Inputs are ONLY [ATLAS:WALL] threads= and [ATLAS:PARALLEL] counters: host vCPUs and process
    threads cannot reach here. peak_active_workers > 1 is REQUIRED -- a pool is not engagement.
    EVERY record is checked for contradictions: a later clean record does not retract an earlier
    impossible one, and reading only the last would let the contradiction be shadowed away."""
    declared = wall_record.threads if wall_record else None
    if not parallel_records:
        # One declared worker cannot enter a parallel region, so regions=0 is a fact, not a guess.
        return ParallelVerdict(declared, None, 0 if declared == 1 else None, None, None,
                               "NO" if declared == 1 else UNKNOWN, ())
    reasons = tuple(reason for rec in parallel_records
                    for reason in _parallel_contradictions(declared, rec))
    rec = parallel_records[-1]
    engaged = ((rec.parallel_regions_started or 0) > 0 and (rec.jobs_completed or 0) > 0
               and (rec.peak_active_workers or 0) > 1)
    verdict = "INVALID" if reasons else ("YES" if engaged else UNKNOWN)
    return ParallelVerdict(declared, rec.peak_active_workers, rec.parallel_regions_started,
                           rec.jobs_submitted, rec.jobs_completed, verdict, reasons)


def _result(reasons: Tuple[Reason, ...], coverage: Coverage, expected: OptI) -> str:
    """First match wins: a hard violation outranks coverage, coverage outranks silence."""
    if any(reason.slug in HARD_SLUGS for reason in reasons):
        return "INVALID"
    if coverage.final and (expected is None or coverage.observed_windows == expected):
        return "COMPLETE"
    return "PARTIAL" if expected is not None else UNKNOWN


def _unique(reasons: Tuple[Reason, ...]) -> Tuple[Reason, ...]:
    """Order-preserving. Repeated heartbeats can raise the same fault; one statement of it is one."""
    unique = ()
    for reason in reasons:
        if reason not in unique:
            unique += (reason,)
    return unique


def build_report(path: str, lines: Tuple[str, ...], expected: OptI) -> Report:
    source = os.path.abspath(path)
    walls = parse_wall_records(lines)
    coverage = derive_coverage(walls, expected)
    wall = _authoritative(walls)
    # THE EXECUTOR IS READ FROM ITS OWN RECORD, BY ITS OWN AUTHORITATIVE RULE. It is not read from
    # `wall` and it CANNOT be: WallRecord has no exec_* member to reach for. Two records, two
    # owners, two clocks -- and a log that carries the planning window but not the executor tick
    # reports the executor as UNKNOWN rather than borrowing a zero from the record next to it.
    exec_wall = _authoritative_exec(parse_exec_wall_records(lines))
    deadline = derive_deadline(parse_deadline_records(lines), wall, coverage)
    parallel = derive_parallel_verdict(wall, parse_parallel_records(lines))
    reasons = _unique(find_record_defects(lines) + _coverage_reasons(source, walls, coverage,
                                                                     expected)
                      + validate_budget(wall) + validate_exec_wall(exec_wall) + deadline.reasons
                      + parallel.reasons)
    get = (lambda field: getattr(wall, field)) if wall else (lambda field: None)
    get_exec = (lambda field: getattr(exec_wall, field)) if exec_wall else (lambda field: None)
    budget = get("budget_ms")
    share = lambda mean: None if (mean is None or not budget) else mean / budget
    return Report(
        source=source, coverage=coverage, budget_ms=budget,
        scheduler=Component(get("sched_ms_mean"), get("sched_ms_max"),
                            share(get("sched_ms_mean"))),
        planner=Component(get("plan_ms_mean"), get("plan_ms_max"), share(get("plan_ms_mean"))),
        combined=CombinedWindow(get("window_ms_mean"), get("window_ms_max"),
                                get("headroom_ms_mean"), get("util_mean"), get("util_max")),
        executor=ExecutorTick(EXECUTION_CLOCK, get_exec("exec_ms_mean"), get_exec("exec_ms_max"),
                              get_exec("exec_ticks")),
        parallel=parallel, deadline=deadline, result=_result(reasons, coverage, expected),
        reasons=reasons)


def _fmt(value: Any, spec: Optional[str] = None) -> str:
    """An unknown scalar renders as the literal UNKNOWN -- never 0, never `-`, never blank."""
    if value is None:
        return UNKNOWN
    return str(value) if spec is None else format(value, spec)


def _component_line(label: str, component: Component) -> str:
    return "%s: mean_ms=%s max_ms=%s budget_share_mean=%s" % (
        label, _fmt(component.mean_ms, MS_FORMAT), _fmt(component.max_ms, MS_FORMAT),
        _fmt(component.budget_share_mean, SHARE_FORMAT))


def render_text(report: Report) -> str:
    """RESULT= is the last line, always; reason lines precede it."""
    cov, dead, par, ex = report.coverage, report.deadline, report.parallel, report.executor
    lines = [
        "ATLAS RUNTIME BUDGET REPORT",
        "source=%s" % report.source,
        "coverage: observed_windows=%s expected_windows=%s fraction=%s final=%s" % (
            _fmt(cov.observed_windows), _fmt(cov.expected_windows),
            _fmt(cov.fraction, FRACTION_FORMAT), "YES" if cov.final else "NO"),
        "planning: budget_ms=%s deadline=%s busy_after_deadline=%s late_windows=%s" % (
            _fmt(report.budget_ms, MS_FORMAT), dead.status,
            _fmt(dead.busy_after_deadline), _fmt(dead.late_windows)),
        _component_line("scheduler", report.scheduler),
        _component_line("planner", report.planner),
        "combined: mean_ms=%s max_ms=%s headroom_mean_ms=%s" % (
            _fmt(report.combined.mean_ms, MS_FORMAT), _fmt(report.combined.max_ms, MS_FORMAT),
            _fmt(report.combined.headroom_mean_ms, MS_FORMAT)),
        "executor: clock=%s mean_ms=%s max_ms=%s ticks=%s" % (
            ex.clock, _fmt(ex.mean_ms, EXEC_MEAN_FORMAT), _fmt(ex.max_ms, EXEC_MAX_FORMAT),
            _fmt(ex.ticks)),
        "cpu_parallel: atlas_workers_declared=%s peak_active=%s regions=%s verdict=%s" % (
            _fmt(par.atlas_workers_declared), _fmt(par.peak_active), _fmt(par.regions),
            par.verdict)]
    reasons = ["reason: %s: %s" % (r.slug, r.message) for r in report.reasons]
    return "\n".join(lines + reasons + ["RESULT=%s" % report.result])


def render_json(report: Report) -> str:
    """Values are numbers, booleans, null, or enum strings -- never a string holding a formatted
    number. executor_tick can never gain a *budget*/*share*/*util* key: ExecutorTick has none.
    allow_nan=False: NaN and Infinity are not JSON (RFC 8259), and a document a strict consumer
    cannot parse is a report nobody can read -- better to raise here than to emit one."""
    drop = lambda record: {k: v for k, v in record._asdict().items() if k != "reasons"}
    payload = {
        "schema_version": SCHEMA_VERSION,
        "source": report.source,
        "coverage": report.coverage._asdict(),
        "planning_budget": {"budget_ms": report.budget_ms},
        "scheduler": report.scheduler._asdict(),
        "planner": report.planner._asdict(),
        "combined_window": report.combined._asdict(),
        "executor_tick": report.executor._asdict(),
        "cpu_parallel": drop(report.parallel),
        "deadline": drop(report.deadline),
        "result": report.result,
        "reasons": ["%s: %s" % (r.slug, r.message) for r in report.reasons]}
    return json.dumps(payload, indent=2, sort_keys=False, allow_nan=False)


def _positive_int(raw: str) -> int:
    try:
        value = int(raw)
    except ValueError:
        raise argparse.ArgumentTypeError("expected a positive integer, got %r" % raw)
    if value <= 0:
        raise argparse.ArgumentTypeError("expected a positive integer, got %r" % raw)
    return value


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="runtime_budget_report",
        description="Read-only runtime budget report over one Atlas run log.")
    parser.add_argument("--log", required=True, help="path to a run log (captured stderr)")
    parser.add_argument("--expect-windows", type=_positive_int, default=None,
                        help="planning windows the caller expects; never inferred when omitted")
    parser.add_argument("--require-final", action="store_true",
                        help="exit nonzero unless a proven final record covers the run")
    parser.add_argument("--format", choices=("text", "json"), default="text")
    return parser


def main(argv) -> int:
    """Exit 1 on INVALID, 0 on COMPLETE, 0 on PARTIAL/UNKNOWN unless --require-final makes it 2."""
    args = _build_parser().parse_args(argv)
    try:
        lines = read_log(args.log)
    except UsageError as error:
        sys.stderr.write("runtime_budget_report: %s\n" % error)
        return 2
    report = build_report(args.log, lines, args.expect_windows)
    text = render_json(report) if args.format == "json" else render_text(report)
    sys.stdout.write(text + "\n")
    if report.result == "INVALID":
        return 1
    if report.result == "COMPLETE":
        return 0
    return 2 if args.require_final else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
