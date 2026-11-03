#!/usr/bin/env python3
"""THE COMMON TICK LEDGER -- one analyzer, IDENTICAL semantics for atlas and dp_fork.

WHY THIS EXISTS. Every loss number we have came from atlas's own in-process telemetry
([ATLAS:M0]). dp_fork emits nothing comparable, so every atlas-vs-dp_fork comparison was
TASKS-ONLY. That is why it took an owner review to notice that atlas's problem on fulfill is
ACTIVE WAIT (44.5% vs 18.2%) and NOT path length (FW/task 365 vs 354). A ledger that only one
arm can produce is not a measurement, it is a self-report.

This reads ONLY the run JSON that BOTH planners already write. It touches no dp_fork code and
requires no instrumentation in either arm.

THE FIVE CLASSES -- exclusive and exhaustive, per ROBOT-TICK. They MUST sum to robots x ticks
or this script refuses to print:

    fw_go            a forward move is executing      <- the ONLY class that finishes tasks
    rotation         a rotation is executing
    delay            the simulator held it            (exogenous, nobody's fault)
    active_wait      it HAS a task and is not moving  <- THE HEADLINE NUMBER
    idle_unassigned  it has NO task and is not moving

============================ HOW THE JSON ACTUALLY ENCODES THIS ============================
Every claim below is from the WRITER, with file:line. None of it is inferred from a sample.

1. actualPaths is RLE and THE RUN LENGTHS ARE IN TICKS, NOT ACTIONS.
   src/Simulator.cpp:441-478 record_actual_movements() is called ONCE PER AGENT PER TICK and
   merges consecutive ticks carrying the same action into one (action, count) run. So "F 15"
   is fifteen TICKS of forward, which at agentMaxCounter=3 is five completed forward MOVES.
   The counter is the AGENT's and CARRIES ACROSS the 100-tick chunk boundary.

   For CLASSIFICATION this subtlety does not bite: an 'F' tick is a fw_go tick whether or not
   it is the tick that completes the move. It bites only for "forward MOVES", which we report
   separately (moves = the counter replay, reused from path_accounting.py).

2. THE BRACKET HEADER IS A TRAP. src/Simulator.cpp:645-655 writes
   chunked_actual_snapshot_states[i][0] -- index [0] -- inside the per-chunk loop. It is the
   agent's START state, repeated verbatim in EVERY chunk. It is NOT its state at that tick.
   We ignore it entirely and get starts from js["start"].

3. A DELAYED TICK IS RECORDED AS 'W', NOT AS THE HELD ACTION.
   src/Simulator.cpp:407-415: if (delayed) { ... actions[i] = Action::W; } and only THEN, at
   :443, record_actual_movements(pre_states[k], actions[k], k). So an F/R/C tick can never be
   a delayed tick. THIS IS WHAT MAKES THE FIVE CLASSES EXCLUSIVE BY CONSTRUCTION rather than
   by a precedence rule we invented. We assert it (a delayed F/R/C tick is a contradiction and
   aborts the run).

4. delayIntervals ARE ON THE SAME TICK BASE AS actualPaths, and are HALF-OPEN [lo, hi).
   This is the one that could silently ruin everything, so here is the proof rather than an
   assurance. DelayGenerator::nextTick() (src/DelayGenerator.cpp:123-147) stamps
   {current_tick, current_tick + duration} and THEN does current_tick++. Simulator::move()
   calls simulate_delay() exactly once per recorded tick -- once at :345 and once per overtime
   iteration at :357, and each overtime iteration also emits exactly one
   record_actual_movements at :352. So nextTick() calls and recorded ticks advance 1:1 and
   generator-tick index == actualPaths index. Decrement-then-sample (:125-131 before :138-144)
   makes an agent inDelay for exactly ticks [lo, lo+duration).

5. THE ONE PLACE THE TICK BASES CAN DIVERGE -- AND WE REFUSE RATHER THAN GUESS.
   Simulator::process_new_plan() (src/Simulator.cpp:306-310) calls move_all_wait(1) with NO
   record_actual_movements. Those ticks advance the GLOBAL clock (Simulator::timestep) but
   never enter actualPaths. Meanwhile events and actualSchedule are stamped with that GLOBAL
   clock (src/CompetitionSystem.cpp:210,243 pass simulator.get_curr_timestep()).
   => If any such tick occurred, the global base and the actualPaths base are offset by an
   amount the JSON never records, and no honest mapping exists. We detect this as
   ticks_recorded != makespan and REFUSE TO PRINT rather than misalign task ownership.

6. HAS-A-TASK IS DERIVABLE. IT IS NOT A PROXY.
   js["actualSchedule"] (src/CompetitionSystem.cpp:415-440) is, per agent, "t:tid,t:tid,..."
   appended by TaskManager::set_task_assignment (src/TaskManager.cpp:129-136) whenever the
   assignment CHANGES; tid == -1 means unassigned. That is a piecewise-constant ownership
   timeline -- the real thing, not a stand-in.

   ONE CORRECTION IS REQUIRED, and skipping it would inflate active_wait. actual_schedule is
   appended ONLY in set_task_assignment, which runs once per PLANNING WINDOW. But
   check_finished_tasks (src/TaskManager.cpp:154-176) clears current_assignment the moment the
   agent lands on the final waypoint. So between completion and the next window, actualSchedule
   still names the finished task. Those ticks are idle_unassigned, not active_wait.
   js["events"] gives the exact completion tick: TaskManager.cpp:177 pushes
   (timestep, agent, task_id, idx_next_loc) AFTER the increment at :157, so a task of W
   waypoints is COMPLETE on the event whose seq == W. We cut ownership there.

   NOTE on js["tasks"] (src/TaskManager.cpp:251-273): locs is FLATTENED row,col,row,col --
   so W = len(locs)//2, NOT len(locs).

7. events/actualSchedule are on the GLOBAL clock; a move() records its tick and THEN does
   timestep++ (:422), and update_tasks runs after move() (CompetitionSystem.cpp:243). So an
   event stamped t means recorded tick t-1 was the last tick the agent worked that task; an
   assignment stamped t is effective from recorded tick t. Given check 5 passes, global tick t
   == actualPaths index t.
"""
import hashlib
import importlib.util
import json
import os
import re
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))


def _load_path_accounting():
    """Reuse the VERIFIED RLE decoder rather than reinvent it.

    path_accounting.py runs a `for arg in sys.argv[1:]` loop at module scope, so we blank argv
    across the import to keep that loop a no-op. We take its CHUNK/runs (the RLE decode whose
    receipt is 400 agents x 3000 ticks replayed with zero wall crossings).
    """
    saved = sys.argv
    sys.argv = [saved[0]]
    try:
        spec = importlib.util.spec_from_file_location(
            "path_accounting", os.path.join(_HERE, "path_accounting.py"))
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        return mod
    finally:
        sys.argv = saved


PA = _load_path_accounting()

FW_GO = "fw_go"
ROTATION = "rotation"
DELAY = "delay"
ACTIVE_WAIT = "active_wait"
IDLE_UNASSIGNED = "idle_unassigned"
CLASSES = [FW_GO, ROTATION, DELAY, ACTIVE_WAIT, IDLE_UNASSIGNED]


class Refuse(Exception):
    """The ledger does not close, or the tick bases cannot be aligned. A number from a broken
    replay is not a weak number -- it is not a number."""


def sha256(path):
    """The hash `run_instance.sh` writes into [PROV], recomputed from the file on disk."""
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


# The [PROV] fields without which a row cannot name what produced it. `json_sha` proves the output
# file is the one that binary wrote; `bin_sha`/`bin_sha_after` prove the binary did not change
# under the run.
_PROV_REQUIRED = ("key", "agents", "horizon", "json_sha", "bin_sha", "bin_sha_after",
                  "src_commit", "arm")
_PROV_INT = ("agents", "horizon")


def parse_prov(line):
    """'[PROV] key=... agents=... json_sha=...' -> dict. REFUSES rather than filling a blank.

    TWO FILES PASSED ON A COMMAND LINE ARE NOT A RUN. This repository has already reported a
    regression that was really a comparison between orz-example_1800 and a baseline measured on
    orz-boot_3600, because a sweep resolved its instance with `grep -i | head -1`. The numbers were
    not wrong; they were about different problems. A shared filename stem is not evidence of
    anything, so nothing here is inferred from one.
    """
    line = line.strip()
    if line.startswith("[PROV]"):
        line = line[len("[PROV]"):].strip()
    out = {}
    for tok in line.split(" "):
        if "=" not in tok:
            continue
        k, v = tok.split("=", 1)
        if k not in out:                     # `arm=controller=atlas,...` keeps its whole value
            out[k] = v
    missing = [k for k in _PROV_REQUIRED if k not in out]
    if missing:
        raise Refuse(
            f"[PROV] is missing {missing}. A row that cannot name the instance it ran, the json it "
            f"wrote, or the binary that wrote it is not evidence. `atlas/tools/run_instance.sh` "
            f"emits every one of these; a log without them was produced some other way.")
    if out["bin_sha"] != out["bin_sha_after"]:
        raise Refuse(
            f"THE BINARY CHANGED UNDER THE RUN: bin_sha={out['bin_sha']} but "
            f"bin_sha_after={out['bin_sha_after']}. Two sessions share this repository and its "
            f"remote and there is no lock. A row produced partly by one binary and partly by "
            f"another is not a weak row; it is not a row.")
    for k in _PROV_INT:
        out[k] = int(out[k])
    return out


def check_same_run(prov, json_path):
    """The log and the run JSON must be TWO HALVES OF ONE RUN, and must prove it.

    The stem is not the proof. The hash is: `run_instance.sh` deletes any json at the output path
    before it starts ("a previous run's json at this path is a loaded gun"), then hashes what the
    binary wrote. If the file on disk hashes to something else, it is not that file.
    """
    actual = sha256(json_path)
    if actual != prov["json_sha"]:
        raise Refuse(
            f"THIS IS NOT THE RUN'S JSON. [PROV] json_sha={prov['json_sha']} but "
            f"{os.path.basename(json_path)} hashes to {actual}. A matching filename is not a "
            f"matching run.")
    j = json.load(open(json_path))
    if prov["agents"] != j["teamSize"] or prov["horizon"] != j["makespan"]:
        raise Refuse(
            f"the log and the json disagree about the episode: [PROV] agents={prov['agents']} "
            f"horizon={prov['horizon']}, json teamSize={j['teamSize']} makespan={j['makespan']}. "
            f"`robot_count * makespan` is built from exactly these, so nothing derived from both "
            f"files means anything.")
    return j


# The ten M0 classes, in the order atlas/core/loss_class.h declares them. Named here because the
# reconciliation must notice a class that goes MISSING from the line, and a parser that iterates
# whatever it happens to find cannot.
M0_CLASSES = ("productive", "no_errand", "no_route", "starved", "contended",
              "stopped_order", "stopped_cert", "delayed", "turning", "at_errand")

# M0's classes, projected onto the five the run JSON can actually rebuild. THE JSON CANNOT SEPARATE
# starved FROM contended: those are told apart by the PLANNER's own verdict (`PlanDisposition`),
# which the JSON never records. They reconcile as a SUM or not at all -- and calling that "an
# independent verifier for every M0 class" would be a claim the data cannot support.
M0_NON_DELAY_WAIT = ("no_errand", "no_route", "starved", "contended",
                     "stopped_order", "stopped_cert", "at_errand")
M0_ACTIVE_WAIT = ("no_route", "starved", "contended", "stopped_order", "stopped_cert", "at_errand")

# THE FINAL M0 LINE IS IDENTIFIED BY ITS `summary=` FIELD, NOT BY ITS TAG -- AND THE TAG IS WHY.
#
# For one commit the final line carried a distinct tag, `[ATLAS:M0:FINAL]`. It reads as an
# improvement and it was a trap: `atlas/tools/sweep.sh` greps the EXACT literal `\[ATLAS:M0\]` and
# takes `tail -1`, and that literal CANNOT match `[ATLAS:M0:FINAL]`. So the closing line existed,
# closed, and was invisible to the only reader that produced evidence -- sweep.sh went on returning
# the window-288 heartbeat, and every committed M0 share stayed a share of 95.67% of its episode.
# The bridge emits ONE tag now (atlas/telemetry/m0_line.h) and says which summary it is in a FIELD,
# where a parser reads it and a grep cannot lose it.
#
# The legacy tag is still ACCEPTED, because logs committed under it are still on disk and a reader
# that cannot read the evidence it already has is not a stricter reader, it is a broken one.
_M0_TAG = "[ATLAS:M0]"
_LEGACY_FINAL_TAG = "[ATLAS:M0:FINAL]"
_SUMMARY_FINAL = re.compile(r"\bsummary=final\b")


def _is_final_m0(line):
    """A line is THE final M0 iff it is an M0 line that SAYS it is final (either spelling)."""
    if line.startswith(_LEGACY_FINAL_TAG):
        return True
    return line.startswith(_M0_TAG) and _SUMMARY_FINAL.search(line) is not None


def parse_m0_final(text):
    """Find THE final M0 summary in a log. Never `tail -1`.

    The block is emitted on a heartbeat cadence AND once at process exit. For the whole campaign the
    two were indistinguishable, so the end of a run was located by position -- and the window-288
    heartbeat was filed as an episode total on all six maps. The line now names itself, and this
    reads the name. Zero final lines is a refusal, and so is two: a duplicated block read by a
    `tail -1` looks exactly like a correct one.
    """
    lines = [ln for ln in text.splitlines() if _is_final_m0(ln)]
    if len(lines) != 1:
        raise Refuse(
            f"the log carries {len(lines)} final M0 lines ('{_M0_TAG} ... summary=final', or the "
            f"legacy '{_LEGACY_FINAL_TAG}') and needs exactly 1. A run that printed none never "
            f"reached its end-of-run summary (crash, timeout, or a binary predating the summary); "
            f"a run that printed two cannot say which is the episode.")
    line = lines[0]

    scalars = {}
    for key in ("ticks", "expected", "unobserved_final", "residue", "closes", "exclusive"):
        m = re.search(r"\b" + key + r"=(-?\d+)\b", line)
        if not m:
            raise Refuse(f"the final M0 line has no '{key}=' field: {line[:120]}")
        scalars[key] = int(m.group(1))

    counts = {}
    for name, value in re.findall(r"\b(\w+)_n=(-?\d+)\b", line):
        if name not in M0_CLASSES:
            raise Refuse(f"the final M0 line carries an unknown class '{name}'.")
        if name in counts:
            raise Refuse(
                f"the final M0 line carries '{name}_n' TWICE. A duplicated class is not a "
                f"redundant one -- whichever a parser keeps, the other was a different number.")
        counts[name] = int(value)
    missing = [c for c in M0_CLASSES if c not in counts]
    if missing:
        raise Refuse(
            f"the final M0 line is missing integer counts for {missing}. A count cannot be "
            f"recovered from the rounded %.4f share printed beside it, and a reconciliation built "
            f"on a reconstructed integer is the divide-two-averages error RULES.md section 13 "
            f"forbids.")
    if sum(counts.values()) != scalars["ticks"]:
        raise Refuse(
            f"M0'S OWN COUNTS DO NOT CLOSE: sum(<class>_n)={sum(counts.values())} against "
            f"ticks={scalars['ticks']}. If the printed counts do not close, the printed shares "
            f"describe nothing, whatever exclusive() says about the struct they came from.")

    scalars["counts"] = counts
    return scalars


def reconcile(log_path, json_path):
    """M0 COARSE PROJECTION RECONCILIATION. One run, two instruments, integers, zero tolerance.

    M0 is Atlas's in-process self-report; the tick ledger replays what the SIMULATOR recorded. They
    have never been read from the same run -- `m0cut_v2/` committed logs and no JSONs,
    `common_ledger/` a JSON and no logs -- so no number either of them has produced has ever been
    checked against the other. That is what this closes.

    GATES (zero tolerance, integer counts):
        total, fw_go, rotation, delay, non_delay_wait
    DIAGNOSTIC (never a gate):
        idle_unassigned, active_wait -- M0's disposition is a PLANNING-WINDOW verdict read on every
        tick of that window; the ledger cuts ownership at the task's COMPLETION TICK. A robot that
        finishes mid-window is idle to one and assigned to the other, and a gate designed to fail
        proves nothing about either.
    """
    text = open(log_path).read()

    prov_lines = [ln for ln in text.splitlines() if ln.startswith("[PROV]")]
    if len(prov_lines) != 1:
        raise Refuse(f"the log carries {len(prov_lines)} [PROV] lines and needs exactly 1.")
    prov = parse_prov(prov_lines[0])

    if "controller=atlas" not in prov["arm"]:
        raise Refuse(
            f"this arm is '{prov['arm'].split(',')[0]}', not controller=atlas. M0 is ATLAS'S OWN "
            f"self-report; the incumbent emits none, so there is nothing here to reconcile -- and "
            f"plan section 8 forbids classifying `dp_fork` with Atlas-only loss labels in any "
            f"case.")

    # THE FINAL SUMMARY MUST HAVE BEEN READ BY ITS OWNER. `BaseSystem::simulate` has NO join after
    # its main loop: it launches a planner thread on its last iteration and RETURNS with that thread
    # running, and src/driver.cpp:237 then calls log_process_summary(), where Atlas emits this
    # summary. A row read out from under a live data race is not weak evidence; it is not evidence,
    # and "the counters are probably main-thread-only" is not a memory model.
    #
    # THE OLD RECEIPT WAS `quiesced=1`, AND IT WAS FALSE. The bridge spun until `in_flight() == 0`
    # and called that a barrier -- but in_flight()==0 is satisfied identically by "the planner has
    # LEFT" and by "the planner has NOT YET ARRIVED", and the framework's never-joined last launch is
    # always the second. TSan on the real lifelong binary: 33/33/31 races per run (maze/room/maze_ra)
    # underneath `quiesced=1 waited_us=19304 in_flight=0`, with main's access the "Previous" one in
    # 97 of 97 reports. Accepting that token would be accepting the very rows it was invented to
    # refuse, so it is NOT accepted, in either spelling.
    #
    # WHAT IS CHECKABLE, AND IS NOW REQUIRED: the exit hook printed ONLY records whose every counter
    # MAIN wrote (`scope=main_owned`), and it printed NO planner-owned record (`planner_records=0`).
    # That is an OWNERSHIP claim, not a timing claim -- it is true by construction of the emitting
    # code and it is the only claim the binary is in a position to make. planner_in_flight /
    # planner_arrivals are printed beside it as OBSERVATIONS and are deliberately not asserted on: a
    # planner still in flight at exit is the FRAMEWORK's behaviour, not a defect in this row.
    q = re.search(r"\[ATLAS:QUIESCE\] owner=main summary=final scope=main_owned "
                  r"planner_records=(\d+) planner_in_flight=(-?\d+) planner_arrivals=(-?\d+)", text)
    if not q:
        legacy = re.search(r"\[ATLAS:QUIESCE\][^\n]*quiesced=(\d+)", text)
        if legacy:
            raise Refuse(
                "the log carries the LEGACY [ATLAS:QUIESCE] receipt (`quiesced=%s`), which claims a "
                "barrier that cannot exist: the exit hook spun on in_flight()==0, an integer that "
                "means 'the planner has left' and 'the planner has not yet arrived' in equal "
                "measure, and the framework's un-joined last launch is always the second. TSan "
                "measured 33/33/31 data races per run behind that token. Re-run on a binary whose "
                "exit hook prints only MAIN-owned records (scope=main_owned planner_records=0)."
                % legacy.group(1))
        raise Refuse(
            "the log carries a final summary but NO [ATLAS:QUIESCE] receipt. It cannot say that the "
            "records in it were read by the thread that wrote them, and it cannot be shown that "
            "they were. Either the binary predates the receipt or the exit hook did not run.")
    if q.group(1) != "0":
        raise Refuse(
            f"THE EXIT HOOK PRINTED {q.group(1)} PLANNER-OWNED RECORD(S) (planner_records="
            f"{q.group(1)}). MAIN cannot read the planner's counters at exit: the framework never "
            f"joins the last planner thread, so those numbers were read through a live data race. "
            f"The planner's final record requires a real join, and this log is not one.")

    j = check_same_run(prov, json_path)          # REFUSES if these two files are not one run
    m0 = parse_m0_final(text)

    # M0 IS DEFERRED. It classifies tick t from the protected observation at t+1 (RULES.md section
    # 7), so it never judges the final tick and reports those robot-ticks as `unobserved_final`. The
    # two instruments are compared ON THE SAME TICKS: the JSON ledger is restricted to the same
    # prefix. Quietly adding n to M0 instead would be inventing the very observation the deferral
    # exists to stop inventing.
    fleet_episode = j["teamSize"] * j["makespan"]
    if m0["ticks"] + m0["unobserved_final"] != fleet_episode:
        raise Refuse(
            f"M0's ledger does not cover the episode: ticks={m0['ticks']} + "
            f"unobserved_final={m0['unobserved_final']} != {j['teamSize']} x {j['makespan']} = "
            f"{fleet_episode}. Its numbers describe neither the run nor a stated prefix of it.")
    if m0["unobserved_final"] not in (0, j["teamSize"]):
        raise Refuse(
            f"unobserved_final={m0['unobserved_final']} is neither 0 nor the fleet "
            f"({j['teamSize']}). A deferred ledger misses EXACTLY the last tick, for every robot.")

    row = ledger(json_path, drop_final_tick=m0["unobserved_final"] > 0)

    c, n = row["counts"], m0["counts"]
    m0_sum = lambda names: sum(n[k] for k in names)

    gates = [
        {"gate": "total", "ledger": row["robot_ticks"], "m0": m0["ticks"]},
        {"gate": "fw_go", "ledger": c[FW_GO], "m0": n["productive"]},
        {"gate": "rotation", "ledger": c[ROTATION], "m0": n["turning"]},
        {"gate": "delay", "ledger": c[DELAY], "m0": n["delayed"]},
        {"gate": "non_delay_wait",
         "ledger": c[ACTIVE_WAIT] + c[IDLE_UNASSIGNED], "m0": m0_sum(M0_NON_DELAY_WAIT)},
    ]
    for g in gates:
        g["delta"] = g["m0"] - g["ledger"]

    diagnostics = [
        {"name": "idle_unassigned", "ledger": c[IDLE_UNASSIGNED], "m0": n["no_errand"]},
        {"name": "active_wait", "ledger": c[ACTIVE_WAIT], "m0": m0_sum(M0_ACTIVE_WAIT)},
    ]
    for d in diagnostics:
        d["delta"] = d["m0"] - d["ledger"]

    # WHERE THE GAP COMES FROM, ACCOUNTED IN INTEGERS AND CLOSED AT ZERO TOLERANCE.
    #
    #     M0_x - JSON_x  =  committed_STOP_x                (a stopped robot booked as moving)
    #                    +  delay_start_committed_x          (a forced W booked as moving)
    #                    -  delay_end_executed_x             (a real motion booked as delayed)
    #                    +  queue_unknown_x                  (go/queue_empty: not in the JSON)
    #
    # Every term but the last is recoverable from the run JSON. If `queue_unknown` is zero on every
    # action, the gap is EXPLAINED and there is nowhere else for it to have come from. If it is not,
    # what remains is the queue boundary, and it is named rather than absorbed.
    audit = intent_audit(json_path)
    pred = audit["predicted_delta"]
    observed = {g["gate"]: g["delta"] for g in gates}
    explain = {}
    for x in ("fw_go", "rotation", "delay"):
        explain[x] = {
            "observed": observed[x],
            "committed_stop": (audit["stopped_committed"]["F"] if x == "fw_go" else
                               audit["stopped_committed"]["R"] + audit["stopped_committed"]["C"]
                               if x == "rotation" else 0),
            "delay_start": (audit["delay_start_committed"]["F"] if x == "fw_go" else
                            audit["delay_start_committed"]["R"] + audit["delay_start_committed"]["C"]
                            if x == "rotation" else 0),
            "delay_end": (-audit["delay_end_executed"]["F"] if x == "fw_go" else
                          -(audit["delay_end_executed"]["R"] + audit["delay_end_executed"]["C"])
                          if x == "rotation" else 0),
            "final_tick_boundary": -audit["delay_on_final_tick"] if x == "delay" else 0,
            "predicted": pred[x],
            "queue_unknown": observed[x] - pred[x],
        }
    explain["closed"] = all(explain[x]["queue_unknown"] == 0 for x in ("fw_go", "rotation", "delay"))
    explain["resolver_demotions"] = sum(audit["demoted"].values())

    return {
        "key": prov["key"], "agents": j["teamSize"], "makespan": j["makespan"],
        "tasks": row["tasks"], "gates": gates, "diagnostics": diagnostics,
        "m0_counts": n, "ok": all(g["delta"] == 0 for g in gates),
        "explain": explain, "audit": audit,
        # NOT "quiesced". The row is accepted because its every number was written and read by the
        # SAME thread (main), which is a statement about ownership, not about a barrier -- there is
        # no barrier, and the one that used to be claimed here was measured to be false. The two
        # observations are carried through so a caller can SEE the framework's un-joined planner
        # thread (planner_in_flight is routinely 1 at exit, and that is the framework's business).
        "owner_read": True,
        "planner_records_at_exit": int(q.group(1)),
        "planner_in_flight_at_exit": int(q.group(2)),
        "planner_arrivals": int(q.group(3)),
    }


def intent_audit(path):
    """L0b-3a. OBSERVATION ONLY -- what the executor ASKED for, against what EXECUTED.

    M0's root defect is one, not three: it classifies what the executor INTENDED at the moment it
    was called and books it as EXECUTED. The simulator keeps BOTH records, and they are different
    objects:

        plannerPaths   src/Simulator.cpp:417 -- written after the delay override (:407-415) and
                       after the GO/STOP mapping (:392-406), but BEFORE the protected resolver runs
                       (:426). THE ACTION THE EXECUTOR REQUESTED.
        actualPaths    src/Simulator.cpp:443 -- written after `model->step()`, which writes its
                       verdict back into the caller's vector (src/ActionModel.cpp:773
                       `actions[i] = decided_actions[i]`). THE ACTION THAT EXECUTED.

    So a W in actualPaths has TWO possible authors, and they have DIFFERENT OWNERS:

        the EXECUTOR stopped it   ->  plannerPaths is W as well; the motion never reached the
                                      resolver. This is the executor's account.
        the RESOLVER demoted it   ->  plannerPaths still carries the F/R/C that was requested. This
                                      is geometry's account, and the executor did nothing wrong.

    THE FIRST ATTRIBUTION COULD NOT SEE THE DIFFERENCE. 50 robot-ticks on maze and 1665 on room were
    counted as "a W tick, not delayed, with a live counter" -- which reads ONLY actualPaths -- and
    charged in full to the executor. A demotion of a COMMITTED robot has exactly that shape. The
    charge was unconfirmed, and `stopped_committed_naive` reproduces the old measure here so the
    over-charge is a number rather than an argument.

    THE DELAY BOUNDARY TERM. M0 reads `delay.inDelay` inside next_command; the simulator calls
    simulate_delay() AFTERWARDS (src/Simulator.cpp:345). M0 therefore sees the PREVIOUS tick's delay
    state, so its delayed set is the true one shifted one tick later. A shift preserves the count
    except where it runs off the end of the episode, which gives a pre-registered identity:

        M0_delay - JSON_delay  ==  -(robots in delay on the FINAL tick)

    This reports both terms. It does not fix anything.
    """
    j = json.load(open(path))
    if "plannerPaths" not in j:
        raise Refuse(
            "'plannerPaths' absent. Without the REQUESTED action there is no way to tell an "
            "executor STOP from a resolver DEMOTION, and separating them is the whole point.")

    n = j["teamSize"]
    d = int(j.get("agentMaxCounter", 3))
    actual = [per_tick_actions(s) for s in j["actualPaths"]]
    planned = [per_tick_actions(s) for s in j["plannerPaths"]]
    DI = j["delayIntervals"] or [[] for _ in range(n)]

    zero = lambda: {"F": 0, "R": 0, "C": 0}
    demoted, stopped, dstart, dend = zero(), zero(), zero(), zero()
    naive = 0
    disagreements = 0
    delay_json = 0
    delay_final = 0
    T = len(actual[0])

    for i in range(n):
        a, p = actual[i], planned[i]
        if len(p) != len(a):
            raise Refuse(
                f"agent {i}: plannerPaths has {len(p)} ticks and actualPaths {len(a)}. The two "
                f"records are written once per agent per tick from the same loop; a length "
                f"difference means one of them is not what this file says it is.")
        stalled = delayed_ticks(DI[i])
        # CLAMPED TO THE EPISODE. A delayInterval may run past the last recorded tick, and counting
        # those would make this disagree with the ledger's own `delay` class for no reason -- which
        # is exactly the kind of quiet denominator difference this whole node exists to remove.
        delay_json += sum(1 for t in stalled if t < T)
        if (T - 1) in stalled:
            delay_final += 1

        prog = 0
        committed = None          # the action whose counter is running, or None
        for t in range(len(a)):
            ca, cp = a[t], p[t]
            # M0's delay flag is the PREVIOUS tick's: it reads delay.inDelay inside next_command,
            # and the simulator calls simulate_delay() afterwards (src/Simulator.cpp:345).
            d_now = t in stalled
            d_m0 = (t - 1) in stalled          # t == 0 -> nothing was delayed before the run

            if ca != cp:
                disagreements += 1

            if ca == "W" and cp in "FRC":
                # THE RESOLVER REFUSED A MOTION THE EXECUTOR ASKED FOR. Not the executor's.
                demoted[cp] += 1
            elif ca == "W" and cp == "W" and not d_now and not d_m0 and committed is not None:
                # THE EXECUTOR STOPPED A ROBOT MID-ACTION, and M0 knew it was not delayed. Its
                # counter does not advance (RULES.md section 5), so it made no progress -- and M0
                # books it as productive or turning.
                #
                # `not d_m0` is the correction. Across a delay's TRAILING edge the robot looks
                # exactly like this -- a live counter, a W, and D(t) false -- but M0 still carries
                # the stale delayed flag and books the tick as kDelayed, not as a motion. The first
                # audit had no such term and charged those ticks to the executor.
                stopped[committed] += 1

            if d_now and not d_m0 and committed is not None:
                # THE DELAY STARTED THIS TICK. The simulator forces W (src/Simulator.cpp:407-415);
                # M0 has not seen the delay yet and the robot is committed, so it books a motion.
                # The ledger books delay. THIS TERM WAS NEVER MEASURED.
                dstart[committed] += 1

            if not d_now and d_m0 and ca in "FRC":
                # THE DELAY ENDED. The robot really executed a motion, and M0 -- still holding the
                # previous tick's flag -- books it as kDelayed. M0 is LOW on this action by one.
                dend[ca] += 1

            # The old measure, reproduced verbatim so its over-charge is a number and not an
            # argument: it reads only actualPaths, so it can see neither of the two edges above.
            if ca == "W" and not d_now and committed is not None:
                naive += 1

            if ca in "FRC" and not d_now:
                committed = ca
                prog += 1
                if prog == d:
                    prog = 0
                    committed = None    # the action completed; nothing is committed any more

    turn = lambda m: m["R"] + m["C"]
    predicted = {
        "fw_go": stopped["F"] + dstart["F"] - dend["F"],
        "rotation": turn(stopped) + turn(dstart) - turn(dend),
        # The identity that already closed on maze and room: the shift preserves the delay COUNT
        # except for the robots still in delay when the episode ends, whose delayed tick M0 would
        # only have filed on a tick that never happened.
        "delay": -delay_final,
    }

    return {
        "map": os.path.basename(path).replace(".json", ""),
        "agents": n, "ticks": T,
        "demoted": demoted,
        "stopped_committed": stopped,
        "stopped_committed_naive": naive,
        "delay_start_committed": dstart,
        "delay_end_executed": dend,
        "predicted_delta": predicted,
        "planner_actual_disagreements": disagreements,
        "delay_json": delay_json,
        "delay_on_final_tick": delay_final,
    }


def report_intent(a):
    dem = sum(a["demoted"].values())
    stop = sum(a["stopped_committed"].values())
    print(f"{a['map']}: {a['agents']} robots x {a['ticks']} ticks")
    print(f"  plannerPaths != actualPaths on            {a['planner_actual_disagreements']:>8} "
          f"robot-ticks")
    print(f"  RESOLVER DEMOTIONS (requested F/R/C -> W) {dem:>8}   "
          f"F={a['demoted']['F']} R={a['demoted']['R']} C={a['demoted']['C']}")
    print(f"  EXECUTOR STOPS of a committed robot       {stop:>8}   "
          f"F={a['stopped_committed']['F']} R={a['stopped_committed']['R']} "
          f"C={a['stopped_committed']['C']}")
    print(f"  the OLD measure (actualPaths only)        {a['stopped_committed_naive']:>8}   "
          f"over-charging the executor by "
          f"{a['stopped_committed_naive'] - stop} robot-ticks")
    print(f"  delay: json={a['delay_json']}  robots in delay on the FINAL tick="
          f"{a['delay_on_final_tick']}")
    print(f"    => pre-registered identity: M0_delay - JSON_delay == "
          f"-{a['delay_on_final_tick']}")


def report_reconcile(r):
    print(f"{r['key']}: {r['agents']} robots x {r['makespan']} ticks = "
          f"{r['agents'] * r['makespan']} robot-ticks; tasks={r['tasks']}")
    print(f"  {'GATE (zero tolerance, integer counts)':<38} {'ledger':>10} {'M0':>10} "
          f"{'delta':>10}")
    for g in r["gates"]:
        mark = "OK" if g["delta"] == 0 else "MISMATCH"
        print(f"  {g['gate']:<38} {g['ledger']:>10} {g['m0']:>10} {g['delta']:>+10}  {mark}")
    print(f"  {'DIAGNOSTIC (never a gate)':<38} {'ledger':>10} {'M0':>10} {'delta':>10}")
    for d in r["diagnostics"]:
        print(f"  {d['name']:<38} {d['ledger']:>10} {d['m0']:>10} {d['delta']:>+10}")
    e = r["explain"]
    print(f"  {'WHERE THE GAP COMES FROM (integers)':<38} {'observed':>10} {'stop':>7} "
          f"{'d.start':>8} {'d.end':>7} {'final':>7} {'UNKNOWN':>9}")
    for x in ("fw_go", "rotation", "delay"):
        g = e[x]
        print(f"  {x:<38} {g['observed']:>+10} {g['committed_stop']:>+7} {g['delay_start']:>+8} "
              f"{g['delay_end']:>+7} {g['final_tick_boundary']:>+7} {g['queue_unknown']:>+9}")
    print(f"  resolver demotions: {e['resolver_demotions']} "
          f"(a W the RESOLVER caused, not the executor)")
    if e["closed"]:
        print("  => THE GAP IS FULLY EXPLAINED. queue_unknown is zero on every action: M0's error "
              "is entirely 'intent at call time', and there is no fourth mechanism.")
    else:
        print("  => queue_unknown is NONZERO. What remains is the queue boundary "
              "(go / queue_empty), which the run JSON cannot see. It is NAMED, not absorbed.")
    if not r["ok"]:
        print("  => THE TWO INSTRUMENTS DISAGREE. Both conclusions are suspended until the "
              "mismatch is explained.")


def per_tick_actions(rle):
    """RLE -> one action char per TICK. Uses path_accounting.runs (see docstring note 1)."""
    out = []
    for a, n in PA.runs(rle):
        out.extend(a * n)
    return out


def delayed_ticks(intervals):
    s = set()
    for lo, hi in intervals:
        s.update(range(lo, hi))  # HALF-OPEN [lo, hi) -- writer note 4
    return s


def parse_schedule(s, T=None):
    """'t:tid,t:tid,...' -> sorted [(t, tid)]. Writer note 6.

    THE FIRST TICK IS GARBAGE, AND IT IS THE FRAMEWORK'S, NOT OURS.
    TaskManager::set_task_assignment (src/TaskManager.cpp:135) pushes
    (curr_timestep, assignment) whenever the assignment changes -- but on the FIRST call
    curr_timestep has not been set, and every agent's schedule therefore begins with the same
    uninitialised value. Measured: all 5,000 agent schedules across both planners begin with tick
    741880117, in runs whose makespan is 3000.

    Left alone, `out.sort()` banishes that first entry to the END of the timeline, so the INITIAL
    ASSIGNMENT covers no tick of the run at all -- and every agent looks UNASSIGNED from tick 0
    until its second schedule entry.

    THAT IS NOT A HARMLESS OFF-BY-ONE. It inflates idle_unassigned, and it inflates it MORE for the
    planner that reassigns LESS often: atlas averages 3.4 schedule entries per agent against the
    incumbent's 6.0, so its phantom-unassigned prefix is longer. Uncorrected, this ledger reported
    atlas idle at 25.3% against the incumbent's 5.7% -- and I nearly went hunting for a scheduler
    that leaves a quarter of the fleet without work. It does not. The number was mine.

    The initial assignment is in force from the start of the run, so an out-of-range tick is 0.

    AND NORMALISING IS NOT ENOUGH -- THE ORDER MUST SURVIVE IT. Once the garbage stamp becomes 0 it
    can COLLIDE with a real tick-0 assignment: TaskManager writes the first assignment during
    initial planning (uninitialised stamp) and the first in-loop window IS tick 0, so
    "741880117:7,0:3" is the framework saying "task 7, then reassigned to task 3 at tick 0".
    A plain `out.sort()` sorts (tick, task_id) TUPLES, so once both ticks are 0 the winner is
    decided BY TASK ID: it returns [(0,3),(0,7)], the SUPERSEDED entry lands last, and it owns the
    rest of the run. Swap the two ids and the answer silently flips.

    Supersession is WRITE ORDER. Nothing else in this string carries chronological meaning. So the
    key is the tick alone and `list.sort` -- which is stable -- keeps the framework's write order
    for the entries that tie. (`scripts/kpi_extra.py:127-149` documents the same sentinel,
    implements the same normalisation, and still carries this same hole.)
    """
    out = []
    for tok in s.split(","):
        tok = tok.strip()
        if not tok:
            continue
        t, tid = tok.split(":")
        t = int(t)
        if t < 0 or (T is not None and t > T):
            t = 0          # the framework's uninitialised first stamp: ownership starts at tick 0
        out.append((t, int(tid)))
    out.sort(key=lambda e: e[0])   # STABLE: ties keep the write order, never the task id
    return out


def completion_ticks(j):
    """(agent, task_id) -> tick at which the task became COMPLETE.

    A task with W waypoints completes on the event whose seq == W. seq is idx_next_loc AFTER
    the increment (TaskManager.cpp:157,177), and js["tasks"] locs is FLATTENED r,c so
    W = len(locs)//2 (TaskManager.cpp:251-273). Writer note 6.
    """
    nwp = {t[0]: len(t[2]) // 2 for t in j["tasks"]}
    done = {}
    for ts, agent, tid, seq in j["events"]:
        w = nwp.get(tid)
        if w is not None and seq >= w:
            done[(agent, tid)] = ts
    return done


def replay_positions(rle, start, d, stalled):
    """Agent position at the START of each recorded tick.

    The counter rule is path_accounting.py:56-65 verbatim (the counter is the AGENT's and
    CARRIES across runs and chunks; a delayed tick does not advance it), minus the wall check
    -- we need coordinates here, not legality. Used only to PROVE the tick bases align.
    """
    r, c, o = start
    pos = {}
    t = 0
    prog = 0
    for a, n in PA.runs(rle):
        for _ in range(n):
            pos[t] = (r, c)
            if a in "FRC" and t not in stalled:
                prog += 1
                if prog == d:
                    prog = 0
                    if a == "F":
                        r += PA.DR[o]
                        c += PA.DC[o]
                    elif a == "R":
                        o = (o + 1) % 4
                    elif a == "C":
                        o = (o + 3) % 4
            t += 1
    pos[t] = (r, c)
    return pos


def check_alignment(j, DI, d):
    """THE RECEIPT FOR WRITER NOTE 7 -- events and actualPaths are on the SAME tick base.

    Every reading in this file rests on that claim, so it is verified rather than asserted.
    An event (t, agent, task, seq) fires when the agent LANDS on waypoint seq-1. If the bases
    align, the agent's position at the start of recorded tick t IS that waypoint.

    Measured: 100.0% on both random runs (1637 / 1179 events); pos[t-1] matches 0.1%, which
    rules out an off-by-one. (pos[t+1] also matches ~100% -- an agent needs >=1 tick to leave
    a cell, so it is not discriminating. pos[t] vs pos[t-1] is the test that bites.)
    """
    locs = {t[0]: t[2] for t in j["tasks"]}
    hit = tot = 0
    P = {}
    for ts, ag, tid, seq in j["events"]:
        L = locs.get(tid)
        k = seq - 1  # seq is idx_next_loc AFTER the increment: waypoint k was just reached
        if not L or 2 * k + 1 >= len(L):
            continue
        if ag not in P:
            st = j["start"][ag]
            P[ag] = replay_positions(j["actualPaths"][ag],
                                     (st[0], st[1], PA.ORI[st[2]]), d,
                                     delayed_ticks(DI[ag]))
        tot += 1
        if P[ag].get(ts) == (L[2 * k], L[2 * k + 1]):
            hit += 1
    return hit, tot


def owns_task(sched, done, agent, T):
    """Per-tick ownership: True iff the agent HOLDS a task on that tick.

    Piecewise-constant from actualSchedule, cut at the completion tick so the post-completion
    /pre-reassignment ticks land in idle_unassigned, not active_wait. Writer note 6."""
    held = [False] * T
    lag = 0  # ticks where actualSchedule still named a task that was already delivered
    for i, (t, tid) in enumerate(sched):
        if tid < 0:
            continue
        end = sched[i + 1][0] if i + 1 < len(sched) else T
        stop = min(end, T)
        cut = done.get((agent, tid))
        if cut is not None and cut < stop:
            lag += stop - max(cut, min(t, stop))
            stop = max(cut, min(t, stop))
        for r in range(max(t, 0), stop):
            held[r] = True
    return held, lag


def ledger(path, drop_final_tick=False):
    """`drop_final_tick` restricts the ledger to the ticks a DEFERRED M0 could observe.

    M0 classifies tick t from the protected observation at t+1 (RULES.md section 7), so it never
    judges the LAST tick of the episode -- it reports those robot-ticks as `unobserved_final`. To
    compare the two instruments they must cover the same ticks, and the honest way to do that is to
    take the same prefix from the JSON, not to quietly add n to M0.
    """
    try:
        j = json.load(open(path))
    except json.JSONDecodeError as e:
        raise Refuse(f"not valid JSON ({e})")
    if not isinstance(j, dict) or "teamSize" not in j or "makespan" not in j:
        raise Refuse("no teamSize/makespan -- this is not a run output json "
                     "(src/CompetitionSystem.cpp:346-355 writes both).")

    for key in ("actualPaths", "actualSchedule", "events", "tasks", "delayIntervals",
                "start", "numTaskFinished"):
        if key not in j:
            raise Refuse(
                f"'{key}' absent. actualSchedule needs screen<=1 "
                f"(src/CompetitionSystem.cpp:405); events/actualPaths/delayIntervals need "
                f"screen<=2 (:367,:374,:380). Without '{key}' this ledger cannot be built -- "
                f"re-run at a lower screen rather than substituting a proxy.")

    n_agents = j["teamSize"]
    makespan = j["makespan"]
    d = int(j.get("agentMaxCounter", 3))

    acts = [per_tick_actions(s) for s in j["actualPaths"]]
    lens = {len(a) for a in acts}
    if len(lens) != 1:
        raise Refuse(f"agents recorded different tick counts: {sorted(lens)[:6]}")
    T = lens.pop()

    # WRITER NOTE 5. The one way the tick bases can silently diverge.
    if T != makespan:
        raise Refuse(
            f"ticks_recorded={T} != makespan={makespan}. Simulator::process_new_plan "
            f"(src/Simulator.cpp:306-310) burns move_all_wait ticks that advance the GLOBAL "
            f"clock but are NEVER written to actualPaths, while events/actualSchedule are "
            f"stamped with that global clock. The JSON does not record WHERE those "
            f"{makespan - T} ticks fell, so task ownership cannot be aligned to the path. "
            f"REFUSING -- a misaligned active_wait is worse than no active_wait.")

    DI = j["delayIntervals"] or [[] for _ in range(n_agents)]
    done = completion_ticks(j)

    # Verify (do not assume) that events and actualPaths share a tick base -- all task
    # ownership, and therefore active_wait, depends on it.
    align_hit, align_tot = check_alignment(j, DI, d)
    if align_tot and align_hit / align_tot < 0.98:
        raise Refuse(
            f"tick bases DISAGREE: only {align_hit}/{align_tot} ({align_hit / align_tot:.1%}) "
            f"of waypoint events find the agent standing on that waypoint. Task ownership "
            f"cannot be trusted, so active_wait cannot be reported. REFUSING.")

    covered = T - 1 if drop_final_tick else T

    counts = {c: 0 for c in CLASSES}
    fw_ticks = 0
    fw_moves = 0
    sched_lag = 0
    contradictions = 0
    unknown = {}

    for i in range(n_agents):
        a = acts[i]
        stalled = delayed_ticks(DI[i])
        held, lag = owns_task(parse_schedule(j["actualSchedule"][i], T), done, i, T)
        sched_lag += lag
        prog = 0
        for t, ch in enumerate(a):
            if t >= covered:
                break
            if ch not in "FRCW":
                unknown[ch] = unknown.get(ch, 0) + 1
                continue
            dly = t in stalled
            if ch in "FRC":
                if dly:
                    # WRITER NOTE 3 says this is impossible. If it fires, my reading of the
                    # writer is wrong and every number below is void.
                    contradictions += 1
                # counter replay (path_accounting.py:56-65): the counter is the AGENT's and
                # carries; only a completed counter is a MOVE.
                prog += 1
                if prog == d:
                    prog = 0
                    if ch == "F":
                        fw_moves += 1
                if ch == "F":
                    counts[FW_GO] += 1
                    fw_ticks += 1
                else:
                    counts[ROTATION] += 1
            elif dly:
                counts[DELAY] += 1
            elif held[t]:
                counts[ACTIVE_WAIT] += 1
            else:
                counts[IDLE_UNASSIGNED] += 1

    if unknown:
        raise Refuse(f"unhandled action tokens in actualPaths: {unknown}")
    if contradictions:
        raise Refuse(
            f"{contradictions} ticks are inside a delayInterval yet recorded F/R/C. "
            f"src/Simulator.cpp:412-415 forces W on a delayed tick, so this is impossible "
            f"unless the tick bases are misaligned. REFUSING.")

    total = sum(counts.values())
    expect = n_agents * covered
    if total != expect:
        raise Refuse(f"LEDGER DOES NOT CLOSE: {total} != {n_agents} x {covered} = {expect}")

    return {
        "map": os.path.basename(path).replace(".json", ""),
        "agents": n_agents, "ticks": covered, "episode_ticks": T, "robot_ticks": total,
        "tasks": j["numTaskFinished"], "counts": counts,
        "fw_ticks": fw_ticks, "fw_moves": fw_moves,
        "sched_lag": sched_lag, "d": d,
        "align": (align_hit, align_tot),
    }


def report(rows):
    w = max([len(r["map"]) for r in rows] + [8])
    print(f"{'map':<{w}} {'agents':>6} {'ticks':>6} {'tasks':>6} "
          f"{'fw_go':>7} {'rot':>7} {'delay':>7} {'ACTIVE_WAIT':>12} {'idle':>7} "
          f"{'FWtick/task':>11}")
    for r in rows:
        c, tot, n = r["counts"], r["robot_ticks"], max(r["tasks"], 1)
        print(f"{r['map']:<{w}} {r['agents']:>6} {r['ticks']:>6} {r['tasks']:>6} "
              f"{c[FW_GO] / tot:>6.1%} {c[ROTATION] / tot:>6.1%} {c[DELAY] / tot:>6.1%} "
              f"{c[ACTIVE_WAIT] / tot:>11.1%} {c[IDLE_UNASSIGNED] / tot:>6.1%} "
              f"{r['fw_ticks'] / n:>11.1f}")
    print()
    for r in rows:
        c, tot = r["counts"], r["robot_ticks"]
        act = tot - c[DELAY]  # M0's actionable denominator (loss_class.h:151-153)
        print(f"{r['map']}: robot_ticks={tot} (= {r['agents']} x {r['ticks']}) CLOSES; "
              f"tasks={r['tasks']}; FW ticks={r['fw_ticks']} "
              f"(= {r['fw_moves']} forward MOVES at d={r['d']}); "
              f"FW-ticks/task={r['fw_ticks'] / max(r['tasks'], 1):.1f}; "
              f"FW-moves/task={r['fw_moves'] / max(r['tasks'], 1):.1f}")
        print(f"    active_wait  = {c[ACTIVE_WAIT] / tot:.1%} of all robot-ticks"
              f"  |  {c[ACTIVE_WAIT] / act:.1%} of ACTIONABLE (delay removed, = M0's base)")
        print(f"    M0-comparable actionable shares: "
              f"productive={c[FW_GO] / act:.1%} turning={c[ROTATION] / act:.1%} "
              f"no_errand={c[IDLE_UNASSIGNED] / act:.1%} "
              f"[active_wait = M0's no_route+starved+contended+stopped_*+at_errand]")
        ah, at = r["align"]
        if at:
            print(f"    tick-base receipt: {ah}/{at} ({ah / at:.1%}) waypoint events find the "
                  f"agent standing on that waypoint -- events and actualPaths ARE aligned")
        if r["sched_lag"]:
            print(f"    ({r['sched_lag']} robot-ticks reclassified active_wait -> "
                  f"idle_unassigned: task delivered, actualSchedule not yet refreshed)")


_USAGE = """usage:
  tick_ledger.py <run.json> [run.json ...]        the five common classes, per run
  tick_ledger.py --m0-log <run.log> <run.json>    reconcile M0 against them, on ONE run

The --m0-log form pairs Atlas's in-process self-report with the simulator's own record of what
executed. They have never been read from the same run: evidence/m0cut_v2/ committed logs and no
JSONs, evidence/common_ledger/ a JSON and no logs. Both files must prove they ARE one run (the
log's [PROV] json_sha, re-hashed from disk) before a single number is compared."""


def _cli(args):
    if args and args[0] == "--m0-log":
        if len(args) != 3:
            print(_USAGE, file=sys.stderr)
            return 2
        try:
            r = reconcile(args[1], args[2])
        except Refuse as e:
            print(f"REFUSED: {e}", file=sys.stderr)
            return 1
        report_reconcile(r)
        return 0 if r["ok"] else 1

    if not args:
        print(_USAGE, file=sys.stderr)
        return 2
    rows, bad = [], 0
    for p in args:
        try:
            rows.append(ledger(p))
        except Refuse as e:
            print(f"REFUSED {os.path.basename(p)}: {e}", file=sys.stderr)
            bad = 1
    if rows:
        report(rows)
    return bad


if __name__ == "__main__":
    sys.exit(_cli(sys.argv[1:]))
