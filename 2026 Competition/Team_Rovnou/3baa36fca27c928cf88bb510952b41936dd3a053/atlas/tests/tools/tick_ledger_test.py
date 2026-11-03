#!/usr/bin/env python3
"""L0a -- THE INITIAL ASSIGNMENT TIMELINE CONTRACT.

THE COMMON LEDGER IS THE ONE INSTRUMENT THAT READS BOTH CONTROLLERS, AND UNTIL NOW IT HAD NO TEST.
It is also the instrument that already produced one false finding and nearly produced a second:

  1. Uncorrected, `out.sort()` banished the framework's uninitialised first assignment stamp
     (measured: 741880117, in runs whose makespan is 3000) to the END of the timeline, so every
     agent looked UNASSIGNED from tick 0 until its second schedule entry. It reported atlas idle at
     25.3% against the incumbent's 5.7% -- a scheduler catastrophe that did not exist. And it did
     not hurt the arms equally: atlas averages 3.4 schedule entries per agent to the incumbent's
     6.0, so its phantom-unassigned prefix is longer. A bug in a SHARED instrument produced a
     difference that looked exactly like a real finding about ONE arm.

  2. The fix (an out-of-range stamp is tick 0) is NOT ENOUGH, and this file is what says so.
     `scripts/kpi_extra.py:127-149` documented the same sentinel, implemented the same fix, and
     carried the same remaining hole. The knowledge was lost and re-derived WITH the hole.

THE REMAINING HOLE. Once the garbage stamp collapses to 0 it can COLLIDE with a real tick-0
assignment -- TaskManager writes the first assignment during initial planning (uninitialised stamp)
and the first in-loop window is tick 0 (src/TaskManager.cpp:129-136). Sorting `(tick, task_id)`
tuples then decides which assignment is in force BY TASK ID. The superseded entry wins whenever it
happens to carry the larger id, and swapping the ids silently flips the answer.

Plan ATLAS_THROUGHPUT_REFOUNDATION_PLAN.md section 8, node L0a, exit, verbatim:
    "out-of-range first stamp is normalized to tick 0; valid later stamps remain ordered;
     regression fixture covers unequal reassignment counts"
The second clause is what this file makes executable. Ordering must come from the framework's WRITE
ORDER, which is the only thing that actually says which assignment supersedes which.

RUN: python3 -m unittest discover -s atlas/tests/tools -p '*_test.py'
     (also `make -C atlas test`)

stdlib unittest only. `atlas/Makefile` is a dependency-free build; a pip import here would make
`make -C atlas test` fail on a clean remote.
"""
import importlib.util
import json
import os
import sys
import tempfile
import unittest

_HERE = os.path.dirname(os.path.abspath(__file__))
_TOOLS = os.path.normpath(os.path.join(_HERE, "..", "..", "tools"))
_FIXTURES = os.path.join(_HERE, "fixtures")

GARBAGE_STAMP = 741880117
"""The framework's uninitialised first stamp, measured on all 5,000 agent schedules across both
planners in runs whose makespan is 3000 (evidence/common_ledger/)."""


def _load(name):
    """Import a tool by PATH. The tools are scripts, not a package, and `tick_ledger` itself
    loads `path_accounting` the same way (tick_ledger.py:98-114) precisely because of that."""
    saved = sys.argv
    sys.argv = [saved[0]]
    try:
        spec = importlib.util.spec_from_file_location(name, os.path.join(_TOOLS, name + ".py"))
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        return mod
    finally:
        sys.argv = saved


TL = _load("tick_ledger")


def fixture(name):
    return os.path.join(_FIXTURES, name + ".json")


class InitialAssignmentTimeline(unittest.TestCase):
    """L0a clause 1 and 2: normalize the out-of-range first stamp, and KEEP THE WRITE ORDER."""

    def test_out_of_range_first_stamp_is_normalized_to_tick_zero(self):
        """Clause 1. The initial assignment is in force from the start of the run."""
        self.assertEqual(TL.parse_schedule(f"{GARBAGE_STAMP}:5", T=3000), [(0, 5)])

    def test_negative_first_stamp_is_normalized_to_tick_zero(self):
        """`t < 0` is the same defect wearing a different sign."""
        self.assertEqual(TL.parse_schedule("-1:5", T=3000), [(0, 5)])

    def test_in_range_stamps_are_left_alone(self):
        """Normalization must touch ONLY the out-of-range stamp. `t == T` is in range."""
        self.assertEqual(
            TL.parse_schedule("0:1,7:2,3000:3", T=3000), [(0, 1), (7, 2), (3000, 3)])

    def test_valid_later_stamps_remain_ordered(self):
        """Clause 2 -- THE RED ONE.

        '741880117:7,0:3' is the framework writing task 7 first (uninitialised stamp) and then
        REASSIGNING to task 3 at tick 0. Task 3 supersedes task 7 and is the assignment in force.

        Sorting (tick, task_id) returns [(0, 3), (0, 7)] -- the SUPERSEDED entry lands last and
        therefore owns the rest of the run. Write order, not task id, decides supersession.
        """
        self.assertEqual(
            TL.parse_schedule(f"{GARBAGE_STAMP}:7,0:3", T=3000), [(0, 7), (0, 3)],
            "the superseded first assignment must stay FIRST: order comes from the write "
            "order, never from the task id")

    def test_ordering_does_not_depend_on_task_id(self):
        """The same collision with the ids swapped must give the same STRUCTURE, or the answer is
        being decided by a number that carries no chronological meaning."""
        self.assertEqual(TL.parse_schedule(f"{GARBAGE_STAMP}:3,0:7", T=3000), [(0, 3), (0, 7)])
        self.assertEqual(TL.parse_schedule(f"{GARBAGE_STAMP}:7,0:3", T=3000), [(0, 7), (0, 3)])


class UnequalReassignmentCounts(unittest.TestCase):
    """L0a clause 3, end to end through `ledger()`: the arm that reassigns LESS must not be
    charged phantom idle for it. Agent 0 has 2 schedule entries, agent 1 has 6."""

    def setUp(self):
        self.row = TL.ledger(fixture("order_and_unequal_reassignment"))

    def test_ledger_closes(self):
        self.assertEqual(self.row["robot_ticks"], 2 * 6)
        self.assertEqual(sum(self.row["counts"].values()), self.row["agents"] * self.row["ticks"])

    def test_superseded_task_does_not_own_the_run(self):
        """THE RED ONE, end to end.

        Agent 0's real assignment (task 3) never completes, so it holds a task for all 6 ticks.
        Read in task-id order the superseded task 7 owns the run instead, its completion event at
        tick 3 cuts ownership there, and 3 robot-ticks are booked as idle_unassigned that the robot
        spent holding a task. That is the 25.3%-idle failure in miniature.

        Agent 1 is unassigned for exactly one tick (its explicit -1 entry).
        """
        self.assertEqual(self.row["counts"][TL.IDLE_UNASSIGNED], 1,
                         "only agent 1's explicit -1 tick is idle; agent 0 holds a task throughout")
        self.assertEqual(self.row["counts"][TL.ACTIVE_WAIT], 11)

    def test_no_ownership_lag_is_reclaimed_from_a_task_never_held(self):
        """`sched_lag` counts ticks where actualSchedule still named a DELIVERED task. Agent 0 never
        held task 7, so nothing may be reclassified on its account."""
        self.assertEqual(self.row["sched_lag"], 0)


class CoverageCliffStaysARefusal(unittest.TestCase):
    """The ledger must REFUSE, not infer, when the two tick bases cannot be aligned."""

    def test_refuses_when_recorded_ticks_short_of_makespan(self):
        with self.assertRaises(TL.Refuse) as caught:
            TL.ledger(fixture("short_makespan"))
        self.assertIn("ticks_recorded=4", str(caught.exception))
        self.assertIn("makespan=5", str(caught.exception))


class SameRunProvenance(unittest.TestCase):
    """L0b-2a RED -- TWO FILES PASSED ON A COMMAND LINE ARE NOT A RUN.

    The reconciliation L0b performs reads a `[ATLAS:M0:FINAL]` line out of a LOG and the five
    classes out of a run JSON, and every number it prints is a lie the moment those two came from
    different runs. This repository has already produced that exact error: a sweep resolved an
    instance by `grep -i | head -1`, compared `orz-example_1800` against a baseline measured on
    `orz-boot_3600`, and reported the difference as a regression. The numbers were not wrong; they
    were about different problems.

    A shared filename stem is not evidence. Two things are:

      * `json_sha` -- the SHA-256 of the output JSON, written into `[PROV]` by the script that ran
        the binary, and re-hashed from the file on disk by the reader. A stem can be reused; a hash
        cannot be faked by a stale file sitting at the same path. `run_instance.sh` already deletes
        a previous run's JSON before it starts precisely because "a previous run's json at this
        path is a loaded gun" -- this is the receipt that the gun was in fact unloaded.

      * `bin_sha` taken BEFORE the run and again AFTER it, and required to be identical. Today it
        is taken only after (`run_instance.sh:128`, and the binary runs at :119). Two sessions share
        this repository and its remote, and there is no lock: a concurrent `make build` landing
        mid-run would hand the second half of the episode to somebody else's code, and the single
        after-the-fact hash would name that code as the one that produced the whole row.
    """

    PROV = ("key=maze path=example_problems/maze.domain/maze-example_40.json "
            "inst_sha=aaaa map_sha=bbbb task_sha=cccc agent_sha=dddd dims=32x32 agents=40 "
            "seed=0 horizon=3000 build=deadbee-20260714T000000Z json_sha=1111 "
            "bin_sha=2222 bin_sha_after=2222 src_commit=cafe src_dirty=0 tasks=254 "
            "timeouts=0 arm=controller=atlas,atlas_horizon=4")

    def test_parses_a_complete_prov_line(self):
        p = TL.parse_prov(self.PROV)
        self.assertEqual(p["key"], "maze")
        self.assertEqual(p["agents"], 40)
        self.assertEqual(p["horizon"], 3000)
        self.assertEqual(p["json_sha"], "1111")
        self.assertEqual(p["bin_sha"], "2222")

    def test_refuses_a_prov_line_with_no_json_sha(self):
        """Without it, the reader has no way to prove the JSON it opened is the one that ran."""
        with self.assertRaises(TL.Refuse):
            TL.parse_prov(self.PROV.replace("json_sha=1111 ", ""))

    def test_refuses_a_prov_line_that_never_hashed_the_binary_twice(self):
        with self.assertRaises(TL.Refuse):
            TL.parse_prov(self.PROV.replace("bin_sha_after=2222 ", ""))

    def test_refuses_when_the_binary_changed_under_the_run(self):
        """The whole reason for hashing twice. A row produced half by one binary and half by
        another is not a weak row; it is not a row."""
        with self.assertRaises(TL.Refuse) as caught:
            TL.parse_prov(self.PROV.replace("bin_sha_after=2222", "bin_sha_after=9999"))
        self.assertIn("bin_sha", str(caught.exception))

    def test_refuses_a_run_whose_json_does_not_hash_to_its_prov(self):
        """The stem matched. The hash did not. The stem was never the evidence."""
        prov = TL.parse_prov(self.PROV)
        with self.assertRaises(TL.Refuse):
            TL.check_same_run(prov, fixture("order_and_unequal_reassignment"))

    def test_accepts_the_run_it_actually_hashed(self):
        path = fixture("order_and_unequal_reassignment")
        prov = TL.parse_prov(self.PROV.replace("json_sha=1111", "json_sha=" + TL.sha256(path))
                                      .replace("agents=40", "agents=2")
                                      .replace("horizon=3000", "horizon=6"))
        TL.check_same_run(prov, path)   # must not raise

    def test_refuses_when_prov_and_json_disagree_about_the_fleet_or_the_episode(self):
        """agents/horizon are what `robot_count * makespan` is built from. If the log and the JSON
        do not even agree on those, no ledger built from both means anything."""
        path = fixture("order_and_unequal_reassignment")
        prov = TL.parse_prov(self.PROV.replace("json_sha=1111", "json_sha=" + TL.sha256(path))
                                      .replace("horizon=3000", "horizon=6"))
        with self.assertRaises(TL.Refuse):
            TL.check_same_run(prov, path)   # agents=40 vs teamSize=2


class Reconciliation(unittest.TestCase):
    """L0b-2b RED -- M0 COARSE PROJECTION RECONCILIATION.

    The run JSON can rebuild FIVE COARSE PROJECTIONS and no more: forward, rotation, exogenous
    delay, waiting-with-a-task, waiting-without-one. `starved`, `contended`, `no_route`,
    `stopped_order` and `stopped_cert` are separated by the PLANNER's own verdict, which the JSON
    never records; they reconcile only as a SUM. Any claim to have independently validated them
    from a run JSON is false, and this suite does not make one.

    WHAT IS A GATE, AT ZERO TOLERANCE, IN INTEGERS:
        total            M0 `ticks`  ==  ledger robot_ticks  ==  teamSize * makespan
        fw_go            ledger fw_go            ==  productive_n
        rotation         ledger rotation         ==  turning_n
        delay            ledger delay            ==  delayed_n
        non_delay_wait   ledger active_wait+idle ==  the other seven counts

    WHAT IS DIAGNOSTIC AND MUST NEVER BE A GATE:
        idle / active_wait separately. M0's `disposition` is decided ONCE PER PLANNING WINDOW and
        read on every tick of that window; the ledger cuts ownership at the task's COMPLETION TICK.
        A robot that finishes mid-window is idle to one instrument and still-assigned to the other.
        A gate designed to fail proves nothing about either of them.
    """

    # The fixture: 2 agents x 6 ticks. Every tick is a W. The ledger reads
    #   fw_go 0, rotation 0, delay 0, active_wait 11, idle_unassigned 1.
    JSON = "order_and_unequal_reassignment"
    AGENTS, HORIZON, TICKS = 2, 6, 12

    def prov_line(self, arm="controller=atlas,atlas_horizon=4"):
        return ("[PROV] key=fixture path=x inst_sha=a variant=x map_sha=b task_sha=c agent_sha=d "
                f"dims=1x1 agents={self.AGENTS} seed=0 horizon={self.HORIZON} build=deadbee-1 "
                f"json_sha={TL.sha256(fixture(self.JSON))} bin_sha=ff bin_sha_after=ff "
                f"src_commit=cafe src_dirty=0 tasks=1 timeouts=0 arm={arm}")

    def m0_line(self, counts, ticks=None, tag="[ATLAS:M0]", summary="final", drop=(),
                duplicate=None, owner="main"):
        """Render an M0 line the way atlas/telemetry/m0_line.h does.

        THE DEFAULT IS THE SHIPPED SHAPE, and that is deliberate. The default used to be the legacy
        `[ATLAS:M0:FINAL]` tag, so every test in this file exercised a line the binary no longer
        emits -- a suite that stays green while the tool it guards cannot read a single real log.
        The legacy spelling still has to be READ (committed evidence is on disk under it), and
        test_accepts_the_legacy_final_tag is what says so, explicitly, instead of by default.
        """
        ticks = self.TICKS if ticks is None else ticks
        owner_field = f" owner={owner}" if owner else ""
        head = (f"{tag}{owner_field} summary={summary} ticks={ticks} expected={ticks} "
                f"unobserved_final=0 residue=0 closes=1 exclusive=1")
        shares = "".join(f" {c}=0.0000" for c in TL.M0_CLASSES)
        ns = "".join(f" {c}_n={counts.get(c, 0)}" for c in TL.M0_CLASSES if c not in drop)
        if duplicate:
            ns += f" {duplicate}_n={counts.get(duplicate, 0)}"
        return head + shares + ns

    def write_log(self, body):
        fd, path = tempfile.mkstemp(suffix=".log")
        with os.fdopen(fd, "w") as f:
            f.write(body)
        self.addCleanup(os.unlink, path)
        return path

    # A reading in which the two instruments AGREE: 11 waiting-with-a-task ticks land in `starved`,
    # the 1 unassigned tick in `no_errand`, and nothing moved.
    AGREES = {"starved": 11, "no_errand": 1}

    # THE OWNERSHIP RECEIPT the real bridge now prints. planner_in_flight=1 is deliberate and it is
    # NOT an error: the framework's last planner thread is never joined, so a real exit hook usually
    # DOES see one in flight. The row is admissible anyway -- every number in it was written and read
    # by main -- and a fixture that quietly set it to 0 would be testing an interleaving that the
    # production binary does not have.
    QUIESCE = ("[ATLAS:QUIESCE] owner=main summary=final scope=main_owned planner_records=0 "
               "planner_in_flight=1 planner_arrivals=301 planner_departures=300")

    def log_for(self, counts, **kw):
        # Every synthetic FINAL block carries the ownership receipt, because a real one must: a
        # summary containing a number main did not write is refused by the reader.
        return self.write_log(self.prov_line(kw.pop("arm", "controller=atlas,atlas_horizon=4"))
                              + "\n" + self.QUIESCE + "\n" + self.m0_line(counts, **kw) + "\n")

    def test_a_consistent_pair_reconciles(self):
        r = TL.reconcile(self.log_for(self.AGREES), fixture(self.JSON))
        self.assertTrue(r["ok"], r)
        for g in r["gates"]:
            self.assertEqual(g["delta"], 0, g)

    def test_gates_are_integers_at_zero_tolerance_and_name_the_exact_delta(self):
        """THE ONE THAT MATTERS. M0 says 7 forward ticks; the replayed actions say none. There is no
        rounding here to hide behind: these are counts."""
        r = TL.reconcile(self.log_for({"productive": 7, "starved": 4, "no_errand": 1}),
                         fixture(self.JSON))
        self.assertFalse(r["ok"])
        g = {x["gate"]: x for x in r["gates"]}
        self.assertEqual(g["fw_go"]["ledger"], 0)
        self.assertEqual(g["fw_go"]["m0"], 7)
        self.assertEqual(g["fw_go"]["delta"], 7)
        self.assertEqual(g["total"]["delta"], 0, "the totals still close; only the split moved")
        self.assertEqual(g["non_delay_wait"]["delta"], -7,
                         "and the seven ticks M0 called forward are seven it did not call waiting")

    def test_idle_and_active_wait_are_diagnostic_never_gates(self):
        """M0 books the whole 12 as assigned; the ledger says one tick is idle. That is the
        window-vs-completion-tick resolution difference, it is EXPECTED, and it must not fail a
        run."""
        r = TL.reconcile(self.log_for({"starved": 12}), fixture(self.JSON))
        self.assertTrue(r["ok"], "a resolution difference in idle/active_wait is not a failure")
        d = {x["name"]: x for x in r["diagnostics"]}
        # The ledger says one tick is idle; M0 books all twelve as starved. So M0 is one HIGH on
        # active_wait and one LOW on idle -- and the two errors cancel inside `non_delay_wait`,
        # which is exactly why that is the gate and these two are not.
        self.assertEqual(d["idle_unassigned"]["ledger"], 1)
        self.assertEqual(d["idle_unassigned"]["m0"], 0)
        self.assertEqual(d["idle_unassigned"]["delta"], -1)
        self.assertEqual(d["active_wait"]["delta"], +1)
        self.assertNotIn("idle_unassigned", {x["gate"] for x in r["gates"]})

    def test_refuses_a_log_with_no_final_line(self):
        """A HEARTBEAT UNDER THE SHIPPED TAG IS NOT A FINAL LINE. This is the whole reason the final
        line is identified by `summary=`, and it is the trap the shipped tag reopens: the heartbeat
        and the final now carry the SAME `[ATLAS:M0]` token, exactly so that sweep.sh's
        `grep '\\[ATLAS:M0\\]' | tail -1` reaches the closing record. A reader that matched the tag
        alone would take the last heartbeat -- which is the 95.67% artefact wearing a fixed tag.
        """
        body = self.prov_line() + "\n" + self.m0_line(self.AGREES, summary="heartbeat") + "\n"
        with self.assertRaises(TL.Refuse):
            TL.reconcile(self.write_log(body), fixture(self.JSON))

    def test_accepts_the_legacy_final_tag(self):
        """Logs committed under `[ATLAS:M0:FINAL]` are still on disk, and a reader that cannot read
        the evidence it already has is not stricter, it is broken. No `owner=` field either: that
        binary did not print one."""
        r = TL.reconcile(self.log_for(self.AGREES, tag="[ATLAS:M0:FINAL]", owner=None),
                         fixture(self.JSON))
        self.assertTrue(r["ok"], r)
        for g in r["gates"]:
            self.assertEqual(g["delta"], 0, g)

    def test_refuses_a_log_with_two_final_lines(self):
        body = (self.prov_line() + "\n" + self.m0_line(self.AGREES) + "\n"
                + self.m0_line(self.AGREES) + "\n")
        with self.assertRaises(TL.Refuse):
            TL.reconcile(self.write_log(body), fixture(self.JSON))

    def test_refuses_a_final_line_with_a_missing_class(self):
        with self.assertRaises(TL.Refuse):
            TL.reconcile(self.log_for(self.AGREES, drop=("at_errand",)), fixture(self.JSON))

    def test_refuses_a_final_line_with_a_duplicated_class(self):
        with self.assertRaises(TL.Refuse):
            TL.reconcile(self.log_for(self.AGREES, duplicate="starved"), fixture(self.JSON))

    def test_refuses_a_final_line_whose_counts_do_not_sum_to_ticks(self):
        """If the printed counts do not close, the printed shares describe nothing -- whatever
        exclusive() says about the struct they came from."""
        with self.assertRaises(TL.Refuse):
            TL.reconcile(self.log_for({"starved": 10, "no_errand": 1}), fixture(self.JSON))

    def test_refuses_when_m0_ticks_is_not_the_fleet_episode(self):
        with self.assertRaises(TL.Refuse):
            TL.reconcile(self.log_for(self.AGREES, ticks=11), fixture(self.JSON))

    def test_refuses_an_arm_that_is_not_atlas(self):
        """M0 is Atlas's OWN self-report. The incumbent emits none, so a log that does not name the
        atlas controller has nothing to reconcile -- and section 8 of the plan forbids classifying
        `dp_fork` with Atlas-only labels in any case."""
        with self.assertRaises(TL.Refuse):
            TL.reconcile(self.log_for(self.AGREES, arm="controller=dp_fork"), fixture(self.JSON))


class IntentVersusExecuted(unittest.TestCase):
    """L0b-3a RED -- OBSERVATION ONLY. The root is ONE, and it is not three bugs.

    M0 classifies what the executor INTENDED at the moment it was called, and books it as EXECUTED.
    The simulator keeps both records, and they are different objects:

        plannerPaths   src/Simulator.cpp:417 -- after the delay override (:407-415) and after the
                       GO/STOP mapping (:392-406), but BEFORE the protected resolver (:426).
                       THE ACTION THE EXECUTOR REQUESTED.
        actualPaths    src/Simulator.cpp:443 -- after `model->step()`, which writes its verdict back
                       into the caller's vector (src/ActionModel.cpp:773).
                       THE ACTION THAT EXECUTED.

    A W in actualPaths therefore has two possible authors, with different owners:
        the EXECUTOR stopped it   -> plannerPaths is W too
        the RESOLVER demoted it   -> plannerPaths still carries the F/R/C that was asked for

    THE FIRST ATTRIBUTION WAS MADE WITHOUT THIS DISTINCTION. `50` robot-ticks on maze and `1665` on
    room were counted as "a W tick, not delayed, with a live counter" and charged in full to the
    executor. That measure cannot see a demotion at all, so the charge is UNCONFIRMED. This is what
    confirms or refutes it, and it changes no classification code.
    """

    JSON = "intent_vs_executed"

    def setUp(self):
        self.a = TL.intent_audit(fixture(self.JSON))

    def test_a_resolver_demotion_is_not_an_executor_stop(self):
        """Agent 1 at t3 and agent 2 at t2: the executor asked for a forward, and the PROTECTED
        RESOLVER refused it. Neither is the executor's doing, and one of them (agent 2) is exactly
        the shape the old measure books as an executor stop."""
        self.assertEqual(self.a["demoted"], {"F": 2, "R": 0, "C": 0})

    def test_an_executor_stop_requires_the_planner_record_to_agree(self):
        """Agent 0 at t2, and agent 2 at t3/t4/t5: plannerPaths is W as well, so the motion never
        reached the resolver. THESE are the executor's."""
        self.assertEqual(self.a["stopped_committed"], {"F": 4, "R": 0, "C": 0})

    def test_the_old_measure_is_reproduced_and_shown_to_over_charge(self):
        """The whole point, in one number. The old measure -- actualPaths W, not delayed, live
        counter -- counts agent 2's t2 demotion as an executor stop. It is 5 against a true 4."""
        self.assertEqual(self.a["stopped_committed_naive"], 5)
        self.assertEqual(
            self.a["stopped_committed_naive"] - sum(self.a["stopped_committed"].values()), 1,
            "and the difference is exactly the demotion of a COMMITTED robot -- the case the old "
            "measure cannot see, and the reason 50/1665 was never confirmed")

    def test_the_delay_boundary_term_is_measured_not_assumed(self):
        """M0 reads `delay.inDelay` inside next_command (framework_bridge_entry.cpp), and the
        simulator calls simulate_delay() AFTERWARDS (src/Simulator.cpp:345). So M0 sees the delay
        state of the PREVIOUS tick, and its delayed set is the true one shifted by +1 tick. A shift
        preserves the count except where it falls off the end of the episode, which gives the
        pre-registered identity:

            M0_delay - JSON_delay  ==  -(robots in delay on the FINAL tick)

        Here one robot (agent 1) is in delay at t5, the last tick."""
        self.assertEqual(self.a["delay_json"], 1)
        self.assertEqual(self.a["delay_on_final_tick"], 1)

    def test_planner_and_actual_agree_everywhere_else(self):
        """Only the demotions differ. A tick where the two records disagree and neither is a
        demotion would mean the reading above is wrong."""
        self.assertEqual(self.a["planner_actual_disagreements"],
                         sum(self.a["demoted"].values()))


class DelayEdge(unittest.TestCase):
    """L0b-3a.1 RED -- THE TERM THE FIRST AUDIT DID NOT MEASURE.

    "It cannot be resolved from the run JSON" was too broad, and it was wrong. M0's delayed flag at
    tick t is D(t-1), the ledger's is D(t) (M0 reads delay.inDelay inside next_command; the
    simulator calls simulate_delay() afterwards, src/Simulator.cpp:345). The TOTAL delay count
    survives that shift -- it only loses the robots still in delay on the final tick, which is the
    identity that already closed. THE PER-ACTION COUNTS DO NOT, because the shift misfiles the two
    edges of every delay interval in OPPOSITE directions:

        M0_x - JSON_x  =  committed_STOP_x
                       +  delay_start_committed_x        (M0 calls a forced W a motion)
                       -  delay_end_executed_x           (M0 calls a real motion a delay)
                       +  queue_unknown_x                (go/queue_empty: not in the JSON)

    The first audit excluded EVERY delayed tick from committed_STOP, so it never saw the start term
    at all -- and it did not exclude ticks where D(t-1) is true, so it over-counted the stop term
    across a delay's trailing edge. Both are corrected here.
    """

    def setUp(self):
        self.a = TL.intent_audit(fixture("delay_edge"))

    def test_a_committed_stop_across_a_delays_trailing_edge_is_not_the_executors(self):
        """Agent D at t2: a=W, the counter is live, and D(t) is false -- the exact shape the old
        measure charges to the executor. But D(t-1) is TRUE, so M0 booked it DELAYED, not moving.
        It is not an executor stop and it never was."""
        self.assertEqual(self.a["stopped_committed"], {"F": 1, "R": 0, "C": 0})
        self.assertEqual(self.a["stopped_committed_naive"], 2)

    def test_a_delay_that_starts_mid_action_is_booked_by_m0_as_a_motion(self):
        """A at t2 (mid-forward), D at t1 (mid-forward), B at t2 (mid-rotation). The simulator
        forces W; M0 has not seen the delay yet and the robot is committed, so M0 books productive
        or turning. THIS IS THE TERM THAT WAS NEVER MEASURED."""
        self.assertEqual(self.a["delay_start_committed"], {"F": 2, "R": 1, "C": 0})

    def test_a_delay_that_ends_hides_a_real_motion_behind_a_stale_flag(self):
        """A at t4 executes F, B at t4 executes R -- and M0 still carries D(t-1)=true, so it books
        both as kDelayed. M0 is LOW on x by exactly this."""
        self.assertEqual(self.a["delay_end_executed"], {"F": 1, "R": 1, "C": 0})

    def test_the_final_tick_boundary_is_still_reported(self):
        self.assertEqual(self.a["delay_on_final_tick"], 1)

    def test_the_predicted_per_action_delta_is_the_signed_sum_of_the_three_terms(self):
        """FW  = +1 (stop) + 2 (delay start) - 1 (delay end) = +2
           TURN=  0        + 1               - 1             =  0
        Anything M0 actually reports beyond this is `queue_unknown`, and it has nowhere else to
        hide."""
        p = self.a["predicted_delta"]
        self.assertEqual(p["fw_go"], 2)
        self.assertEqual(p["rotation"], 0)


class GapClosure(unittest.TestCase):
    """L0b-3a.1 RED -- the identity, closed against a real M0 line at ZERO TOLERANCE."""

    def test_the_gap_closes_and_names_what_is_left(self):
        """A synthetic run whose M0 reports exactly the predicted deltas leaves queue_unknown = 0
        on both actions. If a real run does not, the residual is the queue boundary and nothing
        else -- there is no fourth place for it to be."""
        j = json.load(open(fixture("delay_edge")))
        # The ledger's own reading of this fixture, so the M0 line is built to disagree with it by
        # exactly the predicted amount and by nothing more.
        row = TL.ledger(fixture("delay_edge"))
        led = row["counts"]
        a = TL.intent_audit(fixture("delay_edge"))
        p = a["predicted_delta"]

        counts = {c: 0 for c in TL.M0_CLASSES}
        counts["productive"] = led[TL.FW_GO] + p["fw_go"]
        counts["turning"] = led[TL.ROTATION] + p["rotation"]
        counts["delayed"] = led[TL.DELAY] - a["delay_on_final_tick"]
        counts["starved"] = (row["robot_ticks"] - counts["productive"] - counts["turning"]
                             - counts["delayed"])

        head = (f"[ATLAS:M0:FINAL] summary=final ticks={row['robot_ticks']} "
                f"expected={row['robot_ticks']} unobserved_final=0 residue=0 closes=1 exclusive=1")
        line = head + "".join(f" {c}=0.0000" for c in TL.M0_CLASSES) \
                    + "".join(f" {c}_n={counts[c]}" for c in TL.M0_CLASSES)
        prov = ("[PROV] key=fixture path=x inst_sha=a variant=x map_sha=b task_sha=c agent_sha=d "
                f"dims=1x1 agents={j['teamSize']} seed=0 horizon={j['makespan']} build=b-1 "
                f"json_sha={TL.sha256(fixture('delay_edge'))} bin_sha=ff bin_sha_after=ff "
                f"src_commit=cafe src_dirty=0 tasks=0 timeouts=0 arm=controller=atlas")

        quiesce = ("[ATLAS:QUIESCE] owner=main summary=final scope=main_owned planner_records=0 "
                   "planner_in_flight=1 planner_arrivals=301 planner_departures=300")
        fd, path = tempfile.mkstemp(suffix=".log")
        with os.fdopen(fd, "w") as f:
            f.write(prov + "\n" + quiesce + "\n" + line + "\n")
        self.addCleanup(os.unlink, path)

        r = TL.reconcile(path, fixture("delay_edge"))
        e = r["explain"]
        self.assertEqual(e["fw_go"]["queue_unknown"], 0)
        self.assertEqual(e["rotation"]["queue_unknown"], 0)
        self.assertEqual(e["delay"]["queue_unknown"], 0)
        self.assertTrue(e["closed"], "with queue_unknown zero on every action, the gap is EXPLAINED")


class QuiesceGate(unittest.TestCase):
    """A FINAL SUMMARY READ THROUGH A LIVE DATA RACE IS NOT EVIDENCE -- AND `quiesced=1` NEVER PROVED
    THAT IT WASN'T.

    `BaseSystem::simulate` has NO join after its main loop: it launches a planner thread on its last
    iteration and RETURNS with that thread running, and src/driver.cpp:237 then calls
    log_process_summary(), where Atlas emits this summary.

    The old receipt was `[ATLAS:QUIESCE] summary=final quiesced=1 waited_us=186 in_flight=0`, and
    this class used to accept it. It was false. The exit hook spun until `in_flight() == 0`, but

        in_flight()==0  <=>  "the planner has LEFT"  OR  "the planner has NOT YET ARRIVED"

    and the never-joined launch is always the second, so the wait returned instantly having waited
    for nothing. TSan on the real lifelong binary counted the price behind that token: 33/33/31 data
    races per run (maze/room/maze_ra), main's access the "Previous" one in 97 of 97 reports.

    WHAT IS ADMISSIBLE NOW is an OWNERSHIP claim, which the binary is actually in a position to make:
    the exit hook printed only records whose every counter MAIN wrote (`scope=main_owned`) and NO
    planner-owned record (`planner_records=0`). `planner_in_flight=1` is expected, not an error: it
    is the framework's un-joined thread, and the row does not depend on it.
    """

    JSON = "order_and_unequal_reassignment"
    AGENTS, HORIZON, TICKS = 2, 6, 12

    OWNED = ("[ATLAS:QUIESCE] owner=main summary=final scope=main_owned planner_records=0 "
             "planner_in_flight=1 planner_arrivals=301 planner_departures=300")

    def log_for(self, quiesce_line):
        prov = ("[PROV] key=fixture path=x inst_sha=a variant=x map_sha=b task_sha=c agent_sha=d "
                f"dims=1x1 agents={self.AGENTS} seed=0 horizon={self.HORIZON} build=b-1 "
                f"json_sha={TL.sha256(fixture(self.JSON))} bin_sha=ff bin_sha_after=ff "
                f"src_commit=cafe src_dirty=0 tasks=1 timeouts=0 arm=controller=atlas")
        counts = {"starved": 11, "no_errand": 1}
        head = (f"[ATLAS:M0:FINAL] summary=final ticks={self.TICKS} expected={self.TICKS} "
                f"unobserved_final=0 residue=0 closes=1 exclusive=1")
        line = head + "".join(f" {c}=0.0000" for c in TL.M0_CLASSES) \
                    + "".join(f" {c}_n={counts.get(c, 0)}" for c in TL.M0_CLASSES)
        body = prov + "\n" + (quiesce_line + "\n" if quiesce_line else "") + line + "\n"
        fd, path = tempfile.mkstemp(suffix=".log")
        with os.fdopen(fd, "w") as f:
            f.write(body)
        self.addCleanup(os.unlink, path)
        return path

    def test_accepts_a_final_read_by_its_owner(self):
        r = TL.reconcile(self.log_for(self.OWNED), fixture(self.JSON))
        self.assertTrue(r["owner_read"])
        self.assertEqual(r["planner_records_at_exit"], 0)
        # AND IT ACCEPTS IT WITH A PLANNER STILL IN FLIGHT. That is the framework's behaviour, and a
        # reader that refused it would refuse every real run -- while proving nothing, because the
        # counter it would be refusing on cannot see the thread it is worried about.
        self.assertEqual(r["planner_in_flight_at_exit"], 1)

    def test_refuses_the_legacy_quiesced_receipt(self):
        """`quiesced=1` is not a weaker proof than the ownership receipt -- it is not a proof. The
        barrier it reports could not distinguish a planner that had left from one that had not yet
        arrived, and every row carrying it was read while the planner wrote."""
        p = self.log_for("[ATLAS:QUIESCE] summary=final quiesced=1 waited_us=186 in_flight=0")
        with self.assertRaises(TL.Refuse) as caught:
            TL.reconcile(p, fixture(self.JSON))
        self.assertIn("legacy", str(caught.exception).lower())

    def test_refuses_a_final_whose_hook_printed_a_planner_record(self):
        """The one thing the receipt actually asserts. If main printed a planner-owned record at
        exit, it read counters it does not own with no join -- which is the 33/33/31 TSan class."""
        p = self.log_for("[ATLAS:QUIESCE] owner=main summary=final scope=main_owned "
                         "planner_records=4 planner_in_flight=1 planner_arrivals=301 "
                         "planner_departures=300")
        with self.assertRaises(TL.Refuse) as caught:
            TL.reconcile(p, fixture(self.JSON))
        self.assertIn("planner-owned", str(caught.exception).lower())

    def test_refuses_a_final_with_no_quiesce_receipt_at_all(self):
        """A binary that predates the fix, or one whose hook never ran. Either way the row cannot
        say who read it, and 'the counters are probably main-thread-only' is not a memory model."""
        with self.assertRaises(TL.Refuse):
            TL.reconcile(self.log_for(None), fixture(self.JSON))


if __name__ == "__main__":
    unittest.main(verbosity=2)
