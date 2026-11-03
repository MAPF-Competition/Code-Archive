#!/usr/bin/env python3
"""R1 -- THE RUNTIME BUDGET REPORT CONTRACT.

This repository's signature failure is an instrument that reports a number nobody measured.
This suite exists because the runtime budget has already been misreported four distinct ways,
and every test below is one of those failures made executable.

  1. THE HEARTBEAT SOLD AS A TOTAL. `print_plan_summary()` fires on cycle 1 and every 32nd
     planning cycle, so a 300-window run's last printed `[ATLAS:WALL]` says `windows=288` --
     95.67% of the episode. Neither `[ATLAS:WALL]` nor `[ATLAS:PLAN]` carries a `final=` field
     today, so the LAST LINE IS NOT THE FINAL LINE and the record cannot say so about itself.
     A sweep that grepped the last line therefore counted a snapshot as an episode total, and
     nothing in the log contradicted it. Here: a heartbeat-only log is `PARTIAL` with its
     coverage stated, never `COMPLETE`, and `--require-final` refuses it outright.

  2. THE NUMBER THAT WAS NEVER MEASURED. A knob printed `horizon=12` in the banner while the
     published bytes were identical, because the knob was a ceiling and not a value. An absent
     key must therefore read `UNKNOWN`, NEVER `0`: a plausible zero is indistinguishable from a
     measurement, and this instrument would rather say nothing than say something false.

  3. CPU COUNT MISTAKEN FOR CPU PARALLELISM. `threads=1` is a STRING LITERAL in the WALL
     printf (framework_bridge_entry.cpp:1220). A 32-vCPU host, a 24-thread process, an OpenMP
     banner and a `hardware_concurrency()` call prove exactly nothing about whether Atlas ran a
     parallel region. Only Atlas-owned engagement counters -- regions started, jobs completed,
     and `peak_active_workers > 1` -- may ever produce `YES`. Constructing a pool is not work.

  4. THE ZERO-TOLERANCE CHECK THAT REJECTS REALITY. On the real orz log,
     `sched_ms_mean=13.0 + plan_ms_mean=381.5 = 394.5` but `window_ms_mean=394.6`. The 0.1 ms
     gap is `%.1f` print rounding, not a broken ledger. `rounded_real_orz.log` is a VERBATIM
     copy of that run's records; an implementation that calls it INVALID cannot ship.

  5. THE COUNTER READ ACROSS COHORTS. `busy_after_deadline` is CUMULATIVE and its record is a
     heartbeat, so `busy_after_deadline=0` at `cycles=288` is a statement about cycles 1-288 and
     about nothing else. Reading it as proof for a `windows=300` run is failure 1 wearing the
     deadline's clothes -- and in the real orz log the two copies of the counter genuinely sit at
     different cohorts (`[ATLAS:PERF] ledger_cycles=256` against `[ATLAS:PLAN] cycles=288`), so
     comparing them blind also manufactures a disagreement that does not exist. A clean deadline
     is read ONLY from the cohort that matches the authoritative window count; a violation is
     honoured from any cohort that saw one, because a counter that went nonzero stays nonzero.

WHAT THE REPORTER REFUSES TO DO, and what these tests hold it to:
  - it refuses to add executor time to the planning budget. Scheduler and planner share ONE
    absolute deadline; the executor runs on the fast tick and is a DIFFERENT CLOCK. A report
    that prints `scheduler + planner + executor = 1000 ms` is arithmetic about nothing, so
    `executor_tick` is forbidden from carrying any budget/share/util key at all;
  - it refuses to call a heartbeat a final record, and refuses to let a heartbeat's clean counter
    certify a cohort it never covered;
  - it refuses to print `0` for a quantity it did not measure, and refuses to drop a quantity it
    could not READ (`nan`, a key stated twice, `busy_after_deadline=3.7`) to a silent UNKNOWN --
    an unreadable field in a hard-violation slot is a malformed record and says so;
  - it refuses to infer parallelism from host CPUs or process threads;
  - it refuses to substitute `[ATLAS:PLAN] latency_ms_max` (per-call latency, integer ms) for
    the planner's missing `plan_ms_max` -- silently mixing two clocks is failure 1 again.

It does NOT decide whether wall headroom is recoverable score. Unused milliseconds prove only
that the call returned early. Score effects still require the registered remote ABBA harness.

RUN: python3 -m unittest discover -s atlas/tests/tools -p '*_test.py'
     (also `make -C atlas tools`, which `make -C atlas test` depends on)

stdlib unittest only. `atlas/Makefile` is a dependency-free build; a pip import here would make
`make -C atlas test` fail on a clean remote.
"""
import importlib.util
import json
import os
import shutil
import subprocess
import sys
import tempfile
import unittest

_HERE = os.path.dirname(os.path.abspath(__file__))
_TOOLS = os.path.normpath(os.path.join(_HERE, "..", "..", "tools"))
_ATLAS = os.path.normpath(os.path.join(_HERE, "..", ".."))
_FIXTURES = os.path.join(_HERE, "fixtures", "runtime_budget")
_TOOL = os.path.join(_TOOLS, "runtime_budget_report.py")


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


try:
    RB = _load("runtime_budget_report")
    _LOAD_ERROR = None
except Exception as exc:  # RED: the reporter does not exist yet.
    RB, _LOAD_ERROR = None, exc

# The heartbeat ladder's settled values, read off the fixtures' own [ATLAS:WALL] lines. These
# are deliberately NOT the plan's illustrative block (15.2 / 0.4 / 86.0): a test that pinned an
# example would pin nothing. Precisions are the binary's: ms at %.1f, util at %.3f.
SCHED_MEAN_MS, PLAN_MEAN_MS = 22.7, 1.3
SCHED_MAX_MS, WINDOW_MAX_MS = 91.4, 93.8
WINDOW_MEAN_MS, BUDGET_MS = 24.0, 1000.0
PLAN_LATENCY_MS_MAX = 418  # [ATLAS:PLAN] latency_ms_max -- the WRONG clock for planner.max_ms.


def fixture(name):
    return os.path.join(_FIXTURES, name + ".log")


class ReporterTestCase(unittest.TestCase):
    """Base: every test fails LEGIBLY BY NAME while the reporter is absent (the RED proof)."""

    def setUp(self):
        if RB is None:
            self.fail(f"reporter absent: {_TOOL}: {_LOAD_ERROR!r}")

    def report(self, name, expected=None):
        """The frozen JSON contract. build_report() is the semantic entry point (spec 6), but
        the ASSERTIONS go through render_json() because its keys -- not the Report's private
        attribute names -- are what the spec froze and what other tools will consume."""
        path = fixture(name)
        doc = json.loads(RB.render_json(RB.build_report(path, RB.read_log(path), expected)))
        self.assertEqual(doc["source"], os.path.abspath(path))
        return doc

    def text(self, name, expected=None):
        path = fixture(name)
        return RB.render_text(RB.build_report(path, RB.read_log(path), expected))

    def slugs(self, doc):
        """A reason renders as `<machine_slug>: <human sentence>` (spec 3, 4)."""
        return {r.split(":", 1)[0] for r in doc["reasons"]}

    def report_body(self, body, expected=None):
        """Report over a log written HERE, for the cases where the defect is one field on one line
        and a whole committed fixture would bury it."""
        handle, path = tempfile.mkstemp(suffix=".log")
        with os.fdopen(handle, "w") as out:
            out.write(body)
        self.addCleanup(os.unlink, path)
        return json.loads(RB.render_json(RB.build_report(path, RB.read_log(path), expected)))

    def cli(self, want_code, want_result, *args):
        """Exit code AND printed verdict, together, always.

        An uncaught Python exception exits 1 -- the SAME code as RESULT=INVALID. A test that
        checked only the exit code would therefore go green on a reporter that crashed on every
        log, and would report a deadline violation that was really a stack trace. So a crash is
        named explicitly, and a nonzero exit must be accompanied by the verdict that earned it."""
        done = run_cli(*args)
        self.assertNotIn("Traceback", done.stderr,
                         f"the reporter CRASHED; exit 1 would masquerade as INVALID:\n{done.stderr}")
        self.assertEqual(done.returncode, want_code, f"{done.stdout}{done.stderr}")
        if want_result is None:
            self.assertNotIn("RESULT=", done.stdout, "a usage error is not a verdict about the run")
        else:
            self.assertIn(f"RESULT={want_result}", done.stdout)
        return done


def run_cli(*args):
    """Drive the REAL CLI. Guard the tool's existence first: `python3 missing.py` also exits 2,
    which would let the exit-2 tests pass while measuring nothing at all -- this repo's
    signature failure, reproduced inside the suite built to prevent it."""
    if not os.path.isfile(_TOOL):
        raise AssertionError(f"reporter absent, cannot exercise the CLI: {_TOOL}")
    return subprocess.run([sys.executable, _TOOL, *args], capture_output=True, text=True)


class ParserContract(ReporterTestCase):
    """The two clocks, kept apart."""

    def test_parses_scheduler_and_planner_from_wall_line(self):
        """Scheduler and planner are SEPARATE consumers of one shared budget. Both are read
        key-driven from [ATLAS:WALL]; `plan_ms_max` does not exist in that schema, so the
        planner's max is UNKNOWN -- and must NOT be back-filled from [ATLAS:PLAN]'s
        latency_ms_max, which is a per-call integer-ms clock."""
        doc = self.report("heartbeat_only_288", 300)
        self.assertAlmostEqual(doc["scheduler"]["mean_ms"], SCHED_MEAN_MS)
        self.assertAlmostEqual(doc["scheduler"]["max_ms"], SCHED_MAX_MS)
        self.assertAlmostEqual(doc["planner"]["mean_ms"], PLAN_MEAN_MS)
        self.assertIsNone(doc["planner"]["max_ms"], "planner max_ms does not exist in the WALL schema")
        self.assertEqual(doc["deadline"]["plan_latency_ms_max"], PLAN_LATENCY_MS_MAX)
        self.assertAlmostEqual(doc["planning_budget"]["budget_ms"], BUDGET_MS)
        self.assertAlmostEqual(doc["scheduler"]["budget_share_mean"], SCHED_MEAN_MS / BUDGET_MS, places=3)
        self.assertAlmostEqual(doc["planner"]["budget_share_mean"], PLAN_MEAN_MS / BUDGET_MS, places=3)

    def test_executor_is_not_added_to_planning_window(self):
        """executor_heavy: the tick clock dwarfs the whole planning window. The combined window
        is scheduler + planner and NOTHING ELSE; folding the executor in would inflate it by an
        order of magnitude and break the conservation identity it is checked against."""
        doc = self.report("executor_heavy", 300)
        sched, plan = doc["scheduler"]["mean_ms"], doc["planner"]["mean_ms"]
        combined, exec_ms = doc["combined_window"]["mean_ms"], doc["executor_tick"]["mean_ms"]
        self.assertGreater(exec_ms, combined, "fixture is inert unless exec dwarfs the window")
        self.assertAlmostEqual(combined, sched + plan, places=6)
        self.assertNotAlmostEqual(combined, sched + plan + exec_ms, places=1)
        self.assertEqual(doc["executor_tick"]["clock"], "execution_tick")
        self.assertNotEqual(doc["result"], "INVALID", "excluding the executor must KEEP the ledger closed")

    def test_missing_metric_is_unknown_not_zero(self):
        """A log with NO [ATLAS:EXECWALL] record did not measure zero. It did not measure. This is
        the shape of a log from a binary that predates the record, or from a run that died before
        the executor emitted one -- and the split makes it MORE likely, not less, so the rule has to
        hold: an absent field is UNKNOWN, never a plausible 0."""
        doc = self.report("missing_exec_fields", 300)
        for key in ("mean_ms", "max_ms", "ticks"):
            self.assertIsNone(doc["executor_tick"][key], f"executor_tick.{key} must be null, not 0")
            self.assertNotEqual(doc["executor_tick"][key], 0)
        line = [ln for ln in self.text("missing_exec_fields", 300).splitlines()
                if ln.startswith("executor:")][0]
        self.assertEqual(line.count("UNKNOWN"), 3, f"unknowns must render as UNKNOWN: {line!r}")
        self.assertEqual(doc["result"], "PARTIAL", "an unmeasured executor does not invalidate the log")


class CoverageContract(ReporterTestCase):
    """A heartbeat is not an episode."""

    def test_heartbeat_is_partial_not_final(self):
        """windows=288 of an expected 300 is 95.67% of the run, and the record cannot tell you
        so itself. The reporter must say it."""
        doc = self.report("heartbeat_only_288", 300)
        self.assertEqual(doc["result"], "PARTIAL")
        self.assertIs(doc["coverage"]["final"], False)
        self.assertEqual(doc["coverage"]["observed_windows"], 288)
        self.assertEqual(doc["coverage"]["expected_windows"], 300)
        self.assertAlmostEqual(doc["coverage"]["fraction"], 288 / 300, places=3)
        self.assertEqual(doc["deadline"]["status"], "UNPROVEN",
                         "zero observed violations over 96% of a run proves nothing about the run")
        self.assertTrue(doc["reasons"], "PARTIAL must say why")

    def test_require_final_rejects_heartbeat_only_log(self):
        """--require-final is the gate that stops a snapshot being cited as a total."""
        self.cli(0, "PARTIAL", "--log", fixture("heartbeat_only_288"), "--expect-windows", "300")
        self.cli(2, "PARTIAL", "--log", fixture("heartbeat_only_288"),
                 "--expect-windows", "300", "--require-final")

    def test_final_record_is_complete_and_deadline_pass(self):
        """Only a proven final record covering the expected windows may PASS the deadline."""
        doc = self.report("final_300", 300)
        self.assertEqual(doc["result"], "COMPLETE")
        self.assertIs(doc["coverage"]["final"], True)
        self.assertEqual(doc["coverage"]["observed_windows"], 300)
        self.assertAlmostEqual(doc["coverage"]["fraction"], 1.0)
        self.assertEqual(doc["deadline"]["status"], "PASS")
        self.assertEqual(doc["deadline"]["busy_after_deadline"], 0)
        self.assertEqual(doc["deadline"]["late_windows"], 0)
        self.cli(0, "COMPLETE", "--log", fixture("final_300"), "--expect-windows", "300",
                 "--require-final")

    def test_stale_plan_cohort_cannot_prove_the_deadline(self):
        """THE HEARTBEAT SOLD AS A TOTAL, ONE LAYER DOWN. The [ATLAS:WALL] record is final and
        covers 300 windows, but the newest [ATLAS:PLAN] stops at cycles=288: nothing in the log
        states what the deadline counters did over the last 12 windows. `busy_after_deadline=0`
        at cycle 288 is a statement about cycles 1-288.

        The control is the reporter's own behaviour with NO [ATLAS:PLAN] record at all -- it says
        UNPROVEN. Stale evidence must not be treated more generously than absent evidence, so this
        log must reach the same verdict, and the counters it cannot source must read UNKNOWN and
        not 0. Coverage is genuinely COMPLETE (the WALL record proves the run's length); it is the
        DEADLINE, not the RESULT, that is unproven -- and the report says so on its own line."""
        doc = self.report("stale_plan_cohort", 300)
        self.assertEqual(doc["result"], "COMPLETE", "the final WALL record does cover the run")
        self.assertIs(doc["coverage"]["final"], True)
        self.assertEqual(doc["deadline"]["status"], "UNPROVEN",
                         "a cycles=288 record cannot certify a windows=300 run")
        for key in ("busy_after_deadline", "late_windows", "plan_latency_ms_max"):
            self.assertIsNone(doc["deadline"][key], f"deadline.{key} was never measured for 300")
        self.assertIn("deadline_cohort_unproven", self.slugs(doc), "PARTIAL evidence must say so")
        line = [ln for ln in self.text("stale_plan_cohort", 300).splitlines()
                if ln.startswith("planning:")][0]
        self.assertIn("deadline=UNPROVEN", line)
        self.assertEqual(line.count("UNKNOWN"), 2, f"an unsourced counter is not 0: {line!r}")

    def test_deadline_proof_requires_plan_cycles_to_equal_wall_windows(self):
        """THE TWO COHORT COUNTERS MUST BE THE SAME NUMBER -- AND WHEN THEY ARE NOT, THE REPORT
        MUST SAY WHICH TWO. The deadline is proven only from an [ATLAS:PLAN] record whose `cycles=`
        equals the authoritative [ATLAS:WALL] record's `windows=`; that equality is what stops a
        window-288 heartbeat certifying a 300-window run. It also makes the agreement of TWO
        DIFFERENT bridge counters -- `b.plan_cycles` and `b.window_count` -- load-bearing for every
        PASS this tool will ever print, and nothing in the bridge guarantees they march together:
        they are incremented on different paths, and `plan_cycles` (:1505) sits AFTER an early
        return that skips it. Should they ever drift, PASS becomes unreachable -- and the failure
        mode of a bare `UNPROVEN` is that no human can tell an unproven deadline from a broken
        counter. So the reason must NAME BOTH NUMBERS.

        `plan_cycles_diverged` is NOT `stale_plan_cohort`: there the last [ATLAS:PLAN] is a
        HEARTBEAT (`final=0`) that merely stopped early. Here the [ATLAS:PLAN] record CLAIMS
        `final=1` and STILL disagrees with the final [ATLAS:WALL] about how long the run was -- so a
        reader trusting `final=` alone (R2's whole premise) would take it. The reporter refuses.

        The [ATLAS:PERF] record in that fixture sits at the authoritative cohort with a clean 0 and
        still cannot rescue the proof: it carries no `late_windows` field, so it is not the deadline
        record. Only [ATLAS:PLAN] is.

        Verified by mutation: drop the cohort equality (take the last [ATLAS:PLAN] whatever it
        covers) and this log reports `deadline=PASS` WITH NO REASON LINES AT ALL -- a 288-cycle
        counter certifying a 300-window run, which is failure 1 wearing the deadline's clothes."""
        self.assertEqual(self.report("final_300", 300)["deadline"]["status"], "PASS",
                         "cycles=300 == windows=300 is what a PASS is made of")
        plan = [ln for ln in RB.read_log(fixture("plan_cycles_diverged"))
                if ln.startswith("[%s]" % RB.PLAN_TAG)][-1]
        self.assertIn("final=1", plan, "inert unless the diverging record CLAIMS to be final")
        self.assertIn("cycles=288", plan, "inert unless the two counters actually disagree")

        doc = self.report("plan_cycles_diverged", 300)
        self.assertEqual(doc["result"], "COMPLETE", "the final [ATLAS:WALL] record does cover the run")
        self.assertEqual(doc["deadline"]["status"], "UNPROVEN",
                         "a cycles=288 record cannot certify a windows=300 run, final=1 or not")
        drift = [r for r in doc["reasons"] if r.startswith("deadline_cohort_unproven")]
        self.assertEqual(len(drift), 1, f"the drift must be stated, exactly once: {doc['reasons']}")
        for counter in ("cycles=288", "windows=300"):
            self.assertIn(counter, drift[0],
                          f"UNPROVEN must name BOTH counters or it explains nothing: {drift[0]!r}")
        self.cli(0, "COMPLETE", "--log", fixture("plan_cycles_diverged"), "--expect-windows", "300")

    def test_conflicting_final_records_are_invalid(self):
        """Two records both claiming to be final, disagreeing on how long the run was. There is
        no rule for picking the true one, so the reporter must not invent one."""
        doc = self.report("conflicting_final", 300)
        self.assertEqual(doc["result"], "INVALID")
        self.assertIn("conflicting_final_records", self.slugs(doc))
        self.cli(1, "INVALID", "--log", fixture("conflicting_final"))


class LedgerContract(ReporterTestCase):
    """The budget arithmetic, and the rounding that is not a bug."""

    def test_budget_conservation_mismatch_is_invalid(self):
        """window_ms_mean is 5.0 ms above sched+plan -- 50x the print-rounding floor. This is
        not recomputed into a plausible number; it is refused."""
        doc = self.report("conservation_mismatch", 300)
        self.assertEqual(doc["result"], "INVALID")
        self.assertIn("budget_conservation_mismatch", self.slugs(doc))
        self.cli(1, "INVALID", "--log", fixture("conservation_mismatch"))

    def test_real_rounded_log_is_not_invalid(self):
        """THE REGRESSION. rounded_real_orz.log is a verbatim copy of a real run:
        13.0 + 381.5 = 394.5 against a printed window_ms_mean of 394.6. That 0.1 ms is %.1f
        rounding. A zero-tolerance conservation check calls every real log INVALID -- and would
        have shipped, because no synthetic fixture rounds."""
        doc = self.report("rounded_real_orz")
        sched, plan = doc["scheduler"]["mean_ms"], doc["planner"]["mean_ms"]
        combined = doc["combined_window"]["mean_ms"]
        self.assertNotEqual(combined, sched + plan,
                            "fixture is inert unless the printed sum genuinely disagrees")
        self.assertNotEqual(doc["result"], "INVALID", f"real print rounding refused: {doc['reasons']}")
        for slug in ("budget_conservation_mismatch", "headroom_mismatch", "util_mismatch"):
            self.assertNotIn(slug, self.slugs(doc))

    def test_deadline_violation_is_invalid(self):
        """busy_after_deadline counts real work crossing the hard line. It is never acceptable."""
        doc = self.report("deadline_violation", 300)
        self.assertEqual(doc["result"], "INVALID")
        self.assertEqual(doc["deadline"]["status"], "FAIL")
        self.assertGreater(doc["deadline"]["busy_after_deadline"], 0)
        self.assertIn("deadline_violation", self.slugs(doc))
        self.cli(1, "INVALID", "--log", fixture("deadline_violation"))

    def test_perf_copy_of_busy_after_deadline_fails_the_deadline(self):
        """[ATLAS:PERF] carries a SECOND, INDEPENDENT copy of busy_after_deadline. When it reads 2
        for the same cohort in which [ATLAS:PLAN] reads 0, a counter recorded an overrun -- and
        `deadline=PASS` would be the report affirming, on its own `planning:` line, the very run
        its `RESULT=` line refuses. One record's zero does not acquit the other's two."""
        doc = self.report("perf_only_busy", 300)
        self.assertEqual(doc["result"], "INVALID")
        self.assertEqual(doc["deadline"]["status"], "FAIL",
                         "a recorded overrun cannot be reported as a passed deadline")
        self.assertIn("deadline_disagreement", self.slugs(doc))
        self.assertIn("deadline_violation", self.slugs(doc))
        self.assertNotIn("deadline=PASS", self.text("perf_only_busy", 300))
        self.cli(1, "INVALID", "--log", fixture("perf_only_busy"), "--expect-windows", "300")

    def test_cross_cohort_counters_are_not_a_disagreement(self):
        """The two copies of busy_after_deadline are printed on DIFFERENT cadences: in the real orz
        log [ATLAS:PERF] sits at ledger_cycles=256 while [ATLAS:PLAN] sits at cycles=288. The
        counter is cumulative, so an overrun between cycle 257 and 288 makes them DIFFER without
        DISAGREEING. Accusing the log of self-contradiction there is an instrument inventing a
        fault. The real violation (busy=2) must still be reported -- from the cohort that saw it."""
        doc = self.report("cross_cohort_busy", 300)
        self.assertEqual(doc["deadline"]["status"], "FAIL")
        self.assertEqual(doc["deadline"]["busy_after_deadline"], 2, "read from the cohort at 288")
        self.assertIn("deadline_violation", self.slugs(doc))
        self.assertNotIn("deadline_disagreement", self.slugs(doc),
                         "cycles=288 and ledger_cycles=256 are two cohorts, not two answers")

    def test_late_window_alarm_does_not_mask_the_deadline_record(self):
        """[ATLAS:PLAN] IS TWO RECORD TYPES, AND THE SECOND IS A DECOY. Under the SAME TAG as the
        deadline record, framework_bridge_entry.cpp:1462 prints a starvation alarm:

            [ATLAS:PLAN] late_window=256 (shared window spent before the planner entry; no work
            started)

        `late_window` SINGULAR (the deadline record's field is `late_windows`), no `cycles=`, no
        `busy_after_deadline=`, and a prose tail. It carries not ONE field the deadline is read from.

        On a gridlocked run it is the LAST [ATLAS:PLAN] line in the log, and that is STRUCTURAL, not
        luck: the alarm's early return (:1459-1466) fires BEFORE `plan_cycles += 1` (:1505), so a
        starved planner's `plan_cycles` FREEZES -- and the summary is gated on `plan_cycles % 32`
        (:1671), so no further summary can ever print. Alarms are all that follow, and the process
        dies at the harness timeout without ever reaching the exit hook that would emit a final
        record. (The alarm's own cadence, `late_windows == 1 || late_windows % 256 == 0` at :1460,
        is why the fixture's last alarm reads 256 and not 3: 3 is a value this binary CANNOT print.)

        A parser that took "the newest [ATLAS:PLAN]" as the deadline record would therefore read the
        DECOY -- busy_after_deadline UNKNOWN, late_windows UNKNOWN -- and report a run that overran
        its hard deadline SEVEN TIMES as PARTIAL, exit 0. The [ATLAS:PLAN] record above the alarm is
        the SOLE witness: the [ATLAS:PERF] copy sits at an earlier cohort (256) and saw a clean 0,
        so nothing else can supply the violation once the decoy shadows it.

        BOTH halves below are load-bearing, and they catch DIFFERENT regressions. Verified by
        mutation:
          - select the deadline record by TAG ALONE (take the newest [ATLAS:PLAN]) and the counters
            go UNKNOWN -- while `deadline=FAIL`, `RESULT=INVALID` and exit 1 ALL SURVIVE, because
            violations are honoured from any cohort (_counter_reasons). Only `busy_after_deadline
            == 7` catches it. A test that asserted just the verdict would be INERT here;
          - honour a violation only from the NEWEST record of each tag (the sweep directly below
            _counter_reasons already reads that way, so it is a tempting "simplification") and the
            decoy shadows the sole witness: deadline=UNPROVEN, RESULT=PARTIAL, EXIT 0. Only the
            verdict catches that one. The counters still read 7 and 3."""
        plan_lines = [ln for ln in RB.read_log(fixture("late_window_alarm"))
                      if ln.startswith("[%s]" % RB.PLAN_TAG)]
        self.assertIn("late_window=", plan_lines[-1])
        self.assertNotIn("cycles=", plan_lines[-1], "inert unless the DECOY is the last [ATLAS:PLAN]")

        doc = self.report("late_window_alarm", 300)
        self.assertEqual(doc["deadline"]["busy_after_deadline"], 7,
                         "the alarm carries no counter; the record above it does, and it is 7")
        self.assertEqual(doc["deadline"]["late_windows"], 3, "late_windows, not the alarm's late_window")
        self.assertEqual(doc["deadline"]["plan_latency_ms_max"], PLAN_LATENCY_MS_MAX)
        self.assertEqual(doc["deadline"]["status"], "FAIL")
        self.assertEqual(doc["result"], "INVALID")
        self.assertIn("deadline_violation", self.slugs(doc))
        self.assertNotIn("malformed_record", self.slugs(doc),
                         "the alarm is a legal record of another shape, not a corrupt one")
        named = [r for r in doc["reasons"] if "busy_after_deadline=7" in r]
        self.assertTrue(named, f"the overrun must be named, not merely counted: {doc['reasons']}")
        line = [ln for ln in self.text("late_window_alarm", 300).splitlines()
                if ln.startswith("planning:")][0]
        self.assertNotIn("UNKNOWN", line, f"the decoy blanked a counter that WAS measured: {line!r}")
        self.cli(1, "INVALID", "--log", fixture("late_window_alarm"), "--expect-windows", "300")

    def test_no_wall_record_is_invalid(self):
        """No [ATLAS:WALL] means no measurement. An empty report is not a clean report."""
        doc = self.report("no_wall")
        self.assertEqual(doc["result"], "INVALID")
        self.assertIn("no_wall_record", self.slugs(doc))
        self.cli(1, "INVALID", "--log", fixture("no_wall"))


class RecordIntegrityContract(ReporterTestCase):
    """A field that cannot be READ is not a field that measured zero, and not one to drop in
    silence either. Every guard in the reporter is a `>` comparison, so a value that survives
    parsing but cannot be compared disarms the guard it was supposed to trip."""

    def test_duplicate_key_in_a_record_is_invalid(self):
        """A WALL record that states `windows=32 windows=300` and `final=0 final=1` contradicts
        ITSELF. Resolved last-wins, a window-32 heartbeat silently becomes a final 300-window
        record: COMPLETE, deadline=PASS, exit 0, even under --require-final. There is no rule for
        picking the true value, so the reporter picks neither: the key reads UNKNOWN and the
        record is refused."""
        doc = self.report("duplicate_field", 300)
        self.assertEqual(doc["result"], "INVALID")
        self.assertIn("malformed_record", self.slugs(doc))
        self.assertIsNone(doc["coverage"]["observed_windows"], "neither 32 nor 300 was stated once")
        self.assertIs(doc["coverage"]["final"], False, "a poisoned final= does not prove finality")
        self.assertNotEqual(doc["deadline"]["status"], "PASS")
        self.cli(1, "INVALID", "--log", fixture("duplicate_field"), "--expect-windows", "300",
                 "--require-final")

    def test_non_finite_metric_cannot_certify_a_deadline(self):
        """`window_ms_max=nan` DEFEATS EVERY GUARD: NaN compares False against everything, so
        `nan > budget_ms + tol` is False and the deadline check waves the run through. The report
        then certifies that a run met its budget while its maximum window is not a number.

        NaN must therefore never become a measurement: it parses to UNKNOWN and the record is
        refused. The fixture uses the SHORT legacy schema (no util_max) so that no OTHER check can
        take the credit for the refusal -- strike the malformed_record reason and this log passes."""
        doc = self.report("non_finite_field", 300)
        self.assertEqual(doc["result"], "INVALID")
        self.assertEqual(self.slugs(doc), {"malformed_record"},
                         "no other check catches this: the guards are the thing NaN disarms")
        self.assertIsNone(doc["combined_window"]["max_ms"], "nan is not a maximum")
        self.assertIsNone(doc["executor_tick"]["max_ms"], "inf is not a maximum")
        self.assertNotEqual(doc["deadline"]["status"], "PASS",
                            "a deadline cannot pass against a window that is not a number")

        # AND EACH NON-FINITE VALUE MUST BE FAULTED ON ITS OWN RECORD, BY NAME. This is the trap the
        # split walks straight into if nobody looks. `assertIsNone(executor_tick.max_ms)` passes just
        # as happily when the [ATLAS:EXECWALL] record is ABSENT as when its `inf` was refused --
        # absent reads as UNKNOWN, which is None. Forget EXECWALL_TAG in SCHEMA_FLOATS and the `inf`
        # produces NO fault at all: `malformed_record` still fires on the `nan` alone, the slug set
        # above is unchanged, this test stays GREEN, and the executor half of it has quietly died.
        # So the reasons must NAME both fields, on both records.
        reasons = " | ".join(doc["reasons"])
        self.assertIn("window_ms_max", reasons, f"the nan must be named: {reasons}")
        self.assertIn("exec_ms_max", reasons,
                      "the inf must be named TOO -- and on [ATLAS:EXECWALL], which only happens if "
                      f"the new record has a schema: {reasons}")
        self.assertIn(RB.EXECWALL_TAG, reasons,
                      f"and the fault must be attributed to the record it is on: {reasons}")
        self.cli(1, "INVALID", "--log", fixture("non_finite_field"), "--expect-windows", "300")

    def test_the_executor_is_read_from_its_own_record_and_only_from_there(self):
        """WallRecord HAS NO exec_* MEMBER. Not "is not read from"; has none. A future edit that puts
        exec_ms_max back on [ATLAS:WALL] cannot make this tool read it, because there is nowhere for
        it to land -- and that is the difference between an invariant and a habit. Invariant 1 of
        this file ("the executor is NOT a term in the planning budget") stopped being a convention
        the parser upholds and became a fact about which record the number arrives on."""
        for banned in ("exec_ms_mean", "exec_ms_max", "exec_ticks"):
            self.assertNotIn(banned, RB.WallRecord._fields,
                             f"WallRecord.{banned} re-opens the door the split closed")
        for required in ("exec_ms_mean", "exec_ms_max", "exec_ticks"):
            self.assertIn(required, RB.ExecWallRecord._fields)
        # And the schema PROMISES them on EXECWALL, which is what makes an unreadable one a FAULT
        # rather than a silent UNKNOWN.
        promised = RB.SCHEMA_FLOATS[RB.EXECWALL_TAG] + RB.SCHEMA_INTS[RB.EXECWALL_TAG]
        for required in ("exec_ms_mean", "exec_ms_max", "exec_ticks"):
            self.assertIn(required, promised)

        # AND AN exec_ms_max STRANDED ON THE OLD RECORD IS NOT READ. A log from a binary that still
        # prints the mixed line reports its executor as UNKNOWN -- which is TRUE (this tool cannot
        # know whose instant that number describes) and is the rule this file already lives by:
        # prefer UNKNOWN to a plausible number.
        doc = self.report_body(
            "[ATLAS:WALL] budget_ms=1000 windows=300 sched_ms_mean=1.0 plan_ms_mean=1.0 "
            "window_ms_mean=2.0 window_ms_max=3.0 util_mean=0.002 util_max=0.003 "
            "headroom_ms_mean=998.0 exec_ms_max=0.446 exec_ms_mean=0.2551 exec_ticks=2990 "
            "threads=1 final=1\n", 300)
        for key in ("mean_ms", "max_ms", "ticks"):
            self.assertIsNone(doc["executor_tick"][key],
                              f"executor_tick.{key} must not be recoverable from [ATLAS:WALL]")

    def test_a_negative_executor_duration_is_still_an_ordering_violation(self):
        """NON_NEGATIVE_FIELDS was DERIVED from WALL_FLOATS + WALL_INTS. Taking the exec fields out
        of those tuples would have taken them out of the guard too -- silently, with no line of the
        guard appearing to change. A negative duration is impossible; the tool must still say so."""
        doc = self.report_body(
            "[ATLAS:WALL] budget_ms=1000 windows=300 sched_ms_mean=1.0 plan_ms_mean=1.0 "
            "window_ms_mean=2.0 window_ms_max=3.0 util_mean=0.002 util_max=0.003 "
            "headroom_ms_mean=998.0 threads=1 final=1\n"
            "[ATLAS:EXECWALL] owner=main clock=execution_tick final=1 exec_ms_max=0.4 "
            "exec_ms_mean=-0.2 exec_ticks=2990\n", 300)
        self.assertIn("ordering_violation", self.slugs(doc))
        self.assertIn("exec_ms_mean", " | ".join(doc["reasons"]))
        self.assertEqual(doc["result"], "INVALID")

    def test_unreadable_hard_violation_counter_is_named_not_dropped(self):
        """`busy_after_deadline=3.7` is a STATED OVERRUN in an integral counter. Dropping it to
        None keeps the report honest (it prints UNKNOWN, never 0) but leaves the run reported
        COMPLETE at exit 0 with nothing in the output naming the field that could not be read.
        Prefer UNKNOWN over a plausible zero -- and fail LOUDLY over guessing."""
        doc = self.report("fractional_counter", 300)
        self.assertEqual(doc["result"], "INVALID")
        self.assertIn("malformed_record", self.slugs(doc))
        self.assertIsNone(doc["deadline"]["busy_after_deadline"], "3.7 overruns is not a count")
        self.assertNotEqual(doc["deadline"]["status"], "PASS")
        named = [r for r in doc["reasons"] if "busy_after_deadline" in r]
        self.assertTrue(named, f"the unreadable field must be NAMED: {doc['reasons']}")

    def test_truncated_wall_record_is_invalid(self):
        """`[ATLAS:WALL] budget_ms=` -- the process died mid-line and not one field survived. That
        is a malformed log, not a heartbeat: PARTIAL would claim a valid heartbeat covers part of
        the run when nothing was parsed at all."""
        doc = self.report("truncated_wall", 300)
        self.assertEqual(doc["result"], "INVALID")
        self.assertIn("malformed_record", self.slugs(doc))
        self.cli(1, "INVALID", "--log", fixture("truncated_wall"), "--expect-windows", "300")


class ParallelContract(ReporterTestCase):
    """Atlas-owned engagement, or nothing."""

    def test_process_thread_count_does_not_prove_parallelism(self):
        """thread_noise carries nproc=32, hardware_concurrency=32, `Threads: 24`, an OpenMP
        banner and an [ATLAS:CONFIG] threads=32. `threads=` must be anchored to the WALL record,
        so every one of them is invisible."""
        doc = self.report("thread_noise", 300)
        self.assertEqual(doc["cpu_parallel"]["verdict"], "NO")
        self.assertEqual(doc["cpu_parallel"]["atlas_workers_declared"], 1)
        self.assertIsNone(doc["cpu_parallel"]["peak_active"], "no engagement counters exist")
        for stray in (32, 24, 16):
            self.assertNotIn(stray, doc["cpu_parallel"].values())

    def test_one_declared_atlas_worker_reports_parallel_no(self):
        """Today's Atlas. One worker cannot run a parallel region, so regions=0 by construction."""
        doc = self.report("heartbeat_only_288", 300)
        self.assertEqual(doc["cpu_parallel"]["atlas_workers_declared"], 1)
        self.assertEqual(doc["cpu_parallel"]["regions"], 0)
        self.assertEqual(doc["cpu_parallel"]["verdict"], "NO")

    def test_engaged_parallel_counters_report_yes(self):
        """The R3 world, simulated. Regions started, jobs completed, AND peak_active > 1."""
        doc = self.report("parallel_engaged", 300)
        par = doc["cpu_parallel"]
        self.assertEqual(par["verdict"], "YES")
        self.assertEqual(par["atlas_workers_declared"], 8)
        self.assertGreater(par["peak_active"], 1)
        self.assertGreater(par["regions"], 0)
        self.assertEqual(par["jobs_completed"], par["jobs_submitted"])
        self.assertNotEqual(doc["result"], "INVALID")

    def test_constructed_pool_without_peak_active_is_not_engagement(self):
        """A POOL IS NOT WORK. Eight workers were configured, 132 regions were entered and 4096
        jobs completed -- but peak_active_workers never exceeded 1, so every job ran serially and
        nothing was ever parallel. Spec 5.6 makes `peak_active_workers > 1` REQUIRED for YES.

        This fixture is the only one that separates `peak > 1` from `peak >= 1`: without it, a
        one-character regression turns a pool that was merely CONSTRUCTED into proof of CPU
        parallelism -- the exact inference this reporter was built to refuse -- and the suite
        stays green. Verified by mutation: `> 1` -> `>= 1` is caught here and nowhere else.
        """
        doc = self.report("parallel_pool_idle", 300)
        par = doc["cpu_parallel"]
        self.assertEqual(par["peak_active"], 1, "fixture is inert unless the pool sat idle")
        self.assertGreater(par["regions"], 0, "regions were entered")
        self.assertGreater(par["jobs_completed"], 0, "jobs did complete -- serially")
        self.assertEqual(par["verdict"], "UNKNOWN",
                         "a constructed, job-fed, never-concurrent pool is NOT engagement")
        self.assertNotEqual(doc["result"], "INVALID", "an idle pool is not a corrupt log")

    def test_a_later_clean_parallel_record_does_not_retract_an_earlier_impossible_one(self):
        """An [ATLAS:PARALLEL] record with THREE impossibilities -- 999 jobs completed of 99
        submitted, 64 peak workers of 8 configured, 0 regions with 64 active -- followed by a clean
        one. Reading only the last record lets the clean window shadow the corrupt one away and the
        run reports verdict=YES, exit 0, with not one reason line. A contradiction is not retracted
        by a later window in which it did not recur."""
        doc = self.report("parallel_shadowed_contradiction", 300)
        self.assertEqual(doc["result"], "INVALID")
        self.assertEqual(doc["cpu_parallel"]["verdict"], "INVALID",
                         "the shadowing record's counters are the ones that are engaged-looking")
        self.assertIn("parallel_counters_contradict", self.slugs(doc))
        accusations = [r for r in doc["reasons"] if r.startswith("parallel_counters_contradict")]
        self.assertEqual(len(accusations), 3, f"each impossibility is named: {accusations}")
        self.cli(1, "INVALID", "--log", fixture("parallel_shadowed_contradiction"))

    def test_contradictory_parallel_counters_are_invalid(self):
        """One declared Atlas worker cannot have started 5 parallel regions with 4 peak active.
        The counters accuse each other; the reporter reports the accusation."""
        doc = self.report("parallel_contradiction", 300)
        self.assertEqual(doc["result"], "INVALID")
        self.assertEqual(doc["cpu_parallel"]["verdict"], "INVALID")
        self.assertIn("parallel_counters_contradict", self.slugs(doc))
        self.cli(1, "INVALID", "--log", fixture("parallel_contradiction"))


class SchemaContract(ReporterTestCase):
    """The shape of the JSON is itself a guardrail."""

    def test_json_executor_has_no_budget_share_key(self):
        """The planning budget cannot be given an executor term by ACCIDENT LATER. There is no
        key it could be spelled into."""
        for name in ("heartbeat_only_288", "executor_heavy", "rounded_real_orz"):
            exec_tick = self.report(name, 300)["executor_tick"]
            for key in exec_tick:
                for banned in ("budget", "share", "util"):
                    self.assertNotIn(banned, key, f"{name}: executor_tick.{key} re-opens the door")

    def test_json_values_are_numbers_or_null_never_formatted_strings(self):
        """A formatted number in JSON is a number that has already lost its precision, and a
        string '0.000' is indistinguishable from an unmeasured field."""
        allowed = {"source", "clock", "verdict", "status", "result"}
        doc = self.report("heartbeat_only_288", 300)
        self.assertEqual(doc["schema_version"], 1)
        for reason in doc["reasons"]:
            self.assertIsInstance(reason, str)
        self.walk_leaves(doc, allowed, path="")

    def test_json_of_a_refused_log_is_still_strict_json(self):
        """NaN and Infinity are NOT JSON (RFC 8259), and `json.dumps` emits them anyway unless
        told not to. A downstream gate parsing with JS/Go/serde then chokes on the document --
        including the document that reports the FAILURE, so the gate cannot even read why it was
        refused. The reporter emits `null`, because it never let the non-finite value through."""
        path = fixture("non_finite_field")
        raw = RB.render_json(RB.build_report(path, RB.read_log(path), 300))
        for token in ("NaN", "Infinity"):
            self.assertNotIn(token, raw, f"{token} is not a JSON value")

        def refuse(literal):
            raise AssertionError(f"non-JSON constant in the document: {literal}")

        doc = json.loads(raw, parse_constant=refuse)
        self.assertEqual(doc["result"], "INVALID")
        self.assertIsNone(doc["combined_window"]["max_ms"])

    def walk_leaves(self, node, allowed, path):
        """Every leaf outside the enum/source keys must be int, float, bool or null."""
        if isinstance(node, dict):
            for key, value in node.items():
                if key != "reasons":
                    self.walk_leaves(value, allowed, f"{path}.{key}" if path else key)
            return
        leaf = path.rsplit(".", 1)[-1]
        if leaf in allowed:
            self.assertIsInstance(node, str, f"{path} is an enum/path")
            return
        self.assertIsInstance(node, (int, float, bool, type(None)),
                              f"{path}={node!r} is a formatted string, not a number")


class CommandContract(ReporterTestCase):
    """The exit codes are the only part of this a CI gate can read."""

    def test_missing_log_file_is_usage_error(self):
        """A log that is absent, and a log that is empty, are usage errors -- NOT INVALID runs.
        Exit 1 would tell a caller the planner missed its deadline."""
        self.cli(2, None, "--log", os.path.join(_FIXTURES, "does_not_exist.log"))
        with tempfile.NamedTemporaryFile(suffix=".log") as empty:
            self.cli(2, None, "--log", empty.name)

    def test_exit_codes(self):
        """The frozen table (spec 2). PARTIAL and UNKNOWN are SUCCESSFUL diagnostic parses."""
        cases = (
            (0, "COMPLETE", ("--log", fixture("final_300"), "--expect-windows", "300")),
            (0, "PARTIAL", ("--log", fixture("heartbeat_only_288"), "--expect-windows", "300")),
            (0, "UNKNOWN", ("--log", fixture("heartbeat_only_288"),)),
            (2, "PARTIAL", ("--log", fixture("heartbeat_only_288"), "--expect-windows", "300",
                            "--require-final")),
            (2, "UNKNOWN", ("--log", fixture("heartbeat_only_288"), "--require-final")),
            (1, "INVALID", ("--log", fixture("conservation_mismatch"),)),
            (1, "INVALID", ("--log", fixture("no_wall"), "--require-final")),
        )
        # None of these is a usage error, so every one still renders a verdict: a nonzero exit
        # must say WHAT it refused, not merely that it refused.
        for want_code, want_result, args in cases:
            with self.subTest(exit=want_code, result=want_result, args=args[-1]):
                self.cli(want_code, want_result, *args)

    def test_make_target_runs_the_reporter(self):
        """`make -C atlas runtime-report` is the documented entry point. A target that never
        runs the reporter is a green suite that measured nothing."""
        done = self.make(fixture("heartbeat_only_288"), "EXPECT_WINDOWS=300")
        self.assertEqual(done.returncode, 0, f"{done.stdout}{done.stderr}")
        self.assertIn("ATLAS RUNTIME BUDGET REPORT", done.stdout)
        self.assertIn("RESULT=", done.stdout)

    def test_make_target_fails_on_an_invalid_log(self):
        """Through `make`, a refused log must still refuse. The exit CODE cannot be preserved:
        GNU make collapses every nonzero recipe status to 2, so the reporter's 1 (INVALID) and its
        2 (usage) are indistinguishable through the target -- the 1-vs-2 split of the frozen exit
        table is only observable by running the reporter directly, which is what test_exit_codes
        does. What the target must guarantee, and what nothing tested before, is that an INVALID
        log NEVER exits 0 here: a CI gate reading only make's status must not see a corrupt log
        as a clean run."""
        done = self.make(fixture("conservation_mismatch"), "EXPECT_WINDOWS=300")
        self.assertNotEqual(done.returncode, 0, f"make passed a refused log:\n{done.stdout}")
        self.assertIn("RESULT=INVALID", done.stdout, "and it must say what it refused")
        usage = self.make(os.path.join(_FIXTURES, "does_not_exist.log"))
        self.assertNotEqual(usage.returncode, 0, "a missing LOG is not a clean run either")

    def make(self, log, *args):
        if shutil.which("make") is None:
            raise unittest.SkipTest("make is not installed")
        return subprocess.run(["make", "-C", _ATLAS, "runtime-report", f"LOG={log}", *args],
                              capture_output=True, text=True)


if __name__ == "__main__":
    unittest.main()
