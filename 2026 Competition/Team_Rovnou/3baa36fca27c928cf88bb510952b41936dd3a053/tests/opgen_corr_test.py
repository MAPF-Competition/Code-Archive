#!/usr/bin/env python3
"""Unit test for scripts/opgen_corr.py (OP1 correlation gate computer).

docs/OP_TRACK_PLAN.md OP1 / C1: the gate is a MULTI-WINDOW/COMPOUNDING
correlation -- "does maximizing an objective over an episode raise realized
completions". opgen_corr.py consumes the planner's [OPGEN] dump (one row per
candidate op-block per episode) and computes, per objective form, the
per-episode Spearman rank-correlation between the form's value across the K
candidates and each candidate's realized throughput, averaged over episodes.

Dependency-free (no scipy/pytest), assert-based -- the framework-free test
idiom of this repo. Run: `python3 tests/opgen_corr_test.py`.
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))
import opgen_corr as oc  # noqa: E402

FAILS = []


def check(cond, msg):
    if not cond:
        FAILS.append(msg)
        sys.stderr.write("FAIL: " + msg + "\n")


def approx(a, b, eps=1e-9):
    return a is not None and abs(a - b) <= eps


# Two episodes, 3 candidates each. realized = [1,2,3] (same order per ep).
#   up   : monotone increasing with realized  -> Spearman +1
#   mid  : ranks [1,3,2] vs realized [1,2,3]   -> Spearman +0.5
#   down : monotone decreasing                 -> Spearman -1
#   flat : constant                            -> undefined (skipped)
LOG = """
noise line, not an OPGEN row
[Knobs] epibt=on
[OPGEN] ep=1 cand=0 up=10 mid=10 down=30 flat=5 realized=1
[OPGEN] ep=1 cand=1 up=20 mid=30 down=20 flat=5 realized=2
[OPGEN] ep=1 cand=2 up=30 mid=20 down=10 flat=5 realized=3
[OPGEN] ep=2 cand=0 up=100 mid=1 down=9 flat=8 realized=1
[OPGEN] ep=2 cand=1 up=200 mid=3 down=6 flat=8 realized=2
[OPGEN] ep=2 cand=2 up=300 mid=2 down=3 flat=8 realized=3
[OPGEN] garbage row without required keys
"""


def test_parse():
    rows = oc.parse_lines(LOG)
    check(len(rows) == 6, "parse should yield 6 valid OPGEN rows, got %d" % len(rows))
    check(rows[0]["ep"] == 1 and rows[0]["cand"] == 0, "first row ep/cand")
    check(approx(rows[0]["up"], 10.0), "first row up value")
    check(approx(rows[0]["realized"], 1.0), "first row realized value")


def test_spearman_primitive():
    # Exact hand-computed cases.
    check(approx(oc.spearman([1, 2, 3], [1, 2, 3]), 1.0), "spearman +1")
    check(approx(oc.spearman([1, 2, 3], [3, 2, 1]), -1.0), "spearman -1")
    check(approx(oc.spearman([1, 3, 2], [1, 2, 3]), 0.5), "spearman 0.5")
    check(oc.spearman([5, 5, 5], [1, 2, 3]) is None, "constant -> None")
    check(oc.spearman([1, 2], [1, 2]) is None, "n<3 -> None (2-point rank corr meaningless)")


def test_correlations():
    rows = oc.parse_lines(LOG)
    corr = oc.correlations(rows, realized_key="realized")
    check(approx(corr.get("up"), 1.0), "up mean rho == +1.0, got %r" % corr.get("up"))
    check(approx(corr.get("mid"), 0.5), "mid mean rho == +0.5, got %r" % corr.get("mid"))
    check(approx(corr.get("down"), -1.0), "down mean rho == -1.0, got %r" % corr.get("down"))
    check(corr.get("flat") is None, "flat undefined -> None, got %r" % corr.get("flat"))
    check("ep" not in corr and "cand" not in corr and "realized" not in corr,
          "meta keys excluded from forms")


def test_gate():
    rows = oc.parse_lines(LOG)
    corr = oc.correlations(rows, realized_key="realized")
    g = oc.gate(corr, threshold=0.4)
    check(g.get("up") is True, "up passes gate 0.4")
    check(g.get("mid") is True, "mid (0.5) passes gate 0.4")
    check(g.get("down") is False, "down fails gate")
    check(g.get("flat") is False, "flat (None) fails gate")
    check(oc.any_pass(corr, threshold=0.4) is True, "at least one form passes")
    check(oc.any_pass(corr, threshold=0.99) is True, "up (rho=1.0) passes 0.99")
    check(oc.any_pass(corr, threshold=1.01) is False, "nothing passes above rho=1.0")


def test_empty_and_malformed():
    check(oc.parse_lines("") == [], "empty -> no rows")
    check(oc.correlations([], realized_key="realized") == {}, "no rows -> empty corr")
    # single-candidate episode: correlation undefined, must not crash
    one = oc.parse_lines("[OPGEN] ep=9 cand=0 up=1 realized=1\n")
    check(oc.correlations(one, realized_key="realized").get("up") is None,
          "single-candidate episode -> undefined")
    score = oc.parse_lines("[OPGEN_SCORE] ep=3 cand=2 block=10 tput2=20 realized=4\n")
    check(len(score) == 1 and score[0]["ep"] == 3 and score[0]["cand"] == 2,
          "OPGEN_SCORE row parses like OPGEN")
    check(approx(score[0]["tput2"], 20.0), "OPGEN_SCORE tput2 value")


# --- OP1 non-circular gate: multi-window CUMULATIVE margin -----------------
# The correlation of throughput_aligned with realized completions is circular
# (the objective IS a function of the proxy). The load-bearing, non-circular
# gate is: does the compounding objective's committed policy beat the block
# baseline in CUMULATIVE completions over N windows? objective_correlation_test
# emits [OPGEN_MW] scenario=<> obj=<> K=<> cumulative=<> for that.
MW_LOG = """
[OPGEN_MW] scenario=door obj=block K=8 cumulative=100.0
[OPGEN_MW] scenario=door obj=tput K=8 cumulative=130.0
[OPGEN_MW] scenario=door obj=block K=32 cumulative=110.0
[OPGEN_MW] scenario=door obj=tput K=32 cumulative=150.0
[OPGEN_MW] scenario=junction obj=block K=8 cumulative=200.0
[OPGEN_MW] scenario=junction obj=tput K=8 cumulative=195.0
"""


def test_parse_mw():
    mw = oc.parse_mw(MW_LOG)
    check(len(mw) == 6, "parse_mw 6 rows, got %d" % len(mw))
    check(mw[0]["scenario"] == "door" and mw[0]["obj"] == "block", "mw first row keys")
    check(mw[0]["K"] == 8 and approx(mw[0]["cumulative"], 100.0), "mw first row values")


def test_margin_gate():
    mw = oc.parse_mw(MW_LOG)
    margins = oc.mw_margins(mw, baseline="block", compounding="tput")
    # door: (130-100 + 150-110)/2 = 35 ; junction: (195-200)/1 = -5
    check(approx(margins.get("door"), 35.0), "door mean margin 35, got %r" % margins.get("door"))
    check(approx(margins.get("junction"), -5.0),
          "junction mean margin -5, got %r" % margins.get("junction"))
    g = oc.margin_gate(margins, threshold=0.0)
    check(g.get("door") is True, "door margin passes")
    check(g.get("junction") is False, "junction margin fails")


def main():
    test_parse()
    test_spearman_primitive()
    test_correlations()
    test_gate()
    test_empty_and_malformed()
    test_parse_mw()
    test_margin_gate()
    if FAILS:
        sys.stderr.write("opgen_corr_test: %d FAILED\n" % len(FAILS))
        return 1
    print("opgen_corr_test: all checks passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
