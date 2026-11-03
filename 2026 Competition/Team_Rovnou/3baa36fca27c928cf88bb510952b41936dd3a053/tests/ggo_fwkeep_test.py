#!/usr/bin/env python3
"""Regression tests for GGO arm-B/arm-P fw_keep wiring."""
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
GGO_DIR = os.path.join(ROOT, "scripts", "ggo")
sys.path.insert(0, GGO_DIR)

import evaluate  # noqa: E402
import optimize  # noqa: E402


def test_arm_engagement_distinguishes_repair_from_live_pricing():
    arm_b = (
        "[GUIDE_BAKE] load=ok bucket=0\n"
        "[GUIDE_BAKE] tick=0 static=1 fw_skipped=0 live_pricing=1\n"
    )
    assert evaluate.verify_engagement(arm_b, treatment=True, fwkeep=True) == {
        "loaded": True,
        "fw_skipped": 0,
        "live_pricing": 1,
    }

    arm_p = (
        "[GUIDE_BAKE] load=ok bucket=0\n"
        "[GUIDE_BAKE] tick=0 static=1 fw_skipped=0 live_pricing=0\n"
    )
    assert evaluate.verify_engagement(arm_p, treatment=True, fwkeep=False) == {
        "loaded": True,
        "fw_skipped": 0,
        "live_pricing": 0,
    }

    for bad in (
        "[GUIDE_BAKE] load=ok\n[GUIDE_BAKE] fw_skipped=1 live_pricing=0\n",
        "[GUIDE_BAKE] load=ok\n[GUIDE_BAKE] fw_skipped=0 live_pricing=1\n",
    ):
        try:
            evaluate.verify_engagement(bad, treatment=True, fwkeep=False)
        except evaluate.EngageError:
            pass
        else:
            raise AssertionError("arm P accepted a broken repair/pricing log")


def test_fitness_forwards_fwkeep_false():
    calls = []
    original_run_one = evaluate.run_one

    def fake_run_one(problem, out_path, ticks=3000, agents=None, seed=1,
                     wfile=None, lam=None, fwkeep=True, mem_cap_mb=0,
                     budget_probe=False):
        calls.append(fwkeep)
        return {"tasks": 100 + seed}

    evaluate.run_one = fake_run_one
    try:
        score = evaluate.fitness(
            "random", [1, 2], tempfile.gettempdir(), wfile="field.w",
            lam=17, fwkeep=False)
    finally:
        evaluate.run_one = original_run_one

    assert calls == [False, False]
    assert score == -101.5


def test_optimize_eval_theta_uses_cfg_fwkeep_false():
    calls = []
    original_fitness = optimize.evaluate.fitness
    original_theta_to_w = optimize.theta_to_w

    def fake_theta_to_w(x, template, rows, cols, cells, out_w):
        assert out_w.endswith("theta_armP.w")

    def fake_fitness(problem, seeds, workdir, ticks=3000, agents=None,
                     wfile=None, lam=None, fwkeep=True, floor_tasks=0,
                     mem_cap_mb=0, tag="e"):
        calls.append(fwkeep)
        return -123

    cfg = {
        "problem": "random",
        "template": [],
        "rows": 1,
        "cols": 1,
        "cells": [0],
        "workdir": tempfile.gettempdir(),
        "ticks": 100,
        "agents": None,
        "floor_tasks": 0,
        "mem_cap_mb": 0,
        "fwkeep": False,
    }

    optimize.evaluate.fitness = fake_fitness
    optimize.theta_to_w = fake_theta_to_w
    try:
        score = optimize.eval_theta([1.0] * optimize.DIM, cfg, [7], "armP")
    finally:
        optimize.evaluate.fitness = original_fitness
        optimize.theta_to_w = original_theta_to_w

    assert calls == [False]
    assert score == -123


if __name__ == "__main__":
    test_arm_engagement_distinguishes_repair_from_live_pricing()
    test_fitness_forwards_fwkeep_false()
    test_optimize_eval_theta_uses_cfg_fwkeep_false()
    print("ggo_fwkeep_test: OK")
