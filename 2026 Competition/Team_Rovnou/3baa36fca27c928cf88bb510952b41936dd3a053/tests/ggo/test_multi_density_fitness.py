"""OF-0d RED-first tests (docs/OFFLINE_ANNEAL_SMALLMAP_PLAN.md §3 OF-0d).

Multi-density fitness: theta is scored over a (density x seed) CRN grid
instead of a single problem. Pure-math seams are tested by monkeypatching
evaluate.run_one -- no ./build/lifelong subprocess (dependency-free python,
the tests/ggo convention).

Pre-registered gate honored here: the SINGLE-density path must produce
values identical to the shipped fitness() (regression: none), so
fitness_multi([p], ...) with no baselines is formula-equal to fitness(p).
Aggregation across densities divides each density's mean by its PAIRED
baseline mean (same (density, seed) CRN grid, denominator aggregated
before division -- a fixed constant per density across all thetas, so it
cannot introduce per-theta ratio bias) and equal-weights densities;
without this, raw task counts let one density dominate the mean.
EngageError becomes penalize-continue in eval_theta (previously it
propagated through future.result() and killed the generation loop).
"""
import os
import sys
import tempfile

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "scripts", "ggo"))
import evaluate  # noqa: E402
import optimize  # noqa: E402

REPO = os.path.join(os.path.dirname(__file__), "..", "..")


def _fake_run_one(table, calls=None):
    """run_one stand-in returning table[(problem, seed)] tasks."""
    def fake(problem, out_path, ticks=3000, agents=None, seed=1, wfile=None,
             lam=None, fwkeep=True, mem_cap_mb=0, budget_probe=False):
        if calls is not None:
            calls.append({"problem": problem, "seed": seed, "out": out_path})
        return {"tasks": table[(problem, seed)], "loaded": wfile is not None,
                "fw_skipped": 0, "live_pricing": 1, "wall_s": 0.0, "makespan": 0}
    return fake


# t1: density aliases resolve to the OF-0c artifacts; legacy aliases intact.
def test_density_aliases():
    for n in (100, 200, 333):
        p = evaluate.resolve_problem_path(f"maze_{n}")
        assert p.endswith(f"maze.domain/maze-proxy_{n}.json"), p
        assert os.path.exists(os.path.join(REPO, p)), p
    assert evaluate.resolve_problem_path("maze").endswith("maze-example_40.json")
    assert evaluate.resolve_problem_path("/x/y.json") == "/x/y.json"


# t2: single-density fitness_multi (no baselines) == shipped fitness(),
# including the behavioral-collapse FLOOR trigger.
def test_single_density_equivalence():
    table = {("p1", 1): 100, ("p1", 2): 110, ("p1", 3): 96}
    orig = evaluate.run_one
    evaluate.run_one = _fake_run_one(table)
    try:
        with tempfile.TemporaryDirectory() as d:
            old = evaluate.fitness("p1", [1, 2, 3], d, floor_tasks=50)
            new = evaluate.fitness_multi(["p1"], [1, 2, 3], d, floors=[50])
            assert new == old
            # collapse: one seed under the floor -> FLOOR in both.
            table[("p1", 2)] = 5
            old_f = evaluate.fitness("p1", [1, 2, 3], d, floor_tasks=50)
            new_f = evaluate.fitness_multi(["p1"], [1, 2, 3], d, floors=[50])
            assert old_f == evaluate.FLOOR_FITNESS
            assert new_f == evaluate.FLOOR_FITNESS
    finally:
        evaluate.run_one = orig


# t3: multi-density RAW aggregation = mean of per-density means (equal
# density weighting even if magnitudes differ).
def test_multi_density_raw():
    table = {("a", 1): 100, ("a", 2): 120, ("b", 1): 30, ("b", 2): 50}
    orig = evaluate.run_one
    evaluate.run_one = _fake_run_one(table)
    try:
        with tempfile.TemporaryDirectory() as d:
            fit = evaluate.fitness_multi(["a", "b"], [1, 2], d)
    finally:
        evaluate.run_one = orig
    assert abs(fit - (-(110 + 40) / 2)) < 1e-12


# t4: PAIRED-baseline normalization: per-density mean / baseline mean,
# densities equal-weighted. means (110, 45) over baselines (100, 50)
# -> mean(1.1, 0.9) = 1.0 -> fitness -1.0.
def test_multi_density_normalized():
    table = {("a", 1): 100, ("a", 2): 120, ("b", 1): 40, ("b", 2): 50}
    orig = evaluate.run_one
    evaluate.run_one = _fake_run_one(table)
    try:
        with tempfile.TemporaryDirectory() as d:
            fit = evaluate.fitness_multi(["a", "b"], [1, 2], d,
                                         baselines=[100.0, 50.0])
    finally:
        evaluate.run_one = orig
    assert abs(fit - (-1.0)) < 1e-12


# t5: per-density floors -- a collapse in ANY density floors the theta.
def test_multi_density_floor():
    table = {("a", 1): 100, ("b", 1): 4}
    orig = evaluate.run_one
    evaluate.run_one = _fake_run_one(table)
    try:
        with tempfile.TemporaryDirectory() as d:
            fit = evaluate.fitness_multi(["a", "b"], [1], d, floors=[50, 20])
    finally:
        evaluate.run_one = orig
    assert fit == evaluate.FLOOR_FITNESS


# t6: degenerate baseline is LOUD (ValueError), not a silent 0.0 -- the
# delta_pct degeneracy must not leak into fitness.
def test_degenerate_baseline_raises():
    table = {("a", 1): 100, ("b", 1): 90}
    orig = evaluate.run_one
    evaluate.run_one = _fake_run_one(table)
    try:
        with tempfile.TemporaryDirectory() as d:
            try:
                evaluate.fitness_multi(["a", "b"], [1], d, baselines=[100.0, 0.0])
                assert False, "expected ValueError"
            except ValueError:
                pass
    finally:
        evaluate.run_one = orig


# t7: output paths are unique across the whole (density, seed) grid and
# stay inside workdir (parallel-safe: no path race between densities).
def test_out_path_uniqueness():
    table = {(p, s): 10 for p in ("a", "b", "c") for s in (1, 2)}
    calls = []
    orig = evaluate.run_one
    evaluate.run_one = _fake_run_one(table, calls)
    try:
        with tempfile.TemporaryDirectory() as d:
            evaluate.fitness_multi(["a", "b", "c"], [1, 2], d, tag="g0_7")
            outs = [c["out"] for c in calls]
            assert len(outs) == 6
            assert len(set(outs)) == 6
            assert all(o.startswith(d) for o in outs)
            assert all("g0_7" in os.path.basename(o) for o in outs)
    finally:
        evaluate.run_one = orig


# t8: EngageError is penalize-continue in eval_theta (returns FLOOR, does
# not propagate -- previously it crashed the generation loop through
# future.result()).
def test_engage_error_penalize_continue():
    orig_theta_to_w = optimize.theta_to_w
    orig_fitness = evaluate.fitness

    def boom(*a, **k):
        raise evaluate.EngageError("field did not engage")

    optimize.theta_to_w = lambda *a, **k: None
    evaluate.fitness = boom
    try:
        with tempfile.TemporaryDirectory() as d:
            cfg = {"workdir": d, "template": None, "rows": 0, "cols": 0,
                   "cells": 0, "ticks": 300, "agents": None, "fwkeep": True,
                   "floor_tasks": 0, "mem_cap_mb": 0, "problems": ["p1"],
                   "problem": "p1"}
            x = [1.0] * (optimize.FIELD_DIM + 1)
            fit = optimize.eval_theta(x, cfg, [1], "t8")
            assert fit == evaluate.FLOOR_FITNESS
    finally:
        optimize.theta_to_w = orig_theta_to_w
        evaluate.fitness = orig_fitness


# t9 (review MAJOR): a baseline seed that exhausts its InfraError retries
# must FAIL LOUDLY, never contribute a silent 0 to the mean -- a deflated
# denominator inflates that density's ratio for EVERY theta (1 dropped
# holdout seed of 24 = +4.35% = a false GATE pass on its own).
def test_baseline_seed_drop_raises():
    orig = evaluate.run_one

    def flaky(problem, out_path, ticks=3000, agents=None, seed=1, wfile=None,
              lam=None, fwkeep=True, mem_cap_mb=0, budget_probe=False):
        if seed == 2:
            raise evaluate.InfraError("persistent crash")
        return {"tasks": 100, "loaded": False, "fw_skipped": -1,
                "live_pricing": -1, "wall_s": 0.0, "makespan": 0}

    evaluate.run_one = flaky
    try:
        with tempfile.TemporaryDirectory() as d:
            cfg = {"workdir": d, "ticks": 300, "agents": None,
                   "mem_cap_mb": 0, "problem": "p1"}
            try:
                optimize.baseline_tasks(cfg, [1, 2, 3])
                assert False, "expected InfraError"
            except evaluate.InfraError:
                pass
    finally:
        evaluate.run_one = orig


# t10 (review concurrency): seed-variant input JSONs embed the pid, so two
# concurrent optimize PROCESSES with identical tags/seeds cannot share (and
# race-delete) the same variant file next to the base problem JSON.
def test_variant_path_is_process_unique():
    base = os.path.join(REPO, "example_problems/maze.domain/maze-example_40.json")
    v = evaluate.prepare_problem_input(base, "/tmp/eval_g0_0_d0_s1.json", 1)
    try:
        assert f"_p{os.getpid()}_" in os.path.basename(v), v
        assert (os.path.abspath(os.path.dirname(v))
                == os.path.abspath(os.path.dirname(base)))
    finally:
        evaluate.cleanup_problem_input(v, base)
    assert not os.path.exists(v)


# t11: --problems argument parsing fails loudly on degenerate values
# (',' -> empty list, '' -> falsy) instead of an IndexError far away.
def test_parse_problems_arg():
    assert optimize.parse_problems_arg("maze", None) == ["maze"]
    assert optimize.parse_problems_arg(None, "a,b") == ["a", "b"]
    assert optimize.parse_problems_arg(None, "a") == ["a"]
    for bad in (",", ""):
        try:
            optimize.parse_problems_arg(None, bad)
            assert False, f"expected SystemExit for {bad!r}"
        except SystemExit:
            pass


# t12: per-pool floors -- validation/holdout floors derive from THEIR pool's
# paired baselines, same 20% rule as train (review: floors were train-frozen
# while baselines were re-paired).
def test_pool_floors():
    assert optimize.pool_floors([100.0, 50.0]) == [20, 10]
    assert optimize.pool_floors([4.0]) == [0]  # <5 -> floor disabled (shipped rule)


def main():
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
    print(f"test_multi_density_fitness: {len(fns)}/{len(fns)} passed")


if __name__ == "__main__":
    main()
