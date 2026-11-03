#!/usr/bin/env python3
"""V5 G0-B: an HONEST large-fleet fixture, and the validator that proves it is one.

`orz-proxy_3600` and `orz-t2000` were built by concatenating the official task
file with itself. Measured, line by line:

    orz-example_1800   7200 rows   7200 unique   dup 0.0000   max_mult 1
    orz-proxy_3600    14400 rows   7200 unique   dup 0.5000   max_mult 2
    orz-t2000         14400 rows   7200 unique   dup 0.5000   max_mult 2

Every real task pair appears exactly twice. That is not a sample from the task
distribution, it is a deterministic doubling: the second half of the episode
replays the first half's goals in order, so every per-goal cache is warm by
construction and every goal is predictable. `project_orz_root_cause_final` names
it and mandates the fix: "future proxies must BOOTSTRAP-RESAMPLE real task
pairs, not duplicate". V5 §1.1 C3 forbids these instances for judgement.

The deliverable of this node is not the fixture. It is the VALIDATOR: the thing
that would have caught the artifact. Its most important test is that it rejects
`orz-proxy_3600`.

Run: python3 tests/bootstrap_proxy_test.py
"""
from __future__ import annotations

import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "scripts"))

import lorr_instance as li           # noqa: E402
import make_bootstrap_proxy as mbp   # noqa: E402

GAME = os.path.join(ROOT, "example_problems", "game.domain")
SRC_JSON = os.path.join(GAME, "orz-example_1800.json")


# --------------------------------------------------------------------------- #
# lorr_instance: the shared readers, extracted so a third copy of parse_agents
# does not exist.
# --------------------------------------------------------------------------- #
def test_count_file_round_trip():
    with tempfile.TemporaryDirectory() as d:
        p = os.path.join(d, "a.agents")
        li.write_agents(p, [7, 11, 13])
        assert li.parse_agents(p) == [7, 11, 13]

        t = os.path.join(d, "a.tasks")
        li.write_tasks(t, [(1, 2), (3, 4), (5, 6)])
        assert li.parse_tasks(t) == [(1, 2), (3, 4), (5, 6)]


def test_a_count_line_that_lies_is_an_error():
    with tempfile.TemporaryDirectory() as d:
        p = os.path.join(d, "bad.agents")
        with open(p, "w") as f:
            f.write("# version for LoRR 2026\n3\n1\n2\n")
        try:
            li.parse_agents(p)
        except ValueError:
            return
        raise AssertionError("a wrong count line must be rejected, not trusted")


def test_the_source_instance_parses_and_is_internally_consistent():
    inst = li.load_instance(SRC_JSON)
    assert inst.team_size == 1800
    assert len(inst.starts) == 1800
    assert len(set(inst.starts)) == 1800          # robots may not overlap
    assert len(inst.tasks) == 7200
    assert all(len(c) == 2 for c in inst.tasks)   # every task is a 2-errand chain
    assert inst.agent_counter == 3                # NOT the loader default of 10
    assert inst.agent_size == 1.0


def test_the_component_of_the_official_starts_contains_every_endpoint():
    inst = li.load_instance(SRC_JSON)
    comp = li.component_of(inst.walkable, inst.rows, inst.cols, inst.starts[0])
    assert all(s in comp for s in inst.starts)
    endpoints = {c for chain in inst.tasks for c in chain}
    assert endpoints <= comp                       # source unreachable rate == 0


# --------------------------------------------------------------------------- #
# The validator. Its job is to reject the artifact.
# --------------------------------------------------------------------------- #
def test_the_validator_accepts_the_official_instance_against_itself():
    inst = li.load_instance(SRC_JSON)
    report = mbp.validate(inst, inst)
    assert report.ok, report.failures


def test_the_validator_REJECTS_orz_proxy_3600_as_a_deterministic_doubling():
    src = li.load_instance(SRC_JSON)
    bad = li.load_instance(os.path.join(GAME, "orz-proxy_3600.json"))
    report = mbp.validate(src, bad)
    assert not report.ok
    assert any("doubling" in f for f in report.failures), report.failures


def test_the_validator_REJECTS_orz_t2000_on_supply_AND_doubling():
    src = li.load_instance(SRC_JSON)
    bad = li.load_instance(os.path.join(GAME, "orz-t2000.json"))
    report = mbp.validate(src, bad)
    assert not report.ok
    # 14400 tasks for 2000 robots is 7.2 per robot against the source's 4.0.
    assert any("tasks per robot" in f for f in report.failures), report.failures
    assert any("doubling" in f for f in report.failures), report.failures


def test_the_validator_catches_a_start_outside_the_component():
    src = li.load_instance(SRC_JSON)
    broken = src.replace(starts=[1] + list(src.starts[1:]))   # cell 1 is a wall
    report = mbp.validate(src, broken)
    assert not report.ok
    assert any("walkable" in f or "component" in f for f in report.failures)


def test_the_validator_catches_a_task_endpoint_not_drawn_from_the_source():
    src = li.load_instance(SRC_JSON)
    invented = (src.tasks[0][0], src.tasks[1][1])   # a pair that never occurs
    broken = src.replace(tasks=[invented] + list(src.tasks[1:]))
    report = mbp.validate(src, broken)
    assert not report.ok
    assert any("not drawn from the source pool" in f for f in report.failures)


# --------------------------------------------------------------------------- #
# The generator.
# --------------------------------------------------------------------------- #
def test_bootstrap_draws_whole_pairs_with_replacement():
    pool = [(1, 2), (3, 4), (5, 6), (7, 8)]
    got = mbp.bootstrap_tasks(pool, 12, seed=1234)
    assert len(got) == 12
    assert set(got) <= set(pool)                  # never an invented pair
    assert len(set(got)) > 1                      # not a degenerate constant draw
    # With replacement: multiplicities vary. A deterministic doubling would give
    # exactly one distinct multiplicity, which is the artifact this node exists
    # to eliminate.
    mult = {}
    for t in got:
        mult[t] = mult.get(t, 0) + 1
    assert len(set(mult.values())) >= 2


def test_bootstrap_preserves_the_joint_not_just_the_marginals():
    """Resampling pickups and drops independently would keep both marginals and
    destroy the travel-length distribution. Whole pairs, always."""
    pool = [(0, 100), (1, 101), (2, 102)]
    got = mbp.bootstrap_tasks(pool, 300, seed=7)
    for pickup, drop in got:
        assert drop - pickup == 100


def test_the_generator_is_deterministic_in_its_seed():
    pool = [(i, i + 50) for i in range(40)]
    a = mbp.bootstrap_tasks(pool, 100, seed=99)
    b = mbp.bootstrap_tasks(pool, 100, seed=99)
    c = mbp.bootstrap_tasks(pool, 100, seed=100)
    assert a == b
    assert a != c


def test_extended_starts_are_prefix_nested_distinct_and_walkable():
    inst = li.load_instance(SRC_JSON)
    comp = li.component_of(inst.walkable, inst.rows, inst.cols, inst.starts[0])
    starts = mbp.extend_starts(inst.starts, comp, 2400, seed=5)
    assert len(starts) == 2400
    assert starts[:1800] == list(inst.starts)     # prefix-nested: a ladder
    assert len(set(starts)) == 2400               # robots may not overlap
    assert all(s in comp for s in starts)


def test_shrinking_the_fleet_is_a_strict_prefix():
    inst = li.load_instance(SRC_JSON)
    comp = li.component_of(inst.walkable, inst.rows, inst.cols, inst.starts[0])
    starts = mbp.extend_starts(inst.starts, comp, 900, seed=5)
    assert starts == list(inst.starts[:900])


def test_a_generated_fixture_passes_its_own_validator():
    src = li.load_instance(SRC_JSON)
    fixture = mbp.build(src, agents=3600, seed=20260710)
    report = mbp.validate(src, fixture)
    assert report.ok, report.failures
    assert fixture.team_size == 3600
    # tasks per robot preserved: 7200/1800 == 4.0
    assert len(fixture.tasks) == 14400
    assert fixture.agent_counter == src.agent_counter
    assert fixture.delay_config == src.delay_config


def test_a_generated_fixture_is_not_a_doubling_even_at_exactly_2x():
    """The trap: 3600 robots needs 14400 tasks, exactly twice the source pool.
    A lazy generator concatenates. A bootstrap does not."""
    src = li.load_instance(SRC_JSON)
    fixture = mbp.build(src, agents=3600, seed=20260710)
    mult = {}
    for t in fixture.tasks:
        mult[t] = mult.get(t, 0) + 1
    assert len(set(mult.values())) >= 3, sorted(set(mult.values()))
    assert max(mult.values()) > 2
    assert len(set(fixture.tasks)) < len(src.tasks)   # some pairs never drawn


def test_the_report_carries_its_own_provenance():
    src = li.load_instance(SRC_JSON)
    fixture = mbp.build(src, agents=3600, seed=20260710)
    report = mbp.validate(src, fixture, seed=20260710)
    assert report.stats["seed"] == 20260710
    assert 0.0 < report.stats["duplicate_rate"] < 1.0
    assert report.stats["unreachable_rate"] == 0.0
    assert report.stats["tasks_per_robot"] == 4.0


def test_the_marginal_bound_is_calibrated_against_bootstrap_noise():
    """A fixed TV threshold on a 3,850-tile histogram of 7,200 tasks measures
    multinomial noise, not drift. The bound is the null band of independent
    bootstrap draws, exactly as the harness calibrates its task-delta floor."""
    src = li.load_instance(SRC_JSON)
    fixture = mbp.build(src, agents=3600, seed=20260710)
    report = mbp.validate(src, fixture, seed=20260710)
    for k in ("tv_pickup", "tv_drop", "ks"):
        band = report.stats[f"null_{k}"]
        got = report.stats[{"tv_pickup": "region_tv_pickup",
                            "tv_drop": "region_tv_drop",
                            "ks": "travel_ks"}[k]]
        assert band > 0.0, f"a null band of zero cannot bound anything: {k}"
        assert got <= mbp._NULL_SLACK * band, (k, got, band)


def test_a_zero_marginal_distance_is_the_ARTIFACTS_fingerprint_not_a_virtue():
    """A x2 doubling has the SAME normalised histogram as its source, so its TV
    is exactly 0 and its KS is exactly 0. A validator that only bounds these
    from above would wave the artifact straight through -- which is why the
    multiplicity check, not the distributional one, is what rejects it."""
    src = li.load_instance(SRC_JSON)
    bad = li.load_instance(os.path.join(GAME, "orz-proxy_3600.json"))
    rep = mbp.validate(src, bad)
    assert rep.stats["region_tv_pickup"] == 0.0
    assert rep.stats["travel_ks"] == 0.0
    assert rep.stats["distinct_multiplicities"] == 1
    assert not rep.ok and any("doubling" in f for f in rep.failures)

    good = mbp.build(src, agents=3600, seed=20260710)
    grep = mbp.validate(src, good, seed=20260710)
    assert grep.stats["region_tv_pickup"] > 0.0   # a real sample wanders
    assert grep.stats["distinct_multiplicities"] >= 3
    assert grep.ok, grep.failures


if __name__ == "__main__":
    failures = 0
    for name, fn in sorted(globals().items()):
        if not name.startswith("test_") or not callable(fn):
            continue
        try:
            fn()
            print(f"  ok   {name}")
        except Exception as exc:  # noqa: BLE001 - a test report, not a library
            failures += 1
            print(f"  FAIL {name}: {exc}")
    print(f"\nbootstrap_proxy_test: {failures} failure(s)")
    sys.exit(1 if failures else 0)
