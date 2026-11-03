#!/usr/bin/env python3
"""V5 G0-B: an honest large-fleet fixture, and the validator that proves it is one.

`orz-proxy_3600` and `orz-t2000` were made by concatenating the official task
file with itself. Measured line by line:

    orz-example_1800   7200 rows   7200 unique   dup 0.0000   max_mult 1
    orz-proxy_3600    14400 rows   7200 unique   dup 0.5000   max_mult 2
    orz-t2000         14400 rows   7200 unique   dup 0.5000   max_mult 2

Every real pair appears exactly twice. That is not a sample from the task
distribution; it is a deterministic doubling. The second half of the episode
replays the first half's goals in file order, so every per-goal cache is warm by
construction and every goal is predictable — and the artifact is confounded with
the PIBT depth clip in the one K-ladder that used it.
`project_orz_root_cause_final` mandates the fix: bootstrap-resample real task
pairs, never duplicate them.

WHOLE PAIRS, with replacement. Resampling pickups and drops independently would
preserve both marginals and destroy the travel-length distribution, which is the
joint. Agent count is the only knob; starts stay prefix-nested so the ladder is
comparable rung to rung.

THE DELIVERABLE IS THE VALIDATOR. A fixture is one artifact; the thing that
would have caught this one is reusable. `validate()` rejects the existing
proxies, and `tests/bootstrap_proxy_test.py` asserts that it does.

    python3 scripts/make_bootstrap_proxy.py \\
        --src example_problems/game.domain/orz-example_1800.json \\
        --agents 3600 --seed 20260710
    python3 scripts/make_bootstrap_proxy.py --self-test
"""
from __future__ import annotations

import argparse
import json
import os
import sys
from bisect import bisect_right
from collections import Counter
from dataclasses import dataclass, field

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import lorr_instance as li  # noqa: E402


# --------------------------------------------------------------------------- #
# Generation
# --------------------------------------------------------------------------- #
def bootstrap_tasks(pool, n, seed):
    """Draws `n` task chains i.i.d. with replacement from `pool`.

    Whole chains, never re-mixed endpoints: the travel-length distribution lives
    in the joint, and a fixture that keeps only the marginals would look right on
    every histogram and be wrong about the thing that drives throughput.
    """
    if not pool:
        raise ValueError("empty task pool")
    rng = li.SplitMix64(seed)
    return [tuple(pool[rng.below(len(pool))]) for _ in range(n)]


def extend_starts(official, component, n, seed):
    """`n` distinct starts: the official ones as a PREFIX, then sampled cells.

    Prefix-nesting makes the fleet ladder nested, so a K-sweep varies exactly one
    thing. Shrinking is a strict prefix of the official order.
    """
    if n <= len(official):
        return list(official[:n])
    used = set(official)
    free = sorted(c for c in component if c not in used)
    if len(free) < n - len(official):
        raise ValueError(
            f"component has {len(free)} free cells, need {n - len(official)}")
    rng = li.SplitMix64(seed ^ 0x5EED)
    picked = []
    # Partial Fisher-Yates over the sorted free list: deterministic, no rejection
    # loop, and no bias toward low cell ids (a plain `free[rng.below(len(free))]`
    # with re-draws on collision would still be correct but is slow at 10k).
    for i in range(n - len(official)):
        j = i + rng.below(len(free) - i)
        free[i], free[j] = free[j], free[i]
        picked.append(free[i])
    return list(official) + picked


def build(src, agents, seed):
    """Returns an in-memory Instance: the source, resampled to `agents` robots."""
    comp = li.component_of(src.walkable, src.rows, src.cols, src.starts[0])
    tasks_per_robot = len(src.tasks) / src.team_size
    n_tasks = round(tasks_per_robot * agents)
    base = src.name.split("-")[0]
    return src.replace(
        name=f"{base}-boot_{agents}",
        starts=extend_starts(src.starts, comp, agents, seed),
        tasks=bootstrap_tasks(list(src.tasks), n_tasks, seed),
        team_size=agents,
    )


# --------------------------------------------------------------------------- #
# Validation — the deliverable
# --------------------------------------------------------------------------- #
# Region grid for the marginal comparison. On orz900d, tile 16 gives ~3,850
# tiles for 7,200 tasks -- about two tasks per tile -- so the total variation
# between ANY two samples of the same distribution is dominated by multinomial
# noise. A fixed threshold there measures nothing.
_TILE = 32
# The null band is CALIBRATED, not guessed: draw independent bootstrap samples
# of the same size from the source pool and see how far they wander. A fixture
# must land inside that band. This mirrors the A/A calibration discipline the
# harness already applies to task deltas.
_NULL_DRAWS = 5
_NULL_SLACK = 1.5   # allow the fixture to be 1.5x the worst null draw
_TV_FLOOR = 0.01    # ...but never demand tighter than this on a tiny pool


@dataclass
class Report:
    ok: bool = True
    failures: list = field(default_factory=list)
    stats: dict = field(default_factory=dict)

    def fail(self, msg):
        self.ok = False
        self.failures.append(msg)


def _region_hist(cells, cols, tile):
    h = Counter()
    for c in cells:
        r, col = divmod(c, cols)
        h[(r // tile, col // tile)] += 1
    total = sum(h.values()) or 1
    return {k: v / total for k, v in h.items()}


def _total_variation(a, b):
    keys = set(a) | set(b)
    return 0.5 * sum(abs(a.get(k, 0.0) - b.get(k, 0.0)) for k in keys)


def _manhattan(chain, cols):
    d = 0
    for u, v in zip(chain, chain[1:]):
        d += abs(u // cols - v // cols) + abs(u % cols - v % cols)
    return d


def _ks(xs, ys):
    """Two-sample Kolmogorov-Smirnov statistic; pure stdlib, exact.

    Evaluated at every distinct value of either sample. The classic two-pointer
    sweep silently mis-handles ties -- it reported KS = 1/3 for a sample against
    itself.
    """
    xs, ys = sorted(xs), sorted(ys)
    if not xs or not ys:
        return 0.0
    d = 0.0
    for v in sorted(set(xs) | set(ys)):
        fx = bisect_right(xs, v) / len(xs)
        fy = bisect_right(ys, v) / len(ys)
        d = max(d, abs(fx - fy))
    return d


def _null_bands(src, n, seed):
    """How far do independent bootstrap draws of size `n` wander from the source?

    Returns the worst (TV_pickup, TV_drop, KS) over `_NULL_DRAWS` draws. Any
    fixture that is genuinely a bootstrap lands here; a fixture that drifted the
    distribution does not. And a DOUBLING lands at exactly zero, which is why
    zero is not a passing score -- see the multiplicity check.
    """
    pool = list(src.tasks)
    src_p = _region_hist([c[0] for c in pool], src.cols, _TILE)
    src_d = _region_hist([c[-1] for c in pool], src.cols, _TILE)
    src_len = [_manhattan(c, src.cols) for c in pool]
    tv_p = tv_d = ks = 0.0
    for k in range(_NULL_DRAWS):
        draw = bootstrap_tasks(pool, n, seed=(seed or 0) ^ (0xA11CE + k))
        tv_p = max(tv_p, _total_variation(
            src_p, _region_hist([c[0] for c in draw], src.cols, _TILE)))
        tv_d = max(tv_d, _total_variation(
            src_d, _region_hist([c[-1] for c in draw], src.cols, _TILE)))
        ks = max(ks, _ks(src_len, [_manhattan(c, src.cols) for c in draw]))
    return tv_p, tv_d, ks


def validate(src, fixture, seed=None):
    """Checks a fixture against its source. An honest fixture passes; the
    existing hand-made proxies do not."""
    rep = Report()
    comp = li.component_of(src.walkable, src.rows, src.cols, src.starts[0])

    # --- starts -----------------------------------------------------------
    if len(fixture.starts) != fixture.team_size:
        rep.fail(f"teamSize {fixture.team_size} != {len(fixture.starts)} starts")
    if len(set(fixture.starts)) != len(fixture.starts):
        rep.fail("robots share a start cell")
    off_map = [s for s in fixture.starts if s not in fixture.walkable]
    if off_map:
        rep.fail(f"{len(off_map)} start(s) are not walkable")
    outside = [s for s in fixture.starts if s in fixture.walkable and s not in comp]
    if outside:
        rep.fail(f"{len(outside)} start(s) outside the official component")
    common = min(len(src.starts), len(fixture.starts))
    if tuple(fixture.starts[:common]) != tuple(src.starts[:common]):
        rep.fail("starts are not prefix-nested with the source")

    # --- task supply ------------------------------------------------------
    src_per_robot = len(src.tasks) / src.team_size
    fix_per_robot = len(fixture.tasks) / fixture.team_size
    if abs(fix_per_robot - src_per_robot) > 1e-6:
        rep.fail(f"tasks per robot {fix_per_robot:.3f} != source {src_per_robot:.3f}")

    # --- chains -----------------------------------------------------------
    if Counter(len(c) for c in fixture.tasks) and \
            set(len(c) for c in fixture.tasks) != set(len(c) for c in src.tasks):
        rep.fail("errand-chain length distribution differs from the source")

    pool = set(src.tasks)
    invented = [t for t in fixture.tasks if t not in pool]
    if invented:
        rep.fail(f"{len(invented)} task(s) not drawn from the source pool")

    # --- THE ARTIFACT -----------------------------------------------------
    mult = Counter(fixture.tasks)
    distinct_mult = set(mult.values())
    if len(fixture.tasks) > len(pool) and len(distinct_mult) == 1:
        k = next(iter(distinct_mult))
        rep.fail(
            f"deterministic doubling: every task pair appears exactly {k} times "
            f"({len(fixture.tasks)} rows, {len(mult)} unique). A bootstrap draw "
            f"has a spread of multiplicities.")
    if len(fixture.tasks) == len(pool) == len(mult) and fixture is not src and \
            tuple(fixture.tasks) == tuple(src.tasks):
        pass  # identity: the source against itself, legitimately

    # --- endpoints --------------------------------------------------------
    endpoints = {c for chain in fixture.tasks for c in chain}
    bad = [c for c in endpoints if c not in comp]
    unreachable_rate = len(bad) / max(1, len(endpoints))
    if bad:
        rep.fail(f"{len(bad)} task endpoint(s) unreachable from the starts")

    # --- distributions ----------------------------------------------------
    tv_p = _total_variation(
        _region_hist([c[0] for c in src.tasks], src.cols, _TILE),
        _region_hist([c[0] for c in fixture.tasks], fixture.cols, _TILE))
    tv_d = _total_variation(
        _region_hist([c[-1] for c in src.tasks], src.cols, _TILE),
        _region_hist([c[-1] for c in fixture.tasks], fixture.cols, _TILE))
    ks = _ks([_manhattan(c, src.cols) for c in src.tasks],
             [_manhattan(c, fixture.cols) for c in fixture.tasks])
    null_tv_p, null_tv_d, null_ks = _null_bands(src, len(fixture.tasks), seed)
    lim_tv_p = max(_TV_FLOOR, _NULL_SLACK * null_tv_p)
    lim_tv_d = max(_TV_FLOOR, _NULL_SLACK * null_tv_d)
    lim_ks = max(_TV_FLOOR, _NULL_SLACK * null_ks)
    if tv_p > lim_tv_p:
        rep.fail(f"pickup region marginal drifted: TV={tv_p:.4f} > {lim_tv_p:.4f} "
                 f"(bootstrap null {null_tv_p:.4f})")
    if tv_d > lim_tv_d:
        rep.fail(f"drop region marginal drifted: TV={tv_d:.4f} > {lim_tv_d:.4f} "
                 f"(bootstrap null {null_tv_d:.4f})")
    if ks > lim_ks:
        rep.fail(f"travel-length distribution drifted: KS={ks:.4f} > {lim_ks:.4f} "
                 f"(bootstrap null {null_ks:.4f})")

    # --- config invariants ------------------------------------------------
    for k in ("agent_counter", "agent_size", "num_tasks_reveal", "delay_config"):
        if getattr(fixture, k) != getattr(src, k):
            rep.fail(f"{k} differs from the source")

    rep.stats = {
        "seed": seed,
        "robots": fixture.team_size,
        "tasks": len(fixture.tasks),
        "tasks_per_robot": fix_per_robot,
        "unique_tasks": len(mult),
        "duplicate_rate": 1.0 - len(mult) / max(1, len(fixture.tasks)),
        "max_multiplicity": max(mult.values()) if mult else 0,
        "distinct_multiplicities": len(distinct_mult),
        "unreachable_rate": unreachable_rate,
        "region_tv_pickup": tv_p,
        "region_tv_drop": tv_d,
        "travel_ks": ks,
        "null_tv_pickup": null_tv_p,
        "null_tv_drop": null_tv_d,
        "null_ks": null_ks,
    }
    return rep


# --------------------------------------------------------------------------- #
# Stamped into every generated file. The limitation is real and no amount of
# resampling removes it: a bootstrap can never contain more DISTINCT tasks than
# its source. A true 2x instance would have 14,400 distinct pairs; this one has
# ~6,200, so per-goal caches see a smaller working set than the hidden eval. Use
# these fixtures for the K-ladder and executed-loss mechanism, never for a
# task-count claim about the hidden instance.
_CAVEAT = (
    "GENERATED by scripts/make_bootstrap_proxy.py -- bootstrap resample of the",
    "official task pairs. DISTINCT tasks are bounded by the source pool, so the",
    "per-goal working set is smaller than a true instance of this fleet size.",
    "Use for K-ladder / mechanism classification, never for task-count claims.",
)


def _write(src, fixture, seed, stats):
    base = os.path.dirname(src.json_path)
    agents_rel = f"agents/{fixture.name}.agents"
    tasks_rel = f"tasks/{fixture.name}.tasks"
    notes = _CAVEAT + (
        f"source={os.path.basename(src.json_path)} "
        f"sha256={li.sha256_file(src.json_path)[:16]} seed={seed}",)
    li.write_agents(os.path.join(base, agents_rel), fixture.starts, notes)
    li.write_tasks(os.path.join(base, tasks_rel), fixture.tasks, notes)
    cfg = json.load(open(src.json_path))
    cfg.update({"agentFile": agents_rel, "taskFile": tasks_rel,
                "teamSize": fixture.team_size})
    # The loader reads named params only; an extra key is inert and keeps the
    # fixture's provenance attached to the fixture rather than to a wiki page.
    cfg["provenance"] = {
        "generator": "scripts/make_bootstrap_proxy.py",
        "source": os.path.basename(src.json_path),
        "source_sha256": li.sha256_file(src.json_path),
        "seed": seed,
        "method": "bootstrap resample of whole task pairs, with replacement",
        "caveat": " ".join(_CAVEAT),
        "stats": {k: v for k, v in stats.items() if k != "seed"},
    }
    out = os.path.join(base, f"{fixture.name}.json")
    with open(out, "w") as f:
        json.dump(cfg, f, indent=4)
        f.write("\n")
    return out, os.path.join(base, agents_rel), os.path.join(base, tasks_rel)


def _self_test():
    pool = [(1, 2), (3, 4), (5, 6)]
    got = bootstrap_tasks(pool, 9, seed=3)
    assert set(got) <= set(pool) and len(got) == 9
    assert bootstrap_tasks(pool, 9, seed=3) == got
    assert bootstrap_tasks(pool, 9, seed=4) != got
    comp = set(range(100))
    starts = extend_starts([0, 1, 2], comp, 10, seed=1)
    assert starts[:3] == [0, 1, 2] and len(set(starts)) == 10
    assert extend_starts([0, 1, 2], comp, 2, seed=1) == [0, 1]
    assert _ks([1, 2, 3], [1, 2, 3]) == 0.0
    assert _ks([1, 1, 1], [2, 2, 2]) == 1.0
    assert _total_variation({"a": 1.0}, {"b": 1.0}) == 1.0
    print("make_bootstrap_proxy self-test: ok")


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--src")
    ap.add_argument("--agents", type=int, action="append")
    ap.add_argument("--seed", type=int, default=20260710)
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--validate-only", help="check an existing instance json")
    ap.add_argument("--self-test", action="store_true")
    a = ap.parse_args()

    if a.self_test:
        _self_test()
        return 0
    if a.validate_only:
        if not a.src:
            ap.error("--validate-only needs --src (the official instance)")
        src = li.load_instance(a.src)
        rep = validate(src, li.load_instance(a.validate_only))
        print(json.dumps(rep.stats, indent=2))
        for f in rep.failures:
            print(f"  FAIL {f}")
        print("VALID" if rep.ok else "REJECTED")
        return 0 if rep.ok else 1
    if not a.src or not a.agents:
        ap.error("need --src and at least one --agents")

    src = li.load_instance(a.src)
    rc = 0
    for n in a.agents:
        fixture = build(src, n, a.seed)
        rep = validate(src, fixture, seed=a.seed)
        if not rep.ok:
            for f in rep.failures:
                print(f"  FAIL {f}")
            rc = 1
            continue
        if a.dry_run:
            print(f"{fixture.name}: would write; {json.dumps(rep.stats)}")
            continue
        out, ag, tk = _write(src, fixture, a.seed, rep.stats)
        print(f"{fixture.name}: robots={n} tasks={len(fixture.tasks)} "
              f"dup={rep.stats['duplicate_rate']:.4f} "
              f"max_mult={rep.stats['max_multiplicity']} "
              f"tv_p={rep.stats['region_tv_pickup']:.4f} "
              f"ks={rep.stats['travel_ks']:.4f}")
        print(f"  seed={a.seed} src_sha={li.sha256_file(src.json_path)[:12]}")
        for p in (out, ag, tk):
            print(f"  {os.path.relpath(p)}  sha256={li.sha256_file(p)[:16]}")
    return rc


if __name__ == "__main__":
    sys.exit(main())
