"""OF-0c RED-first tests (docs/OFFLINE_ANNEAL_SMALLMAP_PLAN.md §3 OF-0c).

gen_density_variants.py drafts the multi-density maze/room instances the
multi-density fitness (OF-0d) consumes: per-density .agents+.json pairs
(the committed iron/rand/fulfill proxy convention) whose start lists are
PREFIX-NESTED (agents_100 == agents_333[:100], one seeded shuffle) so
cross-density comparisons share a start core, plus a generated .tasks pool.

Task generation is a measured scope CORRECTION to the plan's "reuse tasks"
assumption: num_tasks_reveal = int(1.5 x teamSize) = 150/300/499 at team
{100,200,333} versus only 160 unique chains in maze-example_40.tasks, so the
ongoing pool would hold the SAME chain up to ~3.1x concurrently (duplicate
spatial demand) and recycle ~4-7x over 3000 ticks (TaskManager.cpp:214
task_id %% tasks.size()). Shipped-task shape is preserved: 2 errands per
task, endpoints walkable and distinct (verified on maze-example_40.tasks:
160/160 two-errand, 0 e1==e2 cases).

Style follows tests/ggo/test_synth_to_w.py: plain asserts, sorted-globals
main, sys.path-based flat imports.
"""
import json
import os
import sys
import tempfile

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "scripts", "ggo"))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "scripts"))
import gen_density_variants as gdv  # noqa: E402
import make_rand_proxy as mrp  # noqa: E402

REPO = os.path.join(os.path.dirname(__file__), "..", "..")
MAZE_MAP = os.path.join(REPO, "example_problems/maze.domain/maps/maze-32-32-2.map")
MAZE_JSON = os.path.join(REPO, "example_problems/maze.domain/maze-example_40.json")


def _walkable():
    _, _, walk = mrp.parse_map(MAZE_MAP)
    return walk


# t1: a start order is a permutation-prefix source: all walkable, all
# distinct, and long enough to serve the densest variant (333 <= 666).
def test_gen_starts_walkable_distinct():
    walk = _walkable()
    order = gdv.gen_starts(walk, seed=7)
    assert len(order) == len(walk)
    assert len(set(order)) == len(order)
    assert all(c in walk for c in order)


# t2: determinism -- same seed identical, different seed differs.
def test_gen_starts_deterministic():
    walk = _walkable()
    assert gdv.gen_starts(walk, seed=7) == gdv.gen_starts(walk, seed=7)
    assert gdv.gen_starts(walk, seed=7) != gdv.gen_starts(walk, seed=8)


# t3: the per-density agents files are PREFIXES of one shared order, so the
# 100-agent instance's fleet is a strict subset of the 333-agent one
# (cross-density comparability; loader reads the first teamSize entries,
# inc/common.h:89-100).
def test_agents_files_prefix_nested():
    walk = _walkable()
    order = gdv.gen_starts(walk, seed=7)
    with tempfile.TemporaryDirectory() as d:
        p100 = os.path.join(d, "a100.agents")
        p333 = os.path.join(d, "a333.agents")
        gdv.write_agents(p100, order, 100)
        gdv.write_agents(p333, order, 333)
        a100 = mrp.parse_agents(p100)
        a333 = mrp.parse_agents(p333)
    assert len(a100) == 100 and len(a333) == 333
    assert a333[:100] == a100


# t4: generated tasks preserve the shipped shape -- exactly 2 errands, both
# walkable, endpoints distinct -- at the requested count, deterministically.
def test_gen_tasks_shape():
    walk = _walkable()
    tasks = gdv.gen_tasks(walk, count=2400, seed=11)
    assert len(tasks) == 2400
    assert all(len(t) == 2 for t in tasks)
    assert all(a in walk and b in walk for a, b in tasks)
    assert all(a != b for a, b in tasks)
    assert tasks == gdv.gen_tasks(walk, count=2400, seed=11)


# t5: tasks file round-trips through the same comma-chain format the loader
# reads (inc/common.h:108-147): count header, one comma-joined chain per line.
def test_tasks_file_roundtrip():
    walk = _walkable()
    tasks = gdv.gen_tasks(walk, count=50, seed=3)
    with tempfile.TemporaryDirectory() as d:
        p = os.path.join(d, "t.tasks")
        gdv.write_tasks(p, tasks)
        lines = [l.strip() for l in open(p)
                 if l.strip() and not l.startswith("#")]
    assert int(lines[0]) == 50
    parsed = [tuple(int(x) for x in l.split(",")) for l in lines[1:]]
    assert parsed == [tuple(t) for t in tasks]


# t6: the variant JSON keeps every base field verbatim except teamSize /
# agentFile / taskFile, and does not mutate the base dict (immutability).
def test_build_variant_json():
    base = json.load(open(MAZE_JSON))
    base_snapshot = json.loads(json.dumps(base))
    out = gdv.build_variant_json(base, 333, "agents/x.agents", "tasks/y.tasks")
    assert out["teamSize"] == 333
    assert out["agentFile"] == "agents/x.agents"
    assert out["taskFile"] == "tasks/y.tasks"
    for k in ("mapFile", "numTasksReveal", "agentCounter", "agentSize",
              "version", "delayConfig"):
        assert out[k] == base[k], k
    assert base == base_snapshot  # no mutation


# t7: end-to-end CLI into a temp dir -- files exist, JSONs parse, counts and
# cross-file references line up.
def test_main_end_to_end():
    with tempfile.TemporaryDirectory() as d:
        os.makedirs(os.path.join(d, "agents"))
        os.makedirs(os.path.join(d, "tasks"))
        gdv.main([
            "--base", MAZE_JSON, "--out-dir", d, "--stem", "maze-proxy",
            "--densities", "100,200,333", "--tasks", "2400", "--seed", "20260707",
        ])
        for n in (100, 200, 333):
            j = json.load(open(os.path.join(d, f"maze-proxy_{n}.json")))
            assert j["teamSize"] == n
            agents = mrp.parse_agents(os.path.join(d, j["agentFile"]))
            assert len(agents) == n
            lines = [l.strip() for l in open(os.path.join(d, j["taskFile"]))
                     if l.strip() and not l.startswith("#")]
            assert int(lines[0]) == 2400


def main():
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
    print(f"test_gen_density: {len(fns)}/{len(fns)} passed")


if __name__ == "__main__":
    main()
