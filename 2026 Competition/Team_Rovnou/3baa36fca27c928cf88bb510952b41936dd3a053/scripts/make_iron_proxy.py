#!/usr/bin/env python3
"""Make a faithful iron DENSE-REGIME proxy: the first-N agents of the real 10k
instance, same map + tasks + delay config, fewer agents.

WHY: the leaderboard 2x gap is concentrated on the dense instances (iron 10k,
fulfill-B) which OOM on the 19GB dev box, so every A/B has been run on the
non-saturated small regime. iron_mini (2000) is the only iron proxy. This builds
intermediate sizes (3000/4000/6000 — the <=6000 band memory says fits dev) so
the SCALING regime where we lose can finally be measured. A proxy is a strict
prefix of the 10k agent list => same start distribution, just fewer agents.

t-wada TDD: self-test FIRST (run `--self-test`); generation mirrors the working
iron_mini format (a bare count line + N cell ids, no version comment).

  scripts/make_iron_proxy.py --src example_problems/iron_harvest.domain/iron-example_10000.json --n 4000
  scripts/make_iron_proxy.py --self-test
"""
import argparse
import json
import os
import sys
import tempfile


def parse_agents(path):
    """Return (count, cells). Format: optional leading '#' comment lines, a
    count line, then `count` integer cell-id lines."""
    cells = []
    count = None
    with open(path) as f:
        for line in f:
            s = line.strip()
            if s == "" or s.startswith("#"):
                continue
            if count is None:
                count = int(s)
                continue
            cells.append(int(s))
    if count is None:
        raise ValueError(f"{path}: no count line")
    if len(cells) != count:
        raise ValueError(f"{path}: count={count} but {len(cells)} cells")
    return count, cells


def write_agents(path, cells):
    # iron_mini format: bare count line then one cell id per line (no comment).
    with open(path, "w") as f:
        f.write(f"{len(cells)}\n")
        for c in cells:
            f.write(f"{c}\n")


def make_proxy(src_json, n, name_prefix="iron-proxy"):
    """Write agents/<prefix>_<n>.agents (first n of src) + <prefix>_<n>.json
    (src JSON with teamSize=n, agentFile repointed). Returns (json_path, n)."""
    base = os.path.dirname(src_json)
    d = json.load(open(src_json))
    src_agents = os.path.join(base, d["agentFile"])
    count, cells = parse_agents(src_agents)
    if n > count:
        raise ValueError(f"n={n} exceeds source agent count {count}")
    sub = cells[:n]
    rel_agents = os.path.join("agents", f"{name_prefix}_{n}.agents")
    write_agents(os.path.join(base, rel_agents), sub)
    d2 = dict(d)
    d2["teamSize"] = n
    d2["agentFile"] = rel_agents
    json_path = os.path.join(base, f"{name_prefix}_{n}.json")
    with open(json_path, "w") as f:
        json.dump(d2, f, indent=2)
    return json_path, len(sub)


def self_test():
    tmp = tempfile.mkdtemp()
    os.makedirs(os.path.join(tmp, "agents"))
    # Fake source: a '# version' comment, count=5, cells 10..14.
    with open(os.path.join(tmp, "agents", "src.agents"), "w") as f:
        f.write("# version for LoRR 2026\n5\n10\n11\n12\n13\n14\n")
    src_json = os.path.join(tmp, "src.json")
    json.dump({"mapFile": "maps/m.map", "agentFile": "agents/src.agents",
               "teamSize": 5, "taskFile": "tasks/t.tasks", "agentCounter": 3,
               "agentSize": 1.0, "delayConfig": {"seed": 0}}, open(src_json, "w"))

    # parse handles the comment + count.
    cnt, cells = parse_agents(os.path.join(tmp, "agents", "src.agents"))
    assert cnt == 5 and cells == [10, 11, 12, 13, 14], (cnt, cells)

    # proxy of 3 = strict prefix; teamSize + agentFile repointed; tasks/map kept.
    jp, n = make_proxy(src_json, 3)
    assert n == 3
    d = json.load(open(jp))
    assert d["teamSize"] == 3
    assert d["agentFile"] == os.path.join("agents", "iron-proxy_3.agents")
    assert d["taskFile"] == "tasks/t.tasks" and d["mapFile"] == "maps/m.map"
    assert d["delayConfig"] == {"seed": 0} and d["agentCounter"] == 3
    pc, pcells = parse_agents(os.path.join(tmp, d["agentFile"]))
    assert pc == 3 and pcells == [10, 11, 12], (pc, pcells)  # first 3, in order

    # over-request rejected.
    try:
        make_proxy(src_json, 99)
        assert False, "expected ValueError for n>count"
    except ValueError:
        pass

    # written .agents round-trips through the loader's format (bare count line).
    with open(os.path.join(tmp, d["agentFile"])) as f:
        first = f.readline().strip()
    assert first == "3", f"first line must be bare count, got {first!r}"
    print("make_iron_proxy self-test: OK")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--src",
                    default="example_problems/iron_harvest.domain/iron-example_10000.json")
    ap.add_argument("--n", type=int, action="append", default=[],
                    help="agent count(s); repeatable")
    ap.add_argument("--self-test", action="store_true")
    a = ap.parse_args()
    if a.self_test:
        self_test()
        return
    if not a.n:
        ap.error("--n is required (or --self-test)")
    for n in a.n:
        jp, got = make_proxy(a.src, n)
        print(f"wrote {jp} (teamSize={got})")


if __name__ == "__main__":
    main()
