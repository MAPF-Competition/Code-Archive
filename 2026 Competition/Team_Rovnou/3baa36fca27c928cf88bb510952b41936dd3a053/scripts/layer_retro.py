#!/usr/bin/env python3
"""Retro-validation scoreboard for the layer micro-benches.

Runs each bench referenced by scripts/layer_retro_fixtures.json, extracts its
headline metric, applies the fixture's predicate, and scores whether the
bench's PREDICTION agrees with the MEASURED full-system A/B sign. Prints a
scoreboard + N/M agreement; exits nonzero if agreement < threshold.

This makes the "6/8 sign-agreement adoption bar" executable: a bench that
stops predicting our measured history is flagged before it is trusted as a
pre-gate filter. Run: python3 scripts/layer_retro.py
Self-test:               python3 scripts/layer_retro.py --self-test
"""
import json
import os
import re
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BUILD = os.path.join(ROOT, "build", "bench")

# bench name -> (source, extra g++ include flags)
BENCHES = {
    "bench_h": ("tools/bench_h.cpp", ["-I", "src/dp_fork"]),
    "bench_lanes": ("tools/bench_lanes.cpp", ["-I", "src/dp_fork"]),
    "bench_l4": ("tools/bench_l4.cpp", ["-I", "tests/planner_arena"]),
    "bench_sched": ("tools/bench_sched.cpp", []),
    "bench_exec": ("tools/bench_exec.cpp", []),
}


def compile_bench(name):
    src, inc = BENCHES[name]
    out = os.path.join(BUILD, name)
    os.makedirs(BUILD, exist_ok=True)
    cmd = ["g++", "-std=c++17", "-O2"] + inc + [os.path.join(ROOT, src), "-o", out]
    r = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
    if r.returncode != 0:
        raise RuntimeError(f"compile {name} failed:\n{r.stderr[-2000:]}")
    return out


_cache = {}


def run_bench(name, mapfile):
    key = (name, mapfile)
    if key in _cache:
        return _cache[key]
    exe = compile_bench(name)
    args = [exe]
    if name in ("bench_h", "bench_lanes"):
        args += [mapfile, "2000", "12345"]
    elif name in ("bench_sched", "bench_exec"):
        args += [mapfile, "12345"]
    elif name == "bench_l4":
        args += ["12345"]
    r = subprocess.run(args, cwd=ROOT, capture_output=True, text=True, timeout=120)
    out = r.stdout + r.stderr
    _cache[key] = out
    return out


def extract(text, pattern, group=1):
    m = re.search(pattern, text)
    if not m:
        return None
    if m.groups():
        return m.group(group)
    return m.group(0)


def evaluate(fx):
    """Return (agree: bool|None, detail: str). None = informational (PENDING)."""
    text = run_bench(fx["bench"], fx["map"])
    if "SELF-TESTS: OK" not in text and fx["bench"] != "bench_l4":
        return (False, "bench self-tests did NOT pass (regression)")
    primary = extract(text, fx["extract"])
    if primary is None:
        return (False, f"could not extract /{fx['extract']}/")

    # Determine the bench's predicted direction.
    predicted = None
    if "predicate_contains" in fx:
        predicted = fx["predicts"] if fx["predicate_contains"] in primary else _flip(fx["predicts"])
        detail = f"matched '{fx['predicate_contains']}' in '{primary[:40]}'"
    elif "predicate_gt" in fx or "predicate_lt" in fx:
        base = extract(text, fx["baseline_extract"])
        if base is None:
            return (False, f"could not extract baseline /{fx['baseline_extract']}/")
        pv, bv = float(primary), float(base)
        if fx.get("predicate_gt"):
            ok = pv > bv
        else:
            ok = pv < bv
        predicted = fx["predicts"] if ok else _flip(fx["predicts"])
        detail = f"value={pv} baseline={bv}"
    else:
        return (False, "fixture has no predicate")

    if fx["measured"] == "PENDING":
        return (None, f"{detail} -> predicts {predicted} (measured PENDING)")
    agree = (predicted == fx["measured"])
    return (agree, f"{detail} -> predicts {predicted}, measured {fx['measured']}")


def _flip(d):
    return {"BETTER": "WORSE", "WORSE": "BETTER"}.get(d, d)


def main():
    fixtures = json.load(open(os.path.join(ROOT, "scripts", "layer_retro_fixtures.json")))
    thr = fixtures.get("_threshold", 0.75)
    rows, agree_n, scored_n = [], 0, 0
    for fx in fixtures["fixtures"]:
        try:
            agree, detail = evaluate(fx)
        except Exception as e:
            agree, detail = (False, f"ERROR: {e}")
        if agree is None:
            mark = "INFO"
        elif agree:
            mark = "AGREE"
            agree_n += 1
            scored_n += 1
        else:
            mark = "DISAGREE"
            scored_n += 1
        rows.append((mark, fx["id"], fx["bench"], detail))

    print("=" * 78)
    print("LAYER RETRO-VALIDATION SCOREBOARD")
    print("=" * 78)
    for mark, fid, bench, detail in rows:
        print(f"  [{mark:8}] {fid:28} ({bench})")
        print(f"             {detail}")
    rate = agree_n / scored_n if scored_n else 1.0
    print("-" * 78)
    print(f"  sign agreement: {agree_n}/{scored_n} = {rate:.0%}  (threshold {thr:.0%})")
    if rate < thr:
        print("  VERDICT: below threshold — layer benches NOT trustworthy as pre-gate filters")
        return 1
    print("  VERDICT: benches retro-validated — usable as pre-gate filters")
    return 0


def self_test():
    # Extraction logic on a synthetic bench output.
    sample = ("mode ordAgree\nmanhattan 0.1 0.2 68.9%\n"
              "cellbfs 0.1 0.1 72.6%\nSELF-TESTS: OK")
    assert extract(sample, r"cellbfs\s+[\d.]+\s+[\d.]+\s+([\d.]+)%") == "72.6"
    assert extract(sample, r"manhattan\s+[\d.]+\s+[\d.]+\s+([\d.]+)%") == "68.9"
    assert _flip("BETTER") == "WORSE"
    # fixtures file parses and every fixture has the required keys
    fx = json.load(open(os.path.join(ROOT, "scripts", "layer_retro_fixtures.json")))
    for f in fx["fixtures"]:
        assert {"id", "bench", "map", "extract", "measured", "predicts"} <= set(f)
        assert f["bench"] in BENCHES
    print("layer_retro self-test: ok")


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "--self-test":
        self_test()
    else:
        sys.exit(main())
