#!/usr/bin/env python3
"""Parallel adaptive-strategy smoke test under online-aligned delay visibility.

DelayConfig still drives the simulator's DelayGenerator (ground truth process).
MyExecutor strips minDelay/maxDelay from system_states on entry, so adaptive
switching only uses observed inDelay continuity — matching online where bounds
may be unavailable.

Runs current adaptive policy (no LORR_FORCE_STRATEGY) on guessed online-like
instances in parallel.
"""

from __future__ import annotations

import json
import os
import subprocess
import time
from concurrent.futures import ThreadPoolExecutor, as_completed
from copy import deepcopy
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BIN = ROOT / "build" / "lifelong"
SIM = int(os.environ.get("LORR_TEST_SIM", "5000"))
JOBS = int(os.environ.get("LORR_TEST_JOBS", "8"))
OUT = ROOT / "output" / f"online_aligned_adaptive_s{SIM}"
GUESS_DIR = OUT / "guessed_instances"

BASE = {
    "maze": ROOT / "example_problems/maze.domain/maze-example_40.json",
    "room": ROOT / "example_problems/room.domain/room-example_150.json",
    "random": ROOT / "example_problems/random.domain/random-example_400.json",
    "warehouse": ROOT / "example_problems/warehouse.domain/fulfill-example_2500.json",
    "bos": ROOT / "example_problems/city.domain/bos-example_600.json",
    "orz": ROOT / "example_problems/game.domain/orz-example_1800.json",
    "iron": ROOT / "example_problems/iron_harvest.domain/iron-example_10000.json",
}

# Prefer focus maps from the online discussion; override with LORR_TEST_INSTANCES.
DEFAULT_INSTANCES = [
    "fulfill-A",
    "fulfill-B",
    "fulfill-C",
    "iron",
    "orz",
    "bos",
    "room-A",
    "room-B",
    "maze-A",
    "rand-A",
]

GUESSES = {
    "maze-A": {
        "base": "maze",
        "delay": {
            "minDelay": 5,
            "maxDelay": 12,
            "pDelay": 0.0008,
            "eventModel": "bernoulli",
            "durationModel": "gaussian",
        },
    },
    "maze-B": {
        "base": "maze",
        "delay": {
            "minDelay": 8,
            "maxDelay": 20,
            "pDelay": 0.0015,
            "eventModel": "bernoulli",
            "durationModel": "gaussian",
        },
    },
    "room-A": {
        "base": "room",
        "delay": {
            "minDelay": 10,
            "maxDelay": 30,
            "pDelay": 0.02,
            "eventModel": "poisson",
            "durationModel": "uniform",
        },
    },
    "room-B": {
        "base": "room",
        "delay": {
            "minDelay": 10,
            "maxDelay": 30,
            "pDelay": 0.01,
            "eventModel": "poisson",
            "durationModel": "uniform",
        },
    },
    "rand-A": {
        "base": "random",
        "delay": {
            "minDelay": 1,
            "maxDelay": 5,
            "pDelay": 0.008,
            "eventModel": "bernoulli",
            "durationModel": "uniform",
        },
    },
    "fulfill-A": {
        "base": "warehouse",
        "delay": {
            "minDelay": 20,
            "maxDelay": 100,
            "pDelay": 0.01,
            "eventModel": "poisson",
            "durationModel": "gaussian",
        },
    },
    "fulfill-B": {
        "base": "warehouse",
        "delay": {
            "minDelay": 10,
            "maxDelay": 80,
            "pDelay": 0.008,
            "eventModel": "poisson",
            "durationModel": "gaussian",
        },
    },
    "fulfill-C": {
        "base": "warehouse",
        "delay": {
            "minDelay": 2,
            "maxDelay": 10,
            "pDelay": 0.003,
            "eventModel": "poisson",
            "durationModel": "gaussian",
        },
    },
    "bos": {
        "base": "bos",
        "delay": {
            "minDelay": 15,
            "maxDelay": 60,
            "pDelay": 0.012,
            "eventModel": "poisson",
            "durationModel": "gaussian",
        },
    },
    "orz": {
        "base": "orz",
        "delay": {
            "minDelay": 20,
            "maxDelay": 100,
            "pDelay": 0.01,
            "eventModel": "bernoulli",
            "durationModel": "gaussian",
        },
    },
    "iron": {
        "base": "iron",
        "delay": {
            "minDelay": 15,
            "maxDelay": 40,
            "pDelay": 0.001,
            "eventModel": "bernoulli",
            "durationModel": "uniform",
        },
    },
}

ONLINE_REF = {
    "maze-A": {"v1": 125, "v2": 137},
    "maze-B": {"v1": 139, "v2": 157},
    "room-A": {"v1": 417, "v2": 375},
    "room-B": {"v1": 497, "v2": 576},
    "rand-A": {"v1": 6295, "v2": 8174},
    "fulfill-A": {"v1": 13206, "v2": 8326},
    "fulfill-B": {"v1": 34974, "v2": 27558},
    "fulfill-C": {"v1": 8782, "v2": 9382},
    "bos": {"v1": 6970, "v2": 5829},
    "orz": {"v1": 3186, "v2": 1849},
    "iron": {"v1": 15138, "v2": 15102},
}


def selected_instances() -> list[str]:
    raw = os.environ.get("LORR_TEST_INSTANCES", "").strip()
    if raw:
        return [x.strip() for x in raw.split(",") if x.strip()]
    return list(DEFAULT_INSTANCES)


def write_guessed_instances(instances: list[str]) -> dict:
    GUESS_DIR.mkdir(parents=True, exist_ok=True)
    meta = {}
    for inst in instances:
        spec = GUESSES[inst]
        base_path = BASE[spec["base"]]
        base = json.load(open(base_path))
        cfg = deepcopy(base)
        cfg["delayConfig"].update(spec["delay"])
        domain = base_path.parent
        for key in ("mapFile", "agentFile", "taskFile"):
            abs_p = (domain / base[key]).resolve()
            cfg[key] = os.path.relpath(abs_p, GUESS_DIR.resolve())
        path = GUESS_DIR / f"{inst}.json"
        with path.open("w") as f:
            json.dump(cfg, f, indent=2)
            f.write("\n")
        meta[inst] = {
            "base": spec["base"],
            "delay": cfg["delayConfig"],
            "path": str(path.relative_to(ROOT)),
            "online_ref": ONLINE_REF.get(inst),
        }
    json.dump(meta, open(OUT / "guess_meta.json", "w"), indent=2)
    return meta


def make_run_env() -> dict:
    env = os.environ.copy()
    # Prefer system libstdc++ over conda's older one (Boost/ICU need GLIBCXX_3.4.30).
    system_lib = "/usr/lib/x86_64-linux-gnu"
    old_ld = env.get("LD_LIBRARY_PATH", "")
    env["LD_LIBRARY_PATH"] = (
        system_lib if not old_ld else f"{system_lib}:{old_ld}"
    )
    # Adaptive current strategy; no force override that would break map policy.
    env.pop("LORR_FORCE_STRATEGY", None)
    env["LORR_ADAPT"] = "1"
    env["LORR_IRON_SHORT_PROMOTE"] = "0"
    env.pop("LORR_DELAY_PROMOTE", None)
    env.pop("LORR_DEP_PROMOTE", None)
    # Verbose adaptive log for post-hoc switch verification.
    env["LORR_ADAPT_LOG"] = env.get("LORR_ADAPT_LOG", "500")
    return env


def run_one(inst: str) -> dict:
    run_dir = OUT / "runs" / inst
    run_dir.mkdir(parents=True, exist_ok=True)
    src = GUESS_DIR / f"{inst}.json"
    cfg = json.load(open(src))
    for key in ("mapFile", "agentFile", "taskFile"):
        abs_t = (GUESS_DIR / cfg[key]).resolve()
        cfg[key] = os.path.relpath(abs_t, run_dir.resolve())
    prob = run_dir / "problem.json"
    json.dump(cfg, open(prob, "w"), indent=2)

    out = run_dir / "out.json"
    log = run_dir / "run.log"
    env = make_run_env()
    cmd = [
        str(BIN),
        "-i",
        str(prob),
        "-o",
        str(out),
        "-s",
        str(SIM),
        "-t",
        "200",
        "-a",
        "20",
        "-n",
        "200",
        "-c",
        "3",
        "-d",
        "3",
    ]
    t0 = time.time()
    with open(log, "w") as f:
        f.write(
            "mode=adaptive_current "
            "executor_strips_min_maxDelay=1 "
            f"LORR_FORCE_STRATEGY={env.get('LORR_FORCE_STRATEGY', 'unset')} "
            f"LORR_ADAPT={env.get('LORR_ADAPT')}\n"
        )
        f.write(f"sim_delayConfig={cfg['delayConfig']}\n")
        f.write(
            "note: delayConfig drives DelayGenerator only; "
            "MyExecutor strips minDelay/maxDelay each entry\n"
        )
        p = subprocess.run(
            cmd, cwd=str(ROOT), env=env, stdout=f, stderr=subprocess.STDOUT
        )
    fin = err = None
    if out.exists():
        data = json.load(open(out))
        fin = data.get("numTaskFinished")
        err = data.get("numPlannerErrors")

    adapt_lines = []
    if log.exists():
        for line in log.read_text(errors="replace").splitlines():
            if "[LORR_ADAPT]" in line:
                adapt_lines.append(line)
    strategies = set()
    for line in adapt_lines:
        if "strategy=v2" in line:
            strategies.add("v2")
        if "strategy=v1" in line:
            strategies.add("v1")

    return {
        "instance": inst,
        "numTaskFinished": fin,
        "numPlannerErrors": err,
        "status": p.returncode,
        "elapsed_sec": round(time.time() - t0, 1),
        "minDelay": cfg["delayConfig"]["minDelay"],
        "maxDelay": cfg["delayConfig"]["maxDelay"],
        "pDelay": cfg["delayConfig"]["pDelay"],
        "mean_configured_span": 0.5
        * (cfg["delayConfig"]["minDelay"] + cfg["delayConfig"]["maxDelay"]),
        "adapt_log_count": len(adapt_lines),
        "observed_strategies": sorted(strategies),
        "online_ref": ONLINE_REF.get(inst),
        "last_adapt": adapt_lines[-1] if adapt_lines else None,
    }


def main():
    if not BIN.exists():
        raise SystemExit(f"missing binary: {BIN} (run ./compile.sh first)")

    OUT.mkdir(parents=True, exist_ok=True)
    instances = selected_instances()
    unknown = [i for i in instances if i not in GUESSES]
    if unknown:
        raise SystemExit(f"unknown instances: {unknown}")

    meta = write_guessed_instances(instances)
    print(f"Binary: {BIN}")
    print(f"Sim ticks: {SIM}  jobs: {JOBS}  instances: {instances}")
    print("Executor visibility: minDelay/maxDelay stripped; inDelay observed only")
    for inst, m in meta.items():
        d = m["delay"]
        print(
            f"  {inst}: sim_delay={d['minDelay']}-{d['maxDelay']} p={d['pDelay']}"
        )

    rows = []
    with ThreadPoolExecutor(max_workers=JOBS) as pool:
        futs = {pool.submit(run_one, inst): inst for inst in instances}
        for i, fut in enumerate(as_completed(futs), 1):
            r = fut.result()
            rows.append(r)
            print(
                f"[{i}/{len(futs)}] {r['instance']} fin={r['numTaskFinished']} "
                f"strat={r['observed_strategies'] or ['(none/no-adapt)']} "
                f"{r['elapsed_sec']}s status={r['status']}",
                flush=True,
            )

    rows.sort(key=lambda r: instances.index(r["instance"]))
    json.dump(rows, open(OUT / "results.json", "w"), indent=2)

    lines = [
        f"{'instance':<12} {'fin':>7} {'cfgSpan':>7} {'strats':<12} "
        f"{'online_v1':>9} {'online_v2':>9} {'sec':>6}",
        "-" * 72,
    ]
    for r in rows:
        ref = r.get("online_ref") or {}
        lines.append(
            f"{r['instance']:<12} {r['numTaskFinished'] if r['numTaskFinished'] is not None else -1:>7} "
            f"{r['mean_configured_span']:>7.1f} "
            f"{','.join(r['observed_strategies']) or '-':<12} "
            f"{ref.get('v1', -1):>9} {ref.get('v2', -1):>9} "
            f"{r['elapsed_sec']:>6}"
        )
    summary = "\n".join(lines)
    (OUT / "summary.txt").write_text(summary + "\n")
    print("\n=== Online-aligned adaptive summary ===")
    print(summary)
    print(f"\nWrote {OUT}")


if __name__ == "__main__":
    main()
