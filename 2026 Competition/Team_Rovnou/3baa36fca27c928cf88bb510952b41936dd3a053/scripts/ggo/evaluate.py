"""GGO-G1 C2: fitness = mean throughput of a .w guidance field over seeds.

Invokes ./build/lifelong DIRECTLY (per-eval unique output path) so the whole
bench.sh slot/archive stale-JSON contamination class (C2-B1/C2-N5) cannot
occur. The anti-contamination invariants that remain:
  - unique out path per eval; rm -f before; require rc==0 AND mtime>t0 (crash)
  - treatment arm B: [GUIDE_BAKE] load=ok AND fw_skipped==0 AND live_pricing==1
  - treatment arm P: [GUIDE_BAKE] load=ok AND fw_skipped==0 AND live_pricing==0
  - baseline: NO load=ok line (incumbent, single-factor control C1-M2)
  - infra failure (rc!=0 / stale / EngageError / mem-kill) -> raise (retry, no fitness)
  - behavioral collapse (loaded ok, ran, but tasks<floor_frac*incumbent) -> FLOOR fitness
CMA minimizes, so fitness = -tasks. FLOOR = large positive (bad).
"""
import json
import os
import re
import subprocess
import time

BINARY = "./build/lifelong"
FLOOR_FITNESS = 1e9  # behavioral collapse (minimization: huge = worst)
_LOAD_OK = re.compile(r"\[GUIDE_BAKE\] load=ok")
_FW_SKIP = re.compile(r"fw_skipped=(\d+)")
_LIVE_PRICING = re.compile(r"live_pricing=(\d+)")
PROBLEM_ALIASES = {
    "rand": "example_problems/random.domain/random-example_400.json",
    "random": "example_problems/random.domain/random-example_400.json",
    "fulfill": "example_problems/warehouse.domain/fulfill-example_2500.json",
    "warehouse": "example_problems/warehouse.domain/fulfill-example_2500.json",
    "bos": "example_problems/city.domain/bos-example_600.json",
    "city": "example_problems/city.domain/bos-example_600.json",
    "orz": "example_problems/game.domain/orz-example_1800.json",
    "game": "example_problems/game.domain/orz-example_1800.json",
    "maze": "example_problems/maze.domain/maze-example_40.json",
    "room": "example_problems/room.domain/room-example_150.json",
    "iron": "example_problems/iron_harvest.domain/iron-example_10000.json",
    "iron_harvest": "example_problems/iron_harvest.domain/iron-example_10000.json",
    "iron_proxy_3000": "example_problems/iron_harvest.domain/iron-proxy_3000.json",
    "iron_proxy_4000": "example_problems/iron_harvest.domain/iron-proxy_4000.json",
    "iron_proxy_6000": "example_problems/iron_harvest.domain/iron-proxy_6000.json",
    "warehouse_moderate": "example_problems/warehouse.domain/fulfill-moderate_2500.json",
    "fulfill_proxy_5000": "example_problems/warehouse.domain/fulfill-proxy_5000.json",
    "fulfill_proxy_7500": "example_problems/warehouse.domain/fulfill-proxy_7500.json",
    "rand_proxy_800": "example_problems/random.domain/rand-proxy_800.json",
    "rand_proxy_1500": "example_problems/random.domain/rand-proxy_1500.json",
    # OF-0c density ladder (prefix-nested starts, generated 2400-task pool).
    "maze_100": "example_problems/maze.domain/maze-proxy_100.json",
    "maze_200": "example_problems/maze.domain/maze-proxy_200.json",
    "maze_333": "example_problems/maze.domain/maze-proxy_333.json",
}


class EngageError(RuntimeError):
    """Treatment arm did not engage the static field, or baseline loaded one."""


class InfraError(RuntimeError):
    """rc!=0 / stale JSON / mem-kill: abort+retry, do NOT record fitness."""


def verify_engagement(log, treatment, fwkeep):
    """Validate baked-field engagement and return parsed guide-bake state."""
    loaded = bool(_LOAD_OK.search(log))
    fw_sk = _FW_SKIP.findall(log)
    live_pr = _LIVE_PRICING.findall(log)
    fw_skipped = int(fw_sk[-1]) if fw_sk else -1
    live_pricing = int(live_pr[-1]) if live_pr else -1
    if treatment:
        if not loaded:
            raise EngageError("treatment: no [GUIDE_BAKE] load=ok")
        if fw_skipped != 0:
            raise EngageError(
                f"treatment: fw_skipped={fw_skipped} (expected repair loop)")
        if fwkeep and live_pricing != 1:
            raise EngageError(
                f"treatment arm B: live_pricing={live_pricing} (expected 1)")
        if not fwkeep and live_pricing != 0:
            raise EngageError(
                f"treatment arm P: live_pricing={live_pricing} (expected 0)")
    else:
        if loaded:
            raise EngageError("baseline loaded a static field (control broken)")
    return {"loaded": loaded, "fw_skipped": fw_skipped,
            "live_pricing": live_pricing}


def resolve_problem_path(problem):
    """Resolve bench/map aliases while preserving explicit JSON paths."""
    return PROBLEM_ALIASES.get(str(problem), problem)


def _safe_stem(path):
    stem = os.path.splitext(os.path.basename(path))[0]
    safe = re.sub(r"[^A-Za-z0-9_.-]+", "_", stem)
    return safe[:80] or "eval"


def prepare_problem_input(problem, out_path, seed):
    """Return a seed-specific input JSON next to the base problem file.

    The LoRR driver resolves mapFile/agentFile/taskFile relative to the input
    JSON directory, so seed variants must stay beside the base JSON rather than
    inside the GGO workdir.
    """
    base = resolve_problem_path(problem)
    with open(base) as f:
        data = json.load(f)
    updated = dict(data)
    delay_config = dict(updated.get("delayConfig", {}))
    delay_config["seed"] = int(seed)
    updated["delayConfig"] = delay_config
    root, ext = os.path.splitext(base)
    # The pid keeps the variant unique across concurrent optimize PROCESSES
    # (e.g. arm B and arm P farms sharing a box): tags g{gen}_{i} and seeds
    # repeat across runs, and a shared variant would be race-deleted by the
    # other process's cleanup before lifelong opens it.
    variant = (f"{root}.ggo_{_safe_stem(out_path)}_p{os.getpid()}"
               f"_seed{int(seed)}{ext or '.json'}")
    tmp = f"{variant}.tmp.{os.getpid()}"
    with open(tmp, "w") as f:
        json.dump(updated, f, indent=2)
    os.replace(tmp, variant)
    return variant


def cleanup_problem_input(path, base_problem):
    if path != resolve_problem_path(base_problem):
        try:
            os.remove(path)
        except FileNotFoundError:
            pass


def build_run_args(input_file, out_path, ticks=3000, agents=None):
    args = [BINARY, "--inputFile", input_file, "-o", out_path,
            "--simulationTime", str(ticks), "-t", "1000"]
    if agents:
        args += ["-a", str(agents)]
    return args


def _tree_rss_mb(pid):
    try:
        import psutil
        p = psutil.Process(pid)
        rss = p.memory_info().rss
        for ch in p.children(recursive=True):
            try:
                rss += ch.memory_info().rss
            except Exception:
                pass
        return rss / (1 << 20)
    except Exception:
        return 0.0


def run_one(problem, out_path, ticks=3000, agents=None, seed=1,
            wfile=None, lam=None, fwkeep=True, mem_cap_mb=0, budget_probe=False):
    """Run a single lifelong instance. Returns dict(tasks, loaded, fw_skipped, ...).
    Raises InfraError on crash/stale/mem-kill, EngageError on engage mismatch."""
    if os.path.exists(out_path):
        os.remove(out_path)  # stale removal (C2-B1)
    env = dict(os.environ)
    # clean the env of any inherited LORR_* to avoid cross-contamination
    for k in list(env):
        if k.startswith("LORR_STATIC_GUIDE"):
            del env[k]
    treatment = wfile is not None
    if treatment:
        env["LORR_STATIC_GUIDE"] = "on"
        env["LORR_STATIC_GUIDE_FILE"] = wfile
        env["LORR_STATIC_GUIDE_FWKEEP"] = "on" if fwkeep else "off"
        if lam is not None:
            env["LORR_STATIC_GUIDE_LAMBDA"] = str(int(round(lam)))
    else:
        # baseline must KILL any map pin (eval binary may pin this map), else
        # the "incumbent" arm loads the static field -> EngageError (control).
        env["LORR_STATIC_GUIDE"] = "off"
    env["LORR_GUIDE_BAKE_LOG"] = "on"
    input_file = prepare_problem_input(problem, out_path, seed)
    args = build_run_args(input_file, out_path, ticks=ticks, agents=agents)
    t0 = time.time()
    log_path = out_path + ".log"
    try:
        with open(log_path, "w") as logf:
            proc = subprocess.Popen(args, env=env, stdout=logf,
                                    stderr=subprocess.STDOUT, text=True)
            while proc.poll() is None:
                if mem_cap_mb and _tree_rss_mb(proc.pid) > mem_cap_mb:
                    proc.kill()
                    proc.wait()
                    raise InfraError(f"mem cap {mem_cap_mb}MB exceeded")
                time.sleep(1.0)
        rc = proc.wait()
        try:
            with open(log_path) as lf:
                log = lf.read()
        except Exception:
            log = ""
        if rc != 0:
            raise InfraError(f"returncode {rc}")
        if not os.path.exists(out_path) or os.path.getmtime(out_path) <= t0:
            raise InfraError("stale/missing output JSON (crash mid-run)")
        engagement = verify_engagement(log, treatment=treatment, fwkeep=fwkeep)
        with open(out_path) as f:
            d = json.load(f)
        tasks = int(d.get("numTaskFinished", 0))
        return {"tasks": tasks, "loaded": engagement["loaded"],
                "fw_skipped": engagement["fw_skipped"],
                "live_pricing": engagement["live_pricing"],
                "wall_s": time.time() - t0, "makespan": d.get("makespan", 0)}
    finally:
        cleanup_problem_input(input_file, problem)


def fitness(problem, seeds, workdir, ticks=3000, agents=None,
            wfile=None, lam=None, fwkeep=True, floor_tasks=0, mem_cap_mb=0,
            tag="e"):
    """Mean -tasks over seeds. floor_tasks: behavioral-collapse threshold.
    Raises InfraError to signal 'retry, do not record' to the optimizer.
    tag makes the output path UNIQUE per theta (parallel-safe: no path race)."""
    total = 0
    for s in seeds:
        out = os.path.join(workdir, f"eval_{tag}_s{s}.json")
        r = run_one(problem, out, ticks=ticks, agents=agents, seed=s,
                    wfile=wfile, lam=lam, fwkeep=fwkeep,
                    mem_cap_mb=mem_cap_mb)
        if floor_tasks and r["tasks"] < floor_tasks:
            return FLOOR_FITNESS  # behavioral collapse
        total += r["tasks"]
    return -(total / len(seeds))  # minimize -mean_tasks


def fitness_multi(problems, seeds, workdir, ticks=3000, agents=None,
                  wfile=None, lam=None, fwkeep=True, floors=None,
                  baselines=None, mem_cap_mb=0, tag="e"):
    """Multi-density fitness (OF-0d): score theta over a (density x seed)
    CRN grid, one problem JSON per density.

    Aggregation: per-density mean tasks; with `baselines` (the incumbent's
    per-density mean over the SAME (density, seed) grid, computed once per
    run), each density is divided by its PAIRED baseline mean -- the
    denominator is aggregated before division and constant across thetas,
    so it cannot introduce per-theta ratio bias -- and densities are
    equal-weighted; returns -(mean ratio). Without `baselines`, returns
    -(mean of per-density means): with a single problem this is
    formula-identical to fitness() (pre-registered regression gate).
    `floors` is a per-density behavioral-collapse threshold list; any
    (density, seed) run under its density's floor floors the whole theta.
    A non-positive baseline is a configuration error and raises loudly
    (never the silent-0.0 degeneracy delta_pct tolerates)."""
    if baselines is not None:
        if len(baselines) != len(problems):
            raise ValueError("baselines/problems length mismatch")
        for b in baselines:
            if b <= 0:
                raise ValueError(f"non-positive baseline mean {b}")
    if floors is not None and len(floors) != len(problems):
        raise ValueError("floors/problems length mismatch")
    density_means = []
    for i, problem in enumerate(problems):
        floor_i = floors[i] if floors else 0
        total = 0
        for s in seeds:
            out = os.path.join(workdir, f"eval_{tag}_d{i}_s{s}.json")
            r = run_one(problem, out, ticks=ticks, agents=agents, seed=s,
                        wfile=wfile, lam=lam, fwkeep=fwkeep,
                        mem_cap_mb=mem_cap_mb)
            if floor_i and r["tasks"] < floor_i:
                return FLOOR_FITNESS  # behavioral collapse in this density
            total += r["tasks"]
        density_means.append(total / len(seeds))
    if baselines is not None:
        score = sum(m / b for m, b in zip(density_means, baselines)) / len(problems)
    else:
        score = sum(density_means) / len(problems)
    return -score
