#!/usr/bin/env python3
"""Comprehensive benchmark comparison: Custom (LaCAM+ePIBT) vs Default (TF-PIBT+TrajLNS).

Discovers all JSON instances from example_problems/, generated_instances/, bench_instances/.
Runs both solvers, produces comparison tables and JSON results.

Usage:
    python3 bench.py                    # Run all instances (quick tier, sim <= 600)
    python3 bench.py --long             # Full simulation times (slower)
    python3 bench.py --domain maze      # Filter by domain
    python3 bench.py --max-agents 400   # Skip instances with more agents
    python3 bench.py --custom-only      # Only run custom solver
"""

import subprocess, json, os, sys, time, argparse, glob
from pathlib import Path
from datetime import datetime

ROOT = Path(os.path.dirname(os.path.abspath(__file__)))
CUSTOM_BIN = ROOT / "build" / "lifelong"
DEFAULT_BIN = ROOT / "build" / "lifelong_default"
OUT_DIR = ROOT / "bench_results"
os.makedirs(OUT_DIR, exist_ok=True)

MAX_QUICK_SIM = 600


def discover_all():
    sources = {
        "example_problems": str(ROOT / "example_problems"),
        "generated_instances": str(ROOT / "generated_instances"),
        "bench_instances": str(ROOT / "bench_instances"),
    }
    instances = []
    for src_name, src_dir in sources.items():
        if not os.path.isdir(src_dir):
            continue
        for json_path in sorted(glob.glob(f"{src_dir}/**/*.json", recursive=True)):
            if (
                "/maps/" in json_path
                or "/agents/" in json_path
                or "/tasks/" in json_path
            ):
                continue
            if "simulation_time.json" in json_path:
                continue
            try:
                d = json.load(open(json_path))
            except Exception:
                continue
            agents = d.get("teamSize", 0)
            if agents <= 0:
                continue
            domain = os.path.basename(os.path.dirname(json_path)).replace(".domain", "")
            name = os.path.basename(json_path).replace(".json", "")
            sim_time = d.get("simulationTime", 0)
            if sim_time <= 0:
                sim_time = _estimate_sim(agents, d.get("mapFile", ""))
            instances.append(
                {
                    "path": json_path,
                    "name": name,
                    "domain": domain,
                    "agents": agents,
                    "sim_time": sim_time,
                }
            )
    return instances


def _estimate_sim(agents, mapfile):
    m = mapfile.lower()
    if "256" in m or "boston" in m or "paris" in m:
        return min(3000, agents * 5)
    if "120" in m or "orz" in m or "brc" in m:
        return min(2000, agents * 3)
    if "warehouse" in m or "sortation" in m:
        return 2000
    return min(800, agents * 2)


def sim_time_for(inst, long_mode):
    stime = inst["sim_time"]
    if long_mode:
        return max(50, int(stime))
    return max(50, min(int(stime), MAX_QUICK_SIM))


def run_instance(binary_path, inst, sim_time, label, timeout_seconds):
    json_path = inst["path"]
    json_dir = os.path.dirname(json_path)
    out_file = OUT_DIR / f"{label}_{inst['domain']}_{inst['name']}.json"
    cmd = [
        str(binary_path),
        "-i",
        json_path,
        "-o",
        str(out_file),
        "--simulationTime",
        str(sim_time),
    ]
    start = time.time()
    try:
        proc = subprocess.run(
            cmd,
            capture_output=True,
            text=True,
            timeout=timeout_seconds,
            cwd=json_dir,
        )
        elapsed = time.time() - start
    except subprocess.TimeoutExpired:
        return _result(inst, "TIMEOUT", elapsed=timeout_seconds)
    if proc.returncode != 0:
        err = (proc.stderr or "")[:200]
        return _result(inst, "CRASH", elapsed=round(elapsed, 1), error=err)
    if not out_file.exists():
        return _result(inst, "NOOUTPUT", elapsed=round(elapsed, 1))
    with open(out_file) as f:
        d = json.load(f)
    plan_times = d.get("plannerTimes", [])
    return _result(
        inst,
        "OK",
        tasks=d.get("numTaskFinished", 0),
        pe=d.get("numPlannerErrors", 0),
        se=d.get("numScheduleErrors", 0),
        makespan=d.get("makespan", -1),
        elapsed=round(elapsed, 1),
        plan_avg=round(sum(plan_times) / len(plan_times), 1) if plan_times else -1,
        plan_n=len(plan_times),
    )


def _result(inst, status, **kw):
    return {
        "name": inst["name"],
        "domain": inst["domain"],
        "agents": inst["agents"],
        "sim_time": inst["sim_time"],
        "status": status,
        "tasks": kw.get("tasks", -1),
        "pe": kw.get("pe", -1),
        "se": kw.get("se", -1),
        "makespan": kw.get("makespan", -1),
        "elapsed": kw.get("elapsed", -1),
        "plan_avg": kw.get("plan_avg", -1),
        "plan_n": kw.get("plan_n", -1),
        "error": kw.get("error", ""),
    }


def print_comparison(custom_results, default_results=None, domain=None):
    if default_results is None:
        default_results = []
    dmap = {(r["name"], r["domain"]): r for r in default_results}
    if domain:
        custom_results = [r for r in custom_results if r["domain"] == domain]
        default_results = [r for r in default_results if r["domain"] == domain]
    ok_c = sum(1 for r in custom_results if r["status"] == "OK")
    ok_d = sum(1 for r in default_results if r["status"] == "OK")
    title = f"{domain or 'ALL'} ({ok_c}C-OK"
    if default_results:
        title += f" / {ok_d}D-OK"
    title += f" / {len(custom_results)} total)"
    print(f"\n{'=' * 120}")
    print(f"  {title}")
    print(f"{'=' * 120}")
    hdr = f"{'Instance':<40} {'Ag':<5} {'Sim':<6} {'Custom':<8} {'Default':<8} {'Diff':<8} {'C-PE':<6} {'D-PE':<6}"
    if domain is None:
        hdr += "  Domain"
    print(hdr)
    print(f"{'-' * 120}")
    ct, dt, cpe, dpe = 0, 0, 0, 0
    for cr in sorted(
        custom_results, key=lambda r: (r["domain"], r["agents"], r["sim_time"])
    ):
        nm = cr["name"][:39]
        dr = dmap.get((cr["name"], cr["domain"]), {})
        ctasks = cr["tasks"] if cr["status"] == "OK" else "?"
        dtasks = dr.get("tasks", "?") if dr.get("status") == "OK" else "?"
        diff = ""
        if (
            isinstance(ctasks, int)
            and isinstance(dtasks, int)
            and ctasks >= 0
            and dtasks >= 0
        ):
            diff = f"{ctasks - dtasks:+d}"
            ct += ctasks
            dt += dtasks
        cpe += cr.get("pe", 0) if isinstance(cr.get("pe"), int) else 0
        dpe += dr.get("pe", 0) if isinstance(dr.get("pe"), int) else 0
        dtag = "" if domain else f"  {cr['domain'][:20]}"
        print(
            f"{nm:<40} {str(cr['agents']):<5} {cr['sim_time']:<6} {str(ctasks):<8} "
            f"{str(dtasks):<8} {diff:<8} {str(cr.get('pe', '?')):<6} "
            f"{str(dr.get('pe', '?')):<6}{dtag}"
        )
    print(f"{'-' * 120}")
    print(
        f"{'TOTAL':<40} {'':<5} {'':<6} {ct:<8} {dt:<8} {(ct - dt):<8} {cpe:<6} {dpe:<6}"
    )
    if default_results and ct + dt > 0:
        if ct > dt:
            pct = (ct / dt - 1) * 100 if dt > 0 else float("inf")
            print(f"\n  >>> Custom WINS by {ct - dt} tasks (+{pct:.0f}%)")
        elif dt > ct:
            pct = (dt / ct - 1) * 100 if ct > 0 else float("inf")
            print(f"\n  >>> Default WINS by {dt - ct} tasks (+{pct:.0f}%)")
        else:
            print(f"\n  >>> TIE at {ct} tasks each")
    return ct, dt


def main():
    parser = argparse.ArgumentParser(description="LORR26 Comprehensive Benchmark")
    parser.add_argument("--long", action="store_true", help="Full simulation times")
    parser.add_argument("--domain", type=str, help="Filter by domain")
    parser.add_argument("--max-agents", type=int, default=2000, help="Max agent count")
    parser.add_argument("--max-instances", type=int, default=0, help="Limit total")
    parser.add_argument("--custom-only", action="store_true", help="Skip default")
    parser.add_argument("--output", type=str, default="", help="Output JSON file")
    args = parser.parse_args()

    instances = discover_all()
    if args.domain:
        instances = [
            i
            for i in instances
            if args.domain.lower() in i["domain"].lower()
            or args.domain.lower() in i["name"].lower()
        ]
    instances = [i for i in instances if i["agents"] <= args.max_agents]
    instances.sort(key=lambda x: (x["domain"], x["agents"], x["sim_time"]))
    if args.max_instances > 0:
        instances = instances[: args.max_instances]

    total_sim = sum(sim_time_for(i, args.long) for i in instances)
    mode = "LONG" if args.long else "QUICK"
    print(f"\n{'=' * 60}")
    print(f"  {len(instances)} instances ({mode}) — est wall: {total_sim * 0.005:.0f}s")
    print(f"  Custom:  {CUSTOM_BIN}")
    if not args.custom_only:
        print(f"  Default: {DEFAULT_BIN}")
    print(f"{'=' * 60}")

    # --- CUSTOM ---
    print(f"\n>>> CUSTOM (LaCAM+ePIBT)")
    custom_results = []
    t_start = time.time()
    for idx, inst in enumerate(instances):
        stime = sim_time_for(inst, args.long)
        timeout = max(60, int(stime * 0.3 + 30))
        print(
            f"  [{idx + 1}/{len(instances)}] {inst['domain'][:15]}/{inst['name'][:40]} "
            f"({inst['agents']}a, {stime}t)... ",
            end="",
            flush=True,
        )
        r = run_instance(CUSTOM_BIN, inst, stime, "custom", timeout)
        print(f"{r['status']} tasks={r['tasks']} pe={r['pe']} {r['elapsed']:.0f}s")
        custom_results.append(r)
    print(f"\nCustom: {time.time() - t_start:.0f}s")
    print_comparison(custom_results)

    # --- DEFAULT ---
    default_results = []
    if not args.custom_only:
        print(f"\n\n>>> DEFAULT (TF-PIBT+TrajLNS)")
        t_start = time.time()
        for idx, inst in enumerate(instances):
            stime = sim_time_for(inst, args.long)
            timeout = max(60, int(stime * 0.3 + 30))
            print(
                f"  [{idx + 1}/{len(instances)}] {inst['domain'][:15]}/{inst['name'][:40]} "
                f"({inst['agents']}a, {stime}t)... ",
                end="",
                flush=True,
            )
            r = run_instance(DEFAULT_BIN, inst, stime, "default", timeout)
            print(f"{r['status']} tasks={r['tasks']} pe={r['pe']} {r['elapsed']:.0f}s")
            default_results.append(r)
        print(f"\nDefault: {time.time() - t_start:.0f}s")
        print_comparison(default_results)

    # --- Per-domain comparison ---
    if not args.custom_only and default_results:
        domains = sorted(set(r["domain"] for r in custom_results + default_results))
        print(f"\n\n{'#' * 100}")
        print(f"  PER-DOMAIN BREAKDOWN")
        print(f"{'#' * 100}")
        total_ct, total_dt = 0, 0
        for d in domains:
            ct_i, dt_i = print_comparison(custom_results, default_results, domain=d)
            total_ct += ct_i
            total_dt += dt_i
        print(f"\n{'=' * 60}")
        print(
            f"  GRAND TOTAL — Custom: {total_ct}  |  Default: {total_dt}  |  Diff: {total_ct - total_dt}"
        )
        if total_ct > total_dt:
            print(
                f"  >>> Custom WINS by {total_ct - total_dt} tasks (+{(total_ct / total_dt - 1) * 100:.0f}%)"
            )
        elif total_dt > total_ct:
            print(f"  >>> Default WINS by {total_dt - total_ct} tasks")
        print(f"{'=' * 60}")

    # --- Save ---
    tag = datetime.now().strftime("%Y%m%d_%H%M%S")
    out_path = OUT_DIR / (args.output or f"bench_{mode.lower()}_{tag}.json")
    data = {
        "timestamp": datetime.now().isoformat(),
        "mode": mode,
        "instances": len(instances),
        "results_custom": custom_results,
    }
    if not args.custom_only:
        data["results_default"] = default_results
        data["summary"] = {
            "custom_tasks": sum(
                r.get("tasks", 0) for r in custom_results if r["status"] == "OK"
            ),
            "default_tasks": sum(
                r.get("tasks", 0) for r in default_results if r["status"] == "OK"
            ),
        }
    with open(out_path, "w") as f:
        json.dump(data, f, indent=2, default=str)
    print(f"\nSaved: {out_path}")


if __name__ == "__main__":
    main()
