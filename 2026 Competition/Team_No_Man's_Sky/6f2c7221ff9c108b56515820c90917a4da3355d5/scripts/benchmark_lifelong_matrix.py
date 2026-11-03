#!/usr/bin/env python3
"""
Matrix benchmark: LORR_PLANNER_TYPE × LORR_SCHEDULER_TYPE × LORR_GRAPH_GUIDANCE_TYPE
for the lifelong binary (random.domain by default).

Planners: DEFAULT (LoRR) plus straple PlannerType from info.hpp:
  PIBT, CAUSAL_PIBT, PIBT_TF, EPIBT, EPIBT_LNS, PEPIBT_LNS.
Schedulers: DEFAULT, GREEDY (CONST omitted).

Writes per-run logs to logs/*.log and a CSV table to logs/matrix_results.csv.

Parallel runs: multiple matrix cells build and execute concurrently (--parallel, default 8).
Each simulation subprocess uses a single OpenMP thread (OMP_NUM_THREADS=1) so cell runs
do not oversubscribe when several cells run at once.

Scheduler/planner average times are not exported by the simulator JSON (plannerTimes stay empty);
avg step time uses wall-clock / simulation steps. CSV includes F/R/C/w/T from actualPaths
(T = NA in path encoding): segment counts and, separately, sum of segment durations (ticks)
per action type plus total dur. total actions = number of (letter, duration) pairs; total dur
sums those durations. Extra: wall time (s), exit code.
"""

from __future__ import annotations

import argparse
import csv
import itertools
import json
import os
import re
import shutil
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path


ACTION_PAIR_RE = re.compile(r"([FRCWT])\s+(\d+)")


def repo_root() -> Path:
    return Path(__file__).resolve().parents[1]


def darwin_cmake_extra(repo: Path) -> list[str]:
    if sys.platform != "darwin":
        return []
    brew = shutil.which("brew")
    if not brew:
        return []
    try:
        boost = subprocess.run(
            [brew, "--prefix", "boost"],
            capture_output=True,
            text=True,
            check=True,
        ).stdout.strip()
        libomp = subprocess.run(
            [brew, "--prefix", "libomp"],
            capture_output=True,
            text=True,
            check=True,
        ).stdout.strip()
    except (subprocess.CalledProcessError, FileNotFoundError):
        return []
    return [
        f"-DBoost_NO_BOOST_CMAKE=ON",
        f"-DBoost_ROOT={boost}",
        f"-DOpenMP_ROOT={libomp}",
        "-DOpenMP_CXX_FLAGS=-Xpreprocessor -fopenmp -I" + libomp + "/include",
        "-DOpenMP_C_FLAGS=-Xpreprocessor -fopenmp -I" + libomp + "/include",
        "-DOpenMP_CXX_LIB_NAMES=omp",
        "-DOpenMP_C_LIB_NAMES=omp",
        f"-DOpenMP_omp_LIBRARY={libomp}/lib/libomp.dylib",
    ]


def configure_build(
    repo: Path,
    build_dir: Path,
    planner: str,
    scheduler: str,
    guidance: str,
    logf,
) -> None:
    extra = darwin_cmake_extra(repo)
    cmd = [
        "cmake",
        "-B",
        str(build_dir),
        "-S",
        str(repo),
        "-DCMAKE_BUILD_TYPE=Release",
        "-DPYTHON=OFF",
        "-DBUILD_TESTS=OFF",
        f"-DLORR_PLANNER_TYPE={planner}",
        f"-DLORR_SCHEDULER_TYPE={scheduler}",
        f"-DLORR_GRAPH_GUIDANCE_TYPE={guidance}",
        *extra,
    ]
    logf.write("$ " + " ".join(cmd) + "\n")
    logf.flush()
    subprocess.run(
        cmd,
        check=True,
        cwd=str(repo),
        stdout=logf,
        stderr=subprocess.STDOUT,
        text=True,
    )


def build(repo: Path, build_dir: Path, logf, parallel_compile_jobs: int) -> None:
    j = max(1, parallel_compile_jobs)
    cmd = ["cmake", "--build", str(build_dir), f"-j{j}"]
    logf.write("$ " + " ".join(cmd) + "\n")
    logf.flush()
    subprocess.run(
        cmd,
        check=True,
        cwd=str(repo),
        stdout=logf,
        stderr=subprocess.STDOUT,
        text=True,
    )


def count_segments_and_durations(
    actual_paths,
) -> tuple[int, int, int, int, int, int, int, int, int, int]:
    """Per action type: segment count and sum of segment durations (simulator ticks)."""
    fc = rc = cc = wc = tc = 0
    fd = rd = cd = wd = td = 0
    if not actual_paths:
        return fc, rc, cc, wc, tc, fd, rd, cd, wd, td
    blob = json.dumps(actual_paths)
    for ch, d_s in ACTION_PAIR_RE.findall(blob):
        d = int(d_s)
        if ch == "F":
            fc += 1
            fd += d
        elif ch == "R":
            rc += 1
            rd += d
        elif ch == "C":
            cc += 1
            cd += d
        elif ch == "W":
            wc += 1
            wd += d
        elif ch == "T":
            tc += 1
            td += d
    return fc, rc, cc, wc, tc, fd, rd, cd, wd, td


def avg_planner_ms_from_json(data: dict) -> str:
    pt = data.get("plannerTimes")
    if not pt or not isinstance(pt, list) or len(pt) == 0:
        return ""
    try:
        xs = [float(x) for x in pt]
        return f"{sum(xs) / len(xs):.6f}"
    except (TypeError, ValueError):
        return ""


def planner_label(planner: str, epibt_depth: int) -> str:
    if planner == "EPIBT":
        return f"EPIBT({epibt_depth})"
    if planner == "EPIBT_LNS":
        return f"EPIBT_LNS(d={epibt_depth})"
    if planner == "PEPIBT_LNS":
        return f"PEPIBT_LNS(d={epibt_depth})"
    return planner


def single_thread_run_env() -> dict[str, str]:
    """Environment so each lifelong run uses one OpenMP / BLAS thread."""
    e = os.environ.copy()
    for k, v in (
        ("OMP_NUM_THREADS", "1"),
        ("OMP_THREAD_LIMIT", "1"),
        ("OPENBLAS_NUM_THREADS", "1"),
        ("MKL_NUM_THREADS", "1"),
        ("VECLIB_MAXIMUM_THREADS", "1"),
        ("NUMEXPR_NUM_THREADS", "1"),
    ):
        e[k] = v
    return e


def default_build_jobs(parallel_cells: int) -> int:
    cpu = os.cpu_count() or 8
    return max(1, min(32, cpu // max(1, parallel_cells)))


def run_matrix_cell(
    repo: Path,
    root_build_dir: Path,
    inp: Path,
    logs_dir: Path,
    test_id: int,
    planner: str,
    scheduler: str,
    guidance: str,
    steps: int,
    epibt_depth: int,
    build_jobs: int,
) -> dict:
    tag = f"{test_id:02d}_{planner}_{scheduler}_{guidance}"
    log_path = logs_dir / f"run_{tag}.log"
    out_json = logs_dir / f"out_{tag}.json"
    cell_build = root_build_dir / f"cell_{tag}"
    cell_build.mkdir(parents=True, exist_ok=True)
    exe = cell_build / "lifelong"

    with open(log_path, "w", encoding="utf-8") as logf:
        try:
            logf.write(f"# configure {planner} {scheduler} {guidance}\n")
            logf.write(f"# build dir: {cell_build}\n")
            configure_build(repo, cell_build, planner, scheduler, guidance, logf)
            logf.write("# build\n")
            build(repo, cell_build, logf, build_jobs)
        except subprocess.CalledProcessError as e:
            logf.write(f"\nBUILD FAILED exit={e.returncode}\n")
            return {
                "task type": "MAPF_T",
                "map type": "RANDOM",
                "test id": str(test_id),
                "scheduler type": scheduler,
                "planner type": planner_label(planner, epibt_depth),
                "graph guidance type": guidance.lower(),
                "agents num": "",
                "steps num": str(steps),
                "finished tasks": "",
                "throughput": "",
                "F": "",
                "R": "",
                "C": "",
                "w": "",
                "T": "",
                "total actions": "",
                "F dur": "",
                "R dur": "",
                "C dur": "",
                "w dur": "",
                "T dur": "",
                "total dur": "",
                "avg step time (ms)": "",
                "avg scheduler time (ms)": "",
                "avg planner time (ms)": "",
                "exit code": str(e.returncode),
                "wall time (s)": "",
                "note": "build_failed",
            }

        if not exe.is_file():
            with open(log_path, "a", encoding="utf-8") as af:
                af.write("\nNo lifelong binary after build\n")
            return {
                "task type": "MAPF_T",
                "map type": "RANDOM",
                "test id": str(test_id),
                "scheduler type": scheduler,
                "planner type": planner_label(planner, epibt_depth),
                "graph guidance type": guidance.lower(),
                "agents num": "",
                "steps num": str(steps),
                "finished tasks": "",
                "throughput": "",
                "F": "",
                "R": "",
                "C": "",
                "w": "",
                "T": "",
                "total actions": "",
                "F dur": "",
                "R dur": "",
                "C dur": "",
                "w dur": "",
                "T dur": "",
                "total dur": "",
                "avg step time (ms)": "",
                "avg scheduler time (ms)": "",
                "avg planner time (ms)": "",
                "exit code": "-1",
                "wall time (s)": "",
                "note": "no_binary",
            }

        cmd = [
            str(exe),
            "--inputFile",
            str(inp),
            "-o",
            str(out_json),
            "-c",
            "2",
            "-s",
            str(steps),
            "-d",
            "3",
        ]
        run_env = single_thread_run_env()
        t0 = time.perf_counter()
        try:
            with open(log_path, "a", encoding="utf-8") as af:
                af.write("\n# run simulation (OMP_NUM_THREADS=1)\n")
                af.write("$ " + " ".join(cmd) + "\n")
                af.flush()
                p = subprocess.run(
                    cmd,
                    cwd=str(repo),
                    stdout=af,
                    stderr=subprocess.STDOUT,
                    text=True,
                    env=run_env,
                )
            wall = time.perf_counter() - t0
            rc = p.returncode
        except Exception as ex:
            wall = time.perf_counter() - t0
            rc = -1
            with open(log_path, "a", encoding="utf-8") as af:
                af.write(f"\nRUN EXCEPTION: {ex}\n")

        task_type = "MAPF_T"
        agents = ""
        finished = ""
        thr = ""
        f = r = c = w = t_na = tot = ""
        fd = rd = cd = wd = td = totd = ""
        avg_step = ""
        avg_plan = ""

        if out_json.is_file() and rc == 0:
            try:
                data = json.loads(out_json.read_text(encoding="utf-8"))
                task_type = data.get("actionModel", "MAPF_T")
                agents = str(data.get("teamSize", ""))
                finished = str(data.get("numTaskFinished", ""))
                msteps = int(data.get("makespan", steps))
                if msteps > 0 and finished.isdigit():
                    thr = f"{int(finished) / msteps:.6f}"
                (
                    fc,
                    rr,
                    cc,
                    wc,
                    tc,
                    fdi,
                    rdi,
                    cdi,
                    wdi,
                    tdi,
                ) = count_segments_and_durations(data.get("actualPaths"))
                f, r, c, w = str(fc), str(rr), str(cc), str(wc)
                t_na = str(tc)
                tot = str(fc + rr + cc + wc + tc)
                fd, rd, cd, wd, td = (
                    str(fdi),
                    str(rdi),
                    str(cdi),
                    str(wdi),
                    str(tdi),
                )
                totd = str(fdi + rdi + cdi + wdi + tdi)
                avg_step = f"{1000.0 * wall / max(msteps, 1):.6f}"
                avg_plan = avg_planner_ms_from_json(data)
            except (json.JSONDecodeError, ValueError, TypeError) as ex:
                with open(log_path, "a", encoding="utf-8") as af:
                    af.write(f"\nparse json failed: {ex}\n")

        return {
            "task type": task_type,
            "map type": "RANDOM",
            "test id": str(test_id),
            "scheduler type": scheduler,
            "planner type": planner_label(planner, epibt_depth),
            "graph guidance type": guidance.lower(),
            "agents num": agents,
            "steps num": str(steps),
            "finished tasks": finished,
            "throughput": thr,
            "F": f,
            "R": r,
            "C": c,
            "w": w,
            "T": t_na,
            "total actions": tot,
            "F dur": fd,
            "R dur": rd,
            "C dur": cd,
            "w dur": wd,
            "T dur": td,
            "total dur": totd,
            "avg step time (ms)": avg_step,
            "avg scheduler time (ms)": "",
            "avg planner time (ms)": avg_plan,
            "exit code": str(rc),
            "wall time (s)": f"{wall:.3f}",
            "note": "",
        }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--input",
        type=Path,
        default=None,
        help="Input JSON (default: example_problems/random.domain/random_32_32_20_100.json)",
    )
    ap.add_argument("--steps", type=int, default=800, help="Simulation steps (-s)")
    ap.add_argument(
        "--build-dir",
        type=Path,
        default=None,
        help="Root CMake build directory (default: <repo>/bench_build); each cell uses a subdir cell_<tag>/",
    )
    ap.add_argument(
        "--parallel",
        "-P",
        type=int,
        default=8,
        metavar="N",
        dest="parallel_cells",
        help="Run up to N matrix cells concurrently (configure+build+simulate per cell)",
    )
    ap.add_argument(
        "--build-jobs",
        type=int,
        default=None,
        metavar="J",
        help="cmake --build -j J per cell (default: CPU//parallel, capped at 32)",
    )
    ap.add_argument(
        "--epibt-depth",
        type=int,
        default=3,
        help="Shown in planner column for EPIBT; must match CMake EPIBT_DEPTH if you change it",
    )
    args = ap.parse_args()

    repo = repo_root()
    build_dir = args.build_dir or (repo / "bench_build")
    inp = args.input or (
        repo / "example_problems" / "random.domain" / "random_32_32_20_100.json"
    )
    if not inp.is_file():
        print(f"Missing input file: {inp}", file=sys.stderr)
        return 1

    logs_dir = repo / "logs"
    logs_dir.mkdir(parents=True, exist_ok=True)

    planners = [
        "DEFAULT",
        "PIBT",
        "CAUSAL_PIBT",
        "PIBT_TF",
        "EPIBT",
        #"EPIBT_LNS",
        #"PEPIBT_LNS",
    ]
    schedulers = ["DEFAULT", "GREEDY"]
    guidances = ["DISABLE", "ENABLE"]

    build_dir.mkdir(parents=True, exist_ok=True)
    parallel = max(1, args.parallel_cells)
    build_jobs = (
        args.build_jobs
        if args.build_jobs is not None
        else default_build_jobs(parallel)
    )

    jobs: list[tuple[int, str, str, str]] = []
    test_id = 0
    for planner, scheduler, guidance in itertools.product(
        planners, schedulers, guidances
    ):
        jobs.append((test_id, planner, scheduler, guidance))
        test_id += 1

    by_test_id: dict[int, dict] = {}
    with ThreadPoolExecutor(max_workers=parallel) as executor:
        future_to_tid = {
            executor.submit(
                run_matrix_cell,
                repo,
                build_dir,
                inp,
                logs_dir,
                tid,
                planner,
                scheduler,
                guidance,
                args.steps,
                args.epibt_depth,
                build_jobs,
            ): tid
            for tid, planner, scheduler, guidance in jobs
        }
        for fut in as_completed(future_to_tid):
            tid = future_to_tid[fut]
            by_test_id[tid] = fut.result()

    rows = [by_test_id[i] for i in sorted(by_test_id)]

    csv_path = logs_dir / "matrix_results.csv"
    fieldnames = [
        "task type",
        "map type",
        "test id",
        "scheduler type",
        "planner type",
        "graph guidance type",
        "agents num",
        "steps num",
        "finished tasks",
        "throughput",
        "F",
        "R",
        "C",
        "w",
        "T",
        "total actions",
        "F dur",
        "R dur",
        "C dur",
        "w dur",
        "T dur",
        "total dur",
        "avg step time (ms)",
        "avg scheduler time (ms)",
        "avg planner time (ms)",
        "exit code",
        "wall time (s)",
        "note",
    ]
    with open(csv_path, "w", newline="", encoding="utf-8") as cf:
        writer = csv.DictWriter(cf, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)

    print(f"Wrote {csv_path} ({len(rows)} rows)")

    md_path = logs_dir / "matrix_results.md"
    with open(csv_path, newline="", encoding="utf-8") as cf:
        table = list(csv.reader(cf))
    if table:
        lines = [
            "| " + " | ".join(table[0]) + " |",
            "| " + " | ".join("---" for _ in table[0]) + " |",
        ]
        for r in table[1:]:
            lines.append("| " + " | ".join(r) + " |")
        md_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
        print(f"Wrote {md_path}")

    return 0


if __name__ == "__main__":
    sys.exit(main())
