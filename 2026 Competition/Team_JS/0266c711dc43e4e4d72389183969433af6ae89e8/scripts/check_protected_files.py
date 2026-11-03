#!/usr/bin/env python3
"""Check that Start-Kit protected files match an upstream reference."""

from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path


COMMON_PROTECTED = [
    "src/ActionModel.cpp",
    "src/Evaluation.cpp",
    "src/Logger.cpp",
    "src/States.cpp",
    "src/driver.cpp",
    "src/CompetitionSystem.cpp",
    "src/Grid.cpp",
    "src/common.cpp",
    "src/TaskManager.cpp",
    "src/Simulator.cpp",
    "src/DelayGenerator.cpp",
    "inc/ActionModel.h",
    "inc/Evaluation.h",
    "inc/Logger.h",
    "inc/SharedEnv.h",
    "inc/Tasks.h",
    "inc/CompetitionSystem.h",
    "inc/Grid.h",
    "inc/States.h",
    "inc/common.h",
    "inc/TaskManager.h",
    "inc/Simulator.h",
    "inc/DelayGenerator.h",
    "inc/Counter.h",
    "inc/Delay.h",
    "inc/Plan.h",
    "inc/nlohmann/json.hpp",
    "inc/nlohmann/json_fwd.hpp",
    "default_planner/Memory.h",
    "default_planner/heap.h",
    "default_planner/pibt.cpp",
    "default_planner/search_node.h",
    "default_planner/planner.h",
    "default_planner/search.cpp",
    "default_planner/utils.cpp",
    "default_planner/TrajLNS.h",
    "default_planner/flow.cpp",
    "default_planner/heuristics.cpp",
    "default_planner/pibt.h",
    "default_planner/scheduler.cpp",
    "default_planner/search.h",
    "default_planner/utils.h",
    "default_planner/Types.h",
    "default_planner/flow.h",
    "default_planner/heuristics.h",
    "default_planner/planner.cpp",
    "default_planner/scheduler.h",
    "default_planner/default_executor.cpp",
    "default_planner/default_executor.h",
    "default_planner/const.h",
    "python/__init__.py",
    "python/common/MAPFbinding.cpp",
    "python/common/opaque_types.h",
    "python/common/pyEntry.hpp",
    "python/common/pyExecutor.cpp",
    "python/common/pyExecutor.hpp",
    "python/common/pyMAPFPlanner.cpp",
    "python/common/pyMAPFPlanner.hpp",
    "python/common/pyTaskScheduler.cpp",
    "python/common/pyTaskScheduler.hpp",
]

EXECUTION_TRACK_PROTECTED = [
    "inc/MAPFPlanner.h",
    "src/MAPFPlanner.cpp",
    "inc/TaskScheduler.h",
    "src/TaskScheduler.cpp",
    "inc/Entry.h",
    "src/Entry.cpp",
    "inc/Plan.h",
]

SCHEDULER_TRACK_PROTECTED = [
    "inc/MAPFPlanner.h",
    "src/MAPFPlanner.cpp",
    "inc/Entry.h",
    "src/Entry.cpp",
    "inc/Executor.h",
    "src/Executor.cpp",
    "inc/Plan.h",
]


def run(args: list[str], cwd: Path, check: bool = True) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        args,
        cwd=cwd,
        check=check,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )


def git_blob(cwd: Path, ref: str, path: str) -> bytes | None:
    proc = subprocess.run(
        ["git", "show", f"{ref}:{path}"],
        cwd=cwd,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )
    if proc.returncode != 0:
        return None
    return proc.stdout


def tracked_files(cwd: Path) -> set[str]:
    proc = run(["git", "ls-files"], cwd)
    return set(proc.stdout.splitlines())


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--ref", default="origin/main", help="Reference tree to compare against")
    parser.add_argument(
        "--track",
        choices=["combined", "execution", "scheduler"],
        default="combined",
        help="Track-specific protected file policy",
    )
    args = parser.parse_args()

    cwd = Path.cwd()
    files = set(COMMON_PROTECTED)
    if args.track == "execution":
        files.update(EXECUTION_TRACK_PROTECTED)
    elif args.track == "scheduler":
        files.update(SCHEDULER_TRACK_PROTECTED)

    local_tracked = tracked_files(cwd)
    failures: list[str] = []
    missing_ref: list[str] = []
    missing_local: list[str] = []

    for path in sorted(files):
        if path not in local_tracked:
            missing_local.append(path)
            continue
        ref_blob = git_blob(cwd, args.ref, path)
        if ref_blob is None:
            missing_ref.append(path)
            continue
        local = (cwd / path).read_bytes()
        if local != ref_blob:
            failures.append(path)

    if missing_ref:
        print(f"Reference {args.ref!r} is missing {len(missing_ref)} protected paths:")
        for path in missing_ref:
            print(f"  missing-ref {path}")
    if missing_local:
        print(f"Local tree is missing {len(missing_local)} protected paths:")
        for path in missing_local:
            print(f"  missing-local {path}")
    if failures:
        print(f"Protected file drift detected against {args.ref}:")
        for path in failures:
            print(f"  modified {path}")
        return 1

    print(f"Protected file check passed for track={args.track} ref={args.ref}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
