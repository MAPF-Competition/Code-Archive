#!/usr/bin/env python3
"""Run a command with wall-clock and resident-memory hard limits."""

from __future__ import annotations

import argparse
import os
import resource
import signal
import subprocess
import sys
import time
from pathlib import Path


def parse_nonnegative_float(raw: str, default: float) -> float:
    try:
        value = float(raw)
    except (TypeError, ValueError):
        return default
    return max(0.0, value)


def process_rss_kb(pid: int, page_kb: int) -> int:
    try:
        fields = Path(f"/proc/{pid}/statm").read_text(encoding="utf-8").split()
    except OSError:
        return 0
    if len(fields) < 2:
        return 0
    try:
        return int(fields[1]) * page_kb
    except ValueError:
        return 0


def child_pids(pid: int) -> list[int]:
    children: list[int] = []
    task_dir = Path(f"/proc/{pid}/task")
    try:
        tids = list(task_dir.iterdir())
    except OSError:
        return children
    for tid_path in tids:
        children_path = tid_path / "children"
        try:
            raw = children_path.read_text(encoding="utf-8").strip()
        except OSError:
            continue
        if not raw:
            continue
        for token in raw.split():
            try:
                children.append(int(token))
            except ValueError:
                continue
    return children


def tree_rss_kb(root_pid: int, page_kb: int) -> int:
    total = 0
    seen: set[int] = set()
    stack = [root_pid]
    while stack:
        pid = stack.pop()
        if pid in seen:
            continue
        seen.add(pid)
        total += process_rss_kb(pid, page_kb)
        stack.extend(child_pids(pid))
    return total


def terminate_process_group(proc: subprocess.Popen[bytes], grace_sec: float) -> None:
    try:
        pgid = os.getpgid(proc.pid)
    except ProcessLookupError:
        return
    try:
        os.killpg(pgid, signal.SIGTERM)
    except ProcessLookupError:
        return
    deadline = time.monotonic() + max(0.0, grace_sec)
    while proc.poll() is None and time.monotonic() < deadline:
        time.sleep(0.05)
    if proc.poll() is None:
        try:
            os.killpg(pgid, signal.SIGKILL)
        except ProcessLookupError:
            pass


def normalized_return_code(return_code: int | None) -> int:
    if return_code is None:
        return 1
    if return_code < 0:
        return 128 + abs(return_code)
    return return_code


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--timeout-sec", default="0")
    parser.add_argument("--memory-limit-gib", default="128")
    parser.add_argument("--poll-interval-sec", default="0.25")
    parser.add_argument("--kill-grace-sec", default="2")
    parser.add_argument("--log-file", required=True)
    parser.add_argument("--time-file", required=True)
    parser.add_argument("command", nargs=argparse.REMAINDER)
    args = parser.parse_args()

    command = args.command
    if command and command[0] == "--":
        command = command[1:]
    if not command:
        parser.error("missing command after --")

    timeout_sec = parse_nonnegative_float(args.timeout_sec, 0.0)
    memory_limit_gib = parse_nonnegative_float(args.memory_limit_gib, 128.0)
    poll_interval_sec = max(0.05, parse_nonnegative_float(args.poll_interval_sec, 0.25))
    kill_grace_sec = parse_nonnegative_float(args.kill_grace_sec, 2.0)
    memory_limit_kb = int(memory_limit_gib * 1024 * 1024)
    page_kb = os.sysconf("SC_PAGE_SIZE") // 1024

    log_file = Path(args.log_file)
    time_file = Path(args.time_file)
    log_file.parent.mkdir(parents=True, exist_ok=True)
    time_file.parent.mkdir(parents=True, exist_ok=True)

    started = time.perf_counter()
    peak_rss_kb = 0
    memory_exceeded = False
    timeout_exceeded = False
    exit_code = 0

    with log_file.open("wb") as log_fp:
        proc = subprocess.Popen(
            command,
            stdout=log_fp,
            stderr=subprocess.STDOUT,
            preexec_fn=os.setsid,
        )
        while True:
            return_code = proc.poll()
            current_rss_kb = tree_rss_kb(proc.pid, page_kb)
            peak_rss_kb = max(peak_rss_kb, current_rss_kb)
            elapsed = time.perf_counter() - started

            if (
                return_code is None
                and memory_limit_kb > 0
                and current_rss_kb > memory_limit_kb
            ):
                memory_exceeded = True
                log_fp.write(
                    (
                        "\n[LORR_RESOURCE_LIMIT] "
                        f"memory_exceeded=1 rss_kb={current_rss_kb} "
                        f"limit_kb={memory_limit_kb} limit_gib={memory_limit_gib:.3f}\n"
                    ).encode("utf-8")
                )
                log_fp.flush()
                terminate_process_group(proc, kill_grace_sec)
                exit_code = 137
                break

            if return_code is None and timeout_sec > 0 and elapsed >= timeout_sec:
                timeout_exceeded = True
                log_fp.write(
                    (
                        "\n[LORR_RESOURCE_LIMIT] "
                        f"timeout_exceeded=1 wall_sec={elapsed:.6f} "
                        f"limit_sec={timeout_sec:.6f}\n"
                    ).encode("utf-8")
                )
                log_fp.flush()
                terminate_process_group(proc, kill_grace_sec)
                exit_code = 124
                break

            if return_code is not None:
                exit_code = normalized_return_code(return_code)
                break

            time.sleep(poll_interval_sec)

    wall_sec = time.perf_counter() - started
    child_maxrss_kb = resource.getrusage(resource.RUSAGE_CHILDREN).ru_maxrss
    peak_rss_kb = max(peak_rss_kb, int(child_maxrss_kb))
    with time_file.open("w", encoding="utf-8") as fp:
        fp.write(f"WALL_SEC={wall_sec:.6f}\n")
        fp.write(f"MAXRSS_KB={peak_rss_kb}\n")
        fp.write(f"PEAK_RSS_KB={peak_rss_kb}\n")
        fp.write(f"MEMORY_LIMIT_GIB={memory_limit_gib:.6f}\n")
        fp.write(f"MEMORY_LIMIT_KB={memory_limit_kb}\n")
        fp.write(f"MEMORY_EXCEEDED={1 if memory_exceeded else 0}\n")
        fp.write(f"TIMEOUT_EXCEEDED={1 if timeout_exceeded else 0}\n")

    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
