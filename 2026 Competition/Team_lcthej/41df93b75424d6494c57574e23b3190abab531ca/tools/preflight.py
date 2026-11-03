#!/usr/bin/env python3
"""Local readiness checks before building/running LoRR experiments."""

from __future__ import annotations

import argparse
import json
import os
import platform
import shutil
import subprocess
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


class Check:
    def __init__(self, name: str, ok: bool, detail: str = "") -> None:
        self.name = name
        self.ok = ok
        self.detail = detail


def run(args: list[str], cwd: Path = ROOT, timeout: float = 30.0) -> subprocess.CompletedProcess[str] | None:
    try:
        return subprocess.run(
            args,
            cwd=cwd,
            text=True,
            encoding="utf-8",
            errors="replace",
            capture_output=True,
            timeout=timeout,
            check=False,
        )
    except (OSError, subprocess.TimeoutExpired):
        return None


def validate_configs_and_examples() -> Check:
    errors: list[str] = []
    for path in sorted(ROOT.glob("configs/**/*.yaml")) + sorted(ROOT.glob("configs/**/*.json")):
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except Exception as exc:  # noqa: BLE001 - preflight should report all parse errors.
            errors.append(f"{path.relative_to(ROOT)}: JSON parse failed: {exc}")
            continue
        parent = path.parent.name
        if parent == "bench":
            for idx, case in enumerate(data.get("cases", [])):
                input_path = case.get("input")
                if not input_path or not (ROOT / input_path).exists():
                    errors.append(f"{path.relative_to(ROOT)}: case {idx} missing input {input_path!r}")
        if parent == "candidates" and "variants" not in data:
            errors.append(f"{path.relative_to(ROOT)}: missing variants")
        if parent == "gates" and path.suffix == ".yaml" and "hard_fail" not in data:
            errors.append(f"{path.relative_to(ROOT)}: missing hard_fail")

    for path in sorted(ROOT.glob("example_problems/**/*.json")):
        try:
            json.loads(path.read_text(encoding="utf-8"))
        except Exception as exc:  # noqa: BLE001 - preflight should report all parse errors.
            errors.append(f"{path.relative_to(ROOT)}: example JSON parse failed: {exc}")

    return Check("configs/examples", not errors, "; ".join(errors[:4]) if errors else "all parse and resolve")


def run_python_tool_tests() -> Check:
    proc = run([sys.executable, "-m", "unittest", "discover", "-s", "tests/tools", "-p", "*_test.py"], timeout=120.0)
    if proc and proc.returncode == 0:
        return Check("python tool tests", True, "unittest tests/tools passed")
    detail = "could not start tests" if proc is None else (proc.stderr.strip() or proc.stdout.strip())
    return Check("python tool tests", False, detail[-500:])


def run_sillm_opt_in_check() -> Check:
    proc = run([sys.executable, "tools/check_sillm_default_opt_in.py"], timeout=60.0)
    if proc and proc.returncode == 0:
        return Check("SILLM default opt-in", True, proc.stdout.strip())
    detail = "could not start check" if proc is None else (proc.stderr.strip() or proc.stdout.strip())
    return Check("SILLM default opt-in", False, detail[-500:])


def command_check(name: str, command: str) -> Check:
    path = shutil.which(command)
    return Check(name, path is not None, path or f"{command} not found on PATH")


def linux_build_deps() -> list[Check]:
    checks = [
        command_check("bash", "bash"),
        command_check("cmake", "cmake"),
        command_check("make", "make"),
        command_check("g++", "g++"),
        command_check("python3", "python3"),
    ]
    proc = run(["g++", "-E", "-x", "c++", "-"], timeout=20.0)
    if shutil.which("g++"):
        boost_probe = subprocess.run(
            ["g++", "-E", "-x", "c++", "-"],
            cwd=ROOT,
            input="#include <boost/version.hpp>\n",
            text=True,
            encoding="utf-8",
            errors="replace",
            capture_output=True,
            timeout=20.0,
            check=False,
        )
        checks.append(Check("Boost headers", boost_probe.returncode == 0, "found" if boost_probe.returncode == 0 else boost_probe.stderr[-500:]))
    else:
        checks.append(Check("Boost headers", False, "cannot probe without g++"))
    if proc is None:
        pass
    return checks


def wsl_check() -> Check:
    if os.name != "nt":
        return Check("WSL", True, "not needed on non-Windows")
    wsl = shutil.which("wsl.exe") or shutil.which("wsl")
    if not wsl:
        return Check("WSL", False, "wsl.exe not found")
    proc = run([wsl, "sh", "-lc", "command -v bash cmake make g++ python3 >/dev/null && echo OK"], timeout=20.0)
    if proc and proc.returncode == 0 and "OK" in proc.stdout:
        return Check("WSL build tools", True, "bash/cmake/make/g++/python3 available in WSL")
    detail = "WSL not installed or build tools missing"
    if proc:
        stderr = proc.stderr or ""
        stdout = proc.stdout or ""
        raw_detail = (stderr.strip() or stdout.strip() or detail)[-500:]
        if "\x00" in raw_detail or "\ufffd" in raw_detail:
            detail = "WSL has no usable Linux distribution/toolchain; run wsl.exe --install, then install build packages inside WSL"
        else:
            detail = raw_detail
    return Check("WSL build tools", False, detail)


def binary_check() -> Check:
    candidates = [ROOT / "build" / "lifelong", ROOT / "build" / "lifelong.exe"]
    existing = [path for path in candidates if path.exists()]
    return Check("solver binary", bool(existing), str(existing[0].relative_to(ROOT)) if existing else "build/lifelong not built yet")


def print_check(check: Check) -> None:
    prefix = "OK" if check.ok else "MISSING"
    print(f"[{prefix}] {check.name}: {check.detail}")


def main(argv: list[str] | None = None) -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    if hasattr(sys.stderr, "reconfigure"):
        sys.stderr.reconfigure(encoding="utf-8", errors="replace")

    parser = argparse.ArgumentParser(description="Check local readiness before building/running LoRR.")
    parser.add_argument("--skip-tests", action="store_true", help="Skip Python tool unit tests")
    args = parser.parse_args(argv)

    checks: list[Check] = [
        Check("repo root", (ROOT / "CMakeLists.txt").exists(), str(ROOT)),
        validate_configs_and_examples(),
        run_sillm_opt_in_check(),
    ]
    if not args.skip_tests:
        checks.append(run_python_tool_tests())
    checks.append(binary_check())
    if os.name == "nt":
        checks.extend([command_check("Windows cmake", "cmake"), command_check("Windows g++", "g++"), command_check("Windows bash", "bash"), wsl_check()])
    else:
        checks.extend(linux_build_deps())

    for check in checks:
        print_check(check)

    hard_failures = [check for check in checks if not check.ok and check.name not in {"solver binary"}]
    if hard_failures:
        if os.name == "nt":
            print("\nNext setup step on Windows:")
            print("  Install WSL, then inside WSL install: cmake g++ libboost-all-dev python3-dev python3-pybind11")
            print("  After that run: ./compile.sh")
        else:
            print("\nNext setup step on Linux/WSL:")
            print("  sudo apt-get update && sudo apt-get install cmake g++ libboost-all-dev python3-dev python3-pybind11")
        return 2
    if not binary_check().ok:
        print("\nPreflight passed except the solver binary is not built yet. Run ./compile.sh in Linux/WSL.")
        return 1
    print("\nPreflight passed. The repository is ready to run local experiments.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
