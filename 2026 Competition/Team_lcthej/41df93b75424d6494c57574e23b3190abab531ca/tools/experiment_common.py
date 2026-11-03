#!/usr/bin/env python3
"""Shared helpers for the LoRR experiment harness.

Configuration files in this harness use a JSON-compatible YAML subset: every
``*.yaml`` file is parsed with the Python standard-library ``json`` module.
That keeps the tooling dependency-free while leaving the files valid YAML.
"""

from __future__ import annotations

import csv
import datetime as _dt
import json
import math
import os
import platform
import re
import socket
import subprocess
from pathlib import Path
from typing import Any, Iterable, Mapping, Sequence

REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_BINARY = "./build/lifelong"
EXPERIMENT_ENV_OFF = {
    "LORR_SILLM_ENABLE": "0",
    "LORR_SILLM_DISABLE": "1",
    "LORR_SILLM_FORCE": "0",
    "LORR_SILLM_REQUIRE_MODEL": "0",
    "LORR_SOTA_DISABLE": "1",
    "LORR_SOTA_MODE": "off",
    "LORR_SOTA_SCHEDULER_ENABLE": "0",
    "LORR_SOTA_PLANNER_ENABLE": "0",
    "LORR_SOTA_EXECUTOR_ENABLE": "0",
    "LORR_SOTA_SCHEDULER_DISABLE": "1",
    "LORR_SOTA_PLANNER_DISABLE": "1",
    "LORR_SOTA_EXECUTOR_DISABLE": "1",
    "LORR_SOTA_ENABLE_LEARNED_RANKER": "0",
    "LORR_SOTA_LEARNED_VALIDATED": "0",
    "LORR_SOTA_TELEMETRY_PATH": "",
}


class ConfigError(ValueError):
    """Raised when a harness configuration file is malformed."""


def repo_root(start: Path | None = None) -> Path:
    start = start or REPO_ROOT
    try:
        proc = subprocess.run(
            ["git", "rev-parse", "--show-toplevel"],
            cwd=start,
            text=True,
            capture_output=True,
            check=False,
        )
        if proc.returncode == 0 and proc.stdout.strip():
            return Path(proc.stdout.strip()).resolve()
    except OSError:
        pass
    return REPO_ROOT


def utc_now_iso() -> str:
    return _dt.datetime.now(_dt.timezone.utc).replace(microsecond=0).isoformat().replace("+00:00", "Z")


def safe_git(args: Sequence[str], cwd: Path | None = None) -> str | None:
    try:
        proc = subprocess.run(
            ["git", *args],
            cwd=cwd or repo_root(),
            text=True,
            capture_output=True,
            check=False,
        )
    except OSError:
        return None
    if proc.returncode != 0:
        return None
    return proc.stdout.strip() or None


def git_sha(cwd: Path | None = None) -> str:
    return safe_git(["rev-parse", "HEAD"], cwd) or "unavailable"


def git_branch(cwd: Path | None = None) -> str:
    return safe_git(["branch", "--show-current"], cwd) or safe_git(["rev-parse", "--abbrev-ref", "HEAD"], cwd) or "unavailable"


def read_text_tail(path: Path, max_chars: int = 4096) -> str:
    try:
        data = path.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return ""
    if len(data) <= max_chars:
        return data
    return data[-max_chars:]


def tail_text(text: str | bytes | None, max_chars: int = 4096) -> str:
    if text is None:
        return ""
    if isinstance(text, bytes):
        text = text.decode("utf-8", errors="replace")
    if len(text) <= max_chars:
        return text
    return text[-max_chars:]


def load_json_yaml(path: Path) -> dict[str, Any]:
    try:
        text = path.read_text(encoding="utf-8")
    except OSError as exc:
        raise ConfigError(f"cannot read config {path}: {exc}") from exc
    try:
        data = json.loads(text)
    except json.JSONDecodeError as exc:
        raise ConfigError(
            f"{path} is not valid JSON-compatible YAML. This harness intentionally "
            "uses only the Python standard library, so configs must be JSON syntax "
            "even when the filename ends in .yaml."
        ) from exc
    if not isinstance(data, dict):
        raise ConfigError(f"{path} must contain a JSON object at the top level")
    return data


def write_json(path: Path, data: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2, sort_keys=True) + "\n", encoding="utf-8")


def read_json(path: Path) -> Any:
    with path.open("r", encoding="utf-8") as handle:
        return json.load(handle)


def normalize_bool(value: Any) -> bool:
    if isinstance(value, bool):
        return value
    if value is None:
        return False
    if isinstance(value, (int, float)):
        return value != 0
    return str(value).strip().lower() in {"1", "true", "yes", "on", "y"}


def env_from_pairs(pairs: Sequence[str] | None) -> dict[str, str]:
    env: dict[str, str] = {}
    for item in pairs or []:
        if "=" not in item:
            raise ConfigError(f"environment override {item!r} must be KEY=VALUE")
        key, value = item.split("=", 1)
        key = key.strip()
        if not key:
            raise ConfigError(f"environment override {item!r} has an empty key")
        env[key] = value
    return env


def merge_env(*maps: Mapping[str, Any] | None) -> dict[str, str]:
    merged: dict[str, str] = {}
    for mapping in maps:
        if not mapping:
            continue
        for key, value in mapping.items():
            merged[str(key)] = "" if value is None else str(value)
    return merged


def command_env(overrides: Mapping[str, Any] | None) -> dict[str, str]:
    env = os.environ.copy()
    for key, value in (overrides or {}).items():
        env[str(key)] = "" if value is None else str(value)
    return env


def discover_cmake_flags(root: Path | None = None) -> str:
    root = root or repo_root()
    cmake = root / "CMakeLists.txt"
    if not cmake.exists():
        return "unavailable"
    text = cmake.read_text(encoding="utf-8", errors="replace")
    matches = re.findall(r"set\s*\(\s*CMAKE_CXX_FLAGS_RELEASE\s+\"([^\"]*)\"\s*\)", text)
    return matches[-1] if matches else "unavailable"


def start_kit_version(root: Path | None = None) -> str:
    root = root or repo_root()
    for name in ("version.txt", "Changelog.md"):
        path = root / name
        if not path.exists():
            continue
        if name == "version.txt":
            text = path.read_text(encoding="utf-8", errors="replace").strip()
            return text or "unavailable"
        for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
            if "v3." in line or "Version" in line or "version" in line:
                return line.strip()[:120] or "unavailable"
    return "unavailable"


def experiment_dir_name(candidate: str, root: Path | None = None) -> str:
    root = root or repo_root()
    stamp = _dt.datetime.now(_dt.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    sha = (git_sha(root) or "unknown")[:12]
    safe_candidate = re.sub(r"[^A-Za-z0-9_.-]+", "_", candidate or "candidate").strip("_") or "candidate"
    return f"{stamp}_{sha}_{safe_candidate}"



def jsonable_env(value: Any) -> Any:
    if isinstance(value, Mapping):
        return {str(k): jsonable_env(v) for k, v in value.items()}
    if isinstance(value, list):
        return [jsonable_env(v) for v in value]
    if value is None:
        return ""
    return str(value)

def metadata(candidate: str, baseline_sha: str | None = None, env: Mapping[str, Any] | None = None, root: Path | None = None) -> dict[str, Any]:
    root = root or repo_root()
    return {
        "git_sha": git_sha(root),
        "branch": git_branch(root),
        "candidate": candidate,
        "baseline_sha": baseline_sha or git_sha(root),
        "build_type": "Release",
        "cmake_flags": discover_cmake_flags(root),
        "env": jsonable_env(env or {}),
        "date_utc": utc_now_iso(),
        "host": socket.gethostname(),
        "platform": platform.platform(),
        "start_kit_version": start_kit_version(root),
        "config_format": "JSON-compatible YAML subset parsed with Python json",
    }


def infer_domain(case_id: str | None = None, input_path: str | None = None) -> str:
    text = " ".join(part for part in (case_id, input_path) if part).lower()
    for token in ("iron_harvest", "warehouse", "fulfill", "maze", "room", "random", "city", "boston", "game", "orz"):
        if token in text:
            if token == "fulfill":
                return "warehouse"
            if token == "boston":
                return "city"
            if token == "orz":
                return "game"
            return token
    if input_path:
        parts = Path(input_path).parts
        for part in parts:
            if part.endswith(".domain"):
                return part[:-7]
    return "unknown"


def to_float(value: Any) -> float | None:
    if value is None or value == "":
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    if math.isnan(number):
        return None
    return number


def to_int(value: Any) -> int | None:
    if value is None or value == "":
        return None
    try:
        return int(float(value))
    except (TypeError, ValueError):
        return None


def csv_bool(value: Any) -> bool:
    return normalize_bool(value)


def read_csv_rows(path: Path) -> list[dict[str, str]]:
    with path.open("r", encoding="utf-8", newline="") as handle:
        return list(csv.DictReader(handle))


def write_csv_rows(path: Path, rows: Sequence[Mapping[str, Any]], fieldnames: Sequence[str]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(fieldnames), extrasaction="ignore")
        writer.writeheader()
        for row in rows:
            writer.writerow({key: row.get(key, "") for key in fieldnames})


def percentile(values: Sequence[float], pct: float) -> float | None:
    clean = sorted(v for v in values if v is not None and not math.isnan(v))
    if not clean:
        return None
    if len(clean) == 1:
        return clean[0]
    rank = (len(clean) - 1) * pct
    lo = int(math.floor(rank))
    hi = int(math.ceil(rank))
    if lo == hi:
        return clean[lo]
    frac = rank - lo
    return clean[lo] * (1 - frac) + clean[hi] * frac


def median(values: Sequence[float]) -> float | None:
    return percentile(values, 0.5)


def cvar_lower_tail(values: Sequence[float], fraction: float = 0.10) -> float | None:
    clean = sorted(v for v in values if v is not None and not math.isnan(v))
    if not clean:
        return None
    count = max(1, int(math.ceil(len(clean) * fraction)))
    return sum(clean[:count]) / count


def mean(values: Sequence[float]) -> float | None:
    clean = [v for v in values if v is not None and not math.isnan(v)]
    if not clean:
        return None
    return sum(clean) / len(clean)


def fmt_float(value: float | None, digits: int = 6) -> str:
    if value is None:
        return ""
    return f"{value:.{digits}f}"
