#!/usr/bin/env python3
"""Build deterministic per-map planning-budget reports from LORR_PROF logs."""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import re
import sys
import tempfile
from typing import Any, Mapping, Sequence

from budget_profile_view import render_report_html


SCHEMA_VERSION = 1
HEADROOM_MAX_SHARE = 0.25
DOMINANT_PHASE_SHARE = 0.50
TIGHT_BUDGET_SHARE = 0.85
SCHEDULER_P95_ALERT_SHARE = 0.40
HIGH_SCALE_RATIO = 4.0
MEDIUM_SCALE_RATIO = 1.5
DEFAULT_JSON_NAME = "budget_profile.json"
DEFAULT_HTML_NAME = "budget_profile.html"

TICK_PATTERN = re.compile(
    r"\[PROF_TICK\]\s+tick=(-?\d+)\s+phase=([A-Za-z0-9_]+)"
    r"\s+us=(\d+)\s+ms=([0-9]+(?:\.[0-9]+)?)"
)
COUNTER_PATTERN = re.compile(
    r"\[PROF_COUNTER\]\s+name=([A-Za-z0-9_]+)\s+value=(-?\d+)"
)
PROCESS_PATTERN = re.compile(
    r"\[PROF_PROCESS\]\s+hw_threads=(\d+)\s+threads=(\d+)\s+"
    r"user_ms=(\d+)\s+sys_ms=(\d+)\s+rss_kb=(\d+)"
)
KNOBS_PATTERN = re.compile(r"^\[Knobs\]\s+(.*)$", re.MULTILINE)
TIME_PATTERNS = {
    "cpu_pct": re.compile(r"Percent of CPU this job got:\s*([0-9.]+)%"),
    "elapsed": re.compile(r"Elapsed \(wall clock\) time.*?:\s*([^\n]+)"),
    "max_rss_kb": re.compile(r"Maximum resident set size \(kbytes\):\s*(\d+)"),
}


@dataclass(frozen=True)
class Scale:
    agents: int
    cells: int
    horizon: int
    width: int | None = None
    height: int | None = None
    walkable: int | None = None


@dataclass(frozen=True)
class InstanceSpec:
    name: str
    log_path: Path
    result_path: Path | None
    time_path: Path | None
    local: Scale
    hidden: Scale | None


@dataclass(frozen=True)
class ProfileManifest:
    title: str
    window_ms: float
    source: Mapping[str, Any]
    comparison: Mapping[str, Any]
    instances: tuple[InstanceSpec, ...]
    manifest_path: Path


@dataclass(frozen=True)
class Distribution:
    n: int
    avg_ms: float
    p50_ms: float
    p95_ms: float
    max_ms: float
    sum_seconds: float


@dataclass(frozen=True)
class InstanceReport:
    name: str
    local: Mapping[str, Any]
    hidden: Mapping[str, Any] | None
    phases: Mapping[str, Distribution]
    tasks_finished: int
    planner_errors: int
    schedule_errors: int
    max_rss_kb: int
    cpu_pct: float | None
    elapsed: str | None
    knobs: Mapping[str, str]
    counters: Mapping[str, int]
    window_used_ms: float
    window_used_pct: float
    regime: str
    bottlenecks: tuple[str, ...]
    deadline: Mapping[str, Any]
    guide_supply_pct: float | None
    scaling: Mapping[str, Any]
    search_policy: Mapping[str, str]


@dataclass(frozen=True)
class BudgetReport:
    schema_version: int
    title: str
    window_ms: float
    source: Mapping[str, Any]
    comparison: Mapping[str, Any]
    instances: tuple[InstanceReport, ...]


def _require_mapping(value: Any, label: str) -> Mapping[str, Any]:
    if not isinstance(value, dict):
        raise ValueError(f"{label} must be an object")
    return value


def _require_positive_int(mapping: Mapping[str, Any], key: str, label: str) -> int:
    value = mapping.get(key)
    if not isinstance(value, int) or isinstance(value, bool) or value <= 0:
        raise ValueError(f"{label}.{key} must be a positive integer")
    return value


def _parse_scale(value: Any, label: str) -> Scale:
    mapping = _require_mapping(value, label)
    width = mapping.get("width")
    height = mapping.get("height")
    walkable = mapping.get("walkable")
    for key, optional_value in (
        ("width", width),
        ("height", height),
        ("walkable", walkable),
    ):
        if optional_value is not None and (
            not isinstance(optional_value, int)
            or isinstance(optional_value, bool)
            or optional_value <= 0
        ):
            raise ValueError(f"{label}.{key} must be a positive integer")
    if (width is None) != (height is None):
        raise ValueError(f"{label}.width and {label}.height must be supplied together")
    cells = _require_positive_int(mapping, "cells", label)
    if width is not None and width * height != cells:
        raise ValueError(f"{label}.width * height must equal cells")
    if walkable is not None and walkable > cells:
        raise ValueError(f"{label}.walkable must not exceed cells")
    return Scale(
        agents=_require_positive_int(mapping, "agents", label),
        cells=cells,
        horizon=_require_positive_int(mapping, "horizon", label),
        width=width,
        height=height,
        walkable=walkable,
    )


def _parse_comparison(
    value: Any,
    instances: Sequence[InstanceSpec],
) -> Mapping[str, Any]:
    if value is None:
        return {}
    mapping = _require_mapping(value, "comparison")
    horizon = _require_positive_int(mapping, "horizon", "comparison")
    required = mapping.get("required_instances")
    if not isinstance(required, list) or not required or not all(
        isinstance(name, str) and name.strip() for name in required
    ):
        raise ValueError("comparison.required_instances must be a non-empty string array")
    normalized_required = tuple(name.strip() for name in required)
    if len(set(normalized_required)) != len(normalized_required):
        raise ValueError("comparison.required_instances contains duplicates")
    actual_names = tuple(instance.name for instance in instances)
    if set(normalized_required) != set(actual_names):
        raise ValueError(
            "comparison required_instances must exactly match measured instances"
        )
    mismatched = tuple(
        instance.name
        for instance in instances
        if instance.local.horizon != horizon
    )
    if mismatched:
        raise ValueError(
            "comparison horizon does not match: " + ", ".join(mismatched)
        )
    return {
        "horizon": horizon,
        "required_instances": normalized_required,
        "status": "comparable",
    }


def _resolve_input_path(root: Path, value: Any, label: str) -> Path:
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{label} must be a non-empty path")
    resolved = (root / value).resolve()
    if not resolved.is_file():
        raise ValueError(f"{label} does not exist: {resolved}")
    return resolved


def _optional_input_path(root: Path, value: Any, label: str) -> Path | None:
    if value is None:
        return None
    return _resolve_input_path(root, value, label)


def _parse_instance(root: Path, value: Any, index: int) -> InstanceSpec:
    label = f"instances[{index}]"
    mapping = _require_mapping(value, label)
    name = mapping.get("name")
    if not isinstance(name, str) or not name.strip():
        raise ValueError(f"{label}.name must be a non-empty string")
    hidden_value = mapping.get("hidden")
    return InstanceSpec(
        name=name.strip(),
        log_path=_resolve_input_path(root, mapping.get("log"), f"{label}.log"),
        result_path=_optional_input_path(root, mapping.get("result"), f"{label}.result"),
        time_path=_optional_input_path(root, mapping.get("time"), f"{label}.time"),
        local=_parse_scale(mapping.get("local"), f"{label}.local"),
        hidden=None if hidden_value is None else _parse_scale(hidden_value, f"{label}.hidden"),
    )


def load_manifest(path: Path | str) -> ProfileManifest:
    manifest_path = Path(path).resolve()
    raw = json.loads(manifest_path.read_text(encoding="utf-8"))
    mapping = _require_mapping(raw, "manifest")
    if mapping.get("schema_version") != SCHEMA_VERSION:
        raise ValueError(f"schema_version must be {SCHEMA_VERSION}")
    title = mapping.get("title")
    window_ms = mapping.get("window_ms")
    instance_values = mapping.get("instances")
    if not isinstance(title, str) or not title.strip():
        raise ValueError("title must be a non-empty string")
    if not isinstance(window_ms, (int, float)) or isinstance(window_ms, bool) or window_ms <= 0:
        raise ValueError("window_ms must be positive")
    if not isinstance(instance_values, list) or not instance_values:
        raise ValueError("instances must be a non-empty array")
    raw_names = tuple(
        value.get("name")
        for value in instance_values
        if isinstance(value, dict)
    )
    if len(raw_names) == len(instance_values) and len(set(raw_names)) != len(raw_names):
        raise ValueError("duplicate instance name")
    instances = tuple(
        _parse_instance(manifest_path.parent, value, index)
        for index, value in enumerate(instance_values)
    )
    names = tuple(instance.name for instance in instances)
    if len(set(names)) != len(names):
        raise ValueError("duplicate instance name")
    source = _require_mapping(mapping.get("source", {}), "source")
    comparison = _parse_comparison(mapping.get("comparison"), instances)
    return ProfileManifest(
        title=title.strip(),
        window_ms=float(window_ms),
        source={str(key): value for key, value in source.items()},
        comparison=comparison,
        instances=instances,
        manifest_path=manifest_path,
    )


def _distribution(values: Sequence[float]) -> Distribution:
    if not values:
        return Distribution(0, 0.0, 0.0, 0.0, 0.0, 0.0)
    ordered = tuple(sorted(values))

    def percentile(quantile: float) -> float:
        index = round(quantile * (len(ordered) - 1))
        return ordered[index]

    total_ms = math.fsum(ordered)
    return Distribution(
        n=len(ordered),
        avg_ms=round(total_ms / len(ordered), 3),
        p50_ms=round(percentile(0.50), 3),
        p95_ms=round(percentile(0.95), 3),
        max_ms=round(ordered[-1], 3),
        sum_seconds=round(total_ms / 1000.0, 3),
    )


def _parse_phases(log_text: str) -> Mapping[str, Distribution]:
    observations = tuple(
        (match.group(2), float(match.group(4)))
        for match in TICK_PATTERN.finditer(log_text)
    )
    phase_names = tuple(sorted({phase for phase, _ in observations}))
    return {
        phase: _distribution(tuple(value for name, value in observations if name == phase))
        for phase in phase_names
    }


def _parse_key_values(payload: str) -> Mapping[str, str]:
    entries = tuple(token.split("=", 1) for token in payload.split() if "=" in token)
    return {key: value for key, value in entries}


def _parse_log_metadata(
    log_text: str,
) -> tuple[Mapping[str, str], Mapping[str, int], int, int]:
    knob_matches = tuple(KNOBS_PATTERN.finditer(log_text))
    knobs = {} if not knob_matches else _parse_key_values(knob_matches[-1].group(1))
    counters = {
        match.group(1): int(match.group(2))
        for match in COUNTER_PATTERN.finditer(log_text)
    }
    process_matches = tuple(PROCESS_PATTERN.finditer(log_text))
    process_rss = 0 if not process_matches else int(process_matches[-1].group(5))
    timeout_count = len(
        re.findall(
            r"planner[^\n]*timeout|timeout[^\n]*planner",
            log_text,
            re.IGNORECASE,
        )
    )
    return knobs, counters, process_rss, timeout_count


def _parse_result(path: Path | None) -> Mapping[str, int]:
    if path is None:
        return {}
    raw = _require_mapping(json.loads(path.read_text(encoding="utf-8")), "result")
    keys = ("numTaskFinished", "numPlannerErrors", "numScheduleErrors")
    return {
        key: int(raw.get(key, 0))
        for key in keys
        if isinstance(raw.get(key, 0), int)
        and not isinstance(raw.get(key, 0), bool)
    }


def _parse_time(path: Path | None) -> Mapping[str, Any]:
    if path is None:
        return {}
    text = path.read_text(encoding="utf-8")
    values = {
        key: (match.group(1).strip() if (match := pattern.search(text)) else None)
        for key, pattern in TIME_PATTERNS.items()
    }
    return {
        "cpu_pct": None if values["cpu_pct"] is None else float(values["cpu_pct"]),
        "elapsed": values["elapsed"],
        "max_rss_kb": (
            0 if values["max_rss_kb"] is None else int(values["max_rss_kb"])
        ),
    }


def _phase(phases: Mapping[str, Distribution], name: str) -> Distribution:
    return phases.get(name, Distribution(0, 0.0, 0.0, 0.0, 0.0, 0.0))


def _classify(
    phases: Mapping[str, Distribution], window_ms: float, window_used_ms: float
) -> tuple[str, tuple[str, ...]]:
    planner = _phase(phases, "planner")
    guide = _phase(phases, "guide_astar")
    flow = _phase(phases, "frank_wolfe")
    portfolio_search = _phase(phases, "restart_racing")
    scheduler = _phase(phases, "scheduler")
    planner_base = max(planner.avg_ms, 0.001)
    planner_components = (
        ("guide-astar", guide.avg_ms),
        ("frank-wolfe", flow.avg_ms),
        ("portfolio-search", portfolio_search.avg_ms),
    )
    bottlenecks = tuple(
        name
        for name, present in (
            (
                "scheduler-p95",
                scheduler.p95_ms >= window_ms * SCHEDULER_P95_ALERT_SHARE,
            ),
            ("guide-astar", guide.avg_ms / planner_base >= DOMINANT_PHASE_SHARE),
            ("frank-wolfe", flow.avg_ms / planner_base >= DOMINANT_PHASE_SHARE),
            (
                "portfolio-search",
                portfolio_search.avg_ms / planner_base >= DOMINANT_PHASE_SHARE,
            ),
        )
        if present
    )
    if window_used_ms / window_ms < HEADROOM_MAX_SHARE:
        return "headroom", bottlenecks
    dominant_name, dominant_ms = max(planner_components, key=lambda item: item[1])
    if dominant_ms / planner_base >= DOMINANT_PHASE_SHARE:
        regimes = {
            "guide-astar": "guide-astar-bound",
            "frank-wolfe": "frank-wolfe-bound",
            "portfolio-search": "portfolio-search-bound",
        }
        return regimes[dominant_name], bottlenecks
    if "scheduler-p95" in bottlenecks:
        return "scheduler-bound", bottlenecks
    return "mixed-bound", bottlenecks


def _deadline(
    phases: Mapping[str, Distribution],
    window_ms: float,
    timeouts: int,
    used_ms: float,
) -> Mapping[str, Any]:
    planner = _phase(phases, "planner")
    exceeded = timeouts > 0 or planner.max_ms > window_ms
    tight = (
        used_ms >= window_ms * TIGHT_BUDGET_SHARE
        or planner.p95_ms >= window_ms * TIGHT_BUDGET_SHARE
    )
    return {
        "status": "exceeded" if exceeded else ("tight" if tight else "healthy"),
        "timeouts": timeouts,
        "planner_max_ms": planner.max_ms,
        "headroom_ms": round(window_ms - used_ms, 3),
    }


def _scaling(
    local: Scale,
    hidden: Scale | None,
    deadline_status: str,
    used_pct: float,
) -> Mapping[str, Any]:
    if hidden is None:
        return {"risk": "unknown", "basis": "hidden scale not supplied"}
    ratios = (
        hidden.agents / local.agents,
        hidden.cells / local.cells,
        hidden.horizon / local.horizon,
    )
    maximum_ratio = max(ratios)
    high_risk = maximum_ratio >= HIGH_SCALE_RATIO or deadline_status == "exceeded"
    medium_risk = (
        maximum_ratio >= MEDIUM_SCALE_RATIO
        or used_pct >= TIGHT_BUDGET_SHARE * 100.0
    )
    return {
        "agent_ratio": round(ratios[0], 3),
        "cell_ratio": round(ratios[1], 3),
        "horizon_ratio": round(ratios[2], 3),
        "risk": "high" if high_risk else ("medium" if medium_risk else "low"),
        "basis": "workload ratios only; no linear runtime extrapolation",
    }


def _search_policy(regime: str) -> Mapping[str, str]:
    policies = {
        "headroom": {
            "astar": "expand",
            "flow": "candidate-source",
            "sa": "expand",
        },
        "frank-wolfe-bound": {
            "astar": "hold",
            "flow": "optimize-first",
            "sa": "hold",
        },
        "guide-astar-bound": {
            "astar": "bounded-only",
            "flow": "hold",
            "sa": "hold",
        },
        "portfolio-search-bound": {
            "astar": "candidate-source",
            "flow": "candidate-source",
            "sa": "realization-first",
        },
        "scheduler-bound": {"astar": "hold", "flow": "hold", "sa": "hold"},
        "mixed-bound": {
            "astar": "measure-first",
            "flow": "measure-first",
            "sa": "measure-first",
        },
    }
    return policies[regime]


def _scale_receipt(scale: Scale) -> Mapping[str, Any]:
    blocked_pct = None
    if scale.walkable is not None:
        blocked_pct = round(100.0 * (scale.cells - scale.walkable) / scale.cells, 1)
    return {
        "agents": scale.agents,
        "cells": scale.cells,
        "horizon": scale.horizon,
        "width": scale.width,
        "height": scale.height,
        "walkable": scale.walkable,
        "blocked_pct": blocked_pct,
    }


def _build_instance(spec: InstanceSpec, window_ms: float) -> InstanceReport:
    log_text = spec.log_path.read_text(encoding="utf-8", errors="replace")
    phases = _parse_phases(log_text)
    if _phase(phases, "planner").n == 0 or _phase(phases, "scheduler").n == 0:
        raise ValueError(
            f"{spec.name}: scheduler and planner PROF_TICK records are required"
        )
    knobs, counters, process_rss, timeouts = _parse_log_metadata(log_text)
    result = _parse_result(spec.result_path)
    time_data = _parse_time(spec.time_path)
    used_ms = (
        _phase(phases, "scheduler").avg_ms + _phase(phases, "planner").avg_ms
    )
    used_pct = round(100.0 * used_ms / window_ms, 2)
    regime, bottlenecks = _classify(phases, window_ms, used_ms)
    deadline = _deadline(phases, window_ms, timeouts, used_ms)
    required = counters.get("guide_paths_required", 0)
    processed = counters.get("guide_paths_processed", 0)
    guide_supply = None if required <= 0 else round(100.0 * processed / required, 2)
    return InstanceReport(
        name=spec.name,
        local=_scale_receipt(spec.local),
        hidden=None if spec.hidden is None else _scale_receipt(spec.hidden),
        phases=phases,
        tasks_finished=result.get("numTaskFinished", 0),
        planner_errors=result.get("numPlannerErrors", 0),
        schedule_errors=result.get("numScheduleErrors", 0),
        max_rss_kb=max(process_rss, int(time_data.get("max_rss_kb", 0))),
        cpu_pct=time_data.get("cpu_pct"),
        elapsed=time_data.get("elapsed"),
        knobs=knobs,
        counters=counters,
        window_used_ms=round(used_ms, 3),
        window_used_pct=used_pct,
        regime=regime,
        bottlenecks=bottlenecks,
        deadline=deadline,
        guide_supply_pct=guide_supply,
        scaling=_scaling(spec.local, spec.hidden, deadline["status"], used_pct),
        search_policy=_search_policy(regime),
    )


def build_report(manifest: ProfileManifest) -> BudgetReport:
    return BudgetReport(
        schema_version=SCHEMA_VERSION,
        title=manifest.title,
        window_ms=manifest.window_ms,
        source={**manifest.source, "manifest": str(manifest.manifest_path)},
        comparison=manifest.comparison,
        instances=tuple(
            _build_instance(spec, manifest.window_ms) for spec in manifest.instances
        ),
    )


def _json_value(value: Any) -> Any:
    if isinstance(value, Mapping):
        return {str(key): _json_value(item) for key, item in value.items()}
    if isinstance(value, (tuple, list)):
        return [_json_value(item) for item in value]
    return value


def report_to_dict(report: BudgetReport) -> Mapping[str, Any]:
    return _json_value(asdict(report))


def render_html(report: BudgetReport) -> str:
    return render_report_html(report_to_dict(report))


def _write_text_atomic(path: Path, content: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(
        "w", encoding="utf-8", dir=path.parent, delete=False
    ) as temporary_file:
        temporary_file.write(content)
        temporary_path = Path(temporary_file.name)
    temporary_path.replace(path)


def write_report(report: BudgetReport, json_path: Path, html_path: Path) -> None:
    serialized = (
        json.dumps(report_to_dict(report), ensure_ascii=False, indent=2, sort_keys=True)
        + "\n"
    )
    _write_text_atomic(json_path, serialized)
    _write_text_atomic(html_path, render_html(report))


def _parse_arguments(arguments: Sequence[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", required=True, type=Path)
    parser.add_argument("--output-dir", required=True, type=Path)
    return parser.parse_args(arguments)


def main(arguments: Sequence[str] | None = None) -> int:
    options = _parse_arguments(sys.argv[1:] if arguments is None else arguments)
    try:
        report = build_report(load_manifest(options.manifest))
        json_path = options.output_dir / DEFAULT_JSON_NAME
        html_path = options.output_dir / DEFAULT_HTML_NAME
        write_report(report, json_path, html_path)
    except (OSError, ValueError, json.JSONDecodeError) as error:
        print(f"budget_profile: {error}", file=sys.stderr)
        return 2
    print(f"instances={len(report.instances)} json={json_path}")
    print(f"html={html_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
