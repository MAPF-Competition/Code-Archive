#!/usr/bin/env python3
"""Run exact-boundary A0 futures against the real Simulator.

This is an external diagnostic runner. It never reads task files and never
changes production admission. Official episode-terminal numTaskFinished is the
primary outcome; A0 logs provide only boundary, prefix, and area receipts.
"""

from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time
from typing import NamedTuple


DEFAULT_SIMULATION_TICKS = 3000
DEFAULT_EVALUATION_WINDOWS = 20
DEFAULT_BATCH_SIZE = 1
MAX_EVALUATION_WINDOWS = 20
MAX_BATCH_SIZE = 32
RUN_TIMEOUT_SECONDS = 7200
PRODUCTION_SOURCE_ID = 256
A0_PREFIX = "a0c1"
DETERMINISTIC_LOG_PREFIXES = (b"[A0_INJECT]", b"[A0_WORK]", b"[A0_OUTCOME]")
NON_CAUSAL_OUTPUT_FIELDS = frozenset(
    ("plannerSchedule", "scheduleErrors", "numScheduleErrors")
)
INITIAL_SCHEDULE_TIMESTAMP = re.compile(r"^-?[0-9]+:")
NANOSECONDS_PER_MICROSECOND = 1000
MAX_DIGEST_HEX_DIGITS = 16


class RunnerError(RuntimeError):
    """A fail-closed experiment contract violation."""


class Candidate(NamedTuple):
    cohort_id: int
    source_id: int
    role: str
    generator_native_score: int = 0
    generator_rank: int = -1


class CandidatePrefix(NamedTuple):
    source_id: int
    digest: str
    encoded: str


class Manifest(NamedTuple):
    target_timestep: int
    evaluation_windows: int
    snapshot: str
    history: str
    priority: str
    production: CandidatePrefix
    generated: tuple[CandidatePrefix, ...]


class RunSpec(NamedTuple):
    binary: Path
    input_file: Path
    manifest: Manifest
    candidate: Candidate
    future_id: int
    output_dir: Path
    target_timestep: int
    evaluation_windows: int
    simulation_ticks: int


class Outcome(NamedTuple):
    cohort_id: int
    future_id: int
    final_tasks: int
    completion_area: int
    exact_boundary: bool
    prefix_executed: bool
    boundary_digest: int
    source_id: int
    installed_prefix_digest: int
    generator_native_score: int
    generator_rank: int
    evaluation_us: int
    receipt_digest: str


class CampaignConfig(NamedTuple):
    binary: Path
    input_file: Path
    manifest_file: Path
    cohort_file: Path
    output_dir: Path
    future_ids: tuple[int, ...]
    target_timestep: int
    evaluation_windows: int
    simulation_ticks: int
    batch_size: int
    require_idle: bool = True


class CampaignResult(NamedTuple):
    outcome_count: int
    aa_pairs: int
    outcomes_file: Path
    aa_receipts_file: Path


def _required_field(raw: str, pattern: str, label: str) -> str:
    match = re.search(pattern, raw)
    if match is None:
        raise RunnerError(f"manifest missing {label}")
    return match.group(1)


def _validate_hex(value: str, label: str) -> str:
    if re.fullmatch(r"[0-9a-f]+", value) is None:
        raise RunnerError(f"manifest {label} is not lowercase hexadecimal")
    return value


def _validate_digest(value: str, label: str) -> str:
    validated = _validate_hex(value, label)
    if len(validated) > MAX_DIGEST_HEX_DIGITS:
        raise RunnerError(f"manifest {label} exceeds 64 bits")
    return validated


def _parse_prefix(raw: str, source_id: int) -> CandidatePrefix:
    parts = raw.split(":", 1)
    if len(parts) != 2:
        raise RunnerError(f"candidate {source_id} has malformed prefix")
    digest = _validate_digest(parts[0], f"candidate {source_id} digest")
    encoded = _validate_hex(parts[1], f"candidate {source_id} prefix")
    return CandidatePrefix(source_id, digest, encoded)


def parse_manifest(raw: str) -> Manifest:
    line = raw.strip()
    if " status=ready " not in line:
        raise RunnerError("manifest is not ready")
    if " entries=" not in line:
        raise RunnerError("manifest missing generated entries")
    target = int(_required_field(line, r" target=([0-9]+) ", "target"))
    windows = int(_required_field(line, r" windows=([0-9]+) ", "windows"))
    snapshot = _validate_digest(
        _required_field(line, r" snapshot=([0-9a-f]+) ", "snapshot"),
        "snapshot",
    )
    history = _validate_hex(
        _required_field(line, r" history=([^ ]+) priority=", "history"),
        "history",
    )
    priority = _validate_hex(
        _required_field(line, r" priority=([^ ]+) production=", "priority"),
        "priority",
    )
    production_raw = _required_field(
        line, r" production=([^ ]+) entries=", "production"
    )
    entries_raw = line.split(" entries=", 1)[1]
    generated = tuple(
        _parse_generated_entry(entry) for entry in entries_raw.split(",")
    )
    if len(generated) != PRODUCTION_SOURCE_ID:
        raise RunnerError(f"manifest has {len(generated)} generated candidates")
    if tuple(item.source_id for item in generated) != tuple(range(256)):
        raise RunnerError("manifest generated candidate ids are not canonical")
    return Manifest(
        target,
        windows,
        snapshot,
        history,
        priority,
        _parse_prefix(production_raw, PRODUCTION_SOURCE_ID),
        generated,
    )


def _parse_generated_entry(raw: str) -> CandidatePrefix:
    source_text, separator, remainder = raw.partition(":")
    if not separator or not source_text.isdigit():
        raise RunnerError("manifest generated entry is malformed")
    return _parse_prefix(remainder, int(source_text))


def parse_cohort(raw: str) -> tuple[Candidate, ...]:
    rows = tuple(line.split("\t") for line in raw.splitlines() if line.strip())
    if not rows:
        raise RunnerError("cohort is empty")
    if any(len(row) not in (3, 5) for row in rows):
        raise RunnerError("cohort rows must have three or five fields")
    candidates = tuple(_parse_candidate(row) for row in rows)
    if len({item.cohort_id for item in candidates}) != len(candidates):
        raise RunnerError("cohort ids are not unique")
    if len({item.source_id for item in candidates}) != len(candidates):
        raise RunnerError("source ids are not unique")
    if len(candidates) > MAX_BATCH_SIZE:
        raise RunnerError("cohort exceeds the A0 candidate limit")
    return candidates


def _parse_candidate(row: list[str]) -> Candidate:
    if not row[0].isdigit() or not row[1].isdigit():
        raise RunnerError("cohort and source ids must be non-negative integers")
    native_score, generator_rank = _candidate_join_fields(row)
    candidate = Candidate(
        int(row[0]), int(row[1]), row[2], native_score, generator_rank
    )
    valid_role = candidate.role in {"production", "generated", "negative"}
    valid_source = 0 <= candidate.source_id <= PRODUCTION_SOURCE_ID
    if not valid_role or not valid_source:
        raise RunnerError("cohort candidate is outside the supported schema")
    if (candidate.role == "production") != (
        candidate.source_id == PRODUCTION_SOURCE_ID
    ):
        raise RunnerError("production role/source identity mismatch")
    return candidate


def _candidate_join_fields(row: list[str]) -> tuple[int, int]:
    if len(row) == 3:
        return 0, -1
    try:
        native_score = int(row[3])
        generator_rank = int(row[4])
    except ValueError as error:
        raise RunnerError("candidate join metadata must be integers") from error
    if generator_rank < -1:
        raise RunnerError("candidate generator rank must be at least -1")
    return native_score, generator_rank


def _candidate_prefix(manifest: Manifest, source_id: int) -> CandidatePrefix:
    if source_id == PRODUCTION_SOURCE_ID:
        return manifest.production
    if 0 <= source_id < len(manifest.generated):
        return manifest.generated[source_id]
    raise RunnerError(f"source id {source_id} is not in the manifest")


def future_seed(future_id: int) -> str:
    if future_id < 0 or future_id >= 1 << 48:
        raise RunnerError("future id must fit in 48 bits")
    return f"{A0_PREFIX}{future_id:012x}"


def build_probe_value(spec: RunSpec) -> str:
    candidate = _candidate_prefix(spec.manifest, spec.candidate.source_id)
    fields = (
        "a0_inject",
        str(spec.target_timestep),
        str(spec.candidate.source_id),
        str(spec.evaluation_windows),
        str(spec.future_id),
        future_seed(spec.future_id),
        spec.manifest.snapshot,
        candidate.digest,
        spec.manifest.history,
        spec.manifest.priority,
        candidate.encoded,
    )
    return ":".join(fields)


def _parse_int_field(line: str, field: str) -> int:
    match = re.search(rf"(?:^| ){re.escape(field)}=(-?[0-9]+)(?: |$)", line)
    if match is None:
        raise RunnerError(f"A0 outcome missing {field}")
    return int(match.group(1))


def _deterministic_log_bytes(log: bytes) -> bytes:
    lines = log.splitlines()
    selected = tuple(
        line for line in lines if line.startswith(DETERMINISTIC_LOG_PREFIXES)
    )
    return b"\n".join(selected) + b"\n"


def _parse_official_output(output_bytes: bytes) -> dict[str, object]:
    try:
        parsed = json.loads(output_bytes)
    except (UnicodeDecodeError, json.JSONDecodeError) as error:
        raise RunnerError("official output is not a JSON object") from error
    if not isinstance(parsed, dict):
        raise RunnerError("official output is not a JSON object")
    return parsed


def _normalize_actual_schedule(value: object) -> tuple[str, ...]:
    if not isinstance(value, list) or any(
        not isinstance(item, str)
        or INITIAL_SCHEDULE_TIMESTAMP.match(item) is None
        for item in value
    ):
        raise RunnerError("official actualSchedule is malformed")
    return tuple(
        INITIAL_SCHEDULE_TIMESTAMP.sub("initial:", item, count=1)
        for item in value
    )


def _causal_output_bytes(output_bytes: bytes) -> bytes:
    parsed = _parse_official_output(output_bytes)
    canonical = {
        key: _normalize_actual_schedule(value)
        if key == "actualSchedule"
        else value
        for key, value in parsed.items()
        if key not in NON_CAUSAL_OUTPUT_FIELDS
    }
    return json.dumps(
        canonical, ensure_ascii=False, separators=(",", ":"), sort_keys=True
    ).encode("utf-8")


def _terminal_tasks(output_bytes: bytes) -> int:
    value = _parse_official_output(output_bytes).get("numTaskFinished")
    if isinstance(value, bool) or not isinstance(value, int) or value < 0:
        raise RunnerError("official numTaskFinished is not a non-negative integer")
    return value


def _parse_outcome(
    spec: RunSpec,
    output_bytes: bytes,
    log_bytes: bytes,
    evaluation_us: int,
) -> Outcome:
    try:
        log_text = log_bytes.decode("utf-8", errors="strict")
    except UnicodeDecodeError as error:
        raise RunnerError("A0 log is not valid UTF-8") from error
    inject_lines = tuple(
        line for line in log_text.splitlines() if line.startswith("[A0_INJECT]")
    )
    outcome_lines = tuple(
        line for line in log_text.splitlines() if line.startswith("[A0_OUTCOME]")
    )
    if not inject_lines or " status=accepted " not in f" {inject_lines[-1]} ":
        raise RunnerError("A0 injection was not accepted")
    if not outcome_lines:
        raise RunnerError("A0 final outcome is missing")
    final_line = outcome_lines[-1]
    final = _parse_int_field(final_line, "final")
    valid = _parse_int_field(final_line, "valid")
    exact = _parse_int_field(final_line, "exact")
    executed = _parse_int_field(final_line, "prefix_executed")
    if (final, valid, exact, executed) != (1, 1, 1, 1):
        raise RunnerError("A0 outcome failed boundary or prefix validation")
    area = _parse_int_field(final_line, "inferred_task_area")
    candidate_prefix = _candidate_prefix(
        spec.manifest, spec.candidate.source_id
    )
    receipt = _causal_output_bytes(output_bytes) + b"\0" + (
        _deterministic_log_bytes(log_bytes)
    )
    return Outcome(
        spec.candidate.cohort_id,
        spec.future_id,
        _terminal_tasks(output_bytes),
        area,
        True,
        True,
        int(spec.manifest.snapshot, 16),
        spec.candidate.source_id,
        int(candidate_prefix.digest, 16),
        spec.candidate.generator_native_score,
        spec.candidate.generator_rank,
        evaluation_us,
        hashlib.sha256(receipt).hexdigest(),
    )


def _validate_run_spec(spec: RunSpec) -> None:
    if not spec.binary.is_file() or not os.access(spec.binary, os.X_OK):
        raise RunnerError("Simulator binary is missing or not executable")
    if not spec.input_file.is_file():
        raise RunnerError("Simulator input file is missing")
    if spec.simulation_ticks != DEFAULT_SIMULATION_TICKS:
        raise RunnerError("R1b requires the 3000-tick episode terminal")
    if spec.target_timestep != spec.manifest.target_timestep:
        raise RunnerError("target timestep differs from the manifest")
    if spec.evaluation_windows != spec.manifest.evaluation_windows:
        raise RunnerError("evaluation windows differ from the manifest")


def execute_item(spec: RunSpec) -> Outcome:
    _validate_run_spec(spec)
    try:
        spec.output_dir.mkdir(parents=True, exist_ok=False)
    except FileExistsError as error:
        raise RunnerError(f"run directory already exists: {spec.output_dir}") from error
    output_file = spec.output_dir / "output.json"
    stdout_file = spec.output_dir / "stdout.log"
    log_file = spec.output_dir / "run.log"
    command = (
        str(spec.binary),
        "--inputFile",
        str(spec.input_file),
        "-o",
        str(output_file),
        "--simulationTime",
        str(spec.simulation_ticks),
    )
    environment = {**os.environ, "LORR_A0_PROBE": build_probe_value(spec)}
    evaluation_start_ns = time.perf_counter_ns()
    with stdout_file.open("wb") as stdout, log_file.open("wb") as stderr:
        completed = subprocess.run(
            command,
            stdout=stdout,
            stderr=stderr,
            env=environment,
            timeout=RUN_TIMEOUT_SECONDS,
            check=False,
        )
    evaluation_ns = time.perf_counter_ns() - evaluation_start_ns
    evaluation_us = max(
        1,
        (evaluation_ns + NANOSECONDS_PER_MICROSECOND - 1)
        // NANOSECONDS_PER_MICROSECOND,
    )
    if completed.returncode != 0:
        raise RunnerError(f"Simulator exited with status {completed.returncode}")
    if not output_file.is_file():
        raise RunnerError("Simulator did not produce official output")
    return _parse_outcome(
        spec,
        output_file.read_bytes(),
        log_file.read_bytes(),
        evaluation_us,
    )


def _validate_campaign(config: CampaignConfig, manifest: Manifest) -> None:
    if config.output_dir.exists():
        raise RunnerError("campaign output directory already exists")
    if not config.future_ids or len(set(config.future_ids)) != len(config.future_ids):
        raise RunnerError("future ids must be non-empty and unique")
    if not 1 <= config.evaluation_windows <= MAX_EVALUATION_WINDOWS:
        raise RunnerError("evaluation window count is outside the A0 contract")
    if not 1 <= config.batch_size <= MAX_BATCH_SIZE:
        raise RunnerError("batch size is outside the runner contract")
    for future_id in config.future_ids:
        future_seed(future_id)
    if config.simulation_ticks != DEFAULT_SIMULATION_TICKS:
        raise RunnerError("campaign must run to the 3000-tick episode terminal")
    if (config.target_timestep, config.evaluation_windows) != (
        manifest.target_timestep,
        manifest.evaluation_windows,
    ):
        raise RunnerError("campaign boundary contract differs from the manifest")


def _assert_idle(binary: Path) -> None:
    status = subprocess.run(
        ("pgrep", "-x", binary.name),
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        check=False,
    )
    if status.returncode == 0:
        raise RunnerError(f"another {binary.name} process is active")
    if status.returncode not in (0, 1):
        raise RunnerError("could not verify exclusive Simulator occupancy")


def _make_spec(
    config: CampaignConfig,
    manifest: Manifest,
    candidate: Candidate,
    future_id: int,
    output_dir: Path,
) -> RunSpec:
    return RunSpec(
        config.binary,
        config.input_file,
        manifest,
        candidate,
        future_id,
        output_dir,
        config.target_timestep,
        config.evaluation_windows,
        config.simulation_ticks,
    )


def _run_batch(
    config: CampaignConfig,
    manifest: Manifest,
    batch_id: int,
    items: tuple[tuple[Candidate, int], ...],
) -> tuple[tuple[Outcome, ...], str]:
    batch_dir = config.output_dir / "staging" / f"batch_{batch_id:04d}"
    candidate, future_id = items[0]
    primary_spec = _make_spec(
        config, manifest, candidate, future_id, batch_dir / "aa_primary"
    )
    twin_spec = _make_spec(
        config, manifest, candidate, future_id, batch_dir / "aa_twin"
    )
    primary = execute_item(primary_spec)
    twin = execute_item(twin_spec)
    if primary.receipt_digest != twin.receipt_digest:
        raise RunnerError(
            f"A/A causal mismatch in batch {batch_id}: "
            f"{primary.receipt_digest} != {twin.receipt_digest}"
        )
    remaining_specs = tuple(
        _make_spec(config, manifest, item[0], item[1], batch_dir / f"item_{index:04d}")
        for index, item in enumerate(items[1:], start=1)
    )
    with ThreadPoolExecutor(max_workers=config.batch_size) as executor:
        remaining = tuple(executor.map(execute_item, remaining_specs))
    aa_row = f"{batch_id}\t{candidate.cohort_id}\t{future_id}\t{primary.receipt_digest}"
    return (primary, *remaining), aa_row


def _outcome_row(outcome: Outcome) -> str:
    return "\t".join(
        (
            str(outcome.cohort_id),
            str(outcome.future_id),
            str(outcome.final_tasks),
            str(outcome.completion_area),
            str(int(outcome.exact_boundary)),
            str(int(outcome.prefix_executed)),
            str(outcome.boundary_digest),
            str(outcome.source_id),
            str(outcome.installed_prefix_digest),
            str(outcome.generator_native_score),
            str(outcome.generator_rank),
            str(outcome.evaluation_us),
        )
    )


def _publish(path: Path, rows: tuple[str, ...]) -> None:
    temporary = path.with_name(f".{path.name}.tmp")
    temporary.write_text("\n".join(rows) + "\n")
    os.replace(temporary, path)


def run_campaign(config: CampaignConfig) -> CampaignResult:
    manifest = parse_manifest(config.manifest_file.read_text())
    cohort = parse_cohort(config.cohort_file.read_text())
    _validate_campaign(config, manifest)
    if config.require_idle:
        _assert_idle(config.binary)
    config.output_dir.mkdir(parents=True, exist_ok=False)
    items = tuple(
        (candidate, future_id)
        for candidate in cohort
        for future_id in config.future_ids
    )
    batches = tuple(
        items[start : start + config.batch_size]
        for start in range(0, len(items), config.batch_size)
    )
    outcomes: tuple[Outcome, ...] = ()
    aa_rows: tuple[str, ...] = ()
    for batch_id, batch in enumerate(batches):
        batch_outcomes, aa_row = _run_batch(config, manifest, batch_id, batch)
        outcomes = (*outcomes, *batch_outcomes)
        aa_rows = (*aa_rows, aa_row)
    if len(outcomes) != len(items):
        raise RunnerError("campaign outcome matrix is incomplete")
    identity = tuple((item.cohort_id, item.future_id) for item in outcomes)
    if len(set(identity)) != len(identity):
        raise RunnerError("campaign outcome matrix contains duplicates")
    outcomes_file = config.output_dir / "outcomes.tsv"
    aa_receipts_file = config.output_dir / "aa_receipts.tsv"
    _publish(outcomes_file, tuple(_outcome_row(item) for item in outcomes))
    _publish(aa_receipts_file, aa_rows)
    return CampaignResult(len(outcomes), len(aa_rows), outcomes_file, aa_receipts_file)


def _future_ids(raw: str) -> tuple[int, ...]:
    try:
        values = tuple(int(item) for item in raw.split(",") if item)
    except ValueError as error:
        raise argparse.ArgumentTypeError("future ids must be comma-separated integers") from error
    if not values:
        raise argparse.ArgumentTypeError("at least one future id is required")
    return values


def _argument_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path, required=True)
    parser.add_argument("--input", dest="input_file", type=Path, required=True)
    parser.add_argument("--manifest", dest="manifest_file", type=Path, required=True)
    parser.add_argument("--cohort", dest="cohort_file", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--future-ids", type=_future_ids, required=True)
    parser.add_argument("--target", type=int, required=True)
    parser.add_argument("--windows", type=int, default=DEFAULT_EVALUATION_WINDOWS)
    parser.add_argument("--ticks", type=int, default=DEFAULT_SIMULATION_TICKS)
    parser.add_argument("--batch-size", type=int, default=DEFAULT_BATCH_SIZE)
    parser.add_argument("--allow-busy", action="store_true")
    return parser


def main(argv: tuple[str, ...] | None = None) -> int:
    arguments = _argument_parser().parse_args(argv)
    config = CampaignConfig(
        arguments.binary,
        arguments.input_file,
        arguments.manifest_file,
        arguments.cohort_file,
        arguments.output_dir,
        arguments.future_ids,
        arguments.target,
        arguments.windows,
        arguments.ticks,
        arguments.batch_size,
        not arguments.allow_busy,
    )
    try:
        result = run_campaign(config)
    except (OSError, RunnerError, subprocess.TimeoutExpired) as error:
        print(f"a0_future_runner: FAIL: {error}", file=sys.stderr)
        return 1
    print(f"outcomes={result.outcome_count}")
    print(f"aa_pairs={result.aa_pairs}")
    print(f"outcomes_file={result.outcomes_file}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
