#!/usr/bin/env python3
"""R1b tests for the external A0 closed-loop future runner."""

from __future__ import annotations

import importlib.util
import json
import os
from pathlib import Path
import stat
import subprocess
import sys
import tempfile


ROOT = Path(__file__).resolve().parents[1]
MODULE_PATH = ROOT / "tools" / "nmsdp26" / "a0_future_runner.py"


def load_runner():
    spec = importlib.util.spec_from_file_location("a0_future_runner", MODULE_PATH)
    if spec is None or spec.loader is None:
        raise AssertionError("runner module could not be loaded")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def manifest_text() -> str:
    prefix = "00010201"
    entries = ",".join(
        f"{source_id}:{source_id + 1:016x}:{prefix}"
        for source_id in range(256)
    )
    return (
        "[A0_MANIFEST] mode=a0_record target=300 windows=20 trial=0 "
        "future_seed=a0c1000000000000 status=ready "
        "snapshot=0123456789abcdef physical=1 planner=2 executor=3 "
        "candidates=256 history_entries=1 history=0000 priority=0000 "
        f"production=feedfacecafebeef:{prefix} entries={entries}\n"
    )


def write_fake_simulator(path: Path) -> None:
    path.write_text(
        """#!/usr/bin/env python3
import json
import os
from pathlib import Path
import sys

output = Path(sys.argv[sys.argv.index('-o') + 1])
if not os.environ.get('LORR_A0_PROBE', '').startswith('a0_inject:'):
    raise SystemExit(2)
counter_path = os.environ.get('A0_FAKE_COUNTER')
count = 0
if counter_path:
    counter = Path(counter_path)
    count = int(counter.read_text()) if counter.exists() else 0
    counter.write_text(str(count + 1))
tasks = 42
if os.environ.get('A0_FAKE_DIVERGE') == '1' and count % 2 == 1:
    tasks = 43
output.write_text(json.dumps({'numTaskFinished': tasks}, sort_keys=True))
print('[A0_INJECT] target=300 candidate=256 status=accepted', file=sys.stderr)
print('[A0_WORK] target=300 window=300 fixed=1 raw_pool=abc', file=sys.stderr)
print('[A0_OUTCOME] mode=a0_inject inferred_tasks=999 '
      'inferred_task_area=77 exact=1 prefix_executed=1 final=1 valid=1',
      file=sys.stderr)
"""
    )
    path.chmod(path.stat().st_mode | stat.S_IXUSR)


def make_fixture(directory: Path):
    manifest = directory / "manifest.txt"
    manifest.write_text(manifest_text())
    cohort = directory / "cohort.tsv"
    cohort.write_text("0\t256\tproduction\n")
    problem = directory / "problem.json"
    problem.write_text("{}\n")
    simulator = directory / "lifelong"
    write_fake_simulator(simulator)
    return manifest, cohort, problem, simulator


def test_official_terminal_tasks_override_inferred_probe_tasks():
    runner = load_runner()
    with tempfile.TemporaryDirectory() as raw_directory:
        directory = Path(raw_directory)
        _, _, _, simulator = make_fixture(directory)
        run_directory = directory / "run"
        result = runner.execute_item(
            runner.RunSpec(
                binary=simulator,
                input_file=directory / "problem.json",
                manifest=runner.parse_manifest(manifest_text()),
                candidate=runner.Candidate(4, 7, "generated", -19, 3),
                future_id=100,
                output_dir=run_directory,
                target_timestep=300,
                evaluation_windows=20,
                simulation_ticks=3000,
            )
        )
        assert result.final_tasks == 42
        assert result.completion_area == 77
        assert result.exact_boundary
        assert result.prefix_executed
        assert result.boundary_digest == int("0123456789abcdef", 16)
        assert result.source_id == 7
        assert result.installed_prefix_digest == 8
        assert result.generator_native_score == -19
        assert result.generator_rank == 3
        assert result.evaluation_us > 0
        assert json.loads((run_directory / "output.json").read_text()) == {
            "numTaskFinished": 42
        }


def test_cohort_join_metadata_is_validated_and_defaults_are_compatible():
    runner = load_runner()
    enriched = runner.parse_cohort("4\t7\tgenerated\t-19\t3\n")
    assert enriched == (runner.Candidate(4, 7, "generated", -19, 3),)

    legacy = runner.parse_cohort("0\t256\tproduction\n")
    assert legacy == (runner.Candidate(0, 256, "production", 0, -1),)

    invalid_rows = (
        "4\t7\tgenerated\tbad\t3\n",
        "4\t7\tgenerated\t-19\t-2\n",
        "4\t7\tgenerated\t-19\n",
    )
    for raw in invalid_rows:
        try:
            runner.parse_cohort(raw)
        except runner.RunnerError:
            continue
        raise AssertionError(f"invalid join metadata was accepted: {raw!r}")


def test_causal_output_ignores_rejected_scheduler_observers_only():
    runner = load_runner()
    baseline = {
        "numTaskFinished": 42,
        "actualSchedule": ["-1700623264:1,40:-1,50:2"],
        "plannerSchedule": ["-1700623264:1,40:-1,50:2"],
        "scheduleErrors": [],
        "numScheduleErrors": 0,
        "actualPaths": ["0,1,2"],
    }
    observer_drift = {
        **baseline,
        "actualSchedule": ["767736928:1,40:-1,50:2"],
        "plannerSchedule": ["767736928:1,30:-1,40:1,50:2"],
        "scheduleErrors": [[1, 0, -1, 31, "task already finished"]],
        "numScheduleErrors": 1,
    }
    causal_drift = {
        **observer_drift,
        "actualSchedule": ["767736928:1,40:-1,50:3"],
    }

    baseline_bytes = json.dumps(baseline).encode()
    observer_bytes = json.dumps(observer_drift).encode()
    causal_bytes = json.dumps(causal_drift).encode()

    assert runner._causal_output_bytes(baseline_bytes) == (
        runner._causal_output_bytes(observer_bytes)
    )
    assert runner._causal_output_bytes(baseline_bytes) != (
        runner._causal_output_bytes(causal_bytes)
    )


def test_campaign_publishes_only_after_identical_causal_aa_receipt():
    runner = load_runner()
    with tempfile.TemporaryDirectory() as raw_directory:
        directory = Path(raw_directory)
        manifest, cohort, problem, simulator = make_fixture(directory)
        output_dir = directory / "campaign"
        result = runner.run_campaign(
            runner.CampaignConfig(
                binary=simulator,
                input_file=problem,
                manifest_file=manifest,
                cohort_file=cohort,
                output_dir=output_dir,
                future_ids=(100,),
                target_timestep=300,
                evaluation_windows=20,
                simulation_ticks=3000,
                batch_size=1,
                require_idle=False,
            )
        )
        assert result.outcome_count == 1
        assert result.aa_pairs == 1
        rows = (output_dir / "outcomes.tsv").read_text().splitlines()
        assert len(rows) == 1
        columns = rows[0].split("\t")
        assert columns[:11] == [
            "0",
            "100",
            "42",
            "77",
            "1",
            "1",
            str(int("0123456789abcdef", 16)),
            "256",
            str(int("feedfacecafebeef", 16)),
            "0",
            "-1",
        ]
        assert len(columns) == 12
        assert int(columns[11]) > 0


def test_short_episode_is_rejected_before_simulator_launch():
    runner = load_runner()
    with tempfile.TemporaryDirectory() as raw_directory:
        directory = Path(raw_directory)
        manifest, cohort, problem, simulator = make_fixture(directory)
        output_dir = directory / "campaign"
        try:
            runner.run_campaign(
                runner.CampaignConfig(
                    binary=simulator,
                    input_file=problem,
                    manifest_file=manifest,
                    cohort_file=cohort,
                    output_dir=output_dir,
                    future_ids=(100,),
                    target_timestep=300,
                    evaluation_windows=20,
                    simulation_ticks=505,
                    batch_size=1,
                    require_idle=False,
                )
            )
        except runner.RunnerError as error:
            assert "3000-tick" in str(error)
        else:
            raise AssertionError("short screening episode was accepted")
        assert not output_dir.exists()


def test_cli_e2e_runs_real_process_and_publishes_receipts():
    with tempfile.TemporaryDirectory() as raw_directory:
        directory = Path(raw_directory)
        manifest, cohort, problem, simulator = make_fixture(directory)
        output_dir = directory / "campaign"
        completed = subprocess.run(
            (
                sys.executable,
                str(MODULE_PATH),
                "--binary",
                str(simulator),
                "--input",
                str(problem),
                "--manifest",
                str(manifest),
                "--cohort",
                str(cohort),
                "--output-dir",
                str(output_dir),
                "--future-ids",
                "100",
                "--target",
                "300",
                "--allow-busy",
            ),
            capture_output=True,
            text=True,
            check=False,
        )
        assert completed.returncode == 0, completed.stderr
        assert "outcomes=1" in completed.stdout
        assert "aa_pairs=1" in completed.stdout
        assert (output_dir / "outcomes.tsv").is_file()
        assert (output_dir / "aa_receipts.tsv").is_file()


def test_aa_causal_mismatch_fails_without_publishing_outcomes():
    runner = load_runner()
    with tempfile.TemporaryDirectory() as raw_directory:
        directory = Path(raw_directory)
        manifest, cohort, problem, simulator = make_fixture(directory)
        output_dir = directory / "campaign"
        counter = directory / "counter.txt"
        previous_counter = os.environ.get("A0_FAKE_COUNTER")
        previous_diverge = os.environ.get("A0_FAKE_DIVERGE")
        os.environ["A0_FAKE_COUNTER"] = str(counter)
        os.environ["A0_FAKE_DIVERGE"] = "1"
        try:
            try:
                runner.run_campaign(
                    runner.CampaignConfig(
                        binary=simulator,
                        input_file=problem,
                        manifest_file=manifest,
                        cohort_file=cohort,
                        output_dir=output_dir,
                        future_ids=(100,),
                        target_timestep=300,
                        evaluation_windows=20,
                        simulation_ticks=3000,
                        batch_size=1,
                        require_idle=False,
                    )
                )
            except runner.RunnerError as error:
                assert "A/A causal mismatch" in str(error)
            else:
                raise AssertionError("non-deterministic A/A pair was accepted")
        finally:
            if previous_counter is None:
                os.environ.pop("A0_FAKE_COUNTER", None)
            else:
                os.environ["A0_FAKE_COUNTER"] = previous_counter
            if previous_diverge is None:
                os.environ.pop("A0_FAKE_DIVERGE", None)
            else:
                os.environ["A0_FAKE_DIVERGE"] = previous_diverge
        assert not (output_dir / "outcomes.tsv").exists()


if __name__ == "__main__":
    test_official_terminal_tasks_override_inferred_probe_tasks()
    test_cohort_join_metadata_is_validated_and_defaults_are_compatible()
    test_causal_output_ignores_rejected_scheduler_observers_only()
    test_campaign_publishes_only_after_identical_causal_aa_receipt()
    test_short_episode_is_rejected_before_simulator_launch()
    test_cli_e2e_runs_real_process_and_publishes_receipts()
    test_aa_causal_mismatch_fails_without_publishing_outcomes()
    print("a0_future_runner_test: OK")
