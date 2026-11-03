# Benchmark Checkpoint Policy

Use checkpoint runs before spending a full 5000 ticks on an algorithm
experiment. This is the default rule for exploratory ORZ, iron, and other
lane/wrapper tests unless the experiment is explicitly designed to affect only
late-stage behavior.

## Rule

- Compare every algorithm experiment against the correct baseline for that
  evidence chain.
- Prefer checkpoint ticks every `500` ticks for uncertain experiments. Use
  `1000`-tick spacing for broad sweeps where runtime is the bottleneck.
- After the first few checkpoints, stop that case if it has not shown a
  significant task-finished gain over baseline.
- The default significant-gain threshold is:
  `max(3 tasks, 1% of baseline finished at that checkpoint)`.
- The default early-stop gate is two checkpoints. With the default checkpoint
  list, this means `500` and `1000` ticks.
- Continue to a full `5000`-tick run only when at least one early checkpoint
  reaches the significant-gain threshold, or when there is a written reason that
  the experiment can only pay off after the early window.

This rule is a runtime filter, not a proof of final quality. A lane that passes
the checkpoint gate still needs full clean-baseline comparison before promotion.

## Runner

Use the checkpoint runner instead of launching a full suite directly for early
algorithm sweeps:

```bash
./scripts/run_checkpoint_benchmark.py \
  scripts/benchmark_official_default_cases.tsv \
  local/benchmarks/official7_clean_default_5000_20260417_after_iron_early_window \
  local/benchmarks/<experiment>_checkpoint
```

For the preserved official Start-Kit baseline artifact:

```bash
./scripts/run_checkpoint_benchmark.py \
  baselines/official_startkit_v310_default_5000_20260415/cases.tsv \
  baselines/official_startkit_v310_default_5000_20260415 \
  local/benchmarks/<experiment>_checkpoint
```

For a cheaper 1000-tick spacing sweep:

```bash
./scripts/run_checkpoint_benchmark.py \
  scripts/benchmark_official_default_cases.tsv \
  <baseline-root> \
  local/benchmarks/<experiment>_checkpoint \
  --checkpoints 1000,2000,3000,4000,5000
```

For iron controlled-yield lane experiments, use the dedicated wrapper so the
bounded-lane environment and clean-baseline gate stay consistent:

```bash
./scripts/run_iron_controlled_yield_checkpoint_experiment.sh \
  1000 64 all-quality-early \
  local/benchmarks/<iron-experiment>_checkpoint1000 \
  local/benchmarks/<clean-official7-5000-baseline>
```

Use `LORR_HUGE_BOUNDED_PLANNER_MAX_TIMESTEP=500` when testing a bounded early
window that falls back to the default executor after the first 500 ticks.

The runner writes:

- `checkpoint_policy.json`: exact checkpoint and threshold parameters.
- `checkpoint_summary.csv`: machine-readable per-case checkpoint deltas.
- `checkpoint_summary.md`: readable stop/continue decisions.
- `t<checkpoint>/`: normal benchmark output root for each checkpoint that was
  actually run.

## Baseline Discipline

The checkpoint baseline must match the comparison question:

- For ORZ/default-path and iron bounded lane decisions, use a clean-default
  baseline with scrubbed `LORR_*` environment and zero guidedRelax, external
  facade, and huge bounded activity.
- For official Start-Kit objective comparisons, use the preserved
  `baselines/official_startkit_v310_default_5000_20260415` artifact.
- If benchmark harness or core planner entry behavior changes, rerun the clean
  official 7 5000 baseline before interpreting checkpoint deltas.

Do not promote a change from checkpoint data alone. Checkpoints decide whether
an experiment deserves the full 5000-tick run.
