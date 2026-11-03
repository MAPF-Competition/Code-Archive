# Baseline Parity Smoke Procedure

This repository now contains a dependency-free paired experiment harness for
baseline-first optimization work. The benchmark and gate configuration files use
a JSON-compatible YAML subset: they are saved with `.yaml` names but parsed with
Python's standard-library `json` module to avoid adding PyYAML or other runtime
dependencies.

## Baseline-vs-baseline command

Build first:

```sh
python3 tools/lorrctl.py build
```

Then run the smallest paired smoke with both variants forced to baseline-safe
environment defaults:

```sh
python3 tools/lorrctl.py matrix \
  --config configs/bench/smoke.yaml \
  --candidate-config configs/candidates/baseline_parity.yaml
```

The command prints an experiment directory under `experiments/`. Gate it with:

```sh
python3 tools/lorrctl.py gate \
  --run-dir experiments/<timestamp>_<gitsha>_baseline_parity \
  --config configs/gates/conservative.yaml
```

Summarize it with:

```sh
python3 tools/lorrctl.py report \
  --run-dir experiments/<timestamp>_<gitsha>_baseline_parity
```

Do not commit raw experiment outputs from `experiments/`; only
`experiments/.gitkeep` is tracked.

## Required parity interpretation

A baseline-vs-baseline smoke run should produce exactly `ratio = 1.0` for every
parsed case in `cases.csv`. If any ratio differs from exactly `1.0`, the run is
not baseline-parity evidence until a concrete nondeterminism explanation is
recorded with the experiment report. Acceptable explanations must identify the
source of variation, such as simulator randomness controlled outside the harness,
a non-deterministic solver component, or a timeout/parse failure. Vague claims
such as "probably noise" are not sufficient.

The baseline/candidate environments in `configs/candidates/baseline_parity.yaml`
and the benchmark configs explicitly force known SILLM and SOTA-style opt-in
paths off. Future candidate configs may opt into experiments, but candidate
behavior must remain paired against the same configured cases and must remain
measured, reversible, and guarded.

Protected-file checks for Combined-track work should use `tools/protected_diff_check.py --baseline-ref <known-good-ref> --track combined`; use `--track strict` when the relevant track is unknown.
