# LoRR Optimization Iteration System

This repository is optimized as an experiment system, not as a one-off solver. The release rule is baseline-first: default/no-environment behavior must remain baseline parity, and every future candidate must be optional, measured, reversible, and guarded by a safe fallback to the default path.

## Principles

1. Baseline is the guardrail. A candidate is allowed to take control only in validated situations; when evidence is missing or stale, return baseline behavior.
2. Local experiments are paired. Compare candidate and baseline on the same configured cases, with the same binary and case settings, then use ratios, deltas, log-ratios, and runtime ratios rather than raw task counts.
3. Online submissions are calibration probes. Each online submission must validate one hypothesis. Do not submit a branch that combines multiple unreviewed algorithmic changes.
4. Runtime matters. Scheduler, planner, executor, fallback, and staged-action metrics are part of release quality because slow responses can behave like worse algorithms.
5. Residuals are pessimistic. When online results show local optimism for a bucket, record a negative residual in `configs/gates/residuals.json`. Gate/report tooling applies negative residuals to local ratios and ignores positive residuals for pre-submit decisions.

## Local-to-online loop

1. Build with `python3 tools/lorrctl.py build` or `./compile.sh`.
2. Run a paired local matrix with `python3 tools/lorrctl.py matrix --config configs/bench/smoke.yaml --candidate-config configs/candidates/baseline_parity.yaml`.
3. Inspect `paired_summary.json`, `gate_summary.json`, `gate_report.md`, and `tools/report.py` output.
4. Run `python3 tools/pre_submit_risk_check.py` on the exact branch to be submitted. If a candidate config is being used, include `--candidate-config <path>`.
5. Submit online only when the risk check passes and the gate emits one of the approved pre-submit statuses:
   - `PASS_SUBMIT_CANDIDATE`: candidate submission is locally justified.
   - `PASS_SUBMIT_PARITY_ONLY`: parity/baseline submission is justified, but candidate evidence is not.
   - `NO_SUBMIT`: do not submit.
6. After online results return, append per-instance rows to `experiments/online_results.csv` with `tools/update_online_log.py` or `python3 tools/lorrctl.py record-online`.
7. Regenerate or manually update pessimistic residuals using the workflow in `docs/LOCAL_ONLINE_POSITIVE_LOOP.md`.
8. Complete `docs/ONLINE_POSTMORTEM_TEMPLATE.md`, update residuals if online/local residuals are negative, and choose exactly one next hypothesis.

## Metrics

Metrics are disabled by default. Enable them only for local diagnostics:

```bash
LORR_METRICS_ENABLE=1 \
LORR_METRICS_INTERVAL=100 \
LORR_METRICS_PATH=experiments/manual.metrics.jsonl \
./build/lifelong --inputFile <case.json> -o <output.json>
```

`LORR_METRICS_INTERVAL` bounds hot-loop output; executor `next_command` metrics are emitted at most once per configured interval. The C++ metrics layer records fields that are accessible through the public wrapper environment: scheduler/planner/executor runtimes, fallback counts, completed tasks over time, staged-action empty count and mean length, GO/STOP counts, delayed STOP counts, new free-agent counts, new-task counts, open-task counts, and delayed-agent counts. It intentionally omits hidden evaluator parameters, true hidden bucket labels, protected default-component internals, and collision-propagation internals because those are not safely accessible through the allowed wrapper surface.

## First-week execution sequence

- Day 1: parity only. Confirm no-env behavior is baseline parity and all experimental paths are opt-in.
- Day 2: harness and gate. Require paired local evidence and baseline-vs-baseline ratio exactly 1.0 unless a concrete nondeterminism explanation is documented.
- Day 3: parity submission. Use online evaluation to calibrate repository/build parity, not to test a candidate.
- Day 4-5: scheduler candidate. Test only one scheduler hypothesis, with fallback and paired evidence.
- Day 6: time-budget candidate. Test one time-budget hypothesis separately from algorithmic changes.
- Day 7: postmortem. Record online rows, update residuals, and choose keep, narrow, revert, or retest.

Final principle: optimize for not regressing baseline. Improvements must be optional, measured, reversible, and guarded. When uncertain, return baseline.
