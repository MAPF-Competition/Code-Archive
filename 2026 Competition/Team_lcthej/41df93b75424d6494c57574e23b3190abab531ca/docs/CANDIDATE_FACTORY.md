# Candidate Factory: Batch 4

This batch adds optional candidate-selection utilities and two candidate surfaces. The repository still defaults to baseline/no-candidate behavior: with no `LORR_CANDIDATE` environment variable, `CandidateConfig` resolves to `baseline`, SILLM remains disabled by default, and no scheduler/time-budget candidate is activated.

## Candidate selection

`inc/CandidateConfig.h` and `src/CandidateConfig.cpp` parse only public environment variables. Recognized candidates are:

- `LORR_CANDIDATE=baseline` or unset: baseline behavior.
- `LORR_CANDIDATE=scheduler_fast_v1`: enable the scheduler-only candidate.
- `LORR_CANDIDATE=time_budget_v1`: enable scheduler-wrapper time-budget variants.

Unknown candidates fall back to baseline and are surfaced in metrics as a scheduler fallback reason when metrics are enabled.

## scheduler_fast_v1

`scheduler_fast_v1` is integrated only through the task-scheduler wrapper. It does not modify the default planner, executor, default-planner constants, task pool data, SharedEnvironment internals, or evaluator behavior.

Configuration:

- `LORR_CANDIDATE=scheduler_fast_v1`
- `LORR_SCHED_K`: maximum evaluated tasks per agent, default 16, clamped to 1..256.
- `LORR_SCHED_MAX_MS`: candidate wall-clock budget, default 3 ms.
- `LORR_SCHED_ENABLE_SWAP=1`: enable a single bounded adjacent pairwise-swap pass when time remains.
- `LORR_SCHED_MIN_IMPROVEMENT`: estimated-cost improvement margin, default 1.0.

Safety behavior:

1. The candidate starts from normalized current assignments.
2. Opened tasks and valid current assignments are preserved.
3. New assignments use only revealed, unopened, unclosed, unassigned tasks.
4. Duplicate task assignment is rejected by full schedule validation.
5. Each free/idle agent evaluates at most `LORR_SCHED_K` candidate tasks.
6. The full candidate schedule is validated before return.
7. The scheduler computes a concrete default scheduler result first for fallback and comparison. On invalidity, time guard, uncertainty, unknown candidate state, domain-guard rejection, exception, or insufficient estimated improvement over that default result, the scheduler returns the default result unchanged.

Cost terms used by the candidate are all derived from public `SharedEnvironment` fields:

- agent-to-next-errand Manhattan distance,
- remaining task chain Manhattan distance,
- estimated first-turn count from public orientation/location state,
- bounded task-age bonus from `t_revealed` and public timestep,
- coarse bucket congestion from public robot states,
- coarse bucket/region load-balancing from pending assignments.

Exact graph heuristic distance and hidden delay probability/magnitude/rate/bounds are intentionally not used. Exact default-planner heuristic state is not used because it is owned by default planner internals and is not a stable candidate API surface.

Run with the Batch 2 harness:

```bash
python3 tools/lorrctl.py matrix \
  --config configs/bench/smoke.yaml \
  --candidate-config configs/candidates/scheduler_fast_v1.yaml \
  --max-cases 1
```

## time_budget_v1

`time_budget_v1` is implemented only in the allowed scheduler wrapper by capping the time limit passed to the default scheduler. It does not modify planner/executor internals or protected default planner timing constants. The planner still receives the usual compute `time_limit` through the existing Entry flow; no planner internals or protected timing constants are edited.

Separately benchmarkable variants are provided as candidate parameters in `configs/candidates/time_budget_v1.yaml`:

- `default_half`: no scheduler-wrapper cap; baseline timing behavior.
- `2ms`: pass at most 2 ms to the default scheduler.
- `5ms`: pass at most 5 ms to the default scheduler.
- `10ms`: pass at most 10 ms to the default scheduler.

Example override:

```bash
python3 tools/lorrctl.py matrix \
  --config configs/bench/smoke.yaml \
  --candidate-config configs/candidates/time_budget_v1.yaml \
  --candidate-env LORR_TIME_BUDGET_VARIANT=5ms \
  --candidate-env LORR_TIME_BUDGET_SCHED_MS=5 \
  --candidate-env LORR_TIME_BUDGET_MS=5 \
  --max-cases 1
```

Online note: submission `6a3e51e1fd88f59fbb222c35` tested a 10 ms default-scheduler cap and scored 2.580 versus the 4.206 anchor. It starved scheduler assignments on city and warehouse-style instances. Do not submit the 10 ms v5 branch or the tighter 5 ms v6 branch unchanged. See `docs/SUBMIT_V5_TIME_BUDGET.md`.

## domain_guard_v1

`domain_guard_v1` is reusable and strict when explicitly enabled with `LORR_DOMAIN_GUARD_ENABLE=1`. It uses only exposed fields: map name, agent count, dimensions, max counter, minimum communication time, and exposed delay distribution family strings. It never reads hidden delay probability, magnitude, rate, or bounds.

The guard emits a `candidate_enabled` boolean and reason string. When the scheduler candidate is rejected and metrics are enabled, the reason is recorded through the existing fallback metrics hook.

Strict defaults and configured guards:

- unknown domains return baseline with `domain_guard:unknown_domain`,
- agent-count buckets outside configured min/max return baseline with `domain_guard:untested_agent_count`,
- domains not listed in `LORR_DOMAIN_GUARD_ALLOW_DOMAINS` return baseline with `domain_guard:low_evidence_bucket`,
- missing dimensions, `max_counter`, or `min_planner_communication_time` return baseline with `domain_guard:missing_or_low_evidence_environment_fields`.

## submit_v1_scheduler_guarded

`configs/candidates/submit_v1_scheduler_guarded.yaml` packages the first guarded online-submit candidate. It does not add a new runtime candidate kind; it enables `scheduler_fast_v1` with stricter settings and a narrower domain/agent-count guard:

- allowed domains: `maze,room,random,city`;
- allowed agent count: `1..800`;
- scheduler budget: `2 ms`;
- evaluated tasks per agent: `12`;
- swap pass disabled;
- estimated improvement margin: `2.0`.

This candidate is intended as a calibration probe, not as a broad replacement. It must pass `configs/gates/conservative.yaml` after residual adjustment before online submission. See `docs/SUBMIT_V1_SCHEDULER_GUARDED.md`.

## Executor and ML/SILLM boundaries

No executor behavior is changed in this batch. The Execution Track route is not rerouted by candidate code, and there is no STOP-to-GO release path in this patch.

SILLM and ML remain disabled by default and candidate-only. Future ML/SILLM use must be a reranker behind a planner/executor shield, never main control. It must have checksum, runtime, uncertainty, and domain fallback checks; missing model, checksum mismatch, timeout, uncertain bucket, or failed shield validation must return baseline/default behavior.
