# Submit V1: Guarded Scheduler Candidate

`submit_v1_scheduler_guarded` is the first candidate intended for online-submit consideration after local gate evidence is available. It is deliberately narrow:

- candidate surface: scheduler only;
- runtime candidate: `LORR_CANDIDATE=scheduler_fast_v1`;
- planner: baseline/default;
- executor: baseline/default;
- SILLM: disabled;
- SOTA wrappers: disabled;
- unknown domains: baseline fallback;
- large or unvalidated buckets: baseline fallback.

Configuration:

```bash
configs/candidates/submit_v1_scheduler_guarded.yaml
```

The candidate guard currently allows only:

- domains: `maze,room,random,city`;
- agent count: `1..800`;
- scheduler budget: `2 ms`;
- evaluated tasks per agent: `12`;
- pairwise swap: disabled;
- required estimated improvement: `2.0`.

The purpose is not to maximize local public examples. The purpose is to submit one guarded calibration probe that cannot affect large warehouse/game/iron/unknown instances and can be disabled by changing only candidate config.

## Required Local Evidence

Build:

```bash
python3 tools/lorrctl.py build
```

Run smoke:

```bash
python3 tools/lorrctl.py matrix \
  --config configs/bench/smoke.yaml \
  --candidate-config configs/candidates/submit_v1_scheduler_guarded.yaml
```

Run small stress:

```bash
python3 tools/lorrctl.py matrix \
  --config configs/bench/stress_small.yaml \
  --candidate-config configs/candidates/submit_v1_scheduler_guarded.yaml
```

Gate every run:

```bash
python3 tools/lorrctl.py gate --run-dir <run_dir> --config configs/gates/conservative.yaml
```

Only submit if the conservative gate emits `PASS_SUBMIT_CANDIDATE` after residual adjustment. If it emits `PASS_SUBMIT_PARITY_ONLY`, submit baseline/parity instead. If it emits `NO_SUBMIT`, do not submit this candidate.

## Current Environment Note

In the current workspace session, C++ benchmarking is blocked because `cmake` is unavailable in `PATH`. The config and Python tooling tests are valid, but this candidate still needs a successful `compile.sh` plus paired matrix evidence before online submission.

After installing a temporary `cmake` wheel into `/tmp`, configuration advanced to the next missing dependency: Boost headers/libs are not installed (`/usr/include/boost` is absent). There is also no existing `build/lifelong` binary in this workspace, so paired matrix runs cannot execute here.

Validated in this session:

```bash
python3 -m unittest discover -s tests/tools -p '*_test.py'
g++ -std=c++17 -Iinc tests/candidate_config_test.cpp src/CandidateConfig.cpp src/CandidateScheduler.cpp -o /tmp/candidate_config_test
/tmp/candidate_config_test
```

Results:

- Python tools/config tests: pass.
- Candidate config/domain-guard C++ unit test: pass.
- Full `compile.sh`: blocked by missing Boost.
- Paired matrix/gate: blocked by missing `build/lifelong`.

## Online Anchor From `9090b4d`

Submission `6a3affedba2a6c38b7db98c1` on Main Combined succeeded for commit `9090b4d83b7befd8b074688c08835835b50ee140` with 65340 tasks and total score 4.206. The user reported this result is above baseline.

This should be interpreted as a default/no-env online anchor, not as evidence that this guarded candidate was active. The online evaluator does not automatically consume `configs/candidates/submit_v1_scheduler_guarded.yaml`; under normal submission conditions `LORR_CANDIDATE` remains unset, so runtime behavior remains baseline/default.

For raw map results and analysis, see `docs/online_submissions/2026-06-23_6a3affedba2a6c38b7db98c1.md`.

## Online Probe From `d2f5676`

Submission `6a3bafc7fd88f59fbb18eb59` on Main Combined evaluated commit `d2f5676d2900b092da42d2f83bf0d375d9e7244b`, where the guarded scheduler candidate was enabled by default.

Compared with the `9090b4d` anchor:

- total tasks increased from 65340 to 67687;
- total score decreased from 4.206 to 4.100;
- invalid schedule warnings appeared on `maze-A`, `maze-B`, `room-A`, and `room-B`.

Decision: do not resubmit that branch unchanged. The next probe should narrow the default guard to `city,random` only, preserving the clean `bos` and `rand-A` wins while disabling the warning-producing `maze` and `room` buckets.

For raw map results and analysis, see `docs/online_submissions/2026-06-24_6a3bafc7fd88f59fbb18eb59.md`.

## Online Probe From `20406b6`

Submission `6a3c101ffd88f59fbb1a5245` on Main Combined evaluated commit `20406b6988854725a93e1bf2234bd8a37f277887`, where the guarded scheduler candidate was narrowed to `city,random`.

Compared with the `9090b4d` anchor:

- warnings were eliminated;
- total tasks increased from 65340 to 66298;
- total score decreased from 4.206 to 4.068;
- `rand-A` improved by `+0.030` score;
- `bos` regressed by `-0.016` score.

Decision: do not resubmit that branch unchanged. The next probe should narrow the default guard to `random` only.

For raw map results and analysis, see `docs/online_submissions/2026-06-24_6a3c101ffd88f59fbb1a5245.md`.

## Online Probe From `1b8925e`

Submission `6a3cd456fd88f59fbb1be4fc` on Main Combined evaluated commit `1b8925ea33d6c941bdfc99630e0e63b256da7af0`, where the guarded scheduler candidate was narrowed to `random` only.

Compared with the `9090b4d` anchor:

- warnings remained absent;
- total tasks increased from 65340 to 68217;
- total score increased from 4.206 to 4.223;
- `rand-A` improved by `+0.028` score.

Initial decision: keep `candidate/submit-v3-random-only` as a provisional candidate, but require an unchanged repeat before trusting it.

For raw map results and analysis, see `docs/online_submissions/2026-06-25_6a3cd456fd88f59fbb1be4fc.md`.

## Repeat Probe From `1b8925e`

Submission `6a3d43defd88f59fbb1dd8aa` on Main Combined repeated the exact same commit `1b8925ea33d6c941bdfc99630e0e63b256da7af0`.

Compared with the `9090b4d` anchor:

- warnings remained absent;
- total tasks increased from 65340 to 65949;
- total score decreased from 4.206 to 4.153;
- `rand-A` regressed by `-0.023` score.

Compared with the first v3 run:

- total tasks decreased from 68217 to 65949;
- total score decreased from 4.223 to 4.153;
- `rand-A` fell from 6304 tasks / 0.432 score to 5563 tasks / 0.381 score.

Two-run average for v3 is 67083 tasks and 4.188 score, below the 4.206 anchor score. The active `rand-A` bucket averages only about `+0.0025` score over anchor.

Decision: do not resubmit `candidate/submit-v3-random-only` unchanged as the primary candidate. Use baseline/no-env behavior as the safe online choice until a new local experiment explains or shields the random-bucket variance.

For raw map results and analysis, see `docs/online_submissions/2026-06-25_6a3d43defd88f59fbb1dd8aa.md`.

## Cost-Safe Probe From `b88403d`

Submission `6a3db406fd88f59fbb1ff512` on Main Combined evaluated commit `b88403d4680998cfad7f707ff908106b709d4ea7`, the v4 random-only scheduler with an added cost-safety acceptance gate.

Compared with the `9090b4d` anchor:

- warnings remained absent;
- total tasks increased from 65340 to 68136;
- total score decreased from 4.206 to 4.067;
- `rand-A` regressed by `-0.073` score.

Compared with the two-run v3 average:

- total tasks increased from 67083 to 68136;
- total score decreased from 4.188 to 4.067;
- `rand-A` fell from average score 0.4065 to 0.331.

Decision: stop online submission of the `scheduler_fast_v1` family. The v4 cost gate reduced neither online score risk nor random-bucket instability. Use baseline/no-env behavior as the safe online choice, and move the next candidate to a separate optimization surface rather than another scheduler assignment guard tweak.

For raw map results and analysis, see `docs/online_submissions/2026-06-26_6a3db406fd88f59fbb1ff512.md`.
