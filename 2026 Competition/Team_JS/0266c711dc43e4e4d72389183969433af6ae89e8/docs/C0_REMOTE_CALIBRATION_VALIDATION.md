# C0 Remote Calibration Validation

Date: 2026-06-23

## Purpose

This branch is the exact upstream/default Combined calibration point for the
official remote evaluator.

It intentionally contains no R8, DASH, Flow, selector, or environment-variable
runtime behavior. The only added files are lightweight validation scripts and
this validation note.

## Repository

- private repository:
  `https://github.com/MAPF-COMPETITION-REPOS/LORR26_Jinseong1126.git`
- branch: `submission/combined-c0-upstream-default`
- base source commit: `49f4998a4a8654e74d7dc3b3be41fe9f4c4a204b`
- upstream protected reference: `9bc75d9dd9883de049294ab2981bf325bbe19d49`
- Start-Kit version: `3.1.0`

## Build

Command:

```bash
./compile.sh
```

Result: passed.

Binary:

- `build/lifelong`
- SHA256:
  `3924c424de544a5a33517e9080ed1e4b254a7541be87ef24c3aab2d4d13b154c`

Build environment:

- Ubuntu Jammy userspace
- GCC/G++ 11.4.0
- CMake 3.22.1
- Boost 1.74
- pybind11 2.9.1

## Protected Files

Command:

```bash
python3 scripts/check_protected_files.py --track combined --ref 9bc75d9
```

Result:

```text
Protected file check passed for track=combined ref=9bc75d9
```

## Validator

Command:

```bash
./scripts/validate_submission.sh
```

Result:

```text
Protected file check passed for track=combined ref=9bc75d9
Submission validation checks passed.
```

## Environment-Free Smoke Runs

No LoRR solver environment variables were set.

All runs used the C++ default scheduler, default planner, and default executor.

| run | input | ticks | return code | tasks | planner errors | schedule errors | entry timeouts | elapsed sec |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| maze_tiny | `example_problems/maze.domain/maze-example_40.json` | 50 | 0 | 0 | 0 | 0 | 0 | 5 |
| random_smoke | `example_problems/random.domain/random-example_400.json` | 100 | 0 | 4 | 0 | 0 | 0 | 8 |
| fulfilment_smoke | `example_problems/warehouse.domain/fulfill-example_2500.json` | 50 | 0 | 0 | 0 | 0 | 0 | 5 |
| iron_large_smoke | `example_problems/iron_harvest.domain/iron-example_10000.json` | 20 | 0 | 0 | 0 | 0 | 0 | 2 |

Totals:

- returncode nonzero: 0
- crash/timeout: 0
- planner errors: 0
- schedule errors: 0
- entry timeouts: 0

## Upstream CTest Attribution

Full upstream/default `ctest` is not used as the submission gate here because
two tests fail in the unmodified upstream baseline:

- `multi_step_plan_test`
- `python_interface_test`

This matches the previously attributed upstream/default behavior. The remote
calibration branch is judged by protected-file integrity, build success,
validator pass, and environment-free simulator smokes.

## Website Selection

Use this exact branch in the competition website branch dropdown:

```text
submission/combined-c0-upstream-default
```

Do not start evaluation from automation.
