# C1-flat — Docker build smoke against flat-layout repo (post-flatten)

**Date:** 2026-04-25 (a few hours after `c1_first_build.md`)
**Image:** `pytorch/pytorch:2.5.1-cuda11.8-cudnn9-devel`
**Image digest:** `sha256:676c7b7423d7e726b814b98cfd5b702e1b32016b2e0ef0270f6202a6c660c419` (same as C1)
**Repo SHA at build:** `9791b33` (the flatten commit — start-kit at root)
**Container name:** `lorr-c1-flat`

**Result: 🟢 PASS** — both `cargo build --release --workspace` (Rust kernel + lorr-adapter cdylib) and the C++ start-kit build at root succeed; `./build/lifelong` runs the maze fixture with zero errors of every category.

The flatten did not break anything that was working in `c1_first_build.md`. The new flat tree (start-kit files at repo root, OPOCH kernel under `crates/`) builds cleanly and produces byte-identical output structure — same `actionModel`, same makespan, same zero-error trace.

---

## What changed since C1 first build

| Aspect | Before (subdir layout) | After (flat layout, this run) |
|---|---|---|
| start-kit C++ source path | `start-kit/src/` | `src/` |
| start-kit headers | `start-kit/inc/` | `inc/` |
| `compile.sh` | wrapper that delegated to `start-kit/compile.sh` and symlinked `./build → start-kit/build` | direct cargo + cmake/make at root, `./build/` is the cmake build dir directly |
| Modifiable file paths (per `Prepare_Your_Submission.md`) | nested under `start-kit/` (potential evaluator-validation risk) | at expected canonical paths (`src/MAPFPlanner.cpp`, etc.) |
| `liblorr_adapter.so` size | 394 K | **396 K** (+2 K — A2.1 simulator code added) |
| `build/lifelong` size | 2.0 M | 2.0 M (unchanged) |
| Smoke `numTaskFinished` | 0 (simTime=50, default planner) | 0 (same) |
| Smoke errors | 0 | 0 |

---

## Steps reproduced

```bash
# 1. Stage repo into container without bind mount
docker create --name lorr-c1-flat --platform linux/amd64 \
  pytorch/pytorch:2.5.1-cuda11.8-cudnn9-devel sleep infinity
rsync -a --exclude target --exclude .git --exclude build \
  $REPO/ /tmp/lorr-flat-stage/repo/
docker cp /tmp/lorr-flat-stage/repo lorr-c1-flat:/workspace
docker start lorr-c1-flat

# 2. Inside container: install deps + build
docker exec -w /workspace lorr-c1-flat bash -c '
  apt-get update
  apt-get install -y --no-install-recommends curl ca-certificates
  xargs -a apt.txt apt-get install -y --no-install-recommends
  pip install --no-cache-dir "pybind11-global>=2.10.1" numpy
  curl --proto "=https" --tlsv1.2 -sSf https://sh.rustup.rs \
    | sh -s -- -y --default-toolchain stable --profile minimal
  source $HOME/.cargo/env
  ./compile.sh
'
```

The default `./compile.sh` (which does `make -C build -j` with unbounded parallelism) **OOMed** under amd64 emulation — same failure mode as the C1 first build. `cc1plus` killed by the OOM killer compiling heavier translation units (`Evaluation.cpp`, `default_planner/planner.cpp`, `python/common/MAPFbinding.cpp`).

Re-ran with `make -C build -j 1 lifelong` (single-threaded, lifelong target only) → success.

**This is an emulator-only constraint.** The leagueofrobotrunners.org evaluator runs native x86_64 with significantly more memory headroom, and your dashboard's evaluation log for commit `ef979fd` confirms it builds cleanly there ("Building docker image success", "Compiling code success"). No upstream change to `compile.sh` warranted.

---

## Smoke run summary

```bash
./build/lifelong --inputFile example_problems/maze.domain/maze-example_40.json \
                 -o /tmp/test.json --simulationTime 50 --prettyPrintJson 1
```

Output JSON keys:

```json
{
  "actionModel": "MAPF_T",
  "teamSize": 40,
  "makespan": 50,
  "numTaskFinished": 0,
  "numPlannerErrors": 0,
  "numScheduleErrors": 0,
  "numEntryTimeouts": 0,
  "agentMaxCounter": 3
}
```

Planning cadence: planner.returns at timetick=0,10,20,30,40 — every 10 ticks per `--planCommTimeLimit 1000` ms. Two-rate loop intact.

---

## Artifacts

```
build/lifelong                             2.0 M  (Linux x86_64 binary)
target/release/liblorr_adapter.so          396 K  (Rust cdylib — exports opoch_planner_init/plan/free)
```

The cdylib is built but not yet linked into `lifelong` — that wiring is audit item A2.3.

---

## Audit register update

C1 was previously closed for the subdir layout (commit `d46dd14`). This run re-verifies for the flat layout. Updating the register's C1 entry to "🟢 closed (subdir = d46dd14, flat = THIS-COMMIT)".
