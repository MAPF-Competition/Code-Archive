# R0: A4 Failure Evidence Freeze and Status Correction

Status: **R0 CLOSED (cbbc603, 2026-07-11) — authoritative status record.** This is the R0 deliverable of
[A4/A5 Correctness Recovery](A4_A5_CORRECTNESS_RECOVERY.md) sections 3, 7-R0, and 11.

Frozen at commit: the Atlas framework-bridge integration (`3ea499c`) plus the R0 build-graph
wiring commit that immediately follows this document. No benchmark or "remotely functional"
claim is admissible against A4 until R1-R6 land and the corrected A4 gate (recovery §8.1) is met.

## 1. A4 status: NOT RE-ENTERED (prior "remotely functional" claim withdrawn)

The earlier statement that the A4 remote-functional gate had passed is **withdrawn and wrong.**
It was based on "Atlas enters the simulator and finishes a few tasks with zero staged-prefix
throws", while the run simultaneously produced schedule errors and a permanent liveness stall.
Recovery §8.1 requires **zero schedule errors** and **continued progress**; both fail.

The recovery plan's supersession of any "A4 -> A5 directly" instruction in
`PLANNER_JOINT_SEARCH.md`, `REMOTE_ROLLOUT.md`, and `EXECUTOR.md` remains in force until A4 is
re-established. Uncommitted rolling-horizon (A5) work was reverted per recovery §10; it is not
accepted merely because it exists.

## 2. Independent D1-D6 verification: 6 of 6 NOT_FIXED

Six independent verifiers read the committed code (file:line) and reproduced runtime evidence.

| ID | Defect | Verdict | Decisive evidence |
|---|---|---|---|
| D1 | Stale whole-vector schedule publication | NOT_FIXED | `atlas/integration/framework_bridge_entry.cpp:282,288-290` allocates an all-`-1` vector then unconditionally overwrites every element with the planner's full assignment. `SchedulePatch`/`expected_current_task` = 0 code hits (plan doc only). The finished-task filter runs on the planner snapshot, so it cannot see completions in the async window. |
| D2 | No real planning deadline | NOT_FIXED | `framework_bridge_entry.cpp:278,298` the framework `time_limit` is commented out and unused. `atlas/runtime/deadline.h` `CallBudget` is dead (only its unit test references it). Scheduler configured `candidate_cap=0` / `max_expansions=0` (unbounded A* over all robot*task pairs, recomputed every call). |
| D3 | Split queue ownership | NOT_FIXED | The bridge builds its own `ExecutorCore` (`framework_bridge_entry.cpp:257`) and reconstructs `StagedQueue` from `env->staged_actions`; `ControllerRuntime::process_and_tick` (the unit-tested owner) has zero production callers. A unified `ExecutionRuntime` does not exist in code. |
| D4 | Depth-one coverage gap | NOT_FIXED (present by design) | `atlas/joint/priority_seed.cpp:105` emits one `Act` per robot; both paths append a motion only when the residual is empty. Max consecutive motions observed = 1. |
| D5 | No joint liveness repair | NOT_FIXED | `priority_seed.cpp:124-128` sets every vetoed non-committed request to `W` with no reroute/backtrack; the computed `priority_order` is published then discarded (`controller_runtime.cpp:139-143`); the resolver runs ascending agent-ID. |
| D6 | False observability | NOT_FIXED | `numEntryTimeouts` backing counter is never incremented. The C2 conservation ledgers (`CohortLedger`/`TickLedger`) are wired into nothing on the compiled controller path. |

## 3. Frozen runtime evidence (LORR_CONTROLLER=atlas, staged validation ON)

Exact commands (binary built via `compile.sh` from the working tree; see §5 reproducibility defect):

```text
LORR_CONTROLLER=atlas ./build/lifelong -i example_problems/maze.domain/maze-example_40.json   -o out -s 2000
LORR_CONTROLLER=atlas ./build/lifelong -i example_problems/random.domain/random-example_400.json -o out -s 1500   # and -s 3000
./build/lifelong -i example_problems/maze.domain/maze-example_40.json -o out -s 500              # dp_fork arm, comparison only
```

| Run | Result | A4 gate it fails |
|---|---:|---|
| maze, 40 agents, 500 ticks | 5 tasks, 5 schedule errors | zero schedule errors |
| maze, 40 agents, 2000 ticks | still 5 tasks, still 5 schedule errors | strict progress; no all-W streak > 2 windows |
| random, 400 agents, 1500 ticks | 0 tasks | first useful plan <= one window (first plan ~tick 228) |
| random, 400 agents, 3000 ticks | 9 tasks, 11 schedule errors | correctness + timeliness |
| dp_fork maze, 40 agents, 500 ticks | 48 tasks | comparison only; not an Atlas threshold |

Shape observations: maze forward execution collapses after the 5th completion (~tick 473);
motion-tick fraction ~11% over the first 500 ticks, ~3-4% over 2000; random logged ~1208 planner
timeout events in 1500 ticks. `numEntryTimeouts` reported 0 throughout (see D6).

Raw artifacts retained locally (not committed; ephemeral scratch):
`/tmp/fix2_maze2000.{json,log}`, `/tmp/fix2_rand.{json,log}`, `/tmp/atlas_smoke_rand3000.json`.

## 4. Corrected A4 re-entry is NOT satisfiable at this commit

Recovery §8.1 fails on at least five independent clauses simultaneously (D1, D2, D5 x2, D3/D6).
This is the full R1-R6 slate, not a single fix. Remote execution is a §9 stop condition while the
local ladder is red.

## 5. Reproducibility defect (recovery §1.2) — confirmed and addressed by this R0

The successful local executable was **not** reproducible from commit `3ea499c` alone: the root
`CMakeLists.txt` Atlas source/include wiring was uncommitted (dirty). A clean archive of `3ea499c`
compiles the incumbent arm but not the Atlas arm, so `LORR_CONTROLLER=atlas` would have no effect.

R0 commits that wiring and adds `atlas/tools/deletion_build_gate.sh`. The first R0 wiring commit
(`5865ff4`) was incomplete: it put the atlas include/sources PRIVATE on `lifelong` only, and a
clean-archive build then failed because the gated `src/` entries are also compiled by
`python_interface_test` (via `${TEST_SOURCES}`), which had neither the atlas include nor the atlas
objects — and, behind that, a pre-existing missing `rovnou_core` link. A stale object cache in the
working tree had masked both. Commit `8fdcac5` fixes it: the eight atlas controller TUs are a
STATIC library `atlas_controller` (PUBLIC atlas include) linked by every target that compiles the
gated entries, and `compile.sh` builds the `lifelong` submission target explicitly.

**Reproducibility proof (commit `8fdcac5`):** a clean `git archive` of the exact commit, with no
working-tree dirt, builds via `compile.sh` at `COMPILE_RC=0`; the produced `./build/lifelong`
engages the Atlas arm (`[ATLAS:CONFIG] controller=atlas`) and emits the exact provenance stamp
`[BUILD] stamp=8fdcac5` (env `LORR_BUILD_STAMP`; the evaluator clones with `.git`, so
`git rev-parse` supplies it there). `atlas/tools/deletion_build_gate.sh` is GREEN on `8fdcac5`:
framework-free atlas library + unit + `dependency-check` + `contract-pristine` build with both
legacy trees removed, and the transitive include-closure scan finds no atlas library source
reaching a legacy header.

### 5.1 R0 REOPENED — deletion-build exit condition NOT met (2026-07-11, independent review)

The claim that "R0's reproducibility exit is met" is **corrected and withdrawn**. Recovery §7-R0
exit requires "clean candidate archive **builds and runs without legacy directories** or dirty
files." What was proven above only builds the `lifelong-ab` product, which still links
`src/dp_fork`, `rovnou`, and the incumbent arm; and `deletion_build_gate.sh` (as first committed)
scoped the production bridge and full binary OUT as "PENDING", checking only the framework-free
library + `contract-pristine`. That gate therefore did **not** test the R0 exit condition. It also
wrongly deleted `default_planner`, which the recovery legacy policy ("both legacy planner trees",
"either solver") and the evaluator's protected-overlay both treat as a kept pristine baseline, not
a fork to delete. The two forks to remove are `dp_fork` and `rovnou`.

R0 is reopened to deliver the atlas-only binary (`lifelong-atlas`): under a pristine protected
overlay with `dp_fork` and `rovnou` absent, it must build AND run a smoke, with the framework
entry methods (`MAPFPlanner::plan`, `TaskScheduler::plan`, `Executor::process_new_plan/next_command`)
defined by atlas TUs (`atlas/integration/framework_*_entry.cpp`) that reference no fork. This is a
build/wiring deliverable (the atlas controller already runs, with its D1-D6 defects); it is not
the R3 runtime consolidation. `default_planner` stays as the pristine protected baseline.

### 5.2 R0 subnode ledger

| Subnode | State | Acceptance evidence |
|---|---|---|
| R0.1 Atlas-only product | **CLOSED** | clean `git archive cbbc603` builds `lifelong-atlas` with `src/dp_fork` and `rovnou` removed and RUNS the smoke (exit 0, `[ATLAS:CONFIG] controller=atlas`, no forbidden strings). |
| R0.2 provenance/deletion gate | **CLOSED** | `atlas/tools/deletion_build_gate.sh` GREEN on cbbc603: source_digest=9e0ea98a…c6551a; the normal binary's runtime `[BUILD] stamp` == cbbc603 (source<->stamp verified). The gate's `rm -rf` acts ONLY on a `mktemp` temp export (never the repo) and is not in `command_deny` (git push, cdk); running the mandated deletion build is an owner deliverable, not a worker destructive op. |
| R0.3 durable evidence | **CLOSED** | `atlas/plans/evidence/` committed (3076580); MANIFEST.sha256 committed-file hashes all re-verify from HEAD. |
| R0 closure | **CLOSED (cbbc603, 2026-07-11)** | R0.1-R0.3 all pass from ONE clean candidate commit cbbc603; transitive dependency scan clean (no atlas library source reaches a fork header). |

Owner closure record: the deletion/provenance gate + evidence manifest were re-run/re-verified
from the exact clean commit cbbc603 (working tree confirmed clean, not a self-report). The root
`Makefile` change in 3076580 is a leaderboard-watch convenience target, irrelevant to the
cmake/CMakeLists Atlas build graph, so it does not affect R0.

## 6. Next approved step

R0 is CLOSED (§5.2). R1-R7 production code subsequently landed and was then subjected to the
owner second review of 2026-07-12 (HEAD 95092ce), which did NOT accept "R0-R7 complete":
R1/R2/R3 are REOPENED, R4 is KILLED with D4 unresolved, and the R5/R6/R7 remote gates are
unmet. The authorized work is the remediation slate recorded at the top of `plans/active.md`
(S1 R1 patch-publication, S2 R2 fail-closed deadline, S3 R3 identity in production, S4 R4
killed record, S5 D6 telemetry + D5 escalation, S6 four-point gates, S7 remote gates + ABBA
+ durable evidence), each step RED-test-first with explicit-path commits, closing in that
order under owner review.
