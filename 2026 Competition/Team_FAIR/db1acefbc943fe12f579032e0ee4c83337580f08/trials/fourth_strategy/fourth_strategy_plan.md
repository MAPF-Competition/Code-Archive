# Fourth Strategy: Region-Flow Auction Portfolio

Date: 2026-05-20

## Summary

Fourth strategy is a hybrid scheduler line, not a new fine-tuning pass on third
strategy.

The base should be `second_strategy` Phase 5 commit `0860b38`
(`Add Phase 5 runtime tuning and journey summary`). That branch already
contains the strongest structural scheduler found so far: preprocessed regions,
region-local assignment, shadow traffic, delay/wait heat, and large-map runtime
limits.

The new idea is to add the successful part of third strategy, bounded auction,
only inside selected region-local candidate buckets. It must not reintroduce
first-strategy global top-K assignment or third-strategy broad additive penalty
tuning.

Core hypothesis:

```text
Hidden-map throughput needs an algorithm portfolio:
  second_strategy region-flow mode for broad map robustness
  third_strategy bounded auction only for dense local buckets
  first_strategy sanitizer/guardrails everywhere
```

## History And Lessons

### First Strategy

Survived:

- sanitize outgoing schedules
- preserve opened tasks
- reject stale, finished, opened, assigned, reserved, or duplicate tasks
- keep valid partial schedules under time pressure

Rejected:

- congestion penalties were map-sensitive
- delay-aware deferral was too blunt
- bounded sparse global greedy hurt `bos`
- direct default-scheduler fallback was unsafe because default scheduler state
  could propose stale completed tasks

Fourth-strategy implication:

- keep guardrails
- do not use global top-K assignment
- do not call default scheduler internals as fallback

### Second Strategy

Survived:

- map preprocessing in `initialize()`
- region-local assignment before global fallback
- conservative shadow traffic pressure
- observed delay/wait heat
- large-profile exact-distance scan limits

Best recorded Phase 5 public-style 1000-step values:

| Case | Tasks |
| --- | ---: |
| maze_1000 | 101 |
| room_1000 | 177 |
| random_1000 | 729 |
| bos_1000 | 360 |
| fulfill_1000 | 551 |
| orz_1000 | 368 |
| iron_1000 | 318 |
| Primary total | 2604 |

Fourth Phase 0 reproduced the same code base on the new `fourth_strategy`
branch. Acceptance commands matched the historical command shape and produced:

| Case | Phase 0 Acceptance |
| --- | ---: |
| maze_1000 | 95 |
| room_1000 | 185 |
| random_1000 | 732 |
| bos_1000 | 360 |
| fulfill_1000 | 505 |
| orz_1000 | 366 |
| iron_1000 | 321 |
| Primary total | 2564 |

The gap is mainly `fulfill_1000`, which is wall-clock sensitive: a separate
historical-style fulfill check produced `544`, while a trend-output stress run
produced `470`. Future fourth-strategy probes must compare against a local
same-protocol acceptance baseline, not historical `2604` as a hard threshold.

Fourth-strategy implication:

- branch from second Phase 5
- preserve region-flow and runtime tuning as the default mode
- improve the weak dense-workload case without damaging `bos`, `orz`, or `iron`

### Third Strategy

Survived:

- bounded auction is useful for dense middle-band assignment
- Phase B improved primary total to `2528`
- Phase B was especially strong on `fulfill_1000` with `638`

Rejected:

- B2 stabilization erased Phase B gains
- C1 small coarse-region locality penalty did not beat Phase B
- repeated fine stabilization attempts consumed effort without producing a
  stronger base

Fourth-strategy implication:

- do not continue third Phase C/D fine tuning
- use bounded auction as a local-bucket operator, not as the whole scheduler
- stop a probe quickly if it erases second Phase 5 gains

## Research Basis

Fourth strategy is grounded in four standard ideas:

- Multi-robot task allocation: task assignment quality matters independently of
  the planner/executor, especially when many robots compete for revealed tasks.
- Spatial decomposition for MAPF: large maps are easier when interaction is
  limited by regions, corridors, and local workload ownership.
- Congestion-aware assignment: the scheduler cannot control paths directly, but
  it can control the traffic demand handed to the default planner.
- Algorithm portfolios: small, medium, dense, irregular, and extra-large
  instances are different regimes; one scheduler mode is unlikely to dominate
  all of them.

The specific fourth-strategy research claim:

```text
Region-flow is the right global structure, but dense local buckets need better
assignment ordering than greedy nearest-task. Bucket-local bounded auction can
improve dense workloads while keeping cross-region traffic bounded.
```

## Algorithm Plan

### Phase 0: Reproduce Baselines

Before implementation, rerun the same sequential validation matrix for:

- `second_strategy` Phase 5 commit `0860b38`
- third strategy Phase B historical candidate or reconstructed Phase B if needed

Record:

- primary total
- `fulfill_1000`
- `bos_1000`
- `orz_1000`
- `iron_1000`
- communication guards
- diagnostic scheduler cutoff rows

Phase 0 result:

- complete on 2026-05-20
- branch `fourth_strategy`
- acceptance primary total `2564`
- all hard-fail fields zero
- trend-output runs are diagnostic only because they can shift throughput

Proceed using the reproduced acceptance values as the local baseline. Do not use
trend-output numbers for keep/revert performance decisions.

### Phase 1: Branch From Second Strategy

Implementation branch:

```bash
git switch second_strategy
git switch -c fourth_strategy
```

Status: complete. The branch was created from `second_strategy`, and the first
commit added fourth-strategy planning docs only. Implementation should touch
scheduler-track files only unless a later plan explicitly expands scope.

### Phase 2: Bucket-Local Bounded Auction

Modify second Phase 5 assignment flow:

```text
current-region bucket
adjacent-region buckets
bounded global fallback
```

Use bounded auction only inside current-region and optionally adjacent-region
candidate buckets. Do not run a global auction over all tasks.

Activation must use observable properties only:

- `time_limit >= 500`
- region buckets enabled
- `500 <= teamSize < 5000`
- enough free agents and available tasks in the local bucket
- scheduler budget still has margin

Auction cost starts conservative:

```text
distance
  + existing second-strategy shadow traffic penalty
  + existing second-strategy heat penalty
  - weak task age bonus
```

Candidate budget:

- current region: at most `8` candidates per free agent
- adjacent regions: at most `4` candidates per free agent
- no bucket-local auction in global fallback for the first version

Phase 2 result:

- rejected on 2026-05-20
- primary total fell from Phase 0 acceptance `2564` to `2475`
- `fulfill_1000` fell from `505` to `412`
- hard-fail fields stayed zero
- source candidate was reverted

Interpretation: broad all-agent current/adjacent bucket auction is not the
right fourth-strategy step. It improves `bos` but damages dense warehouse
throughput, likely by changing the rolling greedy pacing inside each scheduler
tick. Do not stabilize this candidate with small penalties.

### Phase 3: Dense Workload Mode

Target the gap where second Phase 5 is weaker than third Phase B:
`fulfill_1000`.

Do not branch on `fulfill` or input names. Use observable profile features:

- large rectangular map
- `500 <= teamSize < 5000`
- many simultaneously available tasks
- high average task count per active region
- enough local candidates per free agent
- region buckets are not sparse or empty

If this profile is active, allow stronger bucket-local auction budgets while
preserving second Phase 5 global fallback behavior.

Phase 2 changes the Phase 3 direction. Phase 3 should not be "stronger version
of Phase 2." It should first explain or isolate the dense workload failure:

- add diagnostics for free agents, available tasks, local bucket sizes,
  assignments made, average assigned distance, and scheduler elapsed time; or
- test a very narrow dense-mode micro-probe that affects only late fallback
  cases or a small subset of free agents

Acceptance for any Phase 3 probe must check `fulfill_1000` first. If it is below
the Phase 0 acceptance baseline by a large margin, stop before running the full
matrix.

Phase 3 result:

- complete on 2026-05-20
- diagnostics-only instrumentation added under `FOURTH_STRATEGY_DIAGNOSTICS`
- normal acceptance sanity stayed safety-clean
- `fulfill_1000` normal acceptance sanity was `549`
- diagnostic `fulfill_1000` showed `9.3%` assignment/free opportunity coverage
- diagnostic `fulfill_500` showed severe early backlog, finishing only `2`
  tasks under diagnostic overhead
- `random` and `room` cleared free agents with `100%` assignment/free ratio

Interpretation: the best-supported bottleneck is dense-start dispatch coverage
/ pacing. The scheduler is not failing the official safety contract, but it is
too conservative or too expensive to assign enough agents early on warehouse-like
dense starts. Broad auction is the wrong fix.

### Phase 4: Dense-Start Dispatch Coverage Probe

Phase 4 should be a narrow source experiment, not an auction restart.

Target condition:

- `time_limit >= 500`
- region buckets enabled
- `1000 <= teamSize < 5000`
- free-agent backlog is high
- available-task count is high
- early assignment coverage would otherwise be low

Allowed behavior:

- preserve existing local, adjacent, global fallback ordering
- add only a cheap emergency fill for dense-start backlog
- use observable profile data only
- do not pre-reserve tasks for all agents
- do not sort global edge sets
- do not call default scheduler fallback

First validation gate:

- run `fulfill_500 -s 500 -c 3` first
- continue only if it improves early dispatch without hard-fail fields
- then run `fulfill_1000`, `bos_1000`, `random_1000`, and `room_1000`

Phase 4 result:

- kept as candidate on 2026-05-20
- source change: dense-start scan profile, not auction
- activation uses observable runtime signals only:
  - `time_limit >= 500`
  - region buckets enabled
  - `1000 <= teamSize < 5000`
  - at least `1000` free agents
  - available tasks at least free agents
  - sampled average local bucket size at least `6`
  - sampled average adjacent bucket size at least `24`
- candidate scan caps when active:
  - per-agent total `24`
  - local `8`
  - adjacent `8`
  - global `8`
  - global region radius `2`
- primary total improved from Phase 0 `2564` to `2663`
- `fulfill_1000` improved from `505` to `605`
- all hard-fail fields stayed zero

Phase 4 acceptance table:

| Case | Phase 0 | Phase 4 | Delta |
| --- | ---: | ---: | ---: |
| maze_1000 | 95 | 100 | +5 |
| room_1000 | 185 | 180 | -5 |
| random_1000 | 732 | 727 | -5 |
| bos_1000 | 360 | 363 | +3 |
| fulfill_1000 | 505 | 605 | +100 |
| orz_1000 | 366 | 364 | -2 |
| iron_1000 | 321 | 324 | +3 |
| Primary total | 2564 | 2663 | +99 |

Interpretation: dense-start coverage is now a stronger explanation than
bucket-local auction. `room_1000` remains a guard concern because the single
acceptance run was below Phase 0 by `5`, but diagnostics showed the dense-start
profile did not activate there, a final diagnostic run finished `187`, and
repeated Phase 3 control runs ranged from `166` to `184`. Treat `room` as a
required next-phase sentinel, not as evidence that Phase 4 should be reverted.

### Phase 5: Mode Arbitration

The next fourth candidate should first harden the Phase 4 dense-start coverage
profile. Do not add auction until this profile passes communication guards and
repeated sentinel checks.

Immediate Phase 5 direction:

- run communication guards for `maze_t250` and `iron_t250`
- rerun `room_1000` and `random_1000` as first sentinels
- verify that dense-start activation remains rare outside dense warehouse-like
  starts
- avoid global auction, broad bucket-local auction, all-agent matching, and
  all-agent pre-reservation

Phase 5 result:

- complete on 2026-05-20
- no source changes
- `maze_1000_t250`: `97`, hard-fail fields zero
- `iron_500_t250`: `94`, hard-fail fields zero
- `room_1000` repeats: `190, 176, 183`, hard-fail fields zero
- `random_1000` repeats: `722, 738, 736`, hard-fail fields zero
- diagnostic dense-start rows:
  - `room_1000`: `0`
  - `random_1000`: `0`
  - `maze_1000_t250`: `0`
  - `iron_500_t250`: `0`

Decision: freeze Phase 4 dense-start coverage as the fourth-strategy base. Do
not add auction or further mode arbitration before submission validation.

### Phase 6: Final Submission Validation

Phase 6 is a submission-readiness phase, not an algorithm phase.

Run the frozen candidate against:

- full primary acceptance matrix
- communication guards
- a small diagnostic activation audit if any final primary run is ambiguous
- `./compile.sh` from a clean build directory if feasible

Submission-readiness checks:

- `./compile.sh` must produce `./build/lifelong`
- fixed Scheduling Track APIs must remain unchanged
- scheduler returns only task ids or `-1`
- no planner/executor/Entry API changes are required
- raw trial outputs must stay ignored
- final docs must identify the frozen commit

Phase 6 result:

- complete on 2026-05-20
- fresh `./compile.sh` produced executable `./build/lifelong`
- final primary total: `2676`
- final `fulfill_1000`: `603`
- final communication guards:
  - `maze_1000_t250`: `98`
  - `iron_500_t250`: `94`
- all hard-fail fields stayed zero
- fixed Scheduling Track API signatures were verified unchanged
- implementation source scope remains `src/TaskScheduler.cpp`

Final decision: freeze current branch as Scheduling Track submission candidate.

The eventual fourth candidate should be a profile-driven scheduler portfolio:

| Profile | Default Mode |
| --- | --- |
| small/pathological | second/first safe greedy or region-disabled behavior |
| medium open/random | whichever mode preserves random guard score |
| city/game/large irregular | second Phase 5 region-flow mode |
| dense warehouse-like | Phase 4 dense-start coverage profile |
| very large team | second Phase 5 large-map runtime-tuned mode |

Selector inputs must be observable:

- map dimensions and traversable count
- team size
- free-agent count
- available-task count
- task density per active region
- region graph/bucket structure
- communication time budget
- measured scheduler elapsed time

Selector inputs must not include:

- public map names
- input file names
- official instance labels
- branch-specific benchmark tags

## Repetition Avoidance Rules

- No global auction. First-strategy Phase 4b already showed global top-K can
  damage city-like layouts.
- No broad all-agent bucket-local auction. Fourth Phase 2 showed that even
  region-local auction can damage dense warehouse throughput.
- No small additive penalty-only phase. Third B2/C1 showed that these consume
  effort without clear upside.
- No long stabilization loop. If a probe erases second Phase 5 gains, revert it.
- No public instance-name branches.
- Do not reimplement second strategy from scratch. Use second Phase 5 as the
  code base.
- Do not use third Phase B as the global base. Use it only as evidence that
  bounded auction can help dense candidate sets.
- Do not modify shared environment, task pool, planner state, executor state, or
  robot state.

## Validation Plan

All benchmark runs must be sequential because scheduler decisions are sensitive
to wall-clock time.

Acceptance primary matrix:

- `maze-example_40 -s 1000 -c 3`
- `room-example_150 -s 1000 -c 3`
- `random-example_400 -s 1000 -c 3`
- `bos-example_600 -s 1000 -c 3`
- `fulfill-example_2500 -s 1000 -c 3`
- `orz-example_1800 -s 1000 -c 3`
- `iron-example_10000 -s 1000 -c 3`

Communication guards:

- `maze-example_40 -s 1000 -t 250 -c 3`
- `iron-example_10000 -s 500 -t 250 -c 3`

Diagnostic/stress runs:

- `bos_1000`
- `fulfill_1000`
- `orz_1000`
- `iron_1000`

Diagnostics may use `-d 3`, `--taskTrendFile`, or diagnostic CSV builds, but
those numbers do not decide keep/revert. They explain acceptance results after
the normal-build acceptance matrix has passed.

Always record:

- `numTaskFinished`
- `numScheduleErrors`
- `numPlannerErrors`
- `numEntryTimeouts`
- `teamSize`
- `makespan`
- scheduler elapsed-time diagnostics
- scheduler cutoff/timed-out rows

## Acceptance Criteria

Hard reject:

- compile failure
- crash
- `numPlannerErrors > 0`
- `numEntryTimeouts > 0`
- broad increase in invalid schedule warnings
- any mutation of shared environment, task pool, planner, executor, robot, or
  system state

Performance reject:

- primary total below the same-protocol Phase 0 acceptance baseline
- `fulfill_1000` below the same-protocol Phase 0 acceptance baseline by more
  than expected run-to-run noise
- `bos_1000 < 350`
- `orz_1000 < 360`
- `iron_1000 < 300`
- `random_1000` regresses materially from second Phase 5
- `maze` or `maze_t250` collapse pattern appears

Keep candidate:

- primary total improves over the same-protocol Phase 0 acceptance baseline
- `fulfill_1000` improves meaningfully without guard-map damage
- `bos_1000 >= 350`
- `orz_1000 >= 360`
- `iron_1000 >= 300`
- all hard-fail fields stay zero
- diagnostics show bounded runtime and no broad scheduler cutoff increase

Strong success target:

- `fulfill_1000 >= 600` with no primary or guard regression. This is the dense
  workload upside suggested by third Phase B, but it is not mandatory for a
  Phase 2 keep decision.

## Subagent Plan

Use subagents only for bounded, parallel work:

- Rules/Eval reviewer: verify that the diff obeys Scheduling Track boundaries,
  hidden-evaluation preprocessing rules, and no instance-name hardcoding.
- Prior-history reviewer: compare the candidate against first Phase 4b, second
  Phase 5, third Phase B/B2/C1 to catch repeated failure patterns.
- Code-review worker: inspect `TaskScheduler.cpp` diff for state mutation,
  fallback leaks, timeout risk, and accidental global auction behavior.
- Results summarizer: extract normal JSON and diagnostic CSV metrics into the
  phase results table.

Main agent keeps final responsibility for:

- branch/base selection
- implementation integration
- keep/revert decision
- updating fourth strategy docs

## Git Discipline

Current cleanup decision:

- failed third-strategy C1 source changes were not kept as the implementation
  base
- third-strategy result documents remain as historical evidence
- fourth strategy implementation should start from `second_strategy`, not the
  current `third_strategy_scheduling` branch

Recommended future branch commands:

```bash
git switch second_strategy
git switch -c fourth_strategy
```

Recommended first commit on the fourth branch:

```text
Add fourth strategy region-flow auction plan
```

Actual branch status:

- branch `fourth_strategy` was created from `second_strategy`
- planning commit: `acf8ee4 Add fourth strategy region-flow auction plan`
- Phase 0 should be committed as a documentation-only milestone before Phase 2
  source changes
