# Remote-first Rollout and Acceptance

Parent contract: [ATLAS 2026](../IMPLEMENTATION_PLAN.md)
Baseline: `dp_fork` only
Implements: A0-A12 delivery and evidence gates

## 1. Evidence rules

ATLAS has three separate completion states:

- **implemented**: code, focused tests, guards, and build are complete;
- **remotely functional**: Atlas-only binary runs the target episode correctly;
- **performance-proven**: paired completed-task evidence clears the registered
  gate.

Local green tests establish only the first state. A trace-enabled score is never
performance evidence. A 1000-tick run is a screen unless a protocol explicitly
registers it as the final horizon.

The only incumbent headline baseline is `dp_fork`. `rovnou` is not built, run,
linked, or reported by this campaign.

## 2. Build products

### 2.1 Atlas-owned targets

The implementation phase extends `atlas/Makefile` with conceptually separate
targets:

```text
make -C atlas unit              # algorithm/constraint tests
make -C atlas contract          # differential protected-simulator tests
make -C atlas standalone        # core/controller library, no legacy includes
make -C atlas smoke             # local framework fixture
make -C atlas dependency-check  # reject legacy names/includes
make -C atlas remote-smoke      # upload/build/run selected Atlas-only fixture
```

`unit` must not require `dp_fork`, `rovnou`, or `default_planner`. `contract`
may compile protected official simulator sources as its oracle, but must not
include a legacy algorithm. Build output is outside source discovery and is not
committed.

At the time of this plan, all 11 existing `atlas/tests/*_test.cpp` files reach a
framework oracle/header and therefore belong to the contract suite. A new
`tests/unit/` suite must be created for framework-free Atlas algorithms; the
existing tests move to or are discovered as `tests/contract/` without weakening
the root `make contract-test` entry.

### 2.2 Root owner wiring

The harness owner, not an Atlas worker, later adds root build-profile wiring:

- `lifelong-atlas`: framework plus Atlas adapters only;
- `lifelong-ab`: development-only same-binary selector for complete dp_fork and
  complete Atlas controllers;
- remote target aliases that invoke the existing harness and assert engagement.

`lifelong-atlas` omits the root translation units that define `Entry` and the
three user component methods and compiles the definitions owned by
`atlas/integration/framework_*_entry.cpp`. `lifelong-ab` is an experiment
fixture and is never submitted.

The A/B selector makes one process-start choice before initialization. It has no
mid-run switching and Atlas never calls the control arm. This satisfies the
harness same-binary requirement without making `dp_fork` an Atlas fallback.

The development A/B target may compile root-owned orchestration/process-start
selector units to satisfy the same-binary harness. The final Atlas target does
not compile those units or the incumbent method-definition units. Copying an
overlay file is not itself an independence proof: the configured source list
and linked symbols are checked.

## 3. Pristine framework and deletion gate

The current development checkout contains measurement includes from `dp_fork`
inside files that the evaluation server overwrites as protected, for example
the local protected `inc/ActionModel.h`, `src/Simulator.cpp`, and
`src/TaskManager.cpp`. A local full build against those contaminated files is
not proof that the submission is independent.

The authoritative deletion test uses a clean isolated source tree:

1. copy/export the current commit without build/results artifacts;
2. overlay the official pristine protected start-kit files, matching evaluation;
3. omit `src/dp_fork/`, `rovnou/`, and `default_planner/` entirely;
4. scan compilable `atlas/` sources and build manifests for forbidden
   include/symbol names (plans may name the baseline);
5. configure only `lifelong-atlas`;
6. build in the selected Ubuntu/CUDA container with no network;
7. run local maze/random smoke with staged-action validation enabled;
8. archive build manifest and command output.

This happens in a temporary/worktree/archive path; it never destructively
deletes the working checkout. Passing the deletion gate is mandatory at A0,
A4, and final submission audit.

## 4. First runnable vertical slice

The shortest path to honest remote data is A0-A4. Each item is one focused
change and is handed back before the next mechanism.

### A0: independent skeleton

Deliver:

- Atlas core value types and framework-free interfaces;
- dependency scanner and standalone library target;
- pristine-framework Atlas-only build profile;
- shared deadline/config/telemetry skeleton;
- explicit resolution of the missing `agentSize` contract;
- concurrency-safe one-time initialization for planner and executor callers;
- remote Atlas smoke target owned under `atlas/` or owner-wired alias.

These deliverables are separate A0 changes, not one implementation commit. The
dependency order and RED/guard policy are defined in
[A0 vertical slice](A0_VERTICAL_SLICE.md).

Verification:

- no algorithm test is invented for glue;
- compile, dependency scan, four-point configuration guard, and deletion build;
- existing geometry/resolver contract tests remain green.

Exit: Atlas-only no-op controller can initialize and safely return valid
wait/no-assignment outputs in a short smoke. This is wiring proof, not a planner
milestone or score result.

### A1: action/orientation truth

RED first:

- orientation transitions, row boundaries, duration 3-10;
- committed action pause/resume and real-position replay;
- planner-start actual/predicted state distinction.

GREEN:

- canonical Atlas action/state types;
- oriented topology;
- adapters to/from protected framework values.

Remote exit: state conversion/replay diagnostics show zero mismatch on a short
maze and random run. The controller may still wait.

### A2: route supply

RED first:

- exact tiny oriented route costs;
- obstacle/row-wrap/unreachable cases;
- mid-action frozen prefix and ordered target selection.

GREEN:

- deterministic oriented A*;
- bounded distance service and persistent route suffix;
- single route per assigned robot.

Remote exit: with a controlled valid task assignment, robots reach errands on
maze, random, and warehouse smoke. Independent routes are not yet a task-score
candidate.

### A3: certified one-action joint planner

RED first:

- exact train/cycle/crossing/committed fixtures;
- randomized one-action parity;
- interaction prefilter false-negative guard.

GREEN:

- one-action fleet seed and exact certificate;
- minimal plan generation/digest;
- deterministic priority/fairness.

Remote exit: nonzero joint FW/turn progress, zero invalid staged actions, zero
known-state resolver mismatch, and no timeout.

### A4: complete minimal controller

RED first only for behavior:

- task ownership legality;
- queue prefix/reconciliation;
- predicted state and command certificate.

GREEN:

- valid greedy Atlas scheduler;
- Atlas production executor;
- planner/scheduler/executor adapters;
- Atlas runtime handoff and bounded telemetry.

Remote exit:

- Atlas-only binary completes at least one task on maze, random, warehouse, and
  one large-map smoke;
- no schedule error, staged-prefix error, parity mismatch, hard timeout, or OOM;
- queue/action/task conservation closes;
- deletion gate passes.

This is the first point where an Atlas-vs-dp_fork task screen is meaningful.

## 5. Remote problem matrix

Use provided official-format development instances and honest proxies only.

| map class | first smoke purpose | later mechanism purpose |
|---|---|---|
| maze | turns, connected conflict graph, one-cell corridors | exact component repair, small-map policy |
| room | doors, aggregation, small/medium exact assignment | resource order and scheduler congestion ETA |
| random | open movement, medium fleet, delay response | route supply, queue coverage, live pressure |
| fulfillment/warehouse | directed lanes, dense chokes, long startup | structural guidance, chain scheduler, memory |
| Boston | large irregular topology | hierarchy and regional boundary reconciliation |
| orz | large-open fleet scale | route supply, fleet interaction, parallel scaling |
| iron | 10,000-agent and map-memory extreme | hierarchical memory and CPU/GPU batching |

Proxy fixtures must carry provenance and limitations. Duplicated-task artifacts
cannot support task-count claims. A map/fleet proxy may classify compute or
memory mechanisms but never stand in for hidden evaluation distribution.

## 6. Run ladder

### L0: local deterministic contracts

- focused RED/GREEN tests;
- full Atlas unit and protected contract suites;
- dependency/deletion build;
- sanitizer/race stress where applicable.

No score claim.

### L1: remote engagement smoke

- same candidate binary as the next screen;
- very short horizon sufficient to exercise initialize, schedule, plan,
  process-plan, and tick commands;
- staged validation on;
- detailed diagnostics allowed;
- `--expect`/banner asserts every requested mechanism engaged.

Exit is correctness and telemetry closure, not task superiority.

### L2: 1000-tick screen

- trace/probes off;
- fixed seeds and same host isolation;
- dp_fork control versus Atlas candidate;
- collect tasks, errors, timeouts, RSS, phase times, queue/execution ledger;
- reject catastrophic arms quickly.

No ship verdict. Random variance and long warehouse errands make a single/short
screen especially easy to misread.

### L3: mechanism proof

- Atlas base versus one Atlas mechanism, one map class;
- same binary and ABBA paired order;
- enough seeds for 95% interval and sign test;
- 3000 ticks by default, 5000 or longer where the mechanism needs fleet/queue
  steady state;
- trace off and telemetry overhead calibrated;
- pre-register causal KPI, population, ceiling, and kill threshold.

The mechanism must change the executor-observed KPI it claims. A task win with
no mechanism engagement is rejected as noise/config failure.

### L4: dp_fork effect gate

- frozen same-binary `dp_fork` control and Atlas portfolio candidate;
- ABBA paired seeds, isolated remote host, same input and limits;
- completed tasks are the primary effect;
- 95% CI and sign probability on paired delta;
- errors/timeouts/OOM are automatic losses;
- every instance reported separately; portfolio aggregation uses per-instance
  normalized ratios, never a raw task sum.

Define for every pair:

```text
D1 = tasks_atlas - tasks_dp_fork
D2 = tasks_atlas - 2 * tasks_dp_fork
R  = tasks_atlas / tasks_dp_fork
```

Parity requires the registered lower bound on `D1` to be nonnegative. A win
requires it to be positive. The 2x claim requires the registered lower bound on
`D2` to be positive; a point estimate near 2 is not enough.

These are development comparisons, not the competition score. Where the current
virtual-best task count `V_i` is known, also report
`S_i = tasks_atlas(i) / V_i`. Portfolio score is `sum_i S_i`; unknown or
changing virtual-best values are never replaced by a raw cross-instance task
total. A 2x `dp_fork` target is not registered on an instance whose known
virtual-best ceiling makes it impossible.

### L5: submission rehearsal

- pristine protected overlay and Atlas-only build;
- no network, submission Docker image, clean artifact storage;
- all provided map classes at representative/full horizons;
- telemetry summary only;
- resource monitor for the actual 32-vCPU affinity, 64/128-GiB container limit,
  and optional A10G facts when on an eval-equivalent host;
- repeat deletion and forbidden-symbol scan;
- archive source hash, build manifest, config banner, and results.

Development remote hardware is not assumed identical to evaluation. Host-tuned
thread/cache/GPU values do not ship without eval-profile evidence. The build
manifest records the selected official container image and detected library/
CUDA versions rather than trusting a stale local environment document.

## 7. Baseline freeze

Before the first Atlas performance gate, record one `dp_fork` baseline per
problem/horizon/seed protocol:

- binary/source hash;
- exact environment and expected banner;
- input/proxy hash and provenance;
- tasks, errors, timeouts, plan/executor p99, RSS;
- host CPU/memory/GPU facts;
- trace disabled;
- A/A noise calibration.

Do not retune `dp_fork` during an Atlas comparison campaign. A baseline code or
configuration change starts a new baseline generation and cannot be mixed into
the same confidence interval.

## 8. Acceptance table by node

| node | causal metric | task gate versus dp_fork | kill/rework trigger |
|---|---|---|---|
| A4 vertical slice | valid tasks, closed ledger | screen only | zero tasks, invalidity, timeout |
| A5 horizon | queue coverage, empty queue | noncatastrophic screen | coverage fails to reach executor |
| A6 repair | collision/order loss | map-class paired win after KPI pass | population ceiling too small |
| A7 hierarchy | route latency/RSS/legality | nonregression large maps | memory or route-quality failure |
| A8 parallel | fixed-work identity, wall time | nonregression then win | no ready work or task regression |
| A8R resource coordination | executed overload/service | paired map-class win | population too small or congestion displaced |
| A9 local search | certified adopted candidates | paired map-class win | objective not predictive / NULL |
| A10 scheduler | recall, realized turnaround | paired map-class win | assignment axis lacks population |
| A11 GPU | transfer-inclusive phase time | paired end-to-end win | CPU faster or no batchable work |
| A12 portfolio | task count | positive D1 per shipped branch | branch/pin regression |

No node advances because implementation is sophisticated or hardware is idle.
It advances because its causal population, executor-observed effect, and remote
task result agree.

## 9. Small-map acceptance

Small maps receive a dedicated gate, not a reduced large-map run:

- exact oriented route cost fixtures;
- full connected interaction component supported;
- turn and door resource telemetry;
- worker count 1/2/4 comparison including launch overhead;
- complete versus sparse scheduler comparison;
- long enough horizon to avoid the known 1000-tick maze false signal;
- paired multi-seed task result for room and deterministic/full maze runs.

SA, GPU, regional decomposition, and many-worker mode default OFF on small maps
unless their own remote gate wins. Exact tables/component repair may be enabled
because their memory/work proof is favorable, not because the map has a known
name.

## 10. Parallel scaling protocol

For A8 and any TPG/component concern, record worker counts
`1, 2, 4, 8, 12, 16, 24` when supported and useful. For each:

- fixed-work result digest;
- completed route queries/components/candidates;
- wall time and speedup;
- worker active/barrier time;
- largest component share and available parallel units;
- RSS/arena bytes;
- planner timeout and completed tasks.

Scaling is accepted only over the portion with enough independent work. A
single fleet-wide interaction component is reported as an algorithmic
serialization bottleneck, not hidden behind low aggregate CPU utilization.

Use strong scaling first. Weak scaling on honest fleet-size ladders may then
show whether throughput stays stable as robots increase. Proxy task
distributions cannot support final score claims.

## 11. Telemetry validity gates

Before trusting a counter:

- identify the exact producer/consumer boundary it measures;
- add a conservation or differential fixture;
- prove nonzero positive and negative populations;
- verify OFF path output and overhead;
- compare adapter result with protected simulator where applicable;
- ensure run result belongs to the run just launched, not a stale fetched CSV;
- assert mechanism engagement in both A/B arms.

Expensive probes run separately from scored arms. If a probe changes planner
anytime iterations or executor p99 materially, its task count is discarded.

## 12. Result record

Every verdict record contains:

```text
question and mechanism
map/problem/horizon/seeds
source/binary/input hashes
A and B configs plus expected banners
paired task values and D1/D2/R statistics
causal KPI population, effect, and ceiling
errors/timeouts/RSS/phase p99
trace/probe state
host facts
decision: CONTINUE, SHIP-MAP, NULL, KILL, or INVALID
reopen condition
```

`INVALID` is used for host contention, stale results, silent-inert knobs,
diagnostic overhead, dishonest proxy, or mismatched binaries. Invalid data is
not averaged into a verdict.

## 13. Final submission gate

The candidate is eligible for submission only when:

- `lifelong-atlas` passes the pristine-framework deletion build;
- the final source list compiles Atlas-owned Entry/component definitions and no
  incumbent/root definition unit;
- no runtime selector or legacy controller is linked;
- all provided map classes finish without correctness errors;
- memory stays below the registered cap on extra-large maps;
- executor and planner hard timeouts are within the accepted zero/rare policy;
- shipped map-profile pins have remote evidence;
- the dp_fork comparison matrix is current and reproducible;
- no claim relies on NMS 2024 behavior, a trace-on score, or a 1000-tick screen;
- artifacts/config/telemetry schemas are versioned and bounded.

First-place readiness is judged from the current leaderboard gap and the Atlas
portfolio's per-instance task evidence at that time. The engineering contract
can establish independence, correctness, headroom, and statistically credible
wins; it cannot declare first place before evaluation.
