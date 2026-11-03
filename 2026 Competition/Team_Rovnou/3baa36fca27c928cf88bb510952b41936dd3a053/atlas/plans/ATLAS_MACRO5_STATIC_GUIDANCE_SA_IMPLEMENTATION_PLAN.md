# Atlas Macro-5, Static Guidance, and SA Implementation Plan

Status: plan only; implementation has not started

Initial live scope: `maze` only (`32x32`, 40 agents)

Second scope after the maze gate: `room` (`64x64`, 4096 cells)

Target owner: Atlas planner

Reference: No Man's Sky 2024 archive, read-only

Runtime/build dependency on `Code-Archive/`, `./lllg`, or `src/dp_fork`: forbidden

## 0. Decision

Atlas will receive a native five-action-slot macro planner. Every invocation under the new gate must construct, evaluate, and certify a complete fleet-wide plan with at least five action slots. It may publish only a cadence-safe prefix, but it may never generate one slot and call that five-step planning.

This removes one-step *generation* from the new path. It does not make the simulator jump five physical actions. Execution remains protected-observation driven and keeps the current duration, delay, GO/STOP, and continuous-geometry contracts.

Atlas is the first and only live target in this plan. `dp_fork` remains the scored control. A `dp_fork` port is a later owner decision after Atlas closes correctness, runtime, and effect gates.

The target architecture consists of:

1. a canonical five-slot operation vocabulary;
2. a complete fleet-wide feasible operation assignment;
3. single-thread simulated annealing (SA) over complete assignments;
4. optional best-of-N independent SA workers sharing immutable precomputation;
5. a separately gated, map-hashed static action field.

No throughput multiplier is promised. The leaderboard motivates this architecture; only same-binary `lorrh ab` can establish an effect here.

## 1. Ground truth and corrections

### 1.1 No Man's Sky 2024

- `operations.hpp:9-13`: `DEPTH = 5`; one operation is five primitive actions.
- `operations.cpp:70-83`: fixed ordered pool of 129 operations.
- `pibts.cpp:40-53`: position/edge reservations cover all five depths.
- `pibts.cpp:121-195`: whole-operation score, endpoint distance, early target arrival.
- `pibts.cpp:12-25`: improving moves plus SA-probabilistic worsening moves.
- `eplanner.cpp:33-54`: independent solver copies run in parallel.
- `eplanner.cpp:63-77`: the best complete worker result is selected.
- `PIBTS::get_actions()`: only the first primitive action is returned to the framework.
- `settings.hpp:60`: the submission uses 32 workers; that number is host-tuned, not portable.
- `GraphGuidance`: orientation/action-dependent graph weights feed the heuristic.

Therefore the reference is **five-slot lookahead with one-slot physical commit**, not atomic five-action execution. Its parallelism is independent SA islands plus best-result selection, not a shared mutable SA chain.

### 1.2 Current Atlas

Atlas is not literally one-step-only:

- `atlas/runtime/rolling_horizon.h` normally selects two action slots.
- `atlas/joint/pibt.cpp:724-796` builds them by repeating a one-slot certified PIBT solve.
- `atlas/joint/lllg/types.h` has a small-map LLLG horizon of five.
- `atlas/joint/lllg/planner.cpp` performs windowed LaCAM/local-guidance search.
- `atlas/integration/controller_runtime.cpp:1368-1439` falls back to repeated one-slot PIBT when LLLG is incomplete/rejected.
- `controller_runtime.cpp:1452-1479` already publishes temporal schedules and motion-only prefixes.
- `PlanGeneration` and the executor snapshot already provide immutable generation publication.

The exact deficiency is:

> The normal path greedily solves each future slot after the preceding slot. It does not choose one five-slot operation per robot and optimize the complete fleet assignment over all five slots as an atomic search object.

### 1.3 Current `dp_fork`

`src/dp_fork/macro_ops.h` names `kOpLen=5` and `kNumOps=129`, but enumerates strings, ranks them with a local heuristic, truncates to 128, and appends all-W. That is not the reference pool's membership/order/pruning. The live EPIBT path also uses a depth-three operation family.

Prior macro-op, selection, parallel-race, and objective failures are important negative evidence, but they did not implement this exact combination:

- reference-parity five-slot vocabulary;
- complete five-depth reservation;
- fast local replacement with SA;
- static action-weighted heuristic;
- independent workers that finish inside the congested-map budget.

Existing `dp_fork` code is comparison material only. Atlas must not include, link, or call it.

## 2. Scope

### 2.1 In scope

- Native code under `atlas/joint/macro5/`.
- Hard minimum of five planned action slots per macro invocation.
- Complete fleet-wide assignments only.
- Atlas swept-geometry certification at every slot.
- Single-worker correctness before parallelism.
- Deterministic-seed SA and optional independent-worker racing.
- Immutable shared precomputation and immutable publication.
- Exact map-signature activation.
- Maze live first; room only after maze closes.
- Separate static-action-field, race, and warm-start refinements.
- TDD, unit, integration, E2E, TSan, deadline, and ABBA gates.

### 2.2 Out of scope

- Simulator/framework lifecycle changes.
- Atomic five-action execution without observations.
- Dimension-only or global activation.
- Large-map activation in the first plan.
- Scheduler/reassignment changes.
- Combining LLLG and macro-5 initially.
- Runtime/build access to `./lllg` or `Code-Archive`.
- Reusing the reference's vertex/edge-only model as Atlas's safety authority.
- Claiming leaderboard parity from local proxies.
- Protected evaluation/harness edits by the implementation worker.

## 3. Semantic contract

### 3.1 Terms

`action slot`: one primitive `FW`, `CR`, `CCR`, or planned `W`.

`simulator tick`: one protected observation/execution tick. Motion consumes the observed `counter_max` successful ticks; W consumes one schedule slot.

`lookahead slots`: slots represented in every candidate/objective; initially exactly five.

`commit slots`: cadence-safe prefix published to the executor; independent from lookahead.

`complete generation`: every robot has exactly five slots and all five fleet transitions are certified.

### 3.2 Mandatory invariants

`M5-01` Every candidate contains exactly five slots for every robot.

`M5-02` Every live invocation records `lookahead_slots >= 5`.

`M5-03` All robot rows have equal length.

`M5-04` Deadline cuts return a previously completed generation, never partial work.

`M5-05` With no current complete result, reuse a source-valid prior macro generation; otherwise create a complete five-slot all-W generation.

`M5-06` While `LORR_ATLAS_MACRO5=on` is active/eligible, `pibt_rollout`, `pibt_step`, and all one-step generators are unreachable as fallback.

`M5-07` Execution advances one protected simulator tick at a time.

`M5-08` Motion uses actual `counter_max`; tests cover at least 3 and 10.

`M5-09` Planned W stays in the temporal schedule, never in the motion-only queue, and retains occupancy.

`M5-10` Committed residual motion cannot be re-decided.

`M5-11` Planned/staged/GO-commanded motion is not called executed until the next protected observation confirms progress.

`M5-12` Feasibility uses Atlas swept geometry and fleet certificates, not only vertex/edge checks.

`M5-13` Workers read one identical immutable snapshot/field version.

`M5-14` Every worker owns its mutable reservations, scores, RNG, current, and best state.

`M5-15` Result selection occurs after stop/join with deterministic total order.

`M5-16` Publication swaps one immutable fleet generation; per-robot generation mixing is forbidden.

`M5-17` Activation requires exact map signature, controller, and profile.

`M5-18` Missing/mismatched static data fails closed and cannot report guidance active.

`M5-19` Initial LLLG+macro double-on configuration is refused.

`M5-20` Telemetry uses `planned`/`commanded` for horizon intent; `executed` is observation-derived.

## 4. Lookahead versus commit

Initial contract:

```text
lookahead_slots = 5
commit_slots    = cadence-derived, 1..5
```

A five-motion operation may span `5 * counter_max` simulator ticks, crossing later replans. Publishing all five unconditionally can make the executor follow stale state. Atlas therefore preserves a complete certified five-slot source plan but lowers only the safe prefix.

The safe prefix derives from current residual, observed duration, planning cadence, staged motions, generation identity, and the next protected replan boundary. It cannot reduce search lookahead. Even at `commit_slots=1`, the first action comes from a complete five-slot solution.

Commit-depth tuning is a separate future mechanism. The first live node changes generation/search granularity only.

## 5. Why Atlas first

Atlas already owns the required safety/publication boundaries:

- immutable `PlanGeneration`;
- command-plane generation linearization;
- committed residual state;
- multi-action schedules and motion-only prefixes;
- continuous action-tube certificate;
- shared deadline tiers;
- M0/common-ledger reconciliation.

`dp_fork` is closer only in names. Its 129 pool is not reference parity, its live EPIBT is depth three, and prior experiments cannot substitute for the missing exact engine. A simultaneous dual port doubles surface area and destroys causal attribution.

After Atlas closes, a separate owner decision chooses a native `dp_fork` port, an implementation-neutral library, or keeping `dp_fork` as the stable baseline. This plan introduces no Atlas-to-`dp_fork` link.

## 6. Target architecture

```text
planner inputs
  -> immutable Macro5ProblemSnapshot
       -> robot starts/residuals/goals
       -> map/profile/field hashes
       -> transition and objective tables
  -> complete seed
  -> independent SA workers W0..Wn-1
  -> deterministic best complete result after join
  -> five-slot fleet certificate
  -> cadence-safe lowering (complete source retained)
  -> immutable PlanGeneration/schedules
  -> executor snapshot
```

### 6.1 Proposed modules

```text
atlas/joint/macro5/types.h
atlas/joint/macro5/op_pool.{h,cpp}
atlas/joint/macro5/transition_table.{h,cpp}
atlas/joint/macro5/problem_snapshot.{h,cpp}
atlas/joint/macro5/reservation.{h,cpp}
atlas/joint/macro5/objective.{h,cpp}
atlas/joint/macro5/seed_builder.{h,cpp}
atlas/joint/macro5/sa_worker.{h,cpp}
atlas/joint/macro5/parallel_race.{h,cpp}
atlas/joint/macro5/lowering.{h,cpp}
atlas/joint/macro5/planner.{h,cpp}
atlas/joint/macro5/telemetry.h
atlas/runtime/macro5_profile.{h,cpp}
atlas/guidance/static_action_field.{h,cpp}
atlas/tests/unit/macro5_*_test.cpp
atlas/tests/integration/macro5_*_test.cpp
atlas/tests/e2e/macro5_smallmap_e2e_test.cpp
```

New files stay under 800 lines and normally 200-400. Existing integration edits must be narrow. No framework, simulator, scheduler, `default_planner`, or harness production file is in scope.

### 6.2 Immutable data model

```cpp
struct Macro5Operation { std::array<Act, 5> actions; };

struct Macro5RobotStart {
    RobotState observed;
    std::optional<Act> committed_action;
    int committed_counter;
    int goal_cell;
};

struct Macro5ProblemSnapshot {
    std::uint64_t generation_id;
    MapSignature map_signature;
    ProfileHash profile_hash;
    FieldHash field_hash;
    std::vector<Macro5RobotStart> robots;
    std::shared_ptr<const TransitionTable> transitions;
    std::shared_ptr<const ObjectiveTable> objective;
};

struct Macro5Assignment {
    std::vector<std::uint16_t> operation_by_robot;
    Macro5Score score;
    CertificateDigest certificate;
};
```

Construction returns new objects. Search mutation is worker-local. Publication never exposes references/raw pointers into mutable search state.

## 7. Operation vocabulary

The reference's three explicit pruning rules do **not** derive its final pool. Exhaustive application to all `4^5` strings yields 216 unique legal operations, while `operations.cpp` bypasses that generator and embeds a selected ordered list of 129. The selection rule for 216 -> 129 is not present in the reference source and must not be invented after seeing benchmark results.

Atlas therefore has two separately tested objects:

1. a rule-generated legal superset of 216 operations;
2. a versioned Atlas-owned canonical table containing the ordered 129 reference-compatible operations.

The legal-superset rules are:

- no rotation after the final forward;
- before the next forward, do not mix clockwise/counter-clockwise rotations;
- before the next forward, do not issue three identical rotations;
- retain W as a temporal slot;
- retain all-W.

Tests prove `legal_count=216`, `canonical_count=129`, uniqueness, all-W presence, every canonical entry belongs to the legal superset, stable order/hash, and representative ids. The canonical table is compiled into Atlas with provenance/schema metadata; it is not read from the archive at build time or runtime.

Existing `dp_fork/macro_ops.h` cannot be reused: it applies a different filter/rank/truncate policy. Membership/order influence tie-breaking and SA neighborhoods, so `129` alone is not parity.

## 8. Transition and feasibility

### 8.1 Transition table

For each traversable `(cell, orientation)` and operation, precompute five slots containing action, start/end pose, occupied tube, directed edge, wall validity, cumulative field cost, and first goal-arrival slot.

Committed robots begin from their actual remaining motion/counter, not a fresh boundary. Macro choices start only after that action completes.

### 8.2 Fleet feasibility

Reference-style slot occupancy/edge reservations are only a cheap rejection layer. Atlas safety remains:

1. per-slot cell/directed-edge filter;
2. existing action-tube certificate for the complete fleet action at each slot.

Every publishable assignment passes all five certificates. The model covers vertex conflicts, swaps, swept crossings, rotations beside motion, W occupancy, committed residuals, delays, borders, and obstacles.

Local replacement may incrementally update affected reservations, but a new best cannot be published without a valid full certificate digest.

## 9. Objective and SA

### 9.1 Initial objective

Mirror the reference shape with Atlas-native fixed-point distances:

- improvement relative to all-W/base operation;
- endpoint distance after five slots;
- earlier target arrival within the operation;
- deterministic operation-id tie-break;
- static field cost only under its separate gate.

Feasibility never depends on floating point. Only SA acceptance may use floating point.

Do not invent another congestion proxy in the correctness node. Prior block-score and naive congestion objectives improved themselves without moving tasks. Any objective change is separately gated/measured.

### 9.2 Complete seed

Process priority order and assign one feasible operation to every robot. Bounded inheritance/backtracking is permitted. If a preferred operation conflicts, try the next; all-W is the terminal safe operation. Never omit a robot or return a short row.

Record assigned robots, candidates, conflict classes, certificate rejects, all-W count, completion, and deadline.

### 9.3 Transactional SA

One proposal selects a robot, removes its operation, and tries a replacement. A bounded dependent set may be removed/rebuilt. Unbounded repair is forbidden.

Proposal transaction:

1. journal affected worker-local state;
2. remove reservations/score terms;
3. construct a complete feasible replacement;
4. compute delta;
5. accept improving or SA-probabilistic moves;
6. otherwise restore the exact old state.

`current` and `best` are distinct. Accepted worsening state never overwrites best. Temperature, proposal cap, and dependency cap are named profile constants, not magic numbers.

## 10. Static action field

Reference guidance is orientation/action dependent and participates in the weighted heuristic. It is not merely a lane tie-break after generation.

Atlas adds immutable `StaticActionField`:

```text
key   = (map_signature, cell, orientation, action)
value = non-negative fixed-point traversal weight
```

Artifacts are Atlas-owned, schema/version/hash validated, and exact-map keyed. No CWD-relative archive lookup is allowed.

Phases:

1. unit field proves macro-5 alone;
2. reconstructed maze field under a separate default-OFF gate;
3. offline-optimized maze field only if phase 2 engages;
4. room field only after maze correctness/runtime close.

Loader telemetry includes active, reason, field hash, and weighted-edge coverage. Missing data cannot silently become zero weights while reporting active.

## 11. Parallel design

### 11.1 Worker ownership

Workers share only finalized immutable snapshot/tables. Each owns RNG, current/best assignment, reservations, journal, and telemetry. No shared mutable incumbent exists.

After all workers stop/join, select via deterministic total order:

1. objective score;
2. completed goals within operation;
3. operation-vector hash;
4. worker id.

### 11.2 No nested oversubscription

Do not copy reference nesting blindly. Atlas phases are exclusive:

1. finalize shared precompute;
2. launch SA workers;
3. stop/join;
4. select/publish.

Worker count derives from the planner CPU allocation and bounded small-map profile, is reported, and is not hardcoded to 32.

### 11.3 Deadline

All workers receive one absolute deadline/stop token and begin with a complete seed. Reserve explicit join/publication margin. Do not start another proposal inside it. Failure to stop within the bound refuses the macro result; live worker state is never read or printed.

## 12. Atlas integration

### 12.1 Dispatch

```text
if macro5 requested and exact-map eligible:
    refuse if LLLG also requested
    run macro5
    publish cadence-safe prefix of complete source
else:
    run incumbent byte-identically
```

Insert the branch before LLLG/PIBT. The OFF arm must not alter incumbent inputs/state.

### 12.2 Publication

Lower the selected assignment into:

- first certified action per robot;
- predicted state after committed prefix, not uncommitted lookahead;
- cadence-safe temporal schedules retaining W;
- motion-only staged prefixes;
- complete five-slot operation ids and certificate/source hash.

The executor receives the prefix and cannot select another operation. The full source remains immutable for telemetry, continuity, and warm start.

### 12.3 No one-step fallback

On deadline/exception:

1. use best complete current result;
2. else use a source-valid previous complete macro result;
3. else publish a new complete five-slot all-W result;
4. never call normal one-step PIBT from the active macro branch.

### 12.4 Warm start

Warm start is a later node. Shift accepted operations by committed slots, re-simulate from the new observation, and use only source-valid suffixes as preferences. Reject on any observation/residual/goal/map/profile/field mismatch. Invalid suffixes use a fresh complete macro seed, not PIBT.

## 13. Runtime gates and four-point

### 13.1 Core gate

```text
LORR_ATLAS_MACRO5=on|off
banner: atlas_macro5=on|off
```

Banner receipts:

```text
atlas_macro5_active=0|1
atlas_macro5_reason=<reason>
atlas_macro5_lookahead=5
atlas_macro5_commit=<n>
atlas_macro5_workers=<n>
atlas_macro5_profile=<hash>
atlas_macro5_field=<hash|none>
```

### 13.2 Separate refinement gates

```text
LORR_ATLAS_MACRO5_FIELD=on|off
LORR_ATLAS_MACRO5_RACE=on|off
LORR_ATLAS_MACRO5_WARM=on|off
```

Each is one default-OFF mechanism with its own four-point and two-arm test. Unreachable foundations do not get artificial knobs.

### 13.3 Owner actions for protected paths

Before live measurement, the owner must wire every live gate into:

- `scripts/verify_knobs.py` `KNOB_MAP`;
- `scripts/bench.sh` Docker `-e` passthrough;
- protected Makefile registration when required.

The implementation worker must not edit those protected paths. The node is incomplete until unset/on/off/garbage behavior is exercised through the real parser and banner expectation.

## 14. Telemetry

One bounded planner-owned line per window:

```text
[ATLAS:MACRO5]
generation=<id> active=<0|1> reason=<reason>
lookahead=5 commit=<n> workers=<n>
profile=<hash> field=<hash|none>
seed_complete=<0|1> complete_results=<n>
candidates=<n> feasible=<n> proposals=<n>
accepted=<n> uphill=<n> improvements=<n>
initial_score=<int> best_score=<int>
planned_motion=<n> planned_wait=<n>
certificate_reject=<n> deadline_cut=<0|1>
source=current|previous|all_wait fallback_pibt=0
plan_hash=<hash>
```

Parallel receipts include worker CPU sum, planner wall time, completed workers, and winner. CPU parallelism requires measured overlap; configured workers are not proof.

Executor outcomes remain in M0/common ledger. Macro telemetry never labels horizon intent executed. Detailed worker traces go to a gated artifact, not unbounded stdout.

## 15. TDD test matrix

Every node records RED before production code. New modules require at least 80% coverage plus unit, integration, and E2E tests.

### 15.1 Unit

- Legal-superset count 216 and canonical-table count 129.
- Canonical order/hash, representative ids, uniqueness, all-W, and subset membership.
- Pruning: trailing rotation, mixed rotation, triple rotation.
- Exactly five slots per operation.
- Wall/rotation/W/early-arrival transitions.
- Duration 3 and 10.
- Committed residual cannot be replaced.
- W schedule occupancy and motion-only lowering.
- Vertex/swap/multi-slot reservation conflicts.
- Continuous-geometry conflict missed by vertex/edge filter.
- Complete seed for every robot.
- Deadline before seed yields no partial result.
- SA reject restores ids/reservations/score/hash.
- Worse current does not overwrite best.
- Deterministic worker seeds/selector.
- Field schema/map/dimension/action/data hash refusal.
- Exact maze eligibility; room inactive until registered.
- Prefix lowering never mutates five-slot source.

### 15.2 Integration

- OFF arm byte-identical.
- Ineligible ON reports inactive and preserves incumbent.
- Eligible maze ON calls no one-step generator.
- LLLG+macro double-on refused.
- One generation id for full fleet.
- Deterministic mixed-generation refusal.
- Deadline returns joined complete result only.
- No result uses valid previous/all-W continuity.
- Planner/executor preserve source hash.
- Delayed/committed starts use observation, not intent.
- High-density TSan has zero macro command/publication races.
- No runtime include/link/file access to archive, `./lllg`, or `src/dp_fork`.

### 15.3 E2E

- Corridor fixture where a certified five-slot detour beats one-step greedy.
- Five-slot crossing remains safe through every observation.
- Deadline stress never publishes partial fleet/rows.
- Maze smoke emits engagement, `lookahead=5`, `fallback_pibt=0`, hashes, no errors.
- One-second fixture proves scheduler/planner completion and worker overlap.
- Fixed snapshot/profile/seeds/workers reproduce source/action hashes.

## 16. Implementation nodes

Each node is one reviewable change. Do not merge nodes to manufacture a result.

### M5-0 - Characterization tests

Change: tests only.

RED:
- incumbent can still reach repeated one-step rollout;
- current `dp_fork` pool differs from canonical fixture;
- pin action-slot versus tick semantics;
- pin exact maze/room signatures.

Exit: intended failures recorded; no production edits/effect claim.

### M5-1 - Native operation vocabulary

Change: Atlas canonical pool only.

RED: legal count 216, canonical count/order/hash/subset membership, and pruning.

GREEN: versioned canonical table; exact fixture; no archive dependency; no dispatch.

KILL: runtime archive access, canonical hash drift, or claims that pruning alone derives 129.

### M5-2 - Transitions and five-slot certificates

Change: transition table/certificate adapter.

RED: duration 3/10, committed residual, W occupancy, continuous-geometry counterexample.

GREEN: table equals Atlas state advancement; every accepted fleet passes five certificates.

KILL: mismatch with protected state or vertex/edge filter treated as final proof.

### M5-3 - Immutable snapshot and complete seed

Change: snapshot plus complete seed.

RED: mixed generation, partial fleet, deadline during seed.

GREEN: complete-or-refuse; stable hashes; TSan read-only snapshot.

KILL: lazy shared write or any robot lacks five slots.

### M5-4 - Single-worker transactional SA

Change: local replacement/rollback/SA engine.

RED: rejected repair rollback, current/best separation, fixed-seed trace, deadline exit.

GREEN: best always complete/certified; incremental objective equals full recomputation.

KILL: accounting fails closure or maze seed cannot complete inside reserved budget.

### M5-5 - Live maze macro path

Change: `LORR_ATLAS_MACRO5`, maze only, single worker, unit field.

RED:
- active dispatch reaches `pibt_rollout`;
- incomplete macro publishes partial result;
- OFF byte identity.

GREEN:
- ON always reads five slots;
- `fallback_pibt=0` for success/deadline/exception;
- complete source and prefix share identity;
- four-point live;
- unit/integration/E2E/TSan green.

KILL: one-step fallback, deadline overrun, safety failure, or generation closure failure.

This node proves correctness/engagement, not performance.

### M5-6 - Static action field

Change: `LORR_ATLAS_MACRO5_FIELD`, maze artifact only.

RED: field changes no objective term; wrong hash can appear active; orientation/action ignored.

GREEN: exact hash, nonzero coverage, objective closure, four-point live.

KILL: CWD dependence, silent mismatch, or zero engagement.

### M5-7 - Parallel independent race

Change: `LORR_ATLAS_MACRO5_RACE`.

RED: configured N executes one worker; shared mutable state; read-before-join; nested thread-cap breach.

GREEN: measured overlap/diversity; selector equals total-order argmax; TSan clean; bounded join; four-point live.

KILL: inferred parallelism, deadline miss, memory cap breach, or safety/source difference.

### M5-8 - Warm-start suffix

Change: `LORR_ATLAS_MACRO5_WARM`.

RED: stale suffix survives goal/residual/field/observation change.

GREEN: only source-identical suffixes seed; invalid suffix uses fresh macro seed; four-point live.

KILL: OFF changes or stale plan reaches executor.

### M5-9 - Room profile

Change: per-map profile only after maze closes.

RED: room ineligible before registration; same-dimension wrong map rejected.

GREEN: exact room signature, local correctness/runtime, remote same-binary measurement.

KILL: dimension dispatch or unreceipted maze constants reused.

## 17. Verification ladder

### L0 - Contract

- `git diff --check`.
- Dependency scan: no archive/LLLG/dp_fork runtime dependency.
- File-size and 80% coverage gates.
- Unit, integration, E2E, TSan green.
- Pool and five-slot source closure receipts.

### L1 - Determinism and A/A

- Fixed snapshot/seed/workers gives identical hashes.
- Repeated OFF maze runs establish current task floor.
- Repeated ON fixed-budget runs separate deadline variation from races.
- No effect claim at L1.

### L2 - Local runtime

- 300 then about 1000 maze ticks.
- `active=1 lookahead=5 fallback_pibt=0`.
- Scheduler/planner inside shared one-second budget.
- Parallel node shows actual overlap.
- No framework/gate/ledger failure.
- M0/common ledger remains closed.

### L3 - Remote effect

Use only real `lorrh ab`:

- same commit/binary both arms;
- ABBA, initially 8 paired seeds;
- explicit banner expectations;
- completed tasks outcome;
- paired delta, 95% CI, wins, sign p;
- deadline/safety pass independently.

Order:

1. baseline vs single-worker unit-field macro-5 on maze;
2. surviving macro vs static field;
3. surviving single worker vs race;
4. surviving cold vs warm;
5. surviving stack on room.

Do not compare baseline directly with the full stack; that would hide ownership of gain/harm.

### L4 - Portfolio

Small-map success does not activate large maps. Any random/fulfill/orz/iron node needs a new memory/runtime model, exact signature, and evidence. Leaderboard results remain external context, not paired evidence.

## 18. Stop/KILL conditions

Stop immediately on:

- lookahead below five;
- active path reaching one-step fallback;
- partial fleet/row publication;
- table/observation mismatch;
- certificate failure after cheap-filter acceptance;
- TSan race;
- reading/printing live worker state;
- one-second planner overrun or executor-clock use;
- active field with missing/mismatched artifact;
- dimension-only activation;
- M0/common-ledger regression;
- OFF byte-identity regression;
- silent/stripped four-point gate;
- mixed builds/hashes/controllers in ABBA.

A mechanism that engages but harms tasks remains default-OFF and is registered KILL. Better objective, motion, diversity, or CPU use is not a throughput win.

## 19. Success criteria

Correctness:
- complete certified five-slot fleet assignments;
- protected-observation execution;
- zero one-step fallback under active eligible macro;
- immutable source identity planner-to-executor;
- deadline/race/geometry/delay/duration gates green.

Runtime:
- seed, SA, join, selection, publication inside one second;
- measured parallel overlap when enabled;
- bounded small-map memory.

Effect:
- only `lorrh ab` declares WIN/NULL/HARM;
- maze closes before room;
- each refinement beats its surviving predecessor;
- no global adoption from small-map evidence.

## 20. Definition of done

This plan is not complete when the pool compiles, unit tests pass, or telemetry says five. Completion requires:

1. selected M5 nodes land in order with RED receipts;
2. four-point wiring is demonstrably live;
3. correctness, TSan, deadline, identity, and ledger gates close;
4. active maze runs prove five-slot generation and zero one-step fallback;
5. same-binary remote ABBA classifies the mechanism;
6. owner records ship/default-OFF/KILL per map;
7. room opens only by a separate decision after maze.

Until then report "implementation in progress" or "correctness complete, performance unproved", never "one-step planning removed repository-wide".
