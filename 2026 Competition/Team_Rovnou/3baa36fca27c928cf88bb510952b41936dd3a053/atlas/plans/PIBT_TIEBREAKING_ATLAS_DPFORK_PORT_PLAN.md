# PIBT tie-breaking port plan: reference -> Atlas and dp_fork

Date: 2026-07-15

Status: **analysis and implementation plan only**. No production implementation has started.

Scope: the `pibt-tiebreaking` hindrance and regret mechanisms, first on the registered
small-map profiles `maze-32-32-2` and `room-64-64-16`. `room` is 64x64, but both maps are
inside the initial 4096-cell capability ceiling. No global default is proposed.

## 0. Executive decision

The reference can be ported, but not as a source drop-in and not as one combined change.

| Mechanism | Atlas live causalPIBT | dp_fork live causalPIBT | Decision |
|---|---:|---:|---|
| Hindrance arithmetic | feasible | feasible | **GO to shadow-first design** |
| Literal next-step semantics | not yet proved | not yet proved | **STOP gate before behavior** |
| Regret propagation | feasible after solver isolation | feasible after solver isolation | **defer until hindrance verdict** |
| Full HR/RH bundle | technically feasible | technically feasible | **NO-GO as first node** |
| Runtime link to `pibt-tiebreaking` | unnecessary | unnecessary | **forbidden** |

The blocking semantic fact is that the reference candidate `u` is the vertex occupied at the
next discrete timestep. Atlas and production dp_fork rank a future **cell claim**. If the claim
is sideways, they publish `CR`/`CCR` first and do not occupy `u` at the next protected
observation. A direct `hindrance(claim_cell)` insertion is therefore an adaptation called
`claim_hindrance`, not the paper's literal `next_step_hindrance`.

The first implementation node must measure this distinction without changing actions. Only if
an executor-grounded projection has real ranking opportunities may the behavior node start.

The recommended order is:

1. a behavior-neutral preference extraction in Atlas;
2. a pure, immutable small-map distance snapshot shared by the mechanism semantics;
3. Atlas shadow attribution for claim-cell vs protected-next-cell hindrance;
4. Atlas hindrance behavior, if the shadow gate opens;
5. the same pure contract and shadow gate in production dp_fork;
6. regret only after hindrance has a positive or clearly informative verdict.

No phase may claim the paper's reported gain transfers to this repository. The paper evaluates
unit-duration location moves, random goal reassignment, and bare PIBT/vanilla LaCAM. LoRR has
orientation, multi-tick actions, delay, task scheduling, window publication, an executor, and an
exact swept-box certificate.

## 1. Governing constraints

The implementation worker must follow `AGENTS.md`, `atlas/RULES.md`, `atlas/README.md`,
`plans/active.md`, and `docs/knowledge/INDEX.md` at the implementation commit, not only the
versions read while this plan was written.

Hard constraints for every node:

- one task equals one mechanism and one default-OFF gate;
- RED test first, observed failing for the intended reason, then GREEN;
- no edits to protected framework/evaluation paths by a worker;
- all new behavior knobs receive the four-point registration in the same integration batch;
- effect claims use `lorrh ab` only: paired ABBA, same binary, both arms `--expect`;
- adoption is an exact map/profile pin, never a global default;
- safety remains owned by Atlas certificate / the existing protected validation path;
- new engagement counters name what reaches the executor interface, not horizon-wide intent;
- no mutable static cache, process-global regret table, `rand()`, or address-dependent order;
- an incomplete distance snapshot or regret round makes the mechanism inert for the whole step;
- OFF must preserve the incumbent action bytes and must not consume distance/deadline budget.

`plans/active.md` and older plans contain historical statements that have since been corrected.
Before implementation, reconcile their status against current code and the curated knowledge
index. Do not silently resurrect a KILL or call a previously shipped but different mechanism the
reference port.

## 2. Reference provenance and legal boundary

Authoritative materials frozen for this audit:

| Item | Frozen identity |
|---|---|
| Paper | Okumura and Nagai, SoCS 2025, DOI `10.1609/socs.v18i1.35982` |
| arXiv | `2505.12623` |
| Repository | `https://github.com/HirokiNagai-39/pibt-tiebreaking` |
| Repository commit | `36b2c28b3f0fcdcbb9824b6556207c7552a5e461` |
| License | MIT |
| `LICENCE.txt` SHA-256 | `9231cce56b8188bbd68dc70e5c70fc8b0aa0313e090378e071d1bf972dd12925` |
| lifelong `pibt.cpp` SHA-256 | `ab341931cfb42d5a9ad3b19b5eee900e9d6622c21c7766490a5a3d3201df2cee` |
| one-shot `pibt.cpp` SHA-256 | `b972c1971af373cc4e7e2a1467f1d376a06855bbc977c49f35169d243ec01db5` |

Provenance re-verified 2026-07-15: the repository was cloned at the frozen commit and all three
SHA-256 hashes matched; the SoCS 2025 PDF (pp. 110-117) was cross-checked against Algorithms
1-3, the variant definitions, and the lifelong/one-shot experiment descriptions. Two additional
source nuances found during that audit are recorded in sections 3.2 and 3.3 below.

Port policy:

- do not link, include, submodule, copy at build time, or read `./pibt-tiebreaking` at runtime;
- implement the small formula and data contracts locally in Atlas and dp_fork;
- preserve attribution and the frozen commit/hash in code comments and tests;
- if source text is copied rather than independently expressed, carry the MIT notice in the
  repository's third-party notice mechanism before that commit;
- the implementation must build when the external checkout is absent.

The reference repository is research code, single-threaded, and mutable. Its data layout and
control flow are evidence of semantics, not a production dependency or an ownership model to
copy.

## 3. What the reference actually does

### 3.1 Baseline preference

For agent `i`, candidate locations are the four graph neighbors plus wait. Vanilla preference is
lexicographic:

```
(distance(candidate, goal_i), random_tie)
```

The reference implementation holds current and next occupancy arrays, recursively asks the
occupant of a desired cell to vacate, and backtracks to the next candidate when that recursion
fails.

### 3.2 Hindrance

For candidate cell `u`, the reference code computes:

```
H(i, u) = sum over j currently adjacent to i:
          1[u != current_cell(j) and
            distance(u, goal_j) < distance(current_cell(j), goal_j)]
```

It then ranks either:

```
Hindrance: (distance_i, H, random)
HR:        (distance_i, H, R, random)
RH:        (distance_i, R, H, random)
```

Properties:

- `H` is an integer in `[0, degree(current_cell(i))]`;
- it looks only at agents in cells adjacent to `i`;
- it excludes `u == current_cell(j)`, so staying on the neighbor's occupied cell is not charged
  as a failed dodge;
- with an O(1) distance table it costs O(degree) per candidate and O(N * degree^2) per PIBT
  configuration generation;
- it changes only preferences; collision/backtracking remains unchanged.

There is a paper/source discrepancy that must remain explicit. Algorithm 2 as typeset compares
against `distance(current_cell(i), goal_j)`. The official code compares against
`distance(current_cell(j), goal_j)`, and the surrounding prose describes progress relative to
the neighboring agent. This plan uses the **official code expression** and pins it in a golden
test. The alternative paper expression may be reported in shadow diagnostics but may not be
silently substituted.

A second source nuance (verified 2026-07-15 against the frozen commit): the source has no
dedicated pure-Hindrance sort order. `SWITCH_ORDER=2` yields `(distance, H, R, random)`, the
regret-table reset in `set_new_config` is guarded by `NUM_REGRET_SAMPLING > 0`, and the EWMA
update inside priority inheritance is unconditional. A pure-Hindrance configuration
(`--sort 2 --num_regret_sampling 0`) therefore carries stale cross-tick `R` values in the third
key -- effectively `(distance, H, stale_R, random)`, not the paper's `(distance, H, random)`.
The port's hindrance mechanism is defined as `H` with no `R` term at all; golden tests pin the
`H` arithmetic but must not claim equivalence with the reference binary's Hindrance arm.

### 3.3 Regret learning

The official regret is **not persistent lifelong memory**. At every `set_new_config` call:

1. initialize `R[i, candidate] = 0` for every agent and neighbor-plus-wait candidate;
2. run complete PIBT configuration generation `m` learning times;
3. when `i` tries the cell occupied by `j`, receive `(valid, downstream_regret)` from `j`;
4. update `R[i, candidate] = (1-w) * old + w * downstream_regret`;
5. return the downstream regret plus `distance(chosen, goal_i) - best_candidate_distance_i`;
6. clear the tentative next configuration but keep `R` for the next learning round;
7. run once more and use that final configuration as output.

The source defaults are `m=3`, `w=0.9`. Thus a configured `m=3` performs three learning runs
plus one output run. This is itself a paper/source discrepancy that must remain explicit:
Algorithm 3 as typeset loops `m` times in total, while the source executes
`NUM_REGRET_SAMPLING + 1` runs (m learning plus one output). Like the hindrance formula, the
source behavior is the pinned contract. Learning is non-stationary and sequential: run `k+1`
consumes the table written by run `k`.

The lifelong executable's overall deadline defaults to 300 seconds for the 1000-step episode;
it does not enforce Atlas's per-window scheduler/planner/publication budget. Its `seed_i`
parameter is unused, while the object's `mt19937` stream advances across samples.

### 3.4 Evidence boundary

The paper reports that hindrance improves throughput on all tested lifelong maps and that the
combined variants exceed vanilla PIBT by at least 40% in one random-32x32-10, 400-agent case.
It also reports that regret is weaker in lifelong operation and costs multiple PIBT passes.
Those are priors, not acceptance evidence here.

The paper explicitly treats hindrance/regret as orthogonal to global guidance and swap. It also
states that short-sighted PIBT does not itself solve long-horizon narrow-corridor exchanges.
Therefore this port must not be sold as a replacement for Atlas lanes, LLLG, liveness repair, or
the safety certificate.

## 4. Current implementation comparison

### 4.1 Summary table

| Dimension | Reference | Atlas live path | dp_fork live path |
|---|---|---|---|
| Candidate meaning | next occupied vertex | future cell claim lowered to primitive action | future cell claim lowered to primitive action |
| Move duration | one timestep | multi-tick FW/CR/CCR | multi-tick FW/CR/CCR |
| Candidate count | neighbors + wait | max five cells | neighbors + wait |
| Primary distance | unweighted graph distance | route/goal field + turn/lane/price policy | guide/goal/ALT/Manhattan + optional costs |
| Tie source | mutable PRNG | deterministic `(robot, step, cell)` hash | rollout-local deterministic source |
| Collision authority | vertex/edge checks | causal claim + moveCheck + exact certificate | causal claim + moveCheck + framework validation |
| Committed action | absent | preclaimed and not re-decided | carried `decided.loc` across primitive turns |
| Planner cadence | one configuration per tick | multi-step rollout per planning window | multi-step rollout per planning window |
| Hindrance on live path | yes when selected | absent | absent |
| Paper-exact regret on live path | yes when selected | absent | absent |

### 4.2 Atlas

The live injection point is `atlas/joint/pibt.cpp` inside `StepSolver::solve`:

```
current order: (guide_miss, h, forward_bias, deterministic_tie)
```

`h` is already a coherent primary policy for that robot. It may come from `RouteGuide` or
`GoalDistance`, with turn/lane/price terms folded in. Both distance providers are lazy and
mutable: calling them for extra hindrance queries can consume expansion budget and change what
later incumbent rankings see. A shadow implementation must therefore not call either provider.

The ranking chooses a claimed cell. `action_for` later lowers that claim to `FW`, `CR`, `CCR`,
or `W`; `move_check` may demote an `FW`; the exact certificate may demote again. The following
three cells must not be conflated:

- `claim_cell`: the cell the causal recursion reserved;
- `protected_next_cell`: the cell occupied after the certified primitive action;
- `observed_next_cell`: the next protected simulator observation.

The paper's `u` corresponds to the latter two in its model, not automatically to `claim_cell`.

`atlas/joint/pibt.cpp` is already above the repository's 800-line ceiling (841 lines in the live
W0 worktree audited here). No behavior addition may land before a coordinated neutral extraction.

Atlas LLLG calls the same `pibt_step`, with a `guide_miss` prefix and forced-claim views. The
initial hindrance gate must target ordinary Atlas only. LLLG plus hindrance is a later factorial
experiment, not an implicit side effect of the first gate.

### 4.3 dp_fork

The production injection point is `src/dp_fork/pibt.cpp` in the normal causalPIBT comparator:

```
current order on equal primary heuristic:
forward, local_phi (when enabled), anti_osc (when enabled),
persistent PibtRegret (when enabled), rollout-local tie
```

`get_gp_h` may read guide-path distances, per-goal heuristic tables, ALT, or Manhattan. Some
paths are lazy or mutable, so hindrance must not call it for neighboring agents from inside the
sort comparator.

Two similarly named implementations already exist, but neither closes this request:

1. `src/dp_fork/pibt_regret.h` is a process-persistent agent-by-direction EWMA. It learns from
   placement success/failure across ticks, does not rerun PIBT, and does not propagate a child's
   distance regret to its parent. Its prior measured result is map-split: maze harm and a
   room-positive signal. It must retain its own gate and name; it is not the reference regret.
2. `src/dp_fork/lacam_pibt.h` contains a close HR/RH implementation, but it is used by LaCAM/LNS
   paths rather than the normal production causalPIBT. Its `(loc,ori)` successor model and
   additional swap/hint/deferred-vacate rules are not the incumbent path. Existing evidence also
   shows that this family can produce weak/identical parallel candidates and carries a rotation
   structural cost. It is an implementation oracle, not proof that production dp_fork has the
   mechanism.

Production dp_fork has the same claim-vs-execution mismatch: a sideways cell claim is lowered to
`CR`/`CCR`, and `decided.loc` is carried while the primitive action completes.

## 5. Feasibility verdict by mechanism

### 5.1 Hindrance: feasible with a semantic shadow gate

The arithmetic is small, bounded, deterministic, and independent of the safety resolver. It can
be implemented for both planners with an immutable unweighted distance snapshot.

However, two projections must first be measured:

```
claim_hindrance(i, candidate) = H(i, claim_cell(candidate))
exec_hindrance(i, candidate)  = H(i, protected_next_cell(candidate))
```

For `FW`, the projections normally agree. For `CR`, `CCR`, and `W`,
`protected_next_cell == current_cell`, so several candidate claims can collapse to one literal
next-step value. If `exec_hindrance` creates no meaningful order changes, the literal paper
mechanism cannot be ported to the live cell-claim generator without redesigning its action
space. That outcome is a valid STOP, not permission to rename `claim_hindrance` as the paper.

### 5.2 Regret: feasible but not a first node

A faithful implementation needs isolated speculative PIBT runs. The current production solvers
write telemetry, claim/witness data, persistent optional state, and mutable distance caches while
they solve. Repeating them naively would contaminate the final run and race in parallel modes.

Regret requires a pure boundary:

```
immutable StepInput
mutable per-run StepScratch
StepResult { claims/actions, propagated_regret, work, deadline status }
```

The `R` table is new per configuration generation and indexed by `(robot, candidate_cell)`, not
by an unstable array position. Learning rounds update only this local table. All other side
effects are emitted once from the final accepted run.

Because `R(k+1)` consumes `R(k)`, the reference learning rounds are sequential. Running them on
multiple CPU threads would implement a different algorithm. Parallelism is explicitly out of
scope for the first faithful regret port.

### 5.3 Combined HR/RH: defer

The paper finds map-dependent ordering and cases where immature regret harms extremely dense
instances. Existing LoRR evidence already shows a map split for the different persistent regret
mechanism and a selection ceiling for several local preference schemes. Hindrance and regret
must therefore receive independent causal verdicts before a factorial composition.

## 6. Shared semantic component: immutable small-map distance snapshot

Both ports should implement equivalent local components, not share a binary/library dependency.
Each component receives the static grid plus the current one-goal-per-robot vector and returns a
new immutable snapshot.

Contract:

- exact eligibility: registered `maze-32-32-2` and `room-64-64-16` signatures only;
- capability ceiling: at most 4096 cells in the first implementation;
- unique goals are sorted by cell ID before construction;
- each goal receives a complete reverse BFS over the unweighted walkable grid;
- fixed E/S/W/N neighbor order; no unordered iteration determines bytes;
- lookup is O(1), read-only, and returns explicit `unreachable`/`no_goal` states;
- no call into live `GoalDistance`, `RouteGuide`, `get_gp_h`, or their mutable caches;
- snapshot construction has an injected work/deadline budget;
- if any required row is incomplete, return `Unavailable` and use incumbent ranking for the
  entire PIBT call; never mix complete and missing robot rows by priority order;
- the OFF arm does not construct the snapshot;
- the shadow arm uses a separate budget and proves published actions remain byte-identical;
- memory/work telemetry reports goals, cells, bytes, BFS expansions, and completion, but no
  score claim.

This unweighted snapshot deliberately follows the reference `dist` semantics. Atlas/dp primary
ranking may still use route, lane, price, or oriented costs. Hindrance remains an orthogonal
secondary term as the paper defines it, rather than mutating those primary policies.

## 7. Atlas implementation nodes

Each row is a separate approval/commit. Do not batch rows.

### A0: behavior-neutral preference extraction

Purpose: make room below the 800-line ceiling and expose a pure ranking contract.

Candidate files:

- new `atlas/joint/pibt_preference.h`
- new `atlas/joint/pibt_preference.cpp`
- modify `atlas/joint/pibt.cpp` only to call the extracted function
- new `atlas/tests/unit/pibt_preference_test.cpp`

RED tests first:

- golden current order `(guide_miss, h, forward, tie)`;
- wait included and idle hold semantics unchanged;
- exact equality cases and deterministic final order;
- existing guided view remains a prefix;
- same reduced fleets produce byte-identical certified actions before/after extraction.

GREEN requirement: behavior-neutral extraction only. No gate, hindrance field, or telemetry in
this node. Run `make -C atlas test` and a 3/3 local A/A byte comparison.

### A1: pure reference arithmetic and distance snapshot

Candidate files:

- new `atlas/joint/pibt_hindrance.h/.cpp`
- new `atlas/joint/small_goal_distance_snapshot.h/.cpp`
- new `atlas/tests/unit/pibt_hindrance_test.cpp`
- new `atlas/tests/unit/small_goal_distance_snapshot_test.cpp`

RED cases:

1. the reference dodge fixture distinguishes the two equal-distance cells;
2. `u == current_cell(j)` is not charged;
3. strict improvement is charged, equality is not;
4. wait is a candidate;
5. no-goal and unreachable neighbor rows are explicit and not charged;
6. official-source formula and typeset-paper formula differ on a constructed fixture;
7. source formula is the pinned production contract;
8. snapshot input remains unchanged and lookup performs no allocation/mutation;
9. a cut snapshot refuses atomically rather than returning partial rows;
10. same grid/goals yield identical bytes and counts across construction orders;
11. the hindrance golden fixture defines the ported order as `(primary, H, tie)` with no regret
    term, and its comment records why byte-equivalence with the reference binary's Hindrance
    arm is not claimed (stale cross-tick `R` in that arm, section 3.2).

This node is framework-free and changes no ranking.

### A2: shadow projection and executor-grounded receipt

New gate: `LORR_ATLAS_PIBT_HINDRANCE_SHADOW`, default OFF, eligible only on exact small-map
profiles. It computes both projections but publishes the incumbent actions.

Candidate files:

- extend `atlas/joint/pibt_preference.*` with a read-only shadow comparison;
- extend `atlas/joint/pibt_views.h` or add `atlas/joint/pibt_hindrance_view.h`;
- add a small immutable receipt to the existing accepted plan/command snapshot boundary;
- add counters to the owner-thread telemetry path, not a shared mutable singleton;
- new Atlas unit and integration tests under auto-discovered test directories.

Required counters:

```
eligible_rankings
equal_primary_pairs
claim_h_nonzero / exec_h_nonzero
claim_order_flips / exec_order_flips
claim_vs_exec_disagree
shadow_certified_head_flips
accepted_head_flips
executor_reached_flips
snapshot_complete / snapshot_refused
shadow_work / shadow_deadline_refused
```

`executor_reached_flips` means the immutable command generation actually acquired by the
executor had a certified head action that differs from the incumbent shadow. Candidate or
horizon-only differences do not increment it.

RED tests:

- side claim: claim projection differs, protected-next projection stays on own cell;
- forward claim: projections agree;
- moveCheck/certificate demotion does not count as executor-reached motion;
- committed robots are not treated as re-decidable next-step neighbors;
- shadow ON/OFF produces the same published actions;
- requested/on but unsupported signature reports inactive with a reason;
- incomplete snapshot reports refused and leaves all actions incumbent;
- the receipt crosses the immutable command generation without a mutable side channel.

Shadow exit gate on full 3000-tick `maze` then `room` runs:

- snapshot coverage is 100%, residue zero;
- OFF/SHADOW published paths are byte-identical 3/3;
- no deadline or liveness gate regresses;
- `exec_order_flips > 0` and `executor_reached_flips > 0` in aggregate;
- the ratio `exec_order_flips / equal_primary_pairs` is reported, not hidden;
- claim-only flips are not accepted as evidence for literal next-step hindrance.

If literal projection is inert, stop A3. A separately named `claim_hindrance` proposal requires
new owner approval and cannot inherit the paper claim.

### A3: Atlas hindrance behavior

New gate: `LORR_ATLAS_PIBT_HINDRANCE`, default OFF, exact small-map eligibility. The first key is:

```
(guide_miss, primary_h, exec_hindrance, forward_bias, deterministic_tie)
```

Rationale: the paper puts hindrance immediately after distance. Putting it after Atlas's forward
bias would recreate the known exact-tie selectivity ceiling. Guidance stays a higher-level
explicit preference and safety checks remain below the ranking.

RED tests:

- reference dodge fixture changes the winning action;
- unequal primary `h` can never be overturned by hindrance;
- equal `h` may be reordered before forward bias;
- inherited blocker uses its own immutable neighbor/goal view;
- committed, delayed, forced, idle, and no-goal cases obey their explicit contracts;
- max depth/node/deadline fallback returns the same safe incumbent behavior;
- certificate remains the final authority;
- OFF remains byte-identical;
- Atlas and LLLG call sites compile, but the initial LLLG path does not activate the mechanism.

Local exit: all Atlas tests GREEN, dependency delta zero, TSan inventory unchanged, 3/3 OFF A/A
identical, and a short eligible run has nonzero executor-grounded engagement.

Effect gate, separately per map:

1. `maze`, 8 delay seeds, 3000 ticks, paired ABBA;
2. only if maze is not HARM, `room`, 8 delay seeds, 3000 ticks, paired ABBA;
3. same binary, both arms name gate state and active/reason profile;
4. report mean paired delta, 95% CI, wins, and sign p;
5. report deadline/gate receipts but do not treat gate improvement as throughput gain.

Adoption can pin maze, room, both, or neither. A loss on one map does not justify a global
compromise default.

### A4: Atlas LLLG factorial, only after A3

This is not implementation of a new mechanism. It is a four-arm evaluation on an already
accepted hindrance gate:

```
Atlas
Atlas + hindrance
Atlas + LLLG
Atlas + LLLG + hindrance
```

The purpose is to test the paper's orthogonality claim against Atlas's actual guidance prefix.
Do not infer the interaction from either main effect. If LLLG is not eligible/shipped on a map,
omit that map rather than forcing the arm.

## 8. dp_fork implementation nodes

These nodes start only after the Atlas semantic shadow has identified the valid projection. They
must not modify `default_planner/**`.

### D0: pure distance/read boundary

Candidate files:

- new `src/dp_fork/pibt_hindrance.h` (small pure value types/functions);
- new `src/dp_fork/pibt_hindrance.cpp` if the root build accepts a TU cleanly;
- new `tests/pibt_hindrance_test.cpp`;
- optional neutral extraction from `src/dp_fork/pibt.cpp` only if needed to keep functions small.

Use an immutable unweighted goal snapshot equivalent to A1. Do not query `get_gp_h` from a
neighbor loop and do not insert into `trajLNS.heuristics` from a comparator.

RED/GREEN contract matches A1, plus:

- existing `LORR_PIBT_REGRET` state is untouched;
- local_phi, anti_osc, guide, lane, and primary heuristic inputs are unchanged when OFF;
- rollout-local tie stream advances exactly as before when OFF;
- speculative/racing rollouts receive private read-only snapshots.

### D1: dp_fork shadow

New gate: `LORR_PIBT_HINDRANCE_SHADOW`, default OFF, exact small-map eligibility.

The shadow comparator evaluates the incumbent and hindrance orders from the same candidate
array but sorts/publishes only the incumbent order. Counters are rollout-local and merge only for
the committed rollout. Speculative PRACE/restart/LNS candidates may not inflate engagement.

The executor-grounded receipt is attached after `moveCheck` to the action block returned through
the planner interface. A candidate flip that becomes the same `CR`, `CCR`, `FW`, or `W` is not an
executor-reached flip.

Exit conditions mirror A2. If the dp_fork action model produces a different literal projection
from Atlas, stop and document it; do not force a shared formula after the action lowering.

### D2: dp_fork hindrance behavior

New gate: `LORR_PIBT_HINDRANCE`, default OFF. On equal primary heuristic, order by:

```
exec_hindrance, incumbent forward bias, existing opt-in tie layers, rollout-local tie
```

For the first effect gate:

- existing experimental `LORR_PIBT_REGRET`, local_phi, and anti_osc are explicitly OFF unless a
  map's shipped baseline contract requires otherwise;
- map-default primary route/lane behavior remains identical in both arms;
- no compatibility result is inferred from a stacked-knob run;
- evaluate maze and room independently with `lorrh ab`.

After internal A/B verdicts, Atlas and dp_fork may be compared on the same instance/binary
provenance protocol. Raw cross-controller score differences do not estimate the hindrance
effect; compare each controller's paired internal delta first.

## 9. Regret nodes, conditional on hindrance results

Do not start this section merely because H is easy to compile. Start only when:

- A2/D1 semantic shadows close;
- at least one hindrance behavior arm has nonzero executor-grounded engagement;
- the remaining planner budget can pay multiple complete PIBT passes;
- the owner explicitly approves a second mechanism.

### R0: behavior-neutral solver isolation

Refactor each live causalPIBT separately into immutable input, per-run scratch, and a returned
result. No regret table or extra run yet.

RED tests:

- old/new final actions and claims byte-identical;
- no global/static write during solve;
- all optional telemetry is returned, not emitted mid-speculation;
- deadline/node work is explicit;
- a discarded run leaves no anti-osc, local_phi, persistent-regret, witness, or stats mutation;
- ThreadSanitizer reports no new race in actual enabled paths.

### R1: exact local regret learner, shadow only

New names must distinguish it from dp_fork's existing persistent EWMA:

- Atlas: `LORR_ATLAS_PIBT_REGRET_EXACT_SHADOW`
- dp_fork: `LORR_PIBT_REGRET_EXACT_SHADOW`

Fixed initial profile: `m3_w09`; do not expose a tuning sweep before a mechanism verdict.

Contract:

- new `R` for every configuration generation;
- key by `(robot, candidate_cell)`;
- three sequential learning passes plus one output pass;
- deterministic sample-specific final tie derived from generation, step, sample, robot, cell;
- reference unweighted distance gap, saturated to a named finite bound;
- incomplete learning discards the table and returns the incumbent one-pass result;
- learning passes never publish, certify as final, or increment executor engagement;
- only the final complete run may cross the normal certificate/publication boundary.

Shadow telemetry reports learned nonzero entries, candidate reorder opportunities, complete
rounds, work multiplier, deadline fallback, final certified action flips, and executor-reached
flips. It must also report certificate demotions of the would-be output, because the reference
does not model Atlas swept-box physics.

### R2: exact regret behavior

Only if R1 completes within the 1-second planning contract with adequate publication margin.
Separate gates:

- `LORR_ATLAS_PIBT_REGRET_EXACT`
- `LORR_PIBT_REGRET_EXACT`

Evaluate Regret alone first. HR and RH are later factorial arms; they are not selectable tuning
values in this node.

Immediate KILL conditions:

- any partial table affects output;
- planner/publication deadline regression;
- output depends on worker count or scheduling;
- certificate/safety regression;
- action engagement occurs only in speculative/horizon rows;
- mean effect is harmful on the map's paired gate;
- the mechanism merely reproduces the existing persistent EWMA order.

### R3: HR/RH factorial

Allowed only if both H and exact R independently survive on the same map. Compare fixed
pre-registered `H`, `R`, `HR`, and `RH` arms. Do not choose the best of four on the same seeds and
report it as confirmatory evidence; use screening seeds followed by held-out confirmation.

## 10. Four-point and protected-path owner actions

A worker may implement Atlas/dp source and auto-discovered unit tests, but may not edit the
protected evaluation files. Every behavior or shadow gate therefore has an OWNER ACTION batch
before any remote measurement:

1. add the exact on/off banner token;
2. add an on/off `KNOB_MAP` entry in `scripts/verify_knobs.py`;
3. add `scripts/bench.sh` Docker `-e` passthrough;
4. add unset/on/off/garbage two-arm tests and the protected guard registration;
5. run `verify_knobs.py --self-test`, knob lint, benchmark tooling guard, and measurement guard;
6. prove a requested but unsupported map says inactive/refused, not silently ON;
7. prove dp_fork logs without the Atlas banner are handled according to the existing verifier
   contract rather than falsely accepted.

Candidate tokens:

```
atlas_pibt_h_shadow=on|off
atlas_pibt_h=on|off
pibt_h_shadow=on|off
pibt_h=on|off
atlas_pibt_r_exact_shadow=on|off
atlas_pibt_r_exact=on|off
pibt_r_exact_shadow=on|off
pibt_r_exact=on|off
```

Do not add all tokens upfront. Register only the gate belonging to the approved node.

## 11. Testing ladder

Every behavior node follows this order:

1. pure formula unit tests;
2. deterministic priority-inheritance microfixtures;
3. primitive action-lowering fixtures (`FW/CR/CCR/W`);
4. moveCheck and Atlas certificate fixtures;
5. immutable command/receipt integration test;
6. deadline, node-budget, incomplete-snapshot, and refusal tests;
7. OFF byte-identity and shadow observer-effect tests;
8. full repository-native local tests;
9. short eligible-map smoke with engagement receipt;
10. 3000-tick paired ABBA through `lorrh ab`;
11. held-out confirmation only after a pre-registered screen survives.

Coverage target is at least 80% for each new pure module, plus branch cases for every refusal.
Unit/integration/E2E obligations are all required; a GREEN unit suite is not an effect verdict.

## 12. Runtime and CPU policy

Hindrance v1 is serial. Its bounded local arithmetic does not justify threading, and a thread pool
would add deadline and determinism risk larger than the work on maze/room.

Regret v1 is also serial because its learning rounds are causally ordered. Parallel independent
PIBT samples would be Monte Carlo/PRACE, not reference regret. The existing parallel race may be
studied separately but cannot be called an optimization of R1/R2.

The existing runtime reporter must show, for each accepted run:

- scheduler/planner allocation inside the 1-second planning period;
- complete vs partial planner windows;
- executor time identified as outside the planning budget where applicable;
- CPU parallel verdict based on observed concurrency, not CPU count;
- snapshot and regret work included in planner time;
- publication margin and deadline refusal counts.

No claim of “fits in 1 second” is accepted from asymptotic complexity or the reference paper's
machine alone.

## 13. Effect protocol and decision table

Primary metric: paired `numTaskFinished`. Mechanism counters are attribution, not the score.

Initial map ladder:

| Stage | Map | Purpose |
|---|---|---|
| semantic | reduced fixtures | source/formula/action meaning |
| shadow 1 | registered maze, 40 robots | 32x32 corridor stress |
| shadow 2 | registered room, 150 robots | 4096-cell door/congestion stress |
| effect 1 | maze, 8 seeds x ABBA | map-local causal verdict |
| effect 2 | room, 8 seeds x ABBA | map-local causal verdict |
| held-out | registered random only after approval | paper-adjacent diversity check, not initial support |

Verdicts:

- **SHIP PIN**: paired CI excludes zero in the beneficial direction, gates GREEN, no safety or
  heavy-tail collapse, and executor engagement is nonzero;
- **NULL**: CI includes zero and no severe seed failure; remain default OFF;
- **HARM**: CI excludes zero negatively, sign direction is consistently negative, or a severe
  fleet-collapse tail appears; KILL for that map;
- **REFUSE**: provenance, identity, deadline, snapshot, receipt, or safety gate fails; report no
  effect number;
- **SEMANTIC STOP**: claim projection engages but literal protected-next projection does not;
  do not proceed under the paper name.

Cross-controller comparison occurs only after both internal verdicts. It reports:

- Atlas H delta vs Atlas control;
- dp_fork H delta vs dp_fork control;
- Atlas-vs-dp raw score as separate context;
- identical map/seed/horizon/delay profile and frozen source/binary identities.

## 14. Risks and explicit non-goals

### Known risks

1. **Selection ceiling**: hindrance can speak only inside primary-distance ties. It is inserted
   before forward bias to match the paper, but shadow opportunity counts may still be too small.
2. **Claim/execution mismatch**: literal next-step information may collapse for rotations.
3. **Observer effect**: extra live distance queries would spend the incumbent's budget; the
   isolated snapshot is mandatory.
4. **Deadline cliff**: exact regret multiplies PIBT work and may consume publication margin.
5. **Map split**: existing persistent regret helps room and harms maze; no global prior is safe.
6. **Guidance interaction**: Atlas/dp primary fields already encode route/lane/price policies.
7. **Committed/delayed agents**: the reference has no equivalent; eligibility must be explicit.
8. **Speculative contamination**: regret samples must not update global stats or persistent knobs.
9. **False equivalence**: dp_fork `lacam_pibt.h` and `pibt_regret.h` are not live paper ports.
10. **Evidence reuse**: old scores cannot validate new action semantics or a new binary.

### Non-goals

- no change to scheduler/task assignment;
- no executor rerouting or safety-policy change;
- no new global guidance, lanes, swap, LLLG, LNS, or LaCAM implementation;
- no runtime dependency on the reference repository;
- no large-map support in v1;
- no global default;
- no simultaneous H+R implementation;
- no parallel regret learner;
- no claim of the paper's 40% result before LoRR ABBA evidence.

## 15. Commit sequence

Suggested focused commit sequence, each after `git diff` review:

1. `refactor: extract atlas pibt preference ordering`
2. `test: pin reference pibt hindrance semantics`
3. `feat: add atlas pibt hindrance shadow`
4. OWNER ACTION four-point commit for the shadow gate
5. `feat: add atlas small-map pibt hindrance gate`
6. OWNER ACTION four-point commit for the behavior gate
7. `test: pin dp fork hindrance semantics`
8. `feat: add dp fork pibt hindrance shadow`
9. OWNER ACTION four-point commit for the shadow gate
10. `feat: add dp fork small-map pibt hindrance gate`
11. OWNER ACTION four-point commit for the behavior gate

Regret commits are not listed as approved work. They require a new approval after H verdicts.

## 16. Acceptance checklist

Analysis/plan acceptance:

- [x] official paper, repository, commit, license, and source hashes recorded;
- [x] hindrance and exact regret semantics reconstructed from source;
- [x] paper/source hindrance discrepancy recorded;
- [x] regret loop-count discrepancy (paper `m` vs source `m+1`) and stale-R contamination of
      the reference binary's Hindrance arm recorded (2026-07-15 audit);
- [x] Atlas live injection point and action lowering identified;
- [x] dp_fork live injection point and action lowering identified;
- [x] existing dp regret and LaCAM PIBT distinguished from the requested port;
- [x] claim vs protected-next semantics made a blocking shadow gate;
- [x] immutable distance/read boundary specified;
- [x] hindrance and regret split into separate mechanisms;
- [x] small-map eligibility and per-map adoption specified;
- [x] TDD, four-point, executor receipt, deadline, safety, and ABBA gates specified;
- [x] protected-path OWNER ACTION separated;
- [x] no implementation or performance claim made.

Implementation may begin only after a new explicit `y` naming the first node (`A0`).
