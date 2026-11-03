# Atlas Small-Map Windowed LaCAM + Local Guidance Port Plan
## 0. Document contract
This document is an implementation plan only. It does not authorize implementation,
does not change a production default, and does not supersede `plans/active.md`,
`atlas/RULES.md`, the measurement registry, or an owner stop decision.

The requested mechanism is the full **windowed LaCAM + Local Guidance** path described
by the LLLG reference implementation. It is not merely a PIBT tie-break. The initial
production scope is deliberately narrow:

- registered `maze`: `maze-32-32-2`, 32x32, 40 robots;
- registered `room`: `room-64-64-16`, 64x64, 150 robots;
- an internal capability ceiling of at most 4096 map cells;
- an explicit instance/map pin in addition to the capability ceiling;
- default-OFF everywhere, including `maze` and `room` until their own ABBA gates pass.

`room` is 64x64, not 32x32. The 4096-cell capability ceiling is therefore the smallest
honest boundary that covers both requested instances. Dimension alone must never activate
the mechanism: an unknown 64x64 map remains unsupported until separately registered.

The implementation must live entirely under `atlas/**`. The repository `./lllg` is a
read-only design and provenance reference. The Atlas binary must not:

- link `lllg/build/lacam/liblacam.a` or any other `lllg` target;
- include a header from `lllg/**`;
- add `lllg` as a submodule, CMake subdirectory, runtime asset, or search path;
- load a model, table, configuration, or generated artifact from `lllg/**`;
- require `./lllg` to exist at build, test, benchmark, or runtime.
## 1. Decision summary
### 1.1 Mechanism being planned
The Atlas port has four layers:

1. **Local Guidance construction**: build short, per-robot, action-slot-indexed guidance
   paths with soft vertex/edge conflict prices.
2. **Guided Atlas successor generation**: use the guidance as the first candidate key in
   Atlas causalPIBT, while retaining Atlas priority inheritance and deterministic ordering.
3. **Windowed LaCAM outer search**: lazily enumerate alternative joint successor
   configurations using high-level configuration nodes and low-level forced-claim nodes.
4. **Lifelong warm start**: seed the next planning window from the unconsumed suffix of the
   previously accepted, certified Atlas plan, reconciled against actual executor progress.

The outer LaCAM layer is essential. A change that only adds a local-guidance term to the
existing `pibt_rollout` is the previously measured `local_phi` shape, not this plan.
### 1.2 Atlas-specific adaptation
The paper replans each discrete MAPF timestep and executes one joint move. Atlas instead
plans on a slower window while the executor advances multi-tick oriented actions. Therefore:

- LaCAM depth is counted in **complete Atlas action slots**, not simulator ticks;
- a high-level configuration contains `(cell, orientation)` for every robot;
- `FW`, `CR`, and `CCR` are advanced to their complete nominal action boundary when a
  search edge is evaluated;
- `W` remains an explicit temporal slot in the schedule;
- already committed actions are frozen and cannot be reconsidered;
- warm-start consumption is per robot and uses executor receipts/residual identity rather
  than blindly dropping one joint row;
- every candidate joint action is re-certified by Atlas swept-box geometry before it can
  become a LaCAM node.

One consequence is pre-registered as a transfer risk rather than discovered post hoc. The
paper replans and refines guidance every executed timestep (h = 1), and its ablation
(paper Figure 8) shows that refreshing inherited guidance only when the window runs out
substantially degrades throughput. Atlas structurally replans once per planning window
while the executor consumes multiple action slots, so the per-executed-slot guidance
refresh rate sits between the paper's `m=1` and its degraded `m=0` regime. This is an
unavoidable consequence of the Atlas cadence, not a tunable defect. If the effect gate
returns NULL or HARM, this registered gap is the first candidate explanation, and it does
not by itself justify re-opening a per-tick replanning architecture.

Local Guidance and LaCAM choose candidates; they are never safety authorities.
### 1.3 Initial fixed profile
The first end-to-end profile is intentionally fixed before any score is observed:

| Parameter | Initial value | Reason |
|---|---:|---|
| high-level search horizon | 5 action slots | reference lightweight LLLG profile; bounded for a 1 s Atlas window |
| Local Guidance horizon | 8 action slots | reference lightweight profile; longer than the publish prefix |
| guidance refinement rounds | 1 | reference CLI default (`--lg_num_refine=1`); the paper's evaluated setting is `m=2`, registered as held-out expansion |
| collision-entry penalty | 2 | reference command-line default, represented as integer cost |
| collision multiplicity | lexicographic secondary count | replaces the reference floating epsilon deterministically |
| PIBT trials per low-level node | 1 | isolates LaCAM branching from Monte Carlo variation |
| LaCAM* rewrite / anytime | OFF | not part of the initial mechanism and can harm lifelong throughput |
| LNS / PLNS | OFF | separate mechanism, separate evidence |
| hindrance tie-break | OFF (explicit exclusion) | default-ON in the reference CLI (`--no_hindrance` is the opt-out) and enabled in every paper result; Atlas has no one-step hindrance estimate, so porting it is a separate held-out mechanism, never a silent part of this one |
| planner worker threads | 1 | avoids adding a new race surface before serial correctness closes |
| existing Atlas publish cap | unchanged | search depth and executor supply are different quantities |

No one may tune these values after looking at the eight registered evaluation seeds. A
different horizon, refinement count, collision weight, objective, or parallel mode is a new
registered node with a new same-binary comparison.
### 1.4 Map identity and eligibility mechanism
Atlas currently has no map-name, instance-name, or map-identity primitive. The existing pins
are structural predicates -- `lane_pinned_` derived from lane structure and `big_map` derived
from exact-field availability (`controller_runtime.cpp`) -- and neither can distinguish the
registered `maze-32-32-2` from an unknown 32x32 map. The pin required by section 0 therefore
needs a new, explicit identity mechanism, fixed here before implementation:

- at initialization, compute `MapSignature { rows, cols, wall_hash }`, where `wall_hash` is
  FNV-1a 64-bit over the row-major wall bitmap (the same hashing discipline as
  `plan_digest` in `atlas/core/plan_generation.h`);
- the eligible set is a named constant table of exactly two registered signatures
  (`maze-32-32-2`, `room-64-64-16`) in `atlas/joint/lllg/types.h`;
- eligibility requires the computed signature to equal a registered entry AND
  `rows * cols <= 4096`; dimension, cell count, or robot count alone must never activate;
- the banner reason distinguishes `unsupported_map` (signature miss) from
  `unsupported_size` (capability-ceiling breach; defensive, since both registered
  signatures already satisfy the ceiling);
- a unit test proves the signature function is deterministic and insertion/allocation-order
  independent on synthetic grids; an integration test recomputes both official signatures
  from the tracked `example_problems/**` map files and must equal the pinned constants.
  `example_problems/**` is the only admissible source of the constants; `./lllg` assets
  are not;
- the two pinned signature constants are recorded in the measurement-registry row (P8
  owner action) so a signature change is a registered profile change, never a silent
  retune.
## 2. Why this is not the current Atlas planner
Current Atlas uses `atlas::pibt_rollout`:

- `atlas/integration/controller_runtime.cpp` selects the PIBT path;
- `atlas/joint/pibt.cpp` invokes `pibt_step` repeatedly;
- each step advances the certified oriented state and appends actions;
- there is no high-level `OPEN`, no configuration-level `EXPLORED`, and no lazy
  low-level constraint tree that can request a different joint successor.

Raising the existing horizon only asks the same greedy generator to produce more steps. It
does not create alternative configurations. The measured horizon experiment already showed
that this cap is not equivalent to deeper search.

The full port is considered engaged only when all of the following occur in one run:

1. at least one high-level node has more than one distinct certified successor;
2. a non-root low-level constraint is expanded;
3. Local Guidance changes at least one PIBT candidate order;
4. an action from the selected LaCAM path is published, accepted, and reaches the executor;
5. a later window successfully reuses at least one certified guidance suffix slot.

Building guidance or expanding a private search without executor writeback is not engagement.
## 3. Prior findings this plan must respect
### 3.1 `local_phi` is not to be re-proposed
The old small-map `local_phi` mechanism built time-indexed soft reservations and injected a
congestion term into incumbent PIBT. It did not include the outer LaCAM configuration search
or a fully wired previous-plan suffix warm start. Its registered maze gate was KILL. Therefore:

- no phase may call a guided PIBT ranking alone "LLLG";
- the factorial must separately expose guidance-only and full-LaCAM engagement;
- a result that reproduces the old guidance-only shape does not reopen that result;
- Local Guidance must be evaluated only as part of the full, registered search mechanism,
  except for unit/mechanism tests that make no effect claim.
### 3.2 The old `dp_fork/lacam_pibt` is not a reusable base
The prior maze LNS path used a different LaCAM/PIBT implementation whose multi-robot
one-cell-corridor behavior was broken. It waited on most ticks in a four-agent corridor probe.
That code must not be copied or linked. The new port must use Atlas causalPIBT as its
configuration generator so that priority inheritance, push chains, oriented actions, and the
Atlas certificate remain the live primitives.
### 3.3 Free wall time is not effect evidence
Small-map measurements show substantial unused wall budget and serial execution. That makes
a bounded search feasible to test, but does not prove throughput headroom. The implementation
may proceed through correctness and engagement gates only; adoption still requires paired
task-throughput evidence.
### 3.4 Current ledgers are the accounting baseline
The port must use the current race-free, end-of-run L0/M0 accounting contract. Historical
heartbeat-era M0 shares must not be used as the before arm. If the common ledger or M0 stops
closing after this mechanism, the effect campaign stops before any score interpretation.
## 4. Reference provenance and clean-room boundary
### 4.1 Pinned reference
The design reference is the tracked source at:

```text
repository: ./lllg
commit:     ae7d1bb6f79fd4dfae6a2b7c20e332c395fe8d26
license:    MIT, AIST copyright 2026
paper:      arXiv:2605.16855 -- "Lifelong LaCAM with Local Guidance for Lifelong MAPF"
```

Pinned source receipts:

| Reference file | SHA-256 | Atlas use |
|---|---|---|
| `lllg/LICENCE.txt` | `3d6037456e604866aa8e91d0672e68e40c536d307b9bbcec9902b35125dcf682` | attribution contract |
| `lllg/lacam/src/lacam.cpp` | `bd5ad8e14fdc81c70426d3ef0140e3e2a10cc50e45973dd7c32326a0cfaf09a0` | high/low-level search control flow |
| `lllg/lacam/src/local_guide.cpp` | `e9787d491c90a3af1c5702411daa77460e0a48e7fa8a2e52493fa379c4a86965` | guidance construction and refinement |
| `lllg/lacam/src/pibt.cpp` | `50841e68cb4e6e6117ac75ea2b2619497c34f3f507c6303f8844b7fc6ab0e777` | behavioral reference only; not ported |
| `lllg/lacam/src/lifelong_runner.cpp` | `61ec5fdb2bc1aaec3a02215b9315eb17ddfe9f96898981b1833b33b9e9726264` | previous-plan suffix seeding |

The reference working tree has untracked run logs. Only objects reachable from the pinned
commit are admissible reference material.
### 4.2 Source-to-Atlas mapping
| `./lllg` concept | Atlas destination | Treatment |
|---|---|---|
| `HNode`, `OPEN`, `EXPLORED` | `atlas/joint/lllg/lacam_search.*` | re-express with immutable value nodes and arena IDs |
| `LNode` lazy constraints | `atlas/joint/lllg/constraint_tree.*` | typed forced-claim values, no raw pointers |
| `LocalGuide` | `atlas/joint/lllg/local_guidance.*` | action-slot and orientation aware |
| `CollisionTable` | `atlas/joint/lllg/soft_reservations.*` | deterministic integer vertex/edge reservations |
| local-guide space-time A* | `atlas/joint/lllg/guidance_search.*` | Atlas grid, GoalDistance, shared Deadline |
| reference PIBT | no port | Atlas `pibt_step` remains the generator |
| `DistTable` | no port | Atlas `GoalDistance`; no per-agent all-map table |
| `lifelong_runner` seeding | `atlas/joint/lllg/warm_start.*` and controller adapter | use accepted Atlas generation identity |
| LaCAM*, LNS, PLNS | no initial destination | explicitly out of scope |
| argparse / third-party dependencies | no destination | prohibited |
### 4.3 Attribution and dependency proof
If implementation translates or substantially copies reference code, the implementation
node must add an Atlas-local third-party notice containing the AIST copyright and MIT terms.
The notice must name the pinned commit and translated files. It must not add an executable
dependency.

The release gate is run from a clean checkout in which `./lllg` is absent or temporarily
unavailable. It must prove:

```text
no include path escapes Atlas to <repo>/lllg         -> GREEN
no add_subdirectory(<repo>/lllg) or link to lacam    -> GREEN
link map / nm / otool or ldd inspection              -> no liblacam dependency
clean atlas-only build without <repo>/lllg            -> GREEN
all Atlas LLLG tests use Atlas-owned fixtures          -> GREEN
```

The dependency guard must distinguish the provenance notice and this plan from a production
include/link reference; documentation mentions are allowed, code/build references are not.
## 5. Semantic model
### 5.1 Search configuration
`LllgConfiguration` is an immutable value containing:

- one boundary state `{ cell, orientation }` per robot, reusing the existing
  `atlas::BoundaryState` (`atlas/core/robot_state.h`) rather than defining a duplicate type;
- one `arrived_current_errand` bit per robot;
- the task/errand generation vector used to form the goals;
- a stable configuration digest independent of pointer addresses and allocation order.

Two configurations with equal cells but different orientations are not equal. Two otherwise
equal configurations built from different task generations are not equal. This prevents a
search node or warm-start suffix from crossing a goal-identity change.

The configuration does not own or mutate live executor state. The root is produced from the
controller's immutable planning snapshot after the existing residual/committed-action
reconciliation.
### 5.2 Search transition
One high-level edge contains:

- a complete, certified joint Atlas action vector;
- the resulting immutable oriented configuration after one nominal action slot;
- a `ClaimWitness` describing PIBT's selected cell/action per robot;
- the step's guidance snapshot ID;
- certificate and deadline receipts.

Rules:

1. A committed robot carries its current action; no low-level constraint may alter it.
2. `FW`, `CR`, and `CCR` advance through the existing Atlas action/tube model to an action
   boundary.
3. `W` keeps cell/orientation but remains an explicit schedule slot.
4. A certificate-demoted vector is re-simulated from the certified actions. The requested
   configuration may not enter `EXPLORED`.
5. A partially produced fleet vector is invalid. Deadline cut returns the most recent complete
   certified path.
### 5.3 Goal semantics
The search may reason only about goals present in the immutable planning snapshot.

- Reaching the current errand marks that robot arrived for the remainder of this search.
- The initial port must not invent a future task assignment.
- If a later errand in the already assigned task is available through an existing immutable
  Atlas task-chain interface, enabling it is a separate node; v1 stops at the current errand.
- Goal arrival is relaxed in the LLLG sense: robots need not all occupy goals simultaneously.
- An arrived robot may be pushed or guided away when necessary, but its current errand is not
  counted twice.
### 5.4 Local Guidance representation
A cell-only path cannot distinguish a wait from a rotation. Atlas guidance therefore stores:

```text
GuidanceStep {
  action_slot;
  requested_action;
  claimed_cell;
  resulting_cell;
  resulting_orientation;
}
```

`GuidancePath` is an immutable vector of these steps plus robot ID, task generation, root
state, and source plan-generation identity.

Guidance cost is soft. The initial deterministic cost key is:

1. `elapsed + GoalDistance + 2 * colliding_action_slots`;
2. total vertex/edge collision multiplicity;
3. rotations, then waits;
4. stable action/cell key.

All arithmetic is integral. No floating epsilon, random shuffle, allocation address, or
wall-clock value may break a tie.
### 5.5 Soft reservation table
`SoftReservationTable` is rebuilt as a value from the current guidance bank for each
refinement pass. It records, by action slot:

- resulting-cell occupancy;
- opposite directed edge use for forwards;
- a conservative claimed-cell occupancy during rotations;
- terminal occupancy after the path ends.

Before replanning robot `i`, its old path is removed by constructing a table view that excludes
`i`; after search, a new table value is returned with the replacement path. The shared bank is
never mutated in place.

The table estimates congestion only. Atlas `certify` remains responsible for swept boxes,
action counters, and exact simultaneous execution.
### 5.6 Warm-start contract
Warm start uses only a plan generation that passed Atlas ingress and was actually adopted.
For each robot, reconcile the old schedule with:

- completed action receipts;
- current committed action and counter;
- residual queue digest;
- current cell and orientation;
- task/errand generation;
- policy/profile version.

Reuse the longest suffix whose boundary state and identity both match. Invalidate only the
affected robot when possible. Invalidate the full joint seed when the source generation,
profile, or root snapshot is ambiguous. Pad a short valid suffix with terminal holds to the
guidance horizon.

Warm-start invalidation causes are a closed enum: `new_task`, `state_deviation`,
`residual_mismatch`, `generation_mismatch`, `profile_change`, `no_accepted_source`, and
`unsupported`. An unrecognized cause is a REFUSE, not an `other` bucket.
## 6. Search architecture
### 6.1 Immutable node storage
Published search-domain objects are immutable. Use append-only arenas and numeric IDs instead
of raw owning pointers:

```text
ConfigurationArena  -> ConfigurationId
GuidanceArena       -> GuidanceId
TransitionArena     -> TransitionId
HighLevelArena      -> HighLevelNodeId
ConstraintArena     -> ConstraintNodeId
```

A `HighLevelNode` contains configuration ID, parent ID, incoming transition ID, depth,
arrived bits/count, deterministic priority state, guidance ID, and the IDs of pending
low-level roots. A node is constructed once and never modified. Ephemeral `OPEN`/queue/index
containers may change locally, but they never expose mutable node state.
### 6.2 High-level LaCAM loop
The initial search follows the reference's lazy shape:

1. Append the root configuration and root guidance snapshot.
2. Put the root high-level node in `OPEN` and `EXPLORED`.
3. Pop a high-level node deterministically.
4. Pop one pending low-level forced-claim constraint.
5. Construct/refine Local Guidance for that high-level configuration, warm-started from
   the parent node's guidance snapshot (the reference initializes successor-node guidance
   from the parent's; only the root seeds from the previous accepted plan suffix).
6. Ask the guided Atlas successor generator for one complete certified successor plus its
   claim witness.
7. From the witness and candidate lists, append lazy child constraints that can request the
   next alternative without enumerating the joint Cartesian product.
8. If the successor key is new, append a high-level node and add it to `OPEN`/`EXPLORED`.
9. If it reaches depth 5, save it as the first horizon solution and stop initial search.
10. If cut before depth 5, return the best deepest complete node already present.

Initial partial-node ordering is fixed before score evaluation:

1. greater depth;
2. more robots that visited their current errand;
3. smaller sum of exact `GoalDistance` values;
4. fewer certified waits;
5. fewer rotations;
6. stable configuration digest.

This is a fallback selection among already certified complete prefixes, not an anytime
optimizer. Changing it later is a separate objective experiment.
### 6.3 Low-level constraint tree
A `ForcedClaim` fixes one robot's next requested claim/action for one successor generation.
A `ConstraintNode` is an immutable ordered vector of forced claims plus a parent ID. The
generator must validate:

- robot and cell indices;
- adjacency/action consistency;
- no attempt to override a committed action;
- no duplicate forced claim to the same cell;
- compatibility with current orientation and map walls.

Invalid constraints are rejected and counted. They are never silently converted to `W`.
Unforced robots are completed by Atlas causalPIBT with priority inheritance. The returned
`ClaimWitness` is the only source used to construct sibling/child constraints.
### 6.4 Guided Atlas successor generator
The existing `pibt_step` needs a narrow, test-first extension, not a second PIBT:

- optional immutable `GuidedPreferenceView` per robot/action slot;
- optional immutable `ForcedClaimView` for the active low-level node;
- a claim witness returned alongside requested/certified actions;
- no behavior or extra allocation when both views are absent.

Candidate ordering when the LLLG view is active is:

1. satisfies the forced claim, if one exists;
2. matches the Local Guidance first action/claimed cell;
3. existing Atlas goal-distance cost, lane price, forward preference, and deterministic tie;
4. existing causalPIBT feasibility and priority inheritance.

The existing `pibt_step` already accepts a preferred-route input (`RouteGuide`) and lane
prices, so the composition rule is fixed here rather than left to the implementer: for a
robot with an active LLLG guided view, the LLLG guidance preference ranks strictly above the
`RouteGuide` preferred action; everything below it (route preference, lane price, cost,
deterministic tie) keeps its existing relative order untouched. For a robot without an
active view -- and for every robot when LLLG is OFF or unsupported -- the `RouteGuide` path
must remain byte-identical. P3 therefore adds two RED tests: guidance and route preference
disagreeing (guidance wins), and a robot with no guidance entry (old bytes).

The extension must not replace push chains, `move_check`, committed claims, or certification.
The OFF-path action vector must remain byte-identical on deterministic fixtures.
### 6.5 Deadline and work bounds
All work uses the one Atlas `Deadline`. LLLG receives only `Tier::Improve`; it cannot consume
publication margin or delay the mandatory preserve/refresh/extend/repair tiers.

`Tier::Improve` already has a resident consumer: the goal-distance prewarm
(`controller_runtime.cpp`, `begin_prewarm_window`). Sharing a budget between two entries is a
measured historical failure mode, so the arbitration is fixed up front:

- the existing prewarm keeps its current budget and runs first, unchanged;
- LLLG may start only while `may_start(Tier::Improve)` still holds after the prewarm loop
  returns, and its consumption is counted separately from `prewarm_expansions_`;
- when LLLG is OFF, prewarm behavior and counters are byte-identical to today;
- an LLLG change that displaces or resizes the prewarm is a defect in this node; moving
  budget between the two consumers is a separate registered experiment.

Poll before:

- every high-level or low-level node pop;
- every robot guidance refinement;
- every guided PIBT call;
- every certificate call;
- every arena growth beyond a pre-reserved block;
- result reconstruction and publication.

Poll inside guidance A* and PIBT at fixed work intervals using the injected clock. Node,
expansion, and memory caps are named members of `SmallLllgProfile`, not anonymous literals.
The first cap values are derived by deterministic unit/load probes before the effect gate and
then frozen in the registry.

On any cut:

- keep the previous accepted PlanGeneration valid;
- publish only the deepest complete certified LLLG prefix if it passes normal ingress;
- never publish an incomplete robot set or a private un-certified configuration;
- emit one typed cut reason and conservation receipt.
## 7. Planned Atlas file layout
All new implementation files are Atlas-owned:

| Future file | Responsibility |
|---|---|
| `atlas/joint/lllg/types.h` | immutable IDs, states, configurations, transitions, profile |
| `atlas/joint/lllg/config_key.h/.cpp` | stable equality/digest including orientation and generation |
| `atlas/joint/lllg/soft_reservations.h/.cpp` | value-built time-indexed soft reservations |
| `atlas/joint/lllg/guidance_search.h/.cpp` | bounded oriented space-time guidance A* |
| `atlas/joint/lllg/local_guidance.h/.cpp` | seed, refine, invalidate, and guidance bank |
| `atlas/joint/lllg/constraint_tree.h/.cpp` | immutable low-level forced-claim nodes |
| `atlas/joint/lllg/successor_generator.h/.cpp` | adapter to Atlas causalPIBT and certificate |
| `atlas/joint/lllg/lacam_search.h/.cpp` | bounded high-level OPEN/EXPLORED search |
| `atlas/joint/lllg/warm_start.h/.cpp` | accepted-generation suffix reconciliation |
| `atlas/joint/lllg/planner.h/.cpp` | end-to-end default-OFF entry and result reconstruction |
| `atlas/joint/lllg/telemetry.h` | typed, additive mechanism counters |
| `atlas/THIRD_PARTY_NOTICES.md` | MIT/AIST notice if substantial translation occurs |

No implementation file should exceed 800 lines; 200-400 lines is the target. Functions should
remain below 50 lines, with early returns instead of deep nesting. Input indices, dimensions,
profile values, and generation identities are validated at module boundaries.

Expected narrow edits to existing Atlas files:

| Future edit | Purpose |
|---|---|
| `atlas/joint/pibt.h/.cpp` | optional guided/forced views and claim witness; null view preserves old path |
| `atlas/integration/controller_runtime.h/.cpp` | eligible-map dispatch, immutable warm-start state, PlanGeneration publication |
| `atlas/runtime/knobs.h` and `atlas/runtime/config.h/.cpp` | parse/resolve `LORR_ATLAS_SMALL_LLLG` once at init (never hot-path `getenv`) |
| `atlas/integration/framework_bridge_entry.cpp` | requested/active/profile/reason banner tokens (there is no `knobs_banner.h`; the knob banner printf lives here) |
| Atlas unit/integration test files | RED/GREEN contracts listed below |

Root `CMakeLists.txt` explicitly lists Atlas translation units and is semi-protected. Adding the
new `.cpp` files is an owner/critic action. The algorithm must not be collapsed into oversized
headers merely to avoid that review.

Protected `scripts/verify_knobs.py` and `scripts/bench.sh` are owner actions. A worker must not
edit them. Their required diffs are specified in section 8, P8.
## 8. TDD implementation nodes
Every node is a separate focused change. For each node: write the stated failing test, show RED,
implement only that contract, show GREEN, inspect `git diff`, and commit with the required
`<type>: <description>` format. No production effect claim is made before node P8.
### P0: provenance and no-dependency guard
**RED tests**
- dependency fixture fails when a production file includes `lllg/lacam/include/lacam.hpp`;
- dependency fixture fails when a CMake target mentions `liblacam` or `add_subdirectory(lllg)`;
- attribution test fails when translated-source metadata lacks commit, hashes, or MIT notice.

**GREEN implementation**
- add the Atlas-local provenance/notice contract;
- add an Atlas-owned dependency scan that ignores documentation-only mentions;
- prove an Atlas-only test target builds with `./lllg` absent.

**Exit**: reference is traceable, but the product has zero build/runtime dependency.
### P1: immutable configuration and action-slot transition
**RED tests**
- same cells plus different orientation produce different keys;
- same state plus different task generation produces different keys;
- key is stable across insertion/allocation order;
- constructing a child does not alter its parent;
- `CR`/`CCR` change orientation but not cell;
- `FW` reaches the same boundary as the existing Atlas action model;
- `W` consumes a schedule slot without entering the staged motion prefix;
- a committed front action cannot be changed by a forced claim;
- an incomplete fleet transition is rejected.

**GREEN implementation**
- implement `types` and `config_key` only;
- call existing Atlas transition primitives rather than duplicating geometry.

**Exit**: oriented configuration identity and action-slot semantics are exact.
### P2: soft reservations and Local Guidance A*
**RED tests**
- vertex collision, opposite edge collision, and terminal occupation are each counted;
- excluding robot `i` removes only its own reservations;
- a turn reserves the claimed cell without pretending the cell transition executed;
- no-collision fixture returns the exact shortest oriented guidance path;
- a two-route fixture chooses the lower-conflict detour with the fixed integer cost;
- deterministic ties return the same path repeatedly;
- expired deadline returns the prior valid seed or a terminal-hold path, never partial data;
- one robot goal change invalidates only that robot's seed;
- residual or root mismatch invalidates the affected suffix;
- one refinement pass never leaves a ghost reservation from the replaced path.

**GREEN implementation**
- implement `soft_reservations`, `guidance_search`, and the single-pass
  `local_guidance` builder;
- use `GoalDistance`, not a copied per-agent `DistTable`;
- no threads, static globals, raw owning pointers, or random shuffles.

**Exit**: deterministic Local Guidance is correct in isolation and deadline-bounded.
### P3: guided/forced causalPIBT successor
**RED tests**
- null views reproduce current `pibt_step` requested and certified bytes;
- a valid guidance cell becomes the first candidate without bypassing feasibility;
- an invalid guidance cell falls through to existing Atlas ranking;
- a valid forced claim is honored;
- committed, wall, duplicate-cell, and non-adjacent forced claims are rejected;
- priority inheritance still pushes a blocker under guidance;
- certificate demotion is reflected in the resulting configuration and witness;
- the known two- and four-robot corridor/pocket fixtures make progress;
- deadline cut returns a complete all-robot certified vector.

**GREEN implementation**
- add optional immutable views and a witness to Atlas PIBT;
- preserve the existing public overload or provide a null-view adapter so every old caller stays
  byte-identical;
- do not port reference PIBT.

**Exit**: Atlas can generate one guided, constrained, certified joint successor.
### P4: lazy low-level constraint tree
**RED tests**
- the root constraint produces the guided first successor;
- a child constraint produces a distinct successor in a pocket fixture;
- sibling generation does not enumerate the full Cartesian product eagerly;
- impossible constraints are counted and do not become silent waits;
- repeated constraint content has one stable identity;
- parent constraints remain immutable after child creation.

**GREEN implementation**
- implement `constraint_tree` and `successor_generator` orchestration;
- preserve deterministic robot/candidate order.

**Exit**: one configuration can lazily expose multiple certified successors.
### P5: bounded high-level LaCAM search
**RED tests**
- a fixture where first PIBT successor deadlocks requires a second low-level branch and reaches
  depth 5;
- `EXPLORED` deduplicates equal oriented configurations but not different orientations/arrival
  bits;
- a configuration cycle terminates under caps;
- horizon cut reconstructs exactly the selected root-to-node transition path;
- deadline cut returns the deepest complete certified prefix;
- no current-goal path does not fabricate a future task;
- ten identical calls return identical paths and counters;
- every reconstructed edge has a certificate receipt.

**GREEN implementation**
- implement serial `lacam_search` with append-only arenas;
- implement the pre-registered partial-node order;
- exclude LaCAM* rewrite, LNS, PLNS, and Monte Carlo trials.

**Exit**: standalone Atlas windowed LaCAM is correct and meaningfully branches.
### P6: accepted-plan warm start
**RED tests**
- an accepted plan with one completed slot reuses the exact remaining suffix;
- robots with different realized progress consume different prefix lengths safely;
- a mid-action committed robot keeps its current action and compatible suffix;
- task generation, state deviation, residual digest, and profile changes produce their named
  invalidation causes;
- a merely proposed/rejected PlanGeneration is never a seed;
- short valid suffixes are terminal-padded to horizon 8;
- no cross-window reservation survives an invalidated seed.

**GREEN implementation**
- implement `warm_start` against existing PlanGeneration/executor receipts;
- store only immutable accepted seed snapshots in controller state.

**Exit**: the `LLLG_Pi` warm-start mechanism reaches the next planning call with identity proof.
### P7: controller vertical slice, default-OFF
**RED tests**
- unset/off leaves baseline actions and banner unchanged except the explicit new off token;
- on + registered maze/room activates LLLG;
- on + unregistered map leaves it inactive with a typed unsupported reason;
- expired `Tier::Improve` leaves the current accepted PlanGeneration untouched;
- valid LLLG result preserves W schedule and produces the normal motion prefix;
- ingress rejection preserves the previous generation;
- OFF fixture is byte-identical before/after implementation;
- no scheduler or executor policy changes when the knob toggles.

**GREEN implementation**
- add `SmallLllgPlanner` dispatch in the existing Atlas planning path;
- use current PIBT rollout as continuity when LLLG produces no complete certified edge;
- do not label continuity use as LLLG engagement;
- add typed banner and telemetry.

**Exit**: a full default-OFF Atlas-only vertical slice exists on maze/room.
### P8: four-point and build owner actions
Proposed gate:

```text
LORR_ATLAS_SMALL_LLLG=0|1
```

Banner contract:

```text
atlas_small_lllg=off|on
atlas_small_lllg_active=0|1
atlas_small_lllg_profile=h5_phi8_m1
atlas_small_lllg_reason=disabled|eligible|unsupported_map|unsupported_size
```

The banner is an initialization/eligibility receipt. Runtime result is separate:

```text
[ATLAS:LLLG] outcome=selected|deadline|no_complete_path|ingress_rejected|continuity ...
```

Required four-point wiring:

1. code gate plus banner in Atlas-owned files;
2. **OWNER ACTION**: add the on/off gate to the live table in
   `scripts/verify_knobs.py`;
3. **OWNER ACTION**: pass `-e LORR_ATLAS_SMALL_LLLG` in `scripts/bench.sh`;
4. unset/on/off/garbage two-arm contract tests, including an active-state assertion.

Additional **CRITIC/OWNER ACTION**: add all new `.cpp` files to the semi-protected root
`CMakeLists.txt` Atlas target. The change must be reviewed as source-list wiring only.

Additional **OWNER ACTION (pre-registration)**: before any effect run, add the LLLG node
row to `ATLAS_THROUGHPUT_MEASUREMENT_REGISTRY.md` carrying: profile `h5_phi8_m1`, map keys
`maze` and `room`, seeds 0..7, 3000 ticks, the frozen `SmallLllgProfile` caps from the
deterministic probes (section 6.5), the two pinned map signatures (section 1.4), the ship
bar of section 10.3, and the KILL bars of section 11.2. The registry contract is
pre-registration -- rows change only before their run -- so this row must be committed
before the first ABBA arm runs. A measurement whose row does not pre-exist is INVALID.

**Exit**: `lorrh lint knobs`, dependency check, Atlas tests, integration tests, and an
Atlas-only clean build are GREEN. A banner request with `active=0` is not considered engaged.
## 9. Telemetry and conservation laws
Telemetry is aggregate, default-bounded, and measures what reaches publication/execution. It
must not dump every robot-tick or every search node to stdout.
### 9.1 Search work
- high-level nodes created/expanded;
- low-level constraints created/expanded/rejected;
- distinct certified successors;
- duplicate configurations;
- guidance A* expansions;
- PIBT calls/nodes/pushes;
- certificate demotions;
- peak arena bytes;
- deadline/node/memory cut counts by typed stage.
### 9.2 Guidance engagement
- robot guidance paths seeded from accepted suffix;
- reusable action slots;
- invalidations by closed cause;
- paths replanned;
- candidate rankings changed by guidance;
- guided first choices requested and certified.
### 9.3 Writeback and execution
- certified LLLG action slots;
- reconstructed/published action slots;
- ingress-accepted action slots;
- staged LLLG motion actions;
- executed GO robot-ticks attributable to an accepted LLLG generation;
- LLLG W schedule slots consumed;
- continuity uses and reason.

Required inequalities, in one unit at a time:

```text
successors_requested >= successors_certified >= successors_selected
selected_slots >= published_slots >= ingress_accepted_slots
ingress_accepted_motion >= staged_motion >= completed_motion
seed_slots_considered = seed_slots_reused + seed_slots_invalidated
guidance_paths = reused_paths + replanned_paths + terminal_hold_paths
```

No ratio may divide counters with different units. Every line names `nodes`, `action_slots`,
`motions`, or `robot_ticks`. Counters that stop at the planner are never presented as executor
effect.

The existing `make -C atlas runtime-report LOG=...` remains the authority for scheduler,
planner, executor, deadline completion, and CPU parallel status. The LLLG node adds mechanism
counters; it does not create a competing wall-time reporter.
## 10. Validation ladder
### 10.1 Local correctness
Run the repository-native Atlas suite after every node. The final local gate includes:

- all existing Atlas unit, contract, integration, Python, and dependency tests;
- all new LLLG unit/integration tests;
- sanitizer build for the new planner-owned data path;
- deterministic fixtures under injected Deadline clocks;
- clean Atlas-only build without the `lllg` directory;
- OFF-path action-byte comparison.

Coverage for the new Atlas-owned LLLG files must be at least 80% line coverage. The repo has
no existing code-coverage target (the `runtime-report` "coverage" is log-window coverage, a
different quantity), so P1 adds an Atlas-owned `make -C atlas coverage` target: a
`--coverage`/gcov build of the unit and integration suites, scoped to `atlas/joint/lllg/**`
plus the P3 PIBT diff. Branch coverage is reported on the deadline, invalid-constraint,
certificate-demotion, warm-start-invalidation, and unsupported-map paths. Coverage does not
replace integration or remote evidence.
### 10.2 Local mechanism smoke
Use only correctness/mechanism claims:

1. registered maze short smoke;
2. registered room short smoke;
3. full 3000-tick maze and room runs after short smokes close;
4. runtime report for each log;
5. L0/M0 closure and schedule-error checks;
6. PlanViz spot check for selected accepted LLLG generations.

Required observations:

- `active=1` on the requested supported arm;
- distinct successors and non-root constraints are nonzero;
- guidance changed rankings and reused suffixes;
- selected actions reached the executor;
- no deadline overrun, busy-after-deadline, schedule error, or ledger residue;
- planner remains serial (`parallel=NO`) in this initial node;
- executor remains outside the planner's 1 s allocation and is reported separately.

A local task count is screening only.
### 10.3 Same-binary remote effect gate
Effect claims use `lorrh ab` only:

- map keys: `maze` and `room`, evaluated separately;
- same binary for OFF and ON;
- both arms assert their expected banner and `active` state;
- paired ABBA across eight registered delay seeds;
- 3000 ticks per arm;
- task delta, 95% paired CI, wins, and exact sign p;
- raw logs and provenance receipts retained;
- scheduler/executor settings identical between arms;
- no deadline, correctness, liveness, schedule, or ledger failure.

The pre-registered ship bar for each map is:

```text
95% paired CI for task delta is entirely above zero
AND no named correctness/liveness gate regresses
AND full LLLG engagement/writeback gates pass
```

If only one map passes, only that map is eligible for an explicit pin. There is no portfolio
average and no inferred dimension-based default.

Both target instances sit outside the paper's evaluated map set (the paper's maze is
`maze-32-32-4`; `room-64-64-16` does not appear at all), so the paper's numbers are
motivation, never an expectation. One paper finding is pre-registered as a per-map risk:
finite-window local guidance is known to struggle where one-cell-wide passages force agents
to account for oncoming traffic beyond the window (the paper's stated reason for losing to
Guided-PIBT on `warehouse-20-40-10-2-1`). `room-64-64-16` contains 42 one-wide doors, the
closest structure in this scope to that weakness; `maze-32-32-2` has two-cell-wide
corridors and almost no one-wide runs. A room-only failure alongside a maze win is
therefore an anticipated, interpretable outcome already covered by the per-map verdict
rule above.
### 10.4 Held-out expansion
Only after at least one initial map wins may a separate node consider:

- `maze_hi` as a density stress on the same topology;
- registered `random` as a route-diversity held-out map;
- refinement rounds `m=2` (the paper's evaluated default; the initial 1 is the reference
  CLI default);
- a different search/guidance horizon (paper Figure 7 supports a horizon near 10 in this
  small-dense map/agent regime; the initial 5 is the deliberately conservative lightweight
  profile);
- the hindrance tie-break (default-ON in the reference implementation and enabled in every
  paper result; Atlas has no equivalent one-step estimate yet);
- parallel guidance construction.

Each item is a new default-OFF mechanism or profile with new registration. None is silently
folded into the initial port.
## 11. Stop, KILL, and adoption rules
### 11.1 Immediate STOP
Stop implementation/evaluation and report before proceeding if:

- any candidate bypasses Atlas certification;
- a committed action is reconsidered;
- a partial fleet vector is published;
- L0/M0 or a new conservation law fails;
- OFF changes published action bytes on deterministic fixtures;
- the binary gains any build/runtime dependency on `./lllg`;
- scheduler or executor behavior changes outside the accepted PlanGeneration;
- `Tier::Improve` work crosses the safe deadline;
- a data race, mutable cross-thread view, use-after-free, or torn generation appears;
- unsupported maps activate through the cell-count predicate alone.
### 11.2 Mechanism KILL
Kill the initial profile, without post-hoc tuning, if:

- the outer search never produces multiple distinct certified successors;
- no non-root low-level constraint reaches successor generation;
- guidance is built but does not change candidate order;
- selected LLLG actions do not reach the executor;
- accepted warm-start writeback is below 80% of eligible accepted suffix slots;
- median accepted guidance survives fewer than two action slots where two are available;
- private candidate score has correlation at or below the master plan's registered floor;
- an oracle selection over generated certified candidates cannot show the registered uplift;
- maze or room has a paired CI entirely below zero;
- either map triggers a new no-progress/livelock, deadline, or safety failure.

The guidance-only `local_phi` result and the broken old `lacam_pibt` result remain closed. They
cannot be rescued by renaming a partial implementation.
### 11.3 Adoption
Passing implementation tests means only that the port exists. Passing engagement means only
that it runs. Passing a local smoke means only that it is measurable. A production pin requires
the remote ABBA bar for that exact map/profile.

Even after a win:

- global default remains OFF;
- adoption is an explicit `maze` or `room` map/profile pin;
- unknown instances remain inactive;
- all arm provenance and active-state assertions remain mandatory;
- the owner makes the final strategy/adoption decision.
## 12. Planned commit and review sequence
Each row is an approval boundary and a focused commit candidate:

| Node | Commit shape | Production behavior |
|---|---|---|
| P0 | `docs/test: pin LLLG provenance and dependency boundary` | none |
| P1 | `feat: add immutable LLLG configuration model` | none |
| P2 | `feat: add bounded local guidance builder` | none |
| P3 | `feat: expose guided Atlas PIBT successor` | null view keeps behavior identical |
| P4 | `feat: add lazy LLLG constraint tree` | none until dispatch |
| P5 | `feat: add bounded windowed LaCAM search` | none until dispatch |
| P6 | `feat: reconcile accepted LLLG warm starts` | none until dispatch |
| P7 | `feat: gate small-map Atlas LLLG planner` | default-OFF |
| P8 | `chore/test: wire and prove LLLG four-point contract` | default-OFF |
| P9 | evidence-only remote ABBA bundle | no code/default change |
| P10 | owner map pin, only if its gate passes | exact map/profile only |

Before every commit: inspect the file-level diff, confirm no unrelated dirty work was staged,
and do not use the shared index while another session is committing. If file ownership overlaps,
wait or coordinate; do not perform hunk surgery in a concurrently shared index.
## 13. Final acceptance checklist
The full initial plan is complete only when every checked item is evidenced:

- [ ] all implementation lives under `atlas/**`;
- [ ] `./lllg` can be removed and Atlas still builds/tests/runs;
- [ ] pinned MIT/AIST attribution is present where required;
- [ ] full outer LaCAM search exists, not guidance-only PIBT;
- [ ] Atlas causalPIBT and Atlas certificate remain the live successor/safety path;
- [ ] oriented action-slot semantics and committed-action floor are tested;
- [ ] accepted PlanGeneration suffix warm start is identity-checked;
- [ ] maze and room are explicit eligible keys; cell count alone cannot activate;
- [ ] the map-signature mechanism exists and both official signatures recompute from
      `example_problems/**` to the pinned constants;
- [ ] the LLLG measurement-registry row was committed before the first effect arm ran;
- [ ] `make -C atlas coverage` exists and reports the LLLG files at >=80% line coverage;
- [ ] `Tier::Improve` arbitration with the goal-distance prewarm is tested and the OFF-path
      prewarm bytes/counters are unchanged;
- [ ] default is OFF and four-point wiring is live;
- [ ] OFF-path deterministic fixtures are byte-identical;
- [ ] deadlines, caps, and memory bounds are deterministic and tested;
- [ ] search/guidance/writeback/executor conservation ledgers close;
- [ ] L0/M0 still close on both maps;
- [ ] runtime report identifies scheduler/planner/executor allocation and serial CPU status;
- [ ] maze remote paired ABBA gate has an explicit verdict;
- [ ] room remote paired ABBA gate has an explicit verdict;
- [ ] only winning exact map/profile pairs are eligible for owner pinning;
- [ ] no claim of global benefit, 2x headroom, or large-map support is made.

Until the owner explicitly opens P0 as an active implementation node, the status of this
document remains **PLAN ONLY / NOT STARTED**.
