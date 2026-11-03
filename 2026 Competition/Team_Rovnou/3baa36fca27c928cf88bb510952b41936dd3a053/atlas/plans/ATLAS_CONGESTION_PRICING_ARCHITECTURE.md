# Atlas Congestion Pricing Architecture

## 0. Document contract

Status: **PLAN ONLY**. Writing this document was requested; implementing any node in it was
not. Every behavior node below still requires its own y/n approval, RED test, default-OFF
gate, four-point wiring, and same-binary remote ABBA before an effect claim.

This document does not supersede:

- `AGENTS.md`, `plans/active.md`, `atlas/RULES.md`;
- `ATLAS_THROUGHPUT_REFOUNDATION_PLAN.md` (§12 ordering, KILL ledger);
- `ATLAS_THROUGHPUT_MEASUREMENT_REGISTRY.md`;
- `ATLAS_SMALLMAP_CONGESTION_ASSIGNMENT_PLAN.md` (the A2 sub-tree, W0-gated);
- `harness/CONTRACT.md`.

## 1. Diagnosis: the gap is placement and activation, not capability

The premise "atlas's congestion pricing performs worse than dp_fork's" is not what the
evidence says. The measured facts:

```text
dp_fork  ONE congestion price, placed ONCE, default ON:
         route search charges  op_flow = (flow[curr].d[d]+1) * flow[next].d[opposite]
                             + all_vertex_flow = (Σ_dir flow[next] - 1)/2
         inside the OPEN ordering (search.cpp:110-136), against a LIVE directional
         flow ledger rebuilt from every robot's current trajectory (flow.cpp), and
         the LNS loop re-plans against the updated ledger continuously.
         On large maps it falls back to unpriced manhattan (is_large_map branch).

atlas    FIVE congestion mechanisms, in FIVE layers, ALL default-OFF:
         field edge price   (LORR_ATLAS_PRICE, EdgePriceSnapshot epochs)
         price gate         (LORR_ATLAS_PRICE_GATE, starved-latch: λ=2 bar=0.28)
         lanes              (LORR_ATLAS_LANES / route lanes, per-map pins)
         route price        (LORR_ATLAS_ROUTE_PRICE + GS sweeps)
         LLLG soft reserv.  (small-map pin, in flight, separate session)
         plus one KILLED:  N6 tie-break price (inert: spoke on 1.9% of decisions)
```

Current screening (local, single seed): atlas/dp_fork = maze 0.88, random 0.81,
room **0.52**, fulfill 0.64, ironmini **1.28**. The losses concentrate exactly where
congestion dominates (room's 42 one-wide doors; fulfill's same-direction aisles), i.e.
exactly where dp_fork's always-on price is doing its work and atlas's prices are off.

Why atlas's prices are off is itself measured: raw field price flips sign on the same
map class (room +37.9% / random −21%), the pre-registered congestion predicate was
REFUTED on held-out instances 2/2, and the campaign's rule — a map-conditional knob is
a PER-MAP PIN, never a global default — held. The one shape that survived with zero
portfolio harm is the **runtime starved-latched gate** (three wins, no map names).

So the work is not to invent a new price. It is to (a) finish and attribute the two
mechanisms already in flight (LLLG, price gate refresh), (b) enforce ONE placement
discipline so every price lives in an objective some ranking actually reads, and
(c) give every mechanism an engagement assert against the `[ATLAS:CONTEND]` class it
claims to own — so a price that does not move its class is killed cheaply.

## 2. The laws (measured; any implementation must obey all of them)

1. **A price must live in the global objective the ranking actually reads.**
   N6 put it in a lexicographic tie-break: it could speak only when everything above
   was exactly equal — 1.9% of decisions — and its weight was inert. KILLED.
   (`pibt_preference.h:65`.)
2. **A price in one layer while another layer ranks unpriced loses.** A congestion
   price added to the ROUTE while PIBT ranked by an unpriced FIELD lost 6/6; the lane
   penalty repeated the same failure until it moved into the field's edge cost
   (`goal_distance.h:50`). Corollary: scheduler-priced profiles must reach the planner
   (route-sync receipt) or the priced decision never reaches execution.
3. **Map-conditional effects are per-map pins, never global defaults.** Raw price:
   room +37.9% (8/8, p=.0078) but random −21% HARM; the density predicate was refuted
   held-out 2/2. Pins key on exact map signature + fleet size (maze vs maze_hi).
4. **The shipped activation shape is the latched runtime gate, not a predictor.**
   GATE_starved latch (λ=2, bar=0.28, 20-window warm-up): room +10.8%, random_hi
   +5.3%, fulfill +1.6%, zero harm anywhere, no map names. Predictors of congestion
   died; the runtime symptom gate lived.
5. **Assignment VOLUME is killed with a ceiling.** S2 fill-only: mechanism engaged
   perfectly (`skip_task_unavailable` 935→0, `no_errand` −87.6%, two instruments
   agreeing) and the portfolio was −5.9%, fulfill HARM, ironmini catastrophic (671→49).
   Idle robots are congestion slack — free precisely because they add no traffic.
   No congestion mechanism may add assigned robots or lengthen pickup legs as a side
   effect; every batch proves `assigned_before == assigned_after`.
6. **Route-supply VOLUME is killed with a ceiling on big maps** (supply 2.5x →
   ironmini 684→338, monotone). Quality (where the route goes) is the lever, not how
   many robots have routes. `guide_all` is KILLED separately: feeding routes to every
   PIBT robot collapsed fulfill 2920→1091 via held_contended 2.3x — universally
   applied guidance is itself a congestion source.
7. **An opposite-flow price cannot disperse same-direction traffic.** `head_on` is
   structurally zero in same-direction aisles (measured; true for the reference too).
   fulfill's aisles need LANES (structural one-way bias), not a head-on price.
8. **The executor axis is killed with a ceiling.** platoon_tax_share = 0.884%
   CI [.835, .932] against a 5% bar: no executor rebuild can pay. The executor
   remains GO/STOP only; its role in pricing is OBSERVATION (see §6).
9. **Rotation is an established cause** (0.221 vs 0.074 turns per forward, 3x,
   constant from window 1). Its three owners are separated in telemetry
   (`rot_geometry` / `rot_shape` / `rot_contention`, pibt.cpp): only the CONTENTION
   share is congestion's; SHAPE belongs to the field's greedy-descent staircase.
   A congestion price must move `rot_contention`, not claim the whole rotation rate.
10. **Prices read live state through sealed epochs only.** The B3 command-plane race
    and the exit-hook/planner race are the campaign's most expensive defects. A price
    table is an immutable generation (`EdgePriceSnapshot::begin_epoch`,
    `SoftReservationTable::build`-as-value); nothing prices against a mutating field.
11. **Integer, lexicographic, deterministic.** No float in an ordering key, no RNG
    (the reference's 1e-7 + mt19937 shuffle is explicitly not reproduced; LLLG's
    key and splitmix64 tie-break are the house pattern).
12. **Engagement is the moved quantity, not the knob.** Three no-op knobs shipped
    (`LORR_ATLAS_HORIZON` is a ceiling; `LORR_ATLAS_WINDOW` did not exist). Every
    mechanism below names the exact counter it must move and the exact zero it must
    hold; a byte-identical `published` count is the no-op fingerprint.

## 3. Who owns which congestion class (the W0 ledger)

`[ATLAS:CONTEND]` (shipped, default-ON, closes with unknown=0) partitions every
contended PIBT hold. Measured on the current default arm (2000t local):

```text
                         maze              room                owner mechanism
opposing_edge          575 (0.82%)      4,650 (2.08%)        lanes / route op-flow / A2
head_on_swap            52 (0.07%)        146 (0.07%)        same as above
crossing             1,220 (1.74%)     11,855 (5.30%)        LLLG space-time reservations
shared_goal             11                 13                scheduler (trivially small)
same_dir_queue         479              3,632                structural (lanes only shape it)
blocker_held           522              7,449                downstream of the above
blocker_idle            47                 19                S2: forbidden to "fix"
(shares of errand_ticks)
```

Three placements, three classes, no overlaps:

- **crossing (largest recoverable class)** is a TIMING conflict: one robot waits one
  slot and both pass. Only a space-time mechanism can price it — that is LLLG's soft
  reservation exactly. Neither a static field price nor an assignment permutation
  reaches it.
- **opposing/head-on** is a DIRECTION conflict: chargeable in route generation
  (op-flow analog), structurally removable by lanes on corridor maps, and removable
  by assignment (A2) only up to its 2.14% ceiling on room.
- **diffuse load** (the pressure that produces blocker_held downstream) is the field
  price's territory, activated by the starved-latch gate.

Every mechanism's engagement assert is written against this ledger (§7).

## 4. SCHEDULER — congestion in assignment

### 4.1 What the scheduler may price

The scheduler owns exactly one congestion decision: **which already-active robot owns
which unopened task**. Its price is the predicted **opposite-direction edge-time
overlap** between candidate profiles (A0 `assignment_route_profile.h`, shipped), and
its solver is the fixed-cardinality rematch (A2, pre-registered in
`ATLAS_SMALLMAP_CONGESTION_ASSIGNMENT_PLAN.md` §7):

```text
J(A) = Σ pickup_eta_ticks + Σ opposite_edge_interval_overlap_ticks + Σ switch_tax_ticks
subject to: assigned_count fixed, opened tasks immobile, task multiset identical,
            incumbent always a candidate, deadline cut keeps the whole old assignment,
            publication via one all-or-nothing UnopenedReassignmentTransaction.
```

Grounding rules (all from the laws):

- **Fixed cardinality is the mechanism's identity** (law 5). The objective may never
  be improved by activating an idle robot or by a pure pickup-ETA improvement with
  unchanged overlap — the latter is the already-NULL global-distance axis (S0e).
- Profiles are built from the scheduler's OWN cached oriented routes
  (`GreedyScheduler::cached_route`), replayed through `route_profile_adapter.h` so
  the motion rule is single-sourced; rotations shift downstream edges in time.
- Integer Hungarian over a bounded candidate graph; exact nonlinear `J` re-checked
  after the linearized solve; stable ties by (robot, task).
- **Route-sync receipt before any route-sync mechanism** (law 2): measure the
  fraction of affected robots whose planned first leg agrees with the priced profile.
  High agreement ⇒ no mechanism; low ⇒ the priced profile must ride the
  AssignmentGeneration as immutable optional metadata, discarded on any generation
  mismatch.

### 4.2 What the scheduler must NOT price

- Idle-filling of any kind (S2 KILL, with ceiling — on the never-reopen list).
- Nearest-task Hungarian presented as congestion work (dp_fork already carries
  default-OFF Hungarian/min-cost paths; distance-global assignment is NULL).
- Destination-region/basin balancing without a W0-nominated owner (generic corridor
  balancing measured NULL historically).
- Anything on large maps: the reference archive itself falls back to the default
  scheduler at ≥40k cells; A2's scope is pinned maze/room, held-out random.

### 4.3 Engagement assert and ceiling

```text
assert:  [ATLAS:ASSIGN_CONGEST] applied batches > 0, objective strictly down,
         opposite_overlap_ticks(new) < opposite_overlap_ticks(old) on every batch,
         assigned_before == assigned_after, opened_moved == 0
effect:  [ATLAS:CONTEND] opposite_edge_n falls, crossing_n does NOT rise,
         numTaskFinished paired CI (8 seeds) — the private objective is never the claim
ceiling: room 2.14% of errand_ticks (W0). If LLLG's shipped arm already moves
         opposite_edge_n materially, A2's remaining headroom must be re-measured
         BEFORE building the solver; if the shadow (A1) predicts ~zero reducible
         overlap, A2 is KILL without implementation.
```

## 5. PLANNER — congestion in field, route, guidance, and lanes (the main lever)

The planner owns four price surfaces. The discipline: **each surface prices a
different class, each reads only sealed inputs, and a surface is activated per-map or
by the runtime gate — never globally by fiat.**

### 5.1 The field edge price (diffuse load) — activation: the starved-latch gate

The field (`GoalDistance`) is the objective PIBT actually ranks by (law 1), so the
diffuse-congestion price lives THERE as an edge-cost addend, epoch-sealed
(`EdgePriceSnapshot`, `begin_epoch`), rebuilt per price period, never mutated in
place (law 10).

What is already measured and must not be re-litigated:

- raw crowd price: HARM 8/8 — dead.
- head-on term as field price: engaged NULL (and law 7: it cannot disperse
  same-direction traffic; the +1 self-term double-charges own traffic).
- λ=2 price under the **starved-latch gate** (fires when the fleet's realized
  GATE_starved share crosses 0.28 after 20 windows, then stays on): room +10.8%,
  random_hi +5.3%, fulfill +1.6%, zero harm. **This is the shipped shape.**

Remaining work is not design; it is a refresh ABBA on the current HEAD (the fleet's
composition changed since: order ON, quiesce, S1/S2-era fixes) and an owner ship
decision. Engagement assert: the gate's own latch line, plus `[ATLAS:CONTEND]`
`blocker_held_n` share falling (diffuse pressure drains the downstream class first)
and `rot_contention` falling; `GATE_starved` PASS retained.

### 5.2 The route-generation price (directional flow — dp_fork's mechanism)

Where atlas generates actual routes (large-map route supply; small-map exact-field
maps have no route layer — P1 structural fact), the dp_fork-analog price belongs in
the ROUTE SEARCH objective, reading a **sealed directional flow ledger built from the
currently-planned trajectories**:

```text
edge cost += α · (my_dir_flow + 1) · opposite_dir_flow      (the op-flow product)
vertex cost += β · (Σ_dir flow − 1)/2                        (crowding)
```

Constraints that make this atlas-legal rather than a transplant:

- the flow ledger is a per-epoch immutable snapshot built from the route bank
  (LLLG's `SoftReservationTable`-as-value is the house pattern; dp_fork's mutable
  clear/re-enroll table is exactly the ghost/phantom-wall shape this repo has
  already shipped and banned);
- integer α, β; the price enters the search's g/f, not a tie-break (laws 1, 11);
- **priced routes bypass the pose-keyed RouteCache in both directions**
  (`cached_route` already does this: a hit against moved traffic is worse than no
  route);
- iteration (dp_fork's LNS re-plan loop) is bounded and deadline-polled; atlas's
  existing `route_price_gs` (Gauss–Seidel sweeps) is the analog — its prior NULL was
  measured while PIBT ranked an unpriced field (law 2 violation); it may be re-opened
  ONLY together with a priced field on the same arm, as a 2x2 factorial, and it is
  otherwise closed;
- scope: routes exist above the large-map switch — this surface is an
  ironmini/orz-class mechanism. Note ironmini is the one map atlas already WINS;
  the bar is non-regression there plus orz improvement, and law 6 caps ambition:
  better-shaped routes, never more routes.

### 5.3 LLLG — the crossing/timing owner (finish and attribute; do not multiply)

LLLG's soft-reservation A* is the only surface that can price **crossing**, the
largest recoverable class (room 5.30%). Its pricing is already best-practice by the
laws: value-rebuilt table (no ghosts), body/claim/terminal ledgers with the claim
blocking entry but never fabricating a traversal, integer lexicographic key
`f = slot + h + collision_penalty·collide_slots` with multiplicity/rotations/waits
ties, deterministic throughout, price-not-permission (certify stays the safety
authority).

What "not working sufficiently" actually is, and the required fixes:

1. **Attribution before tuning.** The first LLLG run shipped 68% held_contended with
   no record of which stage chose the waits (bridge run-ledger comment). The run
   ledger (guidance emitting hold paths vs hold seeds vs LaCAM ordering) must close
   before any parameter moves. A mechanism whose waits cannot be attributed is not
   tunable, only killable.
2. **Guidance confidence gating.** The guided key sits ABOVE `h` in
   `preference_less`, so it speaks on every decision it is present for — the
   guide_all KILL (law 6) shows what unconditional guidance does to a fleet.
   `motion_only_guidance=true` (stay-advice becomes silence) is the shipped guard;
   the same principle extends: a guidance path that is a kept-prior or terminal hold
   must yield NO preferred cell.
3. **Engagement assert against the ledger it exists to move:**
   `[ATLAS:CONTEND] crossing_n` falls and `head_on_n` falls on the guided arm, with
   `same_dir_queue_n` flat (guidance cannot remove followers) and
   `rot_contention` not rising (guided detours cost rotations; a guidance that
   converts crossings into rotations is a wash and the two counters will say so).
4. **Scope stays pinned** (small maps by exact signature + fleet). The reference
   archive's own large-map fallback is the precedent.
5. **One mechanism at a time**: LLLG's S3 effect node is pre-registered and pending.
   Until its verdict, no second guidance-layer mechanism (including A2, which chases
   the neighboring class) gets built — their claims would be unattributable.

### 5.4 Lanes — the same-direction structural owner

Law 7: no price disperses same-direction traffic; lanes do, structurally, and they
are already shipped as per-map pins on corridor classes (fulfill ON/OFF +405%,
warehouse 2.51x with the deadline-gated Dial fix, maze +2.49% at penalty 10).
Best practice already encoded and to be preserved:

- a lane is a BIAS, never a ban (penalty 100 cut 31 maze cells off the map);
- the penalty lives in the field/route objective (it moved there after failing as a
  local cost — law 2's second data point);
- pins are per map class; open maps (orz/bos) are measured NOT lane maps.
- engagement assert: `[ATLAS:CONTEND] opposing_edge_n` falls on the pinned map;
  `lane_charged`-family counters positive (the other session's
  `route_lane_charged` receipt is the pattern: configured-but-inert must be
  distinguishable from engaged).

### 5.5 What the planner must NOT do

- No price in a tie-break (N6, closed).
- No universally-applied route following (guide_all, closed).
- No supply increase dressed as pricing (law 6).
- No live-mutated price tables (law 10).
- No global default for any map-conditional arm (law 3).

## 6. EXECUTOR — observation only (the axis is closed)

Law 8 closes executor-side pricing: 0.884% ceiling against a 5% bar. The executor
remains GO/STOP, never reroutes, never re-prices. Its entire role in this
architecture is to make the prices HONEST, by owning the protected observation:

```text
ExecPressureSnapshot (MAIN-owned, sealed per window, generation-tagged):
  directed motion demand            what the staged fronts asked
  observed directed progress        counter/cell/orientation advanced (RULES §7)
  non-delay blocked directed demand the congestion signal (delays excluded)
  head-on root stops                chains charged ONCE at their root
  closure residue                   must be zero or the snapshot is inadmissible
```

Rules carried over from the measured defect history:

- progress = counter OR cell OR orientation advanced at the NEXT protected
  observation; cell-equality alone is never a stall (mid-FW counters advance);
- external delay ticks are never congestion pressure;
- a blocked chain charges its ROOT once (the M0-cut root-attribution law);
- the snapshot is immutable, acquired once per scheduler entry, and its consumers
  (the field gate's starved share, §5.1; the scheduler feedback factorial, A3) treat
  a missing or non-closing snapshot as INERT ARM, never as zero congestion.

This is also where the reference archive's design is explicitly rejected: its
"previous location unchanged ⇒ stalled" rule would classify atlas's legitimate
multi-tick FW/CR/CCR progress as congestion (implementation-contract correction #4).

## 7. Cross-cutting engineering contract

Every mechanism above ships with:

1. **Four-point gate**: env knob + banner token; `verify_knobs.py` KNOB_MAP entry and
   `bench.sh -e` passthrough (protected — OWNER ACTION when refused); unset/on/off
   two-arm proof. Defaults OFF except pure telemetry.
2. **Epoch-sealed inputs**: every cross-thread read is an immutable generation with a
   digest; per-field atomics are not a snapshot (B3).
3. **Integer lexicographic costs**, stable total-order ties, zero RNG.
4. **Deadline discipline**: every loop polls the shared `Deadline`; a cut returns the
   incumbent whole (assignment) or the prior path whole (guidance) — never partial
   data. Budget is not the excuse: small-map windows run 98% idle; the constraint is
   correctness of the cut, not speed.
5. **Engagement asserts on the class ledger** (the table below is the contract):

```text
mechanism        must move (down)                   must hold
field+gate       blocker_held share, rot_contention  GATE_starved PASS, no class ↑
route op-flow    opposing_edge_n (large maps)        route supply count flat (law 6)
LLLG             crossing_n, head_on_n               same_dir_queue flat, rot_contention ≤
lanes (pinned)   opposing_edge_n (corridor maps)     lane_charged > 0, connectivity intact
A2 rematch       opposite_edge_n                     assigned count fixed, crossing_n ≤
executor         (nothing — observation only)        pressure closure residue == 0
```

6. **Verdict protocol**: per-key A/A floor first (maze is NOT assumed deterministic),
   then 8-seed paired ABBA on the registry instance, one binary, both arms named in
   their own banner, `busy_after_deadline=0`, ledgers closed, task-count CI + sign
   test. Local single-seed numbers are screening only. HARM on any map pins that map
   OFF without erasing another map's WIN.

## 8. Activation order (grounded in what is already running)

```text
1. LLLG S3 effect node (pending, other session)   — owns crossing + head-on locally.
   Its [ATLAS:CONTEND] deltas decide everything downstream.
2. Field price gate REFRESH ABBA on current HEAD  — cheapest live candidate: code
   shipped, shape proven zero-harm; the fleet under it has since changed (order ON,
   quiesce, S1/S2 fixes), so the old numbers may not be quoted.
3. Lanes pin audit                                 — confirm the shipped per-map pins
   still verify on current HEAD (four-point + connectivity).
4. A2 fixed-cardinality rematch                    — ONLY if (1) leaves
   opposite_edge_n materially unmoved AND the A1 shadow predicts reducible overlap.
   W0's 2.14% is the ceiling; S2's discipline (a counterfactual before a mechanism)
   is the gate.
5. Route op-flow price (large maps)                — after 1–4, as its own node,
   2x2 with the priced field (law 2), non-regression bar on ironmini.
Executor: never (closed axis).
```

## 9. CPU model, scale envelope, and orientation

### 9.1 Serial by default; parallelism is a latency lever, never a score lever (H4)

Small-map windows run 98% idle (32 vCPU at 1.4% utilization; maze scheduler 15.2ms of a
1s window): parallelizing them buys nothing. The only measured deadline-bound component
is the **fulfill scheduler (476ms, pegged at the half-window cap)**; the only measured
parallel WINS are preprocessing-shaped (cost-to-go warm 5.25x; supply-burst fork-join
11.5s→1.9s byte-identical; rovnou's amortised flow with FLOW_THREADS=8 as part of
warehouse +22.2%). The measured parallel DISASTERS are equally binding: LORR_ASYNC
939→0, the guide_par rand() race, hotpath getenv across 24 threads = iron −52%, and B3.

Rules (same as SMALLMAP plan §11):

- worker counts 1/2/4 must produce byte-identical rows, costs, assignment, and batch;
  a worker-count-dependent answer is a different mechanism, not an optimization;
- window-scoped fork-join, every thread joined on success/deadline/exception; no pool
  outlives the call (the exit-hook race lesson);
- an atomic row index may distribute work, but no answer may depend on acquisition order;
- `parallel=YES` requires measured `peak_active_workers > 1` — CPU count is not
  parallelism;
- Hungarian state, acceptance, transaction construction, and publication are
  permanently single-writer serial.

Per surface: field-price epoch builds (independent per-errand Dial rows) and A2/A1
profile+cost rows are the parallelizable stages; the flow ledger build is cheap and
stays serial; LLLG's per-robot searches are independent in principle but live on maps
whose budget is already idle — no node until a measured deadline receipt exists.

### 9.2 Scale envelope: fulfill (2,500 robots) is owned by mechanisms that already scale

- **lanes**: measured on fulfill (+405% ON/OFF), static, zero per-window cost. The
  dominant fulfill loss is same-direction aisles where head_on ≡ 0 (law 7): this map
  is lanes territory, not price territory.
- **field price + starved gate**: measured AT fulfill scale (+1.6%, zero harm, 2,500
  robots) — the scaling proof is the shipped measurement itself.
- **scheduler pricing**: `cheap_candidate_price` lookups only (the iron lesson: A*
  per candidate served 91 of 2,000 robots). The fulfill scheduler is already pegged
  at its cap: nothing O(robots²) and no per-pair search may be added there. Pairwise
  overlap aggregation is edge-keyed (O(total intervals)), never all-pairs.
- **A2 (Hungarian rematch)**: scope-pinned to maze/room BY DESIGN; it does not scale
  to 2,500 rows in a half-window and is never attempted there.
- **LLLG**: small-map pinned; the reference archive itself falls back to the default
  scheduler at ≥200 side / ≥40k cells.
- **route op-flow**: not applicable to fulfill at all (exact-field map, no route
  layer); it is an orz/ironmini surface with a non-regression bar on ironmini.

### 9.3 Orientation is first-class everywhere

The reference archive is orientation-blind (cell paths, optional u-turn term;
implementation-contract correction #6). Atlas is not, and every pricing surface
carries the facing:

- A0 profiles: a rotation advances the clock by d and crosses no edge, shifting every
  downstream edge interval in time (pinned by test) — two robots' overlap depends on
  their facings;
- LLLG searches (cell, orientation, slot); a rotation costs one action slot — "the
  thing this guidance exists to price is exactly the thing a cell path cannot see"
  (atlas rotates 3x the reference per forward);
- rotations have three separated owners (`rot_geometry`/`rot_shape`/`rot_contention`);
  a congestion price claims ONLY the contention share — shape belongs to the field's
  greedy-descent staircase and is a route-quality problem, not a congestion one;
- turn_cost and lane penalties enter `h` (law 1), never a tie-break.

## 10. Forbidden reopenings (KILL ledger, congestion-relevant rows)

N6 tie-break price · raw crowd field price · head-on field price as sole term ·
guide_all · S2 fill-only / any assignment-volume arm · route-supply volume ·
executor rebuild axis · P4c multi-step claim · Robbins lanes fallback ·
distance-global assignment (Hungarian-as-mechanism) · generic sibling-corridor
balancing without a W0 owner. Reopening any of these requires regime-changing
evidence registered before code.
