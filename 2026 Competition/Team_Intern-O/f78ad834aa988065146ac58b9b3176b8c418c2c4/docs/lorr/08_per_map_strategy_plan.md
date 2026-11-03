# 08 — Per-Map Strategy Plan (LoRR 2026)

> The master integrating doc that ties together the per-map dossiers
> (`docs/lorr/maps/<map>/`) and the per-map Rust strategy modules
> (`crates/lorr-adapter/src/strategies/<map>.rs`). Read this before any
> work targeted at one specific map's leaderboard score.
>
> Anchored on `docs/anchors/07_negation_action_anchor.md` §16
> (per-packet specialization) + §17 (binary-resource MAPF formulation),
> `docs/anchors/06_physics_information_matrix.md` §X.3 (throughput
> receipts), and `docs/lorr/07_evaluation_environment_and_scoring.md`
> §4 (relative scoring against virtual best).

Snapshot: 2026-04-25. Branch: `lorr-2026-submission`. Remote:
`lorr-eval`. Submission #3 score: **6.969 / 11.000** (63% of theoretical
max on the 11 reported instances; 12-instance evaluator).

---

## §1. Strategic context

The user's stated ambition (verbatim):

> "for each and every game and level... save learnings progress and
> score. We will break leaderboard in each game, and save learnings
> across."

This sentence drives the rest of this plan. Three operating consequences:

1. **Scoring is RELATIVE, not absolute.** Per
   `docs/lorr/07_evaluation_environment_and_scoring.md` §4:
   `Score = Σᵢ (your_tasks_finished_i / virtual_best_tasks_finished_i)`.
   Each instance contributes a value in `[0, 1]`. Maximum total =
   number of instances = **12**. We can only equal the leader, never
   exceed them. Thus the goal is **be #1 on at least one instance**
   (the **Line Honours** prize) plus get every other instance as close
   to 1.0 as possible. Doubling absolute throughput on a 0.823-scoring
   map (`bos`) yields at most +0.18; quadrupling absolute throughput on
   a 0.275-scoring map (`iron`) could yield up to +0.725. Same dev
   hours, 4× the leverage.

2. **Each map is its own packet `Π_map`.** Per
   `docs/anchors/07_negation_action_anchor.md` §16, every code-ready
   packet has its own information matrix `𝕀_{Π_map,G}`; specializing
   the substrate per map is anchor-aligned, not heuristic. The 7
   distinct maps in the evaluator (warehouse, iron_harvest, maze, room,
   random, city, game_orz) span very different topologies — narrow
   corridors, dense cities, sparse open terrain, geometric mazes — and
   each topology induces a different `Σ_Π` shape (different `(E, S)`
   structure, different chokepoint geometry, different agent density).

3. **"Save learnings across" is a cross-map registry.** Some
   techniques transfer (betweenness preprocessing, K-best disjoint
   path families, geometric-bubble collision predictor). Others must
   be tuned per map (scheduler bias weights, hotspot K, pipeline
   density threshold). The `CROSS_MAP_LEARNINGS.md` skeleton in §5
   captures both.

**Framing consequence.** This plan replaces the previous one-size-fits-
all integration model where a single closure receipt tried to dominate
every map. The new model: **one closure receipt per map, one strategy
module per map, one dossier per map**, with the kernel's universal
6-op compiler chain (per `docs/anchors/02_engg_anchor.md` §5) staying
generic. Specialization lives entirely in the adapter, exactly where
the engineering anchor reserves it (§10–§11).

---

## §2. The 12 instances and their maps

From `docs/lorr/07_evaluation_environment_and_scoring.md` §4.1 +
`docs/lorr/05_audit_register.md` §F + the per-map analysis under
`docs/lorr/runs/per_map_analysis.md`:

| # | Map | Instance | Domain | Tasks | Cur. score | Best is X× | OPOCH lever |
|---|---|---|---|---:|---:|---:|---|
| 1 | warehouse_long_corridor_large | fulfill-A | warehouse | 9,799 | 0.775 | 1.29× | Tighten E→S pipeline bias; per `maps/fulfillment/02_strategy.md` adopt receipt-aware **planner** (A9), not just scheduler |
| 2 | warehouse_long_corridor_large | fulfill-B | warehouse | 19,973 | 0.692 | 1.45× | Same lever, larger task volume amplifies pipeline coverage gain |
| 3 | warehouse_long_corridor_large | fulfill-C | warehouse | 5,195 | 0.612 | 1.63× | Same lever; smaller volume so under-utilised pipelines hurt more — A8 betweenness reranks |
| 4 | scene_mp_2p_01 | iron | iron_harvest | 15,358 | **0.275** | **3.64×** | 10K agents on 2.2M free cells, no E/S markers — `AgentToTaskHotspot` strategy must scale; per `maps/iron_harvest/02_strategy.md`, **K-best vertex-disjoint families** (A8) + multi-source pipelines (per-region clustering) |
| 5 | maze-32-32-2 | maze-A | maze | 78 | 0.473 | 2.11× | 32×32 narrow corridor, 666 free cells, only 78 tasks — single hotspot saturation; per `maps/maze/02_strategy.md` use a **hotspot-saturated** receipt with K=8 and a corridor-aware preemptive STOP (A10) |
| 6 | maze-32-32-2 | maze-B | maze | 126 | 0.558 | 1.79× | Same lever; more tasks → wider K |
| 7 | room-64-64-16 | room-A | room | 2 | 0.482 | 2.07× | **Only 2 tasks** — single completion swings the score. Per `maps/room/02_strategy.md` use deterministic single-pipeline receipt (no flow needed) |
| 8 | room-64-64-16 | room-B | room | 467 | 0.740 | 1.35× | Door-passage chokepoints are the bottleneck — A8 betweenness flag rooms |
| 9 | random-64-64-10 | rand-A | random | 5,779 | 0.763 | 1.31× | Dense map (3,687 free / 3,200 tasks). Per `maps/random/02_strategy.md` K=64 hotspots; minimal extra work — already near top |
| 10 | Boston_0_256 | bos | city | 6,510 | 0.823 | 1.21× | Closest to leader. Per `maps/city/02_strategy.md` betweenness preprocessing on the city skeleton; small targeted gain |
| 11 | orz900d | orz | game_orz | 7,200 | 0.776 | 1.29× | Game terrain w/ irregular obstacles. Per `maps/game_orz/02_strategy.md` use connectivity-component-aware hotspot extraction |
| 12 | (12th instance — confirm on next eval) | TBD | TBD | — | — | — | TBD: re-read evaluator on next submission |

(One discrepancy: the leaderboard reports 11 instances under
submission #3; the eval page says 12 are in the evaluation set. Need
to confirm whether one instance is currently disabled or whether a
12th appears only on submissions that complete all 11. Tracked under
audit §F1.)

**OPOCH-lever language.** Each lever is the one-sentence
specialization the framework points to. Every entry cites the
per-map dossier under `docs/lorr/maps/<map>/02_strategy.md` for the
full engineering plan. The dossier agent is landing those files in
parallel; this doc is the entry point that justifies them and ties
them to score deltas.

---

## §3. Per-map plan summary

For each of the 7 distinct maps:

### 3.1 Warehouse (`warehouse_long_corridor_large.map`)

- **Topology:** 140 × 500 long-corridor, 38,643 free cells, 31,357
  obstacles. **352 emitter cells**, **28,144 service cells**. Already
  has constructive 352-throughput receipt (audit `A2.2-receipt`,
  closed in `e2be610`).
- **Instances:** fulfill-A (9,799 tasks, 0.775), fulfill-B (19,973
  tasks, 0.692), fulfill-C (5,195 tasks, 0.612).
- **Current score (sum):** 0.775 + 0.692 + 0.612 = **2.079** out of 3.
- **Target:** 0.85 + 0.80 + 0.75 = **2.40** (+0.32). Substantial
  headroom even before A2.2 (full Dantzig-Wolfe substrate solve).
- **OPOCH technique:** receipt-aware **MAPFPlanner** (audit A9, per
  `docs/lorr/07_evaluation_environment_and_scoring.md` §6), bias
  shortest-path search toward receipt pipeline cells. Currently the
  receipt only biases assignment (TaskScheduler), not path planning.
- **Anchor justification:** `07_negation_action_anchor.md` §17
  (binary-resource ILP) + `06_physics_information_matrix.md` §X.4
  (the receipt is a constructive 352-throughput witness — making it
  steer paths is using its full information content, not just its
  endpoint side).
- **Closes:** A6.5 (fulfillment strategy module) + downstream A9.
- **Strategy doc:** `docs/lorr/maps/fulfillment/02_strategy.md`.

### 3.2 Iron Harvest (`scene_mp_2p_01.map`)

- **Topology:** 1,912 × 1,800, 2.2M free cells, 1.2M obstacles. No
  E/S markers. **10,000 agents** — the highest density in the eval
  set. Tasks are scattered (top hotspot freq = 3 out of 25,000 tasks).
- **Instance:** iron (15,358 tasks, 0.275).
- **Current score:** **0.275** (single largest absolute gap on the
  leaderboard).
- **Target:** **0.55** (+0.275 — still 2× behind virtual best, but
  that single delta dwarfs every other map's potential combined).
- **OPOCH technique:** the framework's `AgentToTaskHotspot` strategy
  (per `closure_receipt::PipelineStrategy`) must scale to K=10,000
  using the 30-min preprocessing window (audit A8). Specifically:
  per-region clustering (split the 2.2M-cell map into ~50 regions
  by connected-component or grid partition), per-region K-best
  disjoint-path families, betweenness-ranked merge.
- **Anchor justification:** `07_negation_action_anchor.md` §16 (each
  map's `Π_map` has its own `𝕀_{Π_map,G}`; iron's matrix is
  high-rank because the agent set is enormous and the task hotspot
  set is dispersed — single-source pipelines under-utilise the
  matrix). `06_physics_information_matrix.md` §X.3 (multi-source flow
  is still a max-flow; just on a multi-source/multi-sink instance).
- **Closes:** A6.7 (iron strategy module — HIGHEST priority) +
  follow-on A7 (iron deep-dive).
- **Strategy doc:** `docs/lorr/maps/iron_harvest/02_strategy.md`.

### 3.3 Maze (`maze-32-32-2.map`)

- **Topology:** 32 × 32, 666 free cells, 358 obstacles. Narrow
  corridor maze. Diameter ≈ 142 (longest shortest path is ~22% of
  the cell count — extremely tortuous).
- **Instances:** maze-A (78 tasks, 0.473), maze-B (126 tasks, 0.558).
- **Current score (sum):** 0.473 + 0.558 = 1.031 of 2.
- **Target:** 0.70 + 0.75 = 1.45 (+0.42). Small absolute task volume
  but high % gain potential.
- **OPOCH technique:** narrow corridors mean **collision avoidance
  dominates throughput**. Receipt-derived pipelines plus geometric-
  bubble preemptive STOP (audit A10) — the executor STOPs an agent
  one tick before a predicted bubble overlap rather than after.
- **Anchor justification:** `06_geometric_collision_model.md` §2
  (bubble overlap is strictly stronger than vertex/edge — in a 1-cell-
  wide corridor, two FW agents necessarily overlap during transition).
- **Closes:** A6.1 (maze strategy module).
- **Strategy doc:** `docs/lorr/maps/maze/02_strategy.md`.

### 3.4 Room (`room-64-64-16.map`)

- **Topology:** 64 × 64, 3,646 free cells, 16-cell rooms with door
  passages. Diameter ≈ 204.
- **Instances:** room-A (2 tasks, 0.482), room-B (467 tasks, 0.740).
- **Current score (sum):** 0.482 + 0.740 = 1.222 of 2.
- **Target:** 0.85 + 0.85 = 1.70 (+0.48). room-A's 2 tasks make a
  single completion delta swing the score significantly.
- **OPOCH technique:** door cells have extreme betweenness; A8
  preprocessing identifies them, and the pipeline construction
  ensures each room is served by one disjoint path through one door
  rather than the planner thrashing between doors.
- **Anchor justification:** `07_negation_action_anchor.md` §17 — the
  resource gadget at a door cell has unit capacity per tick; the
  binary resource view (z_{r,k,t}) directly enforces that.
- **Closes:** A6.2 (room strategy module).
- **Strategy doc:** `docs/lorr/maps/room/02_strategy.md`.

### 3.5 Random (`random-64-64-10.map`)

- **Topology:** 64 × 64, 3,687 free cells, 409 obstacles. 10%
  obstacle density — close to fully connected. Tasks 33%/33%/34% on
  2/3/4 errand counts (only domain other than warehouse to mix).
- **Instance:** rand-A (5,779 tasks, 0.763).
- **Current score:** 0.763.
- **Target:** 0.85 (+0.087). Already near top; small target reflects
  small headroom.
- **OPOCH technique:** dense random maps benefit least from
  pipeline structure (everything is roughly equidistant). K=64
  hotspot extraction + per-cell betweenness should saturate the
  receipt. Effort priority is **low**.
- **Anchor justification:** `07_negation_action_anchor.md` §16 — when
  `𝕀_{Π,G}` is near-uniform, the framework predicts small
  improvement from specialization; flag this as the lower-bound
  reference.
- **Closes:** A6.3 (random strategy module).
- **Strategy doc:** `docs/lorr/maps/random/02_strategy.md`.

### 3.6 City (`Boston_0_256.map`)

- **Topology:** 256 × 256, 47,768 free cells, 17,768 obstacles.
  Real-city street structure (Boston). Diameter ≈ 544.
- **Instance:** bos (3,600 tasks, 0.823).
- **Current score:** 0.823 — closest to leader (1.21× gap).
- **Target:** 0.92 (+0.097).
- **OPOCH technique:** city skeleton has high-betweenness avenues;
  A8 betweenness preprocessing flags these, A9 planner bias keeps
  agents on avenues rather than crossing through residential blocks.
- **Anchor justification:** `06_physics_information_matrix.md` §X.3
  — the throughput receipt's path family naturally aligns with the
  street skeleton because shortest paths concentrate on it.
- **Closes:** A6.4 (city strategy module).
- **Strategy doc:** `docs/lorr/maps/city/02_strategy.md`.

### 3.7 Game (`orz900d.map`)

- **Topology:** 656 × 1,491, 96,603 free cells, 881,493 obstacles
  (89% obstacle density!). Game-terrain irregular. Diameter ≈ 3,500.
- **Instance:** orz (2,803 tasks reported in dossier; 7,200 tasks
  per .tasks file — discrepancy noted).
- **Current score:** 0.776.
- **Target:** 0.85 (+0.074).
- **OPOCH technique:** with 89% obstacles, the free-cell graph is a
  sparse thread network. Connectivity-component-aware hotspot
  extraction: every connected component gets its own receipt, no
  cross-component pipelines. K-best within each component.
- **Anchor justification:** `02_engg_anchor.md` §3 — `Σ_Π = μT_G`
  is closed under the transition algebra; on a disconnected map,
  the transition algebra factors across components, so `𝕀_{Π,G}`
  is block-diagonal. Per-component receipts directly read the block
  structure.
- **Closes:** A6.6 (game_orz strategy module).
- **Strategy doc:** `docs/lorr/maps/game_orz/02_strategy.md`.

---

## §4. Audit register split

The current audit register has one A6 (in flight) plus a deferred A7
(iron deep-dive). Argue for splitting forward work into A6.1–A6.7,
**one per map**.

### Rationale

A single A6 entry conflates seven different strategy modules with
different priorities, different topologies, different score deltas,
and different agent-hour costs. Treating them as one item:

- hides priority (iron deserves a 🔴, random a 🟢; one item can't
  carry both);
- hides progress (we need to know which of the 7 modules has shipped);
- collapses into a single closing commit, defeating the audit log's
  granularity guarantee.

Per the "How to update this register" section in `05_audit_register.md`:
"if new gaps surface during the work, append them as fresh items
before opening the next item." The seven per-map specializations are
exactly that.

### Subitems (severity / current / target / DoD / module / dossier)

| # | Map | Sev | Current | Target | Δ | Owning Rust module | Owning dossier |
|---|---|:---:|---:|---:|---:|---|---|
| A6.1 | maze | 🟡 | 1.031 (sum) | 1.45 | +0.42 | `crates/lorr-adapter/src/strategies/maze.rs` | `docs/lorr/maps/maze/02_strategy.md` |
| A6.2 | room | 🟡 | 1.222 (sum) | 1.70 | +0.48 | `crates/lorr-adapter/src/strategies/room.rs` | `docs/lorr/maps/room/02_strategy.md` |
| A6.3 | random | 🟢 | 0.763 | 0.85 | +0.09 | `crates/lorr-adapter/src/strategies/random.rs` | `docs/lorr/maps/random/02_strategy.md` |
| A6.4 | city | 🟢 | 0.823 | 0.92 | +0.10 | `crates/lorr-adapter/src/strategies/city.rs` | `docs/lorr/maps/city/02_strategy.md` |
| A6.5 | fulfillment | 🟠 | 2.079 (sum) | 2.40 | +0.32 | `crates/lorr-adapter/src/strategies/fulfillment.rs` | `docs/lorr/maps/fulfillment/02_strategy.md` |
| A6.6 | game_orz | 🟡 | 0.776 | 0.85 | +0.07 | `crates/lorr-adapter/src/strategies/game_orz.rs` | `docs/lorr/maps/game_orz/02_strategy.md` |
| A6.7 | iron_harvest | 🔴 | 0.275 | 0.55 | **+0.275** | `crates/lorr-adapter/src/strategies/iron_harvest.rs` | `docs/lorr/maps/iron_harvest/02_strategy.md` |

**Sum of expected lifts (this plan, all 7 modules landed):** +1.745
on a 6.969 baseline → **8.71** projected next eval, before A8/A9/A10.
That target leaves room for measurement noise + virtual-best drift
(other teams improve too).

**Definition of done (per subitem):** the strategy module exists
under `crates/lorr-adapter/src/strategies/<map>.rs`, is exercised by a
test under `crates/lorr-adapter/tests/<map>_strategy.rs`, the dossier
is filed under `docs/lorr/maps/<map>/`, and the next leaderboard
submission's per-map score moves at least 50% of the way toward the
target listed above. (50% gates the close; 100% is the ambition.)

---

## §5. Cross-map learnings registry

The "save learnings across" half of the user's ambition needs a place
to live. Create `docs/lorr/maps/CROSS_MAP_LEARNINGS.md` with the
following skeleton.

### Columns / structure

```markdown
# CROSS_MAP_LEARNINGS.md

## Submission log

| Sub# | Commit | Date | Total | Per-map deltas vs prev | Notes |
|---|---|---|---:|---|---|
| #2 | f7257db | 2026-04-22 | 6.941 | (baseline) | default PIBT |
| #3 | fc0a449 | 2026-04-24 | 6.969 | warehouse +0.028; rest 0 | receipt-biased TaskScheduler, warehouse-only |
| #4 | … | … | … | … | per-map strategies (this plan, session +1) |

## Technique transfer matrix

Rows = OPOCH techniques; columns = the 7 maps. Cell values:
`+` (helps), `-` (hurts), `0` (neutral), `?` (untested).

| Technique | warehouse | iron | maze | room | random | city | game_orz |
|---|:-:|:-:|:-:|:-:|:-:|:-:|:-:|
| EmitterToService receipt | + | ? | 0 | 0 | 0 | 0 | 0 |
| AgentToTaskHotspot K=64 | 0 | + | + | + | + | + | + |
| K-best disjoint families | ? | + | + | + | ? | + | + |
| Betweenness rerank | ? | + | 0 | + | 0 | + | + |
| Per-region clustering | 0 | + | 0 | + | 0 | 0 | + |
| Geometric-bubble preemptive STOP | + | ? | + | + | 0 | + | ? |
| Receipt-aware planner (A9) | + | + | + | + | 0 | + | + |

## Per-map tunings

| Map | Constant | Value | Justification (cite dossier §) |
|---|---|---:|---|
| warehouse | scheduler bias weight | 1.5 | maps/fulfillment/02_strategy.md §3 |
| iron | hotspot K | 10000 | maps/iron_harvest/02_strategy.md §4 |
| maze | hotspot K | 8 | maps/maze/02_strategy.md §3 |
| … | … | … | … |

## Recurring failure modes

(Capture each failure mode + the map(s) it appeared on + the
mitigation. Examples to seed:)

- "K_hotspots > unique_agent_starts" → spurious zero-flow receipt;
  always check `K = min(requested_K, |unique_starts|)`.
  *(seen on: maze-A first attempt)*
- "Receipt produced on a disconnected component subset" → flow
  saturates to 0 on the cross-component edge.
  *(seen on: game_orz first attempt — fix: per-component receipt)*
- "Pipeline length exceeds H" → planner can't fit a single trip in
  the planning horizon; symptom is `numEntryTimeouts > 0`.
  *(seen on: iron — fix: cap pipeline length at H/2)*
```

The skeleton is a doc-only deliverable; the dossier agent fills the
per-map tunings rows as their files land. After ~4 submissions the
matrix should reveal which techniques are universal levers and which
are map-specific tunings — that is the cross-map learning the user
is asking for.

---

## §6. Sequencing — recommended next 5 sessions

Each session should target a clear leaderboard data point. Submission
attempts are **5 per day**, so plan for 1 evaluator submission per
session (the others are smoke runs).

1. **Now (this session, 2026-04-25):** per-map dossiers (parallel
   agent, files under `docs/lorr/maps/`) + strategy module scaffold
   (parallel agent, files under `crates/lorr-adapter/src/strategies/`)
   + 3 priority impls (warehouse / iron / maze — A6.5, A6.7, A6.1).
   **Submission #4.** Expected per-map: iron 0.275 → 0.40 (still
   2.5× behind, but real progress); fulfill-* slight tightening
   (+0.03 each); maze marginal (78-task volume bounds the absolute
   gain). Total: 6.969 → ~7.20 (+0.23).
2. **Session +1 (2026-04-26):** stub strategy module fills (room,
   random, city, game_orz — A6.2/3/4/6). Less leverage individually
   but covers the remaining 4 maps. **Submission #5.** Expected:
   ~7.20 → ~7.45 (+0.25).
3. **Session +2 (2026-04-27 or 28):** **A8** — exploit the 30-min
   preprocessing window. Per-map all-pairs distance matrix (sparse),
   K-best disjoint families (K=10), betweenness rank. The cache feeds
   into A9 + A10 next session. No submission this session; preprocessing
   landing is verified via local smoke runs.
4. **Session +3:** **A9** (receipt-aware MAPFPlanner.cpp) +
   **A10** (Executor.cpp preemption) in parallel. A9 uses the A8
   cache to bias path search toward receipt pipelines; A10 uses the
   geometric-bubble predicate (B1, closed in `bc8baae`) for
   preemptive STOP. **Submission #6.** Expected: ~7.45 → ~8.20
   (+0.75 — A9 is the bigger lever per
   `docs/lorr/07_evaluation_environment_and_scoring.md` §6).
5. **Session +4:** **A2.2** — full Dantzig-Wolfe substrate solve
   (the principled finish per `02_engg_anchor.md` §12). Highest
   implementation risk; only attempt after A8/A9/A10 plateau.

### ROI estimate per session

| Session | Effort (agent-hrs) | Expected Δ score | Δ / hour |
|---|---:|---:|---:|
| Now | 4 | +0.23 | 0.058 |
| +1 | 3 | +0.25 | 0.083 |
| +2 (A8) | 6 | 0 (enables +3) | — (enabling work) |
| +3 (A9+A10) | 8 | +0.75 | 0.094 |
| +4 (A2.2) | 24 | +0.4 (uncertain) | 0.017 |

Session +3 has the highest direct score-per-hour ratio. Session +1
has the cleanest enabling-to-direct pipeline (3 maps stubbed → 4
maps cleared in 3 hours). Session +4 has the highest total potential
but the longest tail risk; defer until A8/A9/A10 cap their gains.

---

## §7. Forbidden moves (per `CLAUDE.md` §4 reread)

The eight rules in `CLAUDE.md` §4 apply **per map**, not just
globally:

1. **No derived quantity that is not a function of `Σ_Π` or
   `Q_{Π,G}`.** Per-map specifics: every per-map tuning constant
   (e.g. `hotspot_K = 64`) must be derivable from the packet's
   own structure (e.g. `K = min(requested_K, |unique_starts|)`).
   Hand-set magic numbers without a derivation in the dossier are
   sidecar features and must be removed.
2. **No hand-designed quotient.** Per-map specifics: do **not** pick
   task hotspots arbitrarily. Extract them from the `.tasks` file via
   `closure_receipt::extract_pipeline_endpoints` (per
   `docs/lorr/runs/per_map_analysis.md` §"Top-10 first-errand cells
   per map"). The per-map dossiers must record the empirical
   distribution; the code must read it from the live `.tasks` at
   adapter init time.
3. **No per-domain code inside kernel modules.** Per-map specifics:
   strategy modules live under `crates/lorr-adapter/src/strategies/`,
   never under `crates/kernel-core/`. The kernel doesn't know what
   "iron_harvest" is; the adapter does.
4. **No opaque or heuristic receipts.** Per-map receipts must each
   carry a `MapClosureReceipt` with constructive paths +
   pigeon-hole upper-bound cut + replay verification (per
   `05_audit_register.md` A2.2-receipt). A receipt that only stores
   "biased weights" is not a receipt — it's a sidecar.
5. **No "search heuristic" framing in doc comments.** Per-map
   specifics: per-map `02_strategy.md` files must say "decode the
   `(E_map, S_map)` structure" / "expose the per-map information
   matrix" / "read out the disjoint pipeline family", never "search
   for good paths" or "find good hotspots".
6. **No silent field-ordering / endianness dependencies.** Per-map
   specifics: every per-map receipt's `canonical_serialize()` must
   be deterministic across runs and machines, including the path
   ordering (sort paths by lex order, not insertion order — flow
   algorithms produce nondeterministic orderings without this).
7. **No optimization claim without an upper-bound certificate.**
   Per-map specifics: every receipt's `upper_cut` field must include
   the pigeon-hole cut for the map's specific `(|E_map|, T_map)`. A
   per-map result of "we hit 95% throughput on iron" without a
   per-map upper bound is incomplete.
8. **Doc comments NEVER say "compute the answer".** Per-map specifics:
   every per-map tuning constant in the strategy module must cite
   the dossier section that derived it. Form:
   `/// per docs/lorr/maps/<map>/02_strategy.md §N: K=<value> because <reason>`.

If the parallel agents produce code or docs that violate any of
these rules per-map, flag in code review and revert.

---

## §8. Pointers

- **Per-map dossiers (parallel agent):** `docs/lorr/maps/{warehouse,
  iron_harvest, maze, room, random, city, game_orz}/02_strategy.md`.
- **Per-map Rust strategy modules (parallel agent):**
  `crates/lorr-adapter/src/strategies/{warehouse, iron_harvest, maze,
  room, random, city, game_orz}.rs`.
- **Cross-map learnings registry:**
  `docs/lorr/maps/CROSS_MAP_LEARNINGS.md` (skeleton in §5 above —
  parallel agent will start populating from session +1).
- **Per-map analysis input data:**
  `docs/lorr/runs/per_map_analysis.md`.
- **Audit register:** `docs/lorr/05_audit_register.md` §A6.1–§A6.7
  (this plan's commit splits A6 into the seven subitems).
- **Eval env + scoring:**
  `docs/lorr/07_evaluation_environment_and_scoring.md`.
- **Anchors:** `docs/anchors/{05,06,07}*.md`.
