# COMPARE_executor.md — RUN 9 knowledge base (LoRR 2026 Execution track)

Written 12 Jul 2026 (RUN 9 opening research). Sources: Start-Kit code read verbatim
(default_executor.cpp, Executor.h, Simulator.cpp, ActionModel.cpp, States/Delay/Counter.h,
driver.cpp), Run-8 ledger (LOOP.md), literature survey (section 5).

The Execution track submits ONLY the executor. Fixed reference planner (kit
Traffic-Flow-Guided PIBT) + fixed reference scheduler. Actuator = per-tick
GO/STOP per agent + staging in `process_new_plan`. Objective = throughput;
any ActionModel error invalidates the run, so correctness dominates.

---

## 1. Ground truth: the simulator's tick pipeline (Simulator.cpp / ActionModel.cpp)

This section is the correctness bible. Every idea must be argued against THIS
order of operations, not against an abstract MAPF model.

### 1.1 Per-tick order inside `Simulator::move()` (Simulator.cpp:127-223)

1. `executor->next_command()` — we compute GO/STOP for all agents. We see
   `env->system_states` = state as of END of previous tick, including
   `delay.inDelay` **as of the previous tick**.
2. `simulate_delay()` — the delay generator advances ONE tick: active delays
   decrement (an inDelay=true agent can become free HERE, after our decision),
   and NEW delays can start (a free agent can freeze HERE, after our decision).
3. Command application: GO → front of `staged_actions[i]`; STOP → W.
   **`inDelay` forces W regardless of our command** (Simulator.cpp:174-178).
4. `model->step()` — ActionModelWithRotate resolves all requested motions.
5. Staged-action pop: front action removed iff location or orientation changed,
   or a staged W was consumed.

Consequences (the two delay races, named for reuse below):
- **RACE-EXPIRE**: an agent we observed as inDelay may move THIS tick — but
  ONLY if we gave it GO. If we command STOP, the simulator honors STOP
  unconditionally. => Delay expiry is only dangerous when the delayed agent
  holds a stale GO. The executor fully controls this.
- **RACE-ONSET**: an agent we gave GO may be freshly frozen this tick and
  execute W instead. Freezing is always the safe direction under a
  wait-preserving order policy (a W never violates a visiting order), BUT it
  matters geometrically: a W issued/forced mid-FW **pauses the robot mid-edge**
  (box frozen partway between two cells).

### 1.2 Multi-tick actions and geometry (ActionModel.cpp)

- Every action takes `max_counter` ticks (env->max_counter, **global and
  uniform for all agents**, 3-10). `result_state`: once an action started
  (counter.count > 0), W pauses it; any GO **continues the in-progress action**
  (you cannot switch actions mid-flight). `location`/`orientation` update only
  on the completing tick.
- Physical position (`get_real_locations`): mid-FW agent sits at
  cell + (count/maxCount) along its heading. **Rotations stay in-cell.** So an
  agent's box can straddle two cells for up to maxCount-1 ticks — and a delayed
  agent can be frozen mid-edge for up to 200 ticks.
- Collision = strict overlap of swept axis-aligned boxes of side `_agent_size`
  (default 1.0 from problem JSON `agentSize`; competition may use <1.0), with
  epsilon tolerance: **touching is legal** (`moving_boxes_collide` uses open
  intervals; sanity check uses `_overlap_eps`).
  - Same-axis, same-direction followers with frac gap >= 0 never collide even
    at size 1.0 (boxes touch at gap 0). This is load-bearing for idea E1.
  - Perpendicular entry into a cell requires the occupant's frac >= size before
    the entrant's box fits; at size 1.0 that means full vacate (no headroom).
- **Errors are demotions, not crashes**: `step()` runs a recursive directional
  dependency resolution; an unsafe requested motion is demoted to W and an
  error is logged in `model->errors` ("Agent waits instead of F: ...",
  occupancy-chain cycles, physical-dependency cycles). These logged errors are
  what invalidated SES v1 (the "107 planner errors"). Zero-error is the bar;
  the sim surviving is irrelevant.

### 1.3 What the executor can observe and do

- Observe (SharedEnv): `system_states` (location, orientation, counter.count/
  maxCount, current_action, delay.inDelay — a BOOL only; minDelay/maxDelay are
  the distribution's config bounds, not remaining time), `staged_actions`,
  `curr_states`/`start_states` = predicted states, timestep, map.
- Act: (a) `process_new_plan`: choose how much of the plan to stage — validated
  only as "staged must be a PREFIX of previous-staged + new plan actions, per
  agent, W/NA stripped" (Simulator.cpp:47-86). Internal structures (the TPG)
  are entirely ours. (b) `next_command`: GO/STOP per agent.
- Timeouts: overruns in either call convert to forced all-wait ticks (and
  `simulate_delay` keeps ticking during forced waits) — a slow executor
  directly burns throughput.
- Traffic-flow infra: `flow_view()` + LTM live in default_planner code compiled
  into the same binary; the reference planner populates flow structures
  in-process, so the executor can read them (verify linkage at C1 impl time).

---

## 2. The incumbent: reference executor anatomy (default_executor.cpp)

### 2.1 `execute_process_new_plan` (staging) — lines 33-189

1. Appends up to `window_size` plan steps per agent to `staged_actions`
   (window = min_planner_communication_time / (action_time*max_counter) + 1),
   pushing each FW's target cell onto `tpg[cell]` (a per-cell FIFO list of
   agent ids = visiting order). W/NA are NOT staged.
2. Runs a **no-delay MCP simulation** of the staged window (unit-cost steps,
   rotations always succeed, FW succeeds iff agent is front of target cell's
   queue), rebuilding a fresh `temp_tpg` from the simulated visit order.
3. **Truncates** each agent's staged actions to what the no-delay simulation
   executed inside the window (`resize(action_index[i])`), returns the
   simulated end states as `predicted_states` (what the planner will plan
   from next episode).

Notes / slack:
- The visiting orders are whatever the synchronous no-delay simulation
  produced — i.e., the plan's timing decides who yields at every shared cell.
  No cost model, no congestion input, no delay-awareness. Any acyclic
  reordering consistent with per-agent action sequences is equally legal.
- Truncation means that under heavy delays agents can exhaust their staged
  buffer and idle until the next planning episode (starvation cliff).
- First-execution quirk: initial occupancy inserted only if the cell key is
  absent (line 45) — benign since starts are unique.

### 2.2 `execute_next_command` + `mcp()` (per-tick) — lines 191-218, 349-407

1. Tick-start bookkeeping: for each agent whose observed `location` changed,
   pop it from `tpg[previous_location]` (the occupant of a cell is always that
   cell's queue front; pop-on-departure).
2. Per agent `mcp(i)`:
   - no staged actions → STOP;
   - front staged action is CR/CCR/W → GO (rotations/waits unconditional);
   - front is FW → GO iff `tpg[next_cell]` is empty or i is its front, else
     STOP (plus the default-off LORR_SES bypass, §3).

This is exactly MCP (Ma/Kumar/Koenig 2017): preserve the planned visiting
order at every cell; an agent enters a cell only when every earlier visitor
has come and gone. Guarantees: collision-free and deadlock-free for any delay
pattern, because the TPG of a valid synchronous plan is acyclic and orders are
never changed. Cost: O(agents) per tick. It is zero-error in all Run-8 logs.

### 2.3 Where the incumbent's slack is (quantified)

- **S1 — full-vacate headway (the big one).** Follower B may start FW into
  cell c only after predecessor A's `location` has left c AND the pop was
  observed (one tick lag). A convoy member therefore enters a cell every
  ~2*maxCount+1 ticks, while geometry legally admits same-axis following at
  ~1-2 tick headway (§1.2). Corridors run at ~half physical capacity; the gap
  scales with max_counter (3-10).
- **S2 — no delay reaction.** A frozen queue-front (up to 200 ticks) stalls
  every later visitor of every cell on its remaining staged path, even
  visitors whose crossing provably cannot conflict (classic MCP conservatism;
  this is what SES/BTPG attack).
- **S3 — arbitrary yield orders.** Staging fixes who-yields from plan timing
  alone; congestion (flow_view/LTM) and delay statistics are ignored.
- **S4 — starvation cliff.** Truncation (§2.1.3) + delays → empty staged
  buffers → forced idling until next plan sync.
- **S5 — observation lags.** Pop-on-departure is observed one tick late;
  decisions use last-tick state. Small but nonzero; bounded, not fixable
  without prediction (counter arithmetic predicts completions exactly).

---

## 3. Autopsy: SES v1/v2 (`LORR_SES`, default_executor.cpp:220-347, OFF by default)

Mechanism: when FW-blocked and the queue front `j` of the contested cell has
`delay.inDelay`, the immediate follower `i` may overtake: flip i before j at
every shared cell on i's remaining staged path (partial-order switch, cf.
Switchable Edge Search), guard checks, then GO. History: v1 = 107 errors on
IRON-07; v2 added "deny if j is adjacent AND facing the contested cell" → 22
errors. Rejected.

Root causes found in this re-read — three distinct defects, all fixable:

- **D1 (structural, the killer): flip interleaved with command issuance.**
  `mcp()` runs per agent in index order and mutates `tpg` mid-loop. Any agent
  processed BEFORE the bypasser already holds a GO computed from the pre-flip
  order. Concretely: delayed j (index < i) is front of some downstream flipped
  cell d and adjacent to it; j's own mcp() call granted GO (mcp never consults
  the agent's own inDelay — the simulator's W-override is what holds delayed
  agents). i then flips d. simulate_delay() expires j's delay post-decision →
  j moves on the stale GO while the flipped order says i precedes it →
  demotion errors now or a poisoned queue that collides ticks later. The v2
  guard checked only the contested cell, not downstream flipped cells, so 22
  residual errors are exactly the downstream variant.
- **D2: rollback corrupts third parties.** The undo path removes i and
  reinserts it "right after j's first occurrence" — for a queue [j,k,i], flip
  → [i,j,k], rollback → [j,i,k]: an UNVERIFIED i-before-k swap survives.
  Silent order corruption breaks the occupant-is-front invariant later.
- **D3: acyclicity check is a heuristic.** Chasing a single-successor
  waits-for chain (64 hops) does not cover branching wait structures; a missed
  cycle = deadlock (stall, throughput collapse) even when no collision fires.

Salvageability: YES — D1 dies by construction with a **two-phase tick**:
phase A commit all order changes; phase B derive EVERY agent's GO/STOP from
the final TPG. Then a demoted j holds STOP, and STOP is honored by the
simulator even if j's delay expired this tick (§1.1 RACE-EXPIRE). The safety
of a flip then never depends on `inDelay` (which is only a desirability hint);
it depends only on the invariant "every GO issued this tick is front of its
target cell's queue in the FINAL order". D2 is a bookkeeping fix (positional
undo log). D3 needs a real bounded cycle check or BTPG-style precomputed
switchable pairs (§7, E2/E3).

---

## 4. Literature (survey, web-verified 12 Jul 2026)

### 4.1 MCP — Ma, Kumar, Koenig, "MAPF with Delay Probabilities", AAAI 2017
- MAPF-DP: per-step delay prob; valid plan must be collision-free AND 1-robust
  (follower enters a cell >= 1 step after previous occupant left).
- MCP policy: extract per-location total visiting orders from the plan;
  agent enters v only when all earlier visitors have LEFT v. Provably
  collision- and deadlock-free for ANY delay realization; O(1)/agent/tick.
- Slack: orders frozen at plan time — a 200-tick-frozen front stalls all later
  visitors even when a swap is safe. Paper's rule is event-based; the same-tick
  race is an implementation concern it never faces (sequential simulator).
- This IS the reference executor (§2.2 matches it exactly).

### 4.2 Switchable Edge Search — Feng, Paul, Chen, Li, ICAPS 2024 (arXiv:2403.18145)
- Switchable TPG: type-2 (inter-agent) edges can be fixed or REVERSED
  (reversing (v^j_{s+1}->v^i_k) yields (v^i_{k+1}->v^j_s)); already-executed
  edges are never switchable. Delay of known duration D modeled as D dummy
  vertices.
- A*-style branch and bound over STPGs; prune cyclic children (cycle =
  deadlock); admissible heuristic from the reduced TPG. GSES (graph/longest-
  path) faster than ESES; optimal (min sum-of-costs acyclic TPG); anytime via
  greedy cutoff. <1s small/medium instances.
- Speedups: Jiang, Lin, Li, AAAI 2025 (arXiv:2412.15908) — stronger
  heuristics, **edge grouping** (all type-2 edges between the same agent pair
  along a corridor flip together), prioritized branching, incremental impl;
  up to 30x.
- Caveats for LoRR: assumes delay duration is KNOWN (we only see an inDelay
  bool); one-shot re-solve per delay event (we get streams of events);
  unit-cost vertices (weight edges by action durations — longest-path
  machinery carries over).

### 4.3 BTPG — Su, Veerapaneni, Li, AAAI 2024 (arXiv:2401.00315); BTPG-max 2025 (arXiv:2508.04849)
- Offline, convert selected type-2 edges into **bidirectional pairs**; at run
  time the passing order resolves first-come-first-served — no online search,
  the delay realization itself decides. Valid BTPG (all cycles are provably
  non-manifesting) + FCFS => collision- and deadlock-free.
- BTPG-n / BTPG-o are anytime (any accepted subset of bi-pairs is valid);
  8-20% median reduction of unnecessary waits vs MCP, up to 64%. BTPG-max
  (2025): complete non-deadlock-cycle characterization + edge grouping,
  3-5x more bi-pairs, mean 8.9-40% improvement.
- Caveat flagged in survey: FCFS "arrives first" is ambiguous when two agents
  become ready in the SAME tick (delay expiry!) — needs deterministic
  tick-atomic tie-breaking, and with multi-tick actions "first" must mean
  "commits the entering action first", not cell arrival. Our two-phase
  STOP-dominance construction (§3) is precisely the required semantics.

### 4.4 k-robust / p-robust planning — Atzmon et al., AAMAS/SoCS 2018, ICAPS 2020
- k-robust: plan survives up to k delays per agent (constraint over [t,t+k]);
  MCP's validity precondition is the k=1 case. p-robust: plan succeeds w.p.
  >= p under a delay model.
- Transfer (we cannot replan): probability-weighted ranking of WHICH orders to
  flip; optional k-style extra holdback at high-delay-traffic cells (throughput
  trade, likely negative here — reference plans are already 1-robust).

### 4.5 ADG line — Hoenig et al. RA-L 2019; MAPF-POST ICAPS 2016; SADG Berndt et al. T-RO 2023
- **ADG**: compile plan to an Action Dependency Graph — vertices are ACTIONS
  with durations; an agent starts an action when all in-edges (predecessor
  actions committed/completed) are satisfied. Industrial phrasing of MCP that
  natively handles multi-tick actions and rotation-as-action; deployed on
  100s of warehouse robots. Cleanest formal frame for LoRR's counter
  semantics: "committed at tick boundary" resolves mid-action ambiguity.
- **MAPF-POST**: TPG -> Simple Temporal Network with velocity-bounded arc
  durations and a guaranteed safety distance; polynomial. Reschedules SPEEDS,
  not orders (its actuator is richer than GO/STOP; its safety-distance
  reasoning parallels our box-frac arithmetic in E1).
- **SADG**: switchable ADG, receding-horizon MILP re-ordering under observed
  delays, provably preserves collision/deadlock-freedom. Best published
  template for persistent delay STREAMS (vs SES's one-shot). Also: "Should I
  Replan?" (arXiv 2026) — learned trigger for when re-ordering pays.

### 4.6 Causal-PIBT / time-independent execution — Okumura et al., AAAI 2021
- Clockless transition system; priority inheritance with backtracking;
  guarantees reachability under arbitrary delays. Mostly inapplicable (it may
  reroute = banned), but its event-driven formalization sidesteps same-tick
  races by construction, and priority inheritance is a candidate yield rule.

### 4.7 Traffic flow at execution time — GAP
- Planning-time congestion art is rich (Chen et al. AAAI 2024 traffic flow;
  GGO/online guidance graphs 2024-26). The survey found **no published work
  using live congestion/flow to choose yielding priorities in a fixed-plan
  executor** — SES uses cost lower bounds, BTPG uses FCFS. Congestion-aware
  tie-breaking/flip-ranking (our E2/E4) is an open, publishable corner and a
  competitive differentiator.

---

## 5. LoRR prior art

- 2023 season: planning tracks only (winner Pikachu — guidance-graph WPPL).
- 2024 season: planning / scheduling / combined / line honours — **no
  execution track**; the simulator executed returned actions directly.
- **2026 is the FIRST edition with an executor submission** (verified against
  the competition site, AAMAS 2026 page, and Start-Kit v3.1.0 changelog:
  "Added support for the Execution component", executor-driven flow, $2,500
  Execution prize). Evaluation_Environment.md lists executor-track no-touch
  files: inc/Executor.h, src/Executor.cpp, inc/Plan.h — our surface is
  default_planner/default_executor.cpp (where SES v1 already lives).
- Consequence: **no prior winners' executor code exists to mine.** The only
  incumbents are the kit's MCP reference (§2) and the academic SES/BTPG/SADG
  code. The Code-Archive is planner-side only. First-mover edge: the field's
  baseline is the stock MCP; every point of §2.3 slack we close is
  differentiation.

---

## 6. Opportunity map — where classical execution theory mismatches LoRR 2026

Classical TPG/MCP/SES/BTPG assume: unit-cost synchronous steps, no
orientation, point/vertex conflicts, delay = "skip a step then resume",
decisions and delays on the same clock. LoRR 2026 breaks all five; each break
is headroom:

| Mismatch | Classical assumption | LoRR reality | Exploit |
|---|---|---|---|
| Sub-action time | move is atomic | FW = maxCount ticks, frac position known exactly (counter.count) | Pipelined following at tick headway instead of action headway (E1); exact earliest-entry lower bounds for overtake safety (E2) |
| Geometry | vertex/edge conflicts | strict-overlap boxes, touching legal, size may be <1 | Same-axis co-occupation of a cell during handover (E1); perpendicular margins when size<1 |
| Orientation | none | CR/CCR cost full actions; entering a cell needs facing | An agent not facing a cell needs >= 2*maxCount ticks to enter it — a large, provable safety window for order flips (E2); predecessor-rotating detection gates E1 |
| Delay model | delay visible on the plan clock | inDelay is a stale bool; expiry/onset happen AFTER our decision inside the same tick | Never use inDelay for safety, only desirability; safety from STOP-dominance (we control the stale-GO channel) + physical reachability bounds (E1/E2) |
| Yield orders | fixed by plan / optimized offline per delay | fixed by no-delay sim timing, congestion ignored | Staging-time order optimization with flow_view/LTM under a full time budget, zero per-tick risk (E4) |

Additional structural facts that shape ideas: errors are demotions logged per
event (zero tolerance); executor timeouts convert to forced waits (per-tick
budget is real); max_counter uniform => all frac arithmetic is exact integer
tick counts; no rerouting => corridor overtakes are impossible, so delay
bypass value concentrates at intersections/diverging paths.

---

## 7. Idea queue (ranked; full arguments)

### E1 — TAILGATE: counter-aware pipelined following  [RECOMMENDED CYCLE-1]
- **Mechanism.** New GO rule for an FW-blocked agent B whose contested cell c
  has queue [A, B, ...] with A = current occupant, A mid-FW OUT of c
  (system_states[A].location == c, current_action == FW), A's exit direction
  == B's entry direction (same axis, same sign; B's entry edge is c's opposite
  edge). Grant B GO iff `fracB_next <= fracA_now`, i.e.
  (B.count+1)/maxCount <= A.count/maxCount — B's box next tick never passes
  A's box now. Everything else unchanged (no TPG mutation, B stays second in
  the queue; orders and pops proceed as stock).
- **Fusion.** tick (counter arithmetic is the whole mechanism) + geometry
  (epsilon-touching semantics) + rotate (a rotating/parked predecessor has no
  exit frac → rule silently degenerates to stock MCP).
- **Why it beats the incumbent.** Kills slack S1: convoy cell-entry period
  drops from ~2*maxCount+1 ticks toward ~maxCount+2; corridors and convoy
  chains (warehouse aisles, city arterials) approach physical capacity. Also
  speeds post-delay recovery (a resumed convoy re-pipelines instead of
  re-serializing). Gain scales with max_counter (3-10) and congestion.
- **Correctness.** Invariant re-derived from observed state EVERY tick; no
  persisted decisions. Worst cases: (a) A freezes post-decision (RACE-ONSET):
  B advances one tick to fracB = fracA — boxes touch, legal; next tick rule
  yields STOP, B pauses mid-edge (legal). (b) A's GO demoted by the model
  (blocked ahead): same as freeze. (c) A resumes/advances: gap only grows.
  (d) B freezes: pauses mid-edge, trivially safe. B completes entry strictly
  after A completes exit (fracB < fracA throughout... equality only when both
  stopped), so pop-order bookkeeping (occupant-is-front, pop-on-departure) is
  preserved and the debug asserts hold. inDelay is never consulted → immune to
  both races by construction. No order changes → TPG acyclicity untouched → no
  new deadlock surface. B's swept motion never strictly overlaps A's wait-box
  (open intervals + eps) → zero demotion errors even under adversarial timing.
- **Cost.** O(1) per blocked agent per tick (a few integer compares), no new
  state. Fully parallelizable. Escape hatch: env `LORR_TG` default off →
  byte-identical stock path.
- **Honest EV.** High on corridor/convoy-dominated maps (warehouse, dense
  city): local corridor throughput up to ~2x; global throughput +5-20% where
  congestion dominates; ~0 on sparse maps or task-starved regimes (planner/
  scheduler bound). Best correctness-risk/reward in the queue.

### E2 — SES-2P: two-phase switchable overtake (SES v3, salvage of v1)
- **Mechanism.** Restructure `execute_next_command` into: phase A — update
  pops; evaluate overtake candidates (blocked follower, queue-front j with
  inDelay hint) and commit flips with (i) positional-undo rollback (fix D2),
  (ii) reachability guard extended to ALL flipped cells: deny unless j needs
  >= 2 actions to enter each flipped cell (not adjacent+facing, or mid-action
  with a different in-progress action — orientation makes most followers
  provably >= 2*maxCount ticks away), (iii) bounded DFS cycle check on the
  staged window (fix D3). Phase B — derive every agent's GO/STOP from the
  final TPG (fix D1).
- **Fusion.** tick (counter-exact reachability lower bounds are the guard) +
  rotate (facing requirement powers the bounds) + traffic-flow (optional:
  prefer bypasses that unblock high-flow chains; pure desirability, zero
  safety role).
- **Why it beats the incumbent.** Kills slack S2 at intersections: a
  200-tick-frozen agent no longer serializes every crossing flow behind its
  reservation. Stock MCP loses O(delay_len * crossing_traffic) per event.
- **Correctness.** RACE-EXPIRE closed structurally: after phase A, the flipped
  j is no longer front anywhere it matters, so phase B gives j STOP, and STOP
  is simulator-honored even if the delay expired this tick (§1.1). No stale
  GO can exist because NO commands exist until all flips are final. RACE-ONSET
  safe as always (forced W preserves orders). Deadlock: DFS on the switched
  TPG restricted to staged windows (bounded by window * queue length); reject
  on any cycle. Residual risk = implementation complexity of the cycle check —
  gate with error-zero A/B on a delay-stress suite before promotion.
- **Cost.** Phase B is stock-cost. Phase A: only triggered per blocked-with-
  delayed-front pair; each check bounded by staged window; worst case bursts
  when many delays coincide — cap flips per tick to bound wall time.
- **Honest EV.** Medium-high, concentrated on high-delay-rate configs and
  intersection-rich maps; near zero at low delay rates. Sequencing: land AFTER
  E1 (independent code paths, compounding gains).

### E3 — BTPG-STAGE: precomputed bidirectional pairs, cheap per-tick choice
- **Mechanism.** At `process_new_plan` (large, once-per-episode budget),
  analyze the staged TPG and precompute provably-safe switchable pairs
  (BTPG bidirectional pairs, AAAI 2024; use BTPG-max's non-deadlock-cycle
  characterization + edge grouping for corridors, anytime cutoff). Per tick,
  unresolved pairs resolve first-come-first-served where "first" = commits
  the entering action first, with a deterministic tick-atomic tie-break
  (the survey's flagged FCFS ambiguity — our two-phase STOP-dominance
  semantics is exactly the required resolution), then phase-B command
  derivation as in E2.
- **Fusion.** tick (readiness ETAs) + rotate (ETA includes turn actions) +
  flow (tie-breaking by congestion).
- **Why over E2.** Moves ALL expensive reasoning off the per-tick path; per-
  tick is O(active pairs). Handles delay onsets symmetrically (any pair
  resolves to whoever is actually ready), not just observed inDelay fronts.
- **Correctness.** Pair safety proven at staging on the full staged TPG
  (anytime: stop analysis at budget, unanalyzed pairs stay fixed = stock).
  Same STOP-dominance argument per tick. Deadlock-freedom from pair
  construction, not per-tick search.
- **Cost.** Staging-time O(pairs * window) with an anytime cutoff; per-tick
  O(agents + pairs).
- **Honest EV.** Highest ceiling of the order-switching family, but largest
  implementation; do E2 first to validate the two-phase skeleton, promote to
  E3 if E2 shows delay-config gains but per-tick cost or missed switches bite.

### E4 — FLOWSTAGE: congestion-informed yield orders at staging
- **Mechanism.** In `process_new_plan`, after building the windowed TPG, apply
  bounded local reorderings (same switchable-pair machinery as E3, or simple
  chain-priority: order contested cells by flow_view/LTM pressure of the
  passing chain — let the congested artery stream, side traffic yields) before
  freezing the episode's orders. Zero runtime decisions change.
- **Fusion.** traffic-flow (primary) + rotate (chain crossing cost includes
  turns).
- **Why it beats the incumbent.** Kills slack S3: stock orders are plan-timing
  accidents; batching same-direction crossings reduces alternation overhead
  (each alternation at an intersection costs ~2*maxCount+1 ticks of handover).
- **Correctness.** Decided at staging with NO delay dependence; any acyclic
  order consistent with per-agent sequences is exactly as safe as stock (same
  MCP theorem). Cycle check per reorder, staging budget. Effectively risk-free
  at tick time.
- **Cost.** Staging-only; per-tick unchanged.
- **Honest EV.** Medium, speculative sizing — alternation overhead is real but
  scattered; expect +2-8% on intersection-dense maps. Cheap to test since the
  benchmark exists before implementation.

### E5 — DEEPSTAGE: stage past the no-delay window (anti-starvation)
- **Mechanism.** Keep windowed truncation for `predicted_states` (planner
  contract untouched) but stage K extra plan steps into `staged_actions` and
  extend TPG queues accordingly (prefix-validation legal, §1.3). Agents never
  idle on an empty buffer while delayed peers lag.
- **Fusion.** tick (buffer sized in delay-ticks, e.g. K ~ mean delay/action
  ticks).
- **Why.** Kills slack S4 under heavy delays. Tension: planner replans from
  predicted states; deeper staged backlog = planner reacting later to reality
  — measure, don't assume.
- **Correctness.** Pure MCP on a longer window: same theorem, zero new
  surface. The single safest change possible.
- **Cost.** Slightly longer queues; O(K) staging.
- **Honest EV.** Low-medium; a one-day A/B. Good throwaway calibration lever
  for the benchmark (its response curve also measures how delay-bound each
  config is).

### Rejected / non-ideas
- Corridor overtake of frozen agents: impossible without rerouting (frozen
  body physically blocks the only path); SES value is intersections only.
- Pre-rotation while blocked (turn toward the NEXT move during a stop):
  requires emitting actions out of staged order — illegal under prefix
  validation (GO executes the front staged action, period).
- Any policy reading `inDelay` as a safety predicate: dead on arrival
  (RACE-EXPIRE); hint only.

---

## 8. What the benchmark must stress (feeds RUN-9 benchmark design)

| Axis | Why | Settings |
|---|---|---|
| Delay rate x duration | E2/E3 value ∝ delay mass; E1 recovery value too | off / low / high Bernoulli p; durations spanning 1-200 (short-many vs long-few) |
| max_counter | E1 gain and E2 safety windows scale with it | 3, 5, 10 |
| Map family | E1 wants corridors/convoys; E2/E4 want intersections | warehouse (aisles), city (arterials/junctions), random, maze; include IRON-07 (the SES killer instance) as permanent regression |
| Density | all congestion ideas need queueing to exist | sparse / mid / near-gridlock team sizes |
| agentSize | <1.0 unlocks perpendicular margins (E1 extension) | 1.0 and one <1.0 config if competition uses it |
| Horizon | starvation (E5) and long-delay effects need room | >= 3000 steps on signal maps |
| Error accounting | correctness bar | assert errors == 0 in every arm; any error = auto-reject of the arm |
| Metrics beyond throughput | mechanism gates | convoy headway distribution (E1), blocked-behind-delayed tick count (E2), staged-buffer-empty ticks (E5), per-tick executor wall time vs budget |

Methodology unchanged from Run 7/8: every change behind a default-off env
flag, byte-identical off-path, mechanism gate before A/B, paired same-session
draws, LOOP.md ledger.
