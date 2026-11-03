# iter1 / focus B — collect-side SIGNAL & WEIGHTING for DHM-steering heatmap

Goal: max `finished` on dense (RANDOM: maze/room/rand A-D) + fulfill-A/B (WAREHOUSE),
10k ticks. Baseline = flagship WITH `--guidances ENABLE` (GG-guided graph) + congestion
heatmap → DHM (congestion-Dijkstra REPLACE) on top.

## Code facts verified (NOT comments — kDefaults + bodies)

- **Shipped baseline is PRESENCE, not WAIT.** kDefaults config.hpp:1397 `stuck_signal_mode=1u`
  (PRESENCE). Comment at :435 says "0 WAIT (default)" — **comment is stale/lies**, kDefaults
  wins. Also `stuck_norm_mode=2u` MAXNORM (:1405), `stuck_post_compress=true` (:1408),
  `stuck_lambda=3` additive (:1389), `dijkstra_lambda=6` REPLACE (:1422). BOTH the additive
  stuck penalty AND the DHM read the SAME `get_movement_heatmap()` — one signal, two consumers.
- **DHM is MAXNORM-only.** dynamic_heuristic_matrix.cpp:223-233: `field_max=heatmap.read_max()`;
  `norm = heatmap.get(cell) * (1/field_max)` ∈[0,1]; `penalty=round(λ·norm·scale)`. ⇒ **only the
  RELATIVE SHAPE of the heatmap drives DHM. Absolute peak/total is normalized away.** A signal
  that doubles every cell uniformly = identical DHM. What matters: *contrast* between jam cells
  and free cells. This reframes every idea below: we want to AMPLIFY the hot/cold contrast at true
  jams, not just "add more weight."
- Additive stuck is ALSO MAXNORM (`stuck_norm_mode=2`) ⇒ same relative-shape sensitivity.
- Collector loop executor_dispatch.cpp:539-593. Per active agent `i`: `s=env->system_states[i]`,
  fields `s.location`(0-based int, <0 skip), `s.orientation`, `s.counter.count`,
  `s.delay.inDelay`(skip if true). Also `s.current_action` (Action enum) — currently UNUSED.
  No goal/task (curr_task_schedule/goal_locations empty on exec_env — confirmed comment :422).
- `emit(loc, w)` (:487) writes cell + (if `radius>=1`) 4 orthogonal FREE neighbors ×`radius_falloff`,
  via `heatmap.accumulate(cell, w, add_mode, cap)` (SUM/MAX + saturation).
- **streak escalation is WAIT-only.** :573-583 — `streak_scale` multiplier lives strictly inside
  `signal_mode==0` && `loc_same&&ori_same&&counter_same`. PRESENCE (:553-556) and MOVEMENT
  (:559-567) ignore streak entirely. So today the structural-bottleneck escalation is unavailable
  for the actually-shipped PRESENCE signal.
- `loc_to_agent` occupancy grid is idiomatic here: executor_priority_tpg_policy.cpp:241-247 builds
  `vector<int> loc_to_agent(map_size,-1)` per tick. ⇒ cheap O(agents) local-density is cheap +
  in-style; for a COUNT grid use `vector<uint16_t> cell_count(map_size,0)`.

## Dense vs fulfill priors (don't re-derive)
- iter6/7/8 (dynamic_hm/): on RANDOM, traffic signals (PRESENCE/MOVEMENT) beat WAIT; PRESENCE
  strongest on OPEN (room-A +11, rand-C +8) but RAW-PRESENCE murders narrow (tunnel/room-B −20..−30)
  UNTIL MAXNORM caps it. MAXNORM-PRESENCE λ8 was first all-group-positive config. ⇒ MAXNORM already
  shipped, so the narrow-collapse is mitigated; remaining headroom = SHARPENING the jam signal.
- fulfill = WAREHOUSE, aisle structure, **huge agent counts → PRESENCE density SATURATES**: in dense
  aisles nearly every cell holds an agent every tick, so PRESENCE≈uniform → low contrast → MAXNORM
  flattens it → DHM barely steers. This is the core fulfill weakness for a pure-density signal and
  the target of V1/V2/V3 below.

---

## V1 — PRESENCE + super-linear local-density weighting ("true jam" amplifier)  ★ top pick
**Exact change (collector code, ~12 lines).** New env-gated knob `stuck_density_exp` (default 1.0
= no-op). At top of `collect_movement_heatmap_from_execution`, after the prev-snapshot block, build a
per-cell occupancy COUNT over active non-delayed agents (same pass discipline as `loc_to_agent`):
```
// only when density_exp != 1.0 (else skip alloc — default-off byte-identical)
static std::vector<uint16_t> cell_occ;            // file-static, reused
cell_occ.assign(static_cast<size_t>(map_cells), 0);
for (int i=0;i<count;i++){ const State&s=env->system_states[i];
    if (s.location>=0 && !s.delay.inDelay) cell_occ[s.location]++; }
```
Then in the `signal_mode==1u` PRESENCE branch (:553-556), replace `emit(loc, weight)` with a
density-weighted contribution that counts agents in the **3×3 (or 5-cell plus) neighborhood**:
```
int local = cell_occ[loc];
for (orth neighbor in {±1,±cols} if in-bounds && free) local += cell_occ[neighbor];
const float w = weight * std::pow(static_cast<float>(local), density_exp - 1.0f); // exp=1 ⇒ ×1
emit(loc, w);
```
(`local` includes self ≥1, so `pow(local,exp-1)` with exp=1 → 1.0 exactly = no-op.) Knob:
`stuck_density_exp` double in epibtx config + `parse_nonneg_double_env("LORR_EPIBTX_STUCK_DENSITY_EXP",…)`
next to the other STUCK_* parsers (config.cpp:338-357). Suggest sweep {1.0, 1.5, 2.0, 3.0}.

**Hypothesis (mechanism).** MAXNORM makes DHM see only contrast. A lone moving agent and a 6-agent
pile-up currently emit the SAME per-cell weight (1) → same normalized heat → DHM can't tell harmless
traffic from a real jam. Super-linear density (exp>1) makes a cell with k packed agents emit ∝k^exp,
so the few true jam cores tower over the diffuse background → after MAXNORM the jam cores stay near 1.0
and ordinary cells shrink toward 0 → DHM penalty concentrates on jams, routing detours specifically
around them. On fulfill this directly fixes the saturation problem: when every aisle cell has ~1 agent,
k^exp barely changes them, but the genuine cross-aisle/intersection pile-ups (k=4-8) spike → restores
contrast that flat PRESENCE lost.

**Expected Δ finished.** dense: **+2 to +6%** (rand-C/rand-A the drivers — sharper jam signal than
flat PRESENCE; room/maze ≈flat, MAXNORM already caps). fulfill: **+2 to +5%** (biggest upside here —
de-saturates the density signal; this is the mechanism fulfill most needs). Risk of over-spiking on
narrow if exp too high → keep exp≤2 for first pass.

**Difficulty 2/5.** **Risk low** (default exp=1 is exact no-op; bounded by MAXNORM regardless).
**Default-off:** `stuck_density_exp=1.0` default → `pow(x,0)=1` → identical emit; alloc guarded behind
`exp!=1.0`. Byte-identical to shipped.

---

## V2 — PRESENCE base + WAIT super-weight blend ("occupied AND stuck")  ★ strong pick
**Exact change (collector code, ~8 lines).** New knob `stuck_wait_bonus` (default 0.0 = no-op).
Run the PRESENCE emit as today, but ADD an extra contribution on cells where the agent is also
stalling. In the `signal_mode==1u` branch, before `emit(loc, weight)`, compute the WAIT predicate
already coded at :570-573 using the prev-snapshot (guard with `prev_ok`):
```
float w = weight;                                  // PRESENCE base
if (stuck_wait_bonus > 0.0f && prev_ok) {
    const bool waiting = (loc==stuck_prev_loc[i]) &&
                         (s.orientation==stuck_prev_ori[i]) &&
                         (s.counter.count==stuck_prev_counter[i]);
    if (waiting) { w += weight * stuck_wait_bonus; }   // occupied AND stuck → heavier
}
emit(loc, w);
```
This needs `prev_ok` even though PRESENCE normally doesn't (`need_prev = signal_mode!=1`); flip the
guard so prev is maintained when `stuck_wait_bonus>0` too (cheap: the snapshot is already written every
tick at :602-610 unconditionally). Sweep `stuck_wait_bonus` {0, 1, 2, 4}.

**Hypothesis.** PRESENCE = "where the crowd is", WAIT = "where the crowd is *stuck*". A jam is precisely
occupied-AND-stalled; free-flowing dense traffic is occupied-but-moving and should NOT be penalized
(detouring around healthy flow wastes path length). Blending makes stalled cells emit (1+bonus)× while
moving-but-present cells stay at 1× → after MAXNORM the standstill cores dominate. Unlike pure-WAIT
(iter6: weak/negative on RANDOM because it loses the traffic context), this keeps the PRESENCE backbone
that worked on open maps and only *adds* jam-sharpening — strictly a superset of the shipped signal.

**Expected Δ finished.** dense: **+1 to +4%** (rand-C/rand-A; complements V1, less aggressive). fulfill:
**+2 to +6%** (in saturated aisles, "present" is uniform but "stuck" is concentrated at the actual
blockage → strong de-saturation, arguably cleaner than V1's neighborhood-count because stall is a
direct jam symptom). **Risk low-med** (narrow maps: if everything stalls in a corridor, bonus could
re-inflate uniformly — but MAXNORM still caps; keep bonus≤2 first).

**Difficulty 2/5. Risk low-med. Default-off:** `stuck_wait_bonus=0.0` → branch skipped → identical.

---

## V3 — PRESENCE persistence escalation (streak for density, not just WAIT)
**Exact change (collector code, ~10 lines).** Generalize the streak machinery (currently WAIT-only,
:573-583) to PRESENCE via a new knob `stuck_presence_streak_scale` (default 0.0). Maintain a per-agent
"ticks continuously occupying *the same cell*" counter (looser than WAIT's loc+ori+counter; here just
`loc_same` — a cell held many ticks = structural bottleneck even if the agent rotates in place):
```
// in signal_mode==1u branch, prev_ok guarded:
const bool loc_same = prev_ok && (loc==stuck_prev_loc[i]);
if (loc_same) { stuck_streak[i]++; } else { stuck_streak[i]=0; }
float w = weight;
if (stuck_presence_streak_scale > 0.0) {
    const double extra = std::min<double>(stuck_streak[i], streak_cap);   // reuse stuck_streak_cap
    w = static_cast<float>(weight * (1.0 + stuck_presence_streak_scale * extra));
}
emit(loc, w);
```
Reuses existing `stuck_streak[]` vector + `stuck_streak_cap`. Sweep scale {0, 0.1, 0.3} (cap 20 →
×1..×7). NB: this differs from V2 — V2 is binary stalled/not, V3 ramps with DURATION of occupancy.

**Hypothesis.** A truly structural bottleneck (warehouse aisle mouth, room doorway, rand chokepoint)
is occupied tick-after-tick by *some* agent. A transient cell is occupied briefly then clears. Time-
persistence separates structural from incidental congestion that single-tick PRESENCE can't see.
Escalating by occupancy-streak makes the chronic bottlenecks bloom in the heatmap → MAXNORM keeps them
hot → DHM learns to route around the *persistent* obstruction, not the momentary cluster. Pairs with
decay=0.99 (~100-tick memory) so it tracks medium-term structure.

**Expected Δ finished.** dense: **+1 to +3%** (room-A/B doorways, rand chokepoints benefit most; open
rand less). fulfill: **+1 to +4%** (aisle intersections are chronically held → escalation marks them;
but careful — if MANY cells are chronically held, contrast doesn't improve → bounded). **Risk med**
(could over-penalize a legitimately-busy-but-throughput-OK corridor → detour into worse routes; cap
the scale low). **Difficulty 3/5** (needs streak bookkeeping in PRESENCE branch; slightly more wiring
than V1/V2). **Default-off:** scale=0.0 → `w=weight` → identical.

---

## V4 — MOVEMENT-deficit signal (penalize where flow STOPS relative to capacity)
**Exact change (collector code).** New `signal_mode==3u` "CONGESTION" = present-but-not-moving, i.e.
the complement of MOVEMENT among present agents, but weighted by *local crowd*. For each active agent:
emit on its cell ONLY if it did NOT move this tick (`loc_same`, like WAIT but ignoring ori/counter so
in-place rotation still counts as not-progressing), with weight scaled by how many neighbors are also
not-moving (a stalled cell surrounded by stalled cells = deadlock core):
```
// requires prev_ok; build cell_occ AND cell_stalled counts in the pre-pass
if (loc_same) {
    int stalled_local = cell_stalled[loc];
    for (orth free neighbor) stalled_local += cell_stalled[neighbor];
    emit(loc, weight * static_cast<float>(stalled_local));   // super-linear via count
}
```
where `cell_stalled[c]` = count of agents on c that didn't move (one O(agents) pre-pass after snapshot).
Add `3u` to the signal_mode switch; gate behind a new mode value so other modes byte-identical.

**Hypothesis.** MOVEMENT (mode 2) marks where flow IS — good for finding healthy arteries but it marks
*good* cells, so penalizing flow cells is backwards for steering-away (iter6: MOVEMENT modest on RANDOM
because it's an indirect signal). The *inverse* — present-AND-stalled, amplified by clustered stalling —
directly marks deadlock cores. Unlike V2 (PRESENCE + stall bonus, keeps density backbone), V4 is a
PURE jam signal: empty/moving cells contribute nothing → maximal contrast → strongest possible MAXNORM
separation between "jam" and "everything else." Highest-contrast variant proposed.

**Expected Δ finished.** dense: **+1 to +4%** but **higher variance** (pure signal = fewer cells hot →
noisier shape, can mislabel a brief stall). fulfill: **+2 to +5%** (deadlock cores in aisles are exactly
present+stalled+clustered → this isolates them cleanly; best-case fulfill signal). **Risk med-high**
(pure signal can be too sparse on open RANDOM where stalls are rare → near-empty heatmap → DHM ≈ off;
and could oscillate as jams form/clear). **Difficulty 3/5.** **Default-off:** new mode `3u`, never
selected unless `LORR_EPIBTX_STUCK_SIGNAL_MODE=3` → existing modes untouched.

---

## V5 — env-only: re-tune the SHIPPED PRESENCE for sharper contrast (no code)
**Exact change (env sweep only, zero code).** Keep signal_mode=1 PRESENCE but sharpen apply-side so the
existing density contrast translates to bigger DHM separation, via knobs already wired:
- `LORR_EPIBTX_STUCK_THRESHOLD` (additive only — DHM ignores threshold) — N/A for DHM, skip.
- For the **additive** layer that co-feeds: `STUCK_APPLY_MODE=0/1/2` (LINEAR/SQRT/LOG1P).
- For **DHM contrast**: sweep `DIJKSTRA_LAMBDA` {4,6,8,10} × `DIJKSTRA_SCALE` {3,4,6}. Higher λ·scale
  = penalty spans more graph-edge-weights → stronger steer, but risks ordering blowup on narrow.
- `STUCK_ADD_MODE=1` (MAX): cell holds the single worst contribution instead of summing repeats —
  with PRESENCE every present agent adds 1, so SUM≈count (good contrast already); MAX would FLATTEN
  to 1 everywhere occupied (BAD for DHM — kills contrast). ⇒ predict MAX *hurts*; include as a
  falsifiable negative control, expect ↓.
- `STUCK_DECAY` {0.97, 0.99, 0.995}: shorter memory (0.97 ≈ 33 ticks) tracks transient jams; longer
  (0.995 ≈ 200) accumulates structural ones. On fulfill, longer decay may build clearer aisle structure.

**Hypothesis.** Before adding collector code, confirm the *apply-side* contrast knobs are at their
sweet spot for PRESENCE; the shipped λ6/scale4 were tuned with the additive layer in the loop, not for
PRESENCE-density-into-DHM specifically. SUM (not MAX) preserves the count-as-contrast that V1 leans on —
verifying MAX↓ confirms the contrast mechanism is real and de-risks V1.

**Expected Δ finished.** dense: **−1 to +2%** (mostly re-confirming current optimum; small upside if
λ/decay sweet spot moved). fulfill: **0 to +3%** (decay/λ retune could matter more here). Cheap insurance
+ mechanism validation. **Risk low.** **Difficulty 1/5** (pure `--env-sweep`). **Default-off:** trivially
(env only; shipped defaults unchanged).

---

## V6 — adjacency-graph local density (jam = co-located OR head-to-tail on a graph edge)
**Exact change (collector code, ~15 lines).** Refine V1's density to be GRAPH-aware rather than grid-
4-neighborhood: count agents that are *graph-adjacent* (reachable in one forward step on the guided
graph), because on GG-guided maps the geometric 4-neighborhood includes cells that aren't actually
connected (walls/one-way edges). Reuse `get_graph()` (already used in DHM at dynamic_heuristic_matrix.cpp:205):
```
int local = cell_occ[loc];
for (uint32_t a=0;a<graph degree of node(loc+1)) { uint32_t nb = graph.neighbor_cell(loc+1,a);
    if (nb) local += cell_occ[nb-1]; }
const float w = weight * std::pow((float)local, density_exp - 1.0f);
emit(loc, w);
```
Same `stuck_density_exp` knob as V1 (this is a *quality* upgrade of V1's neighborhood, gate together).
NB: need to confirm graph neighbor-iteration API (`get_graph().get_weight(node,action)` exists at :209;
check for a `get_next`/`neighbor` accessor — if absent, fall back to V1's geometric neighborhood). I did
NOT verify a neighbor-cell accessor exists — **must grep Graph API before coding** (risk noted).

**Hypothesis.** On WAREHOUSE/maze the real jam topology follows the (one-way, GG-shaped) graph, not the
raw grid. Two agents on opposite sides of a wall are NOT a jam; two nose-to-tail in an aisle ARE. Graph-
adjacency density counts only genuinely-interacting agents → cleaner jam cores than V1's geometric
neighborhood on structured maps, while on open RANDOM (grid≈graph) it's ≈ V1.

**Expected Δ finished.** dense: **+2 to +5%** (≈V1 on open, slightly better on room/maze where grid≠graph).
fulfill: **+3 to +6%** (aisle topology is where graph-vs-grid diverges most → cleanest jam isolation;
plausibly the best fulfill result IF the graph API cooperates). **Risk med** (depends on unverified
graph neighbor API; per-edge lookups add collector cost on huge fulfill — but O(agents·degree),
degree≤4, cheap). **Difficulty 3-4/5** (graph API + must verify accessor). **Default-off:** shares
`stuck_density_exp=1.0` → no-op.

---

## Ranking for orchestrator
1. **V1** (super-linear local-density PRESENCE) — best risk/reward; directly de-saturates fulfill density
   + sharpens dense jams; exact no-op default; only ~12 lines. **Start here.**
2. **V2** (PRESENCE + WAIT super-weight) — orthogonal mechanism (stall vs crowd), strictly superset of
   shipped signal, equally cheap/safe; combine with V1 if both land.
3. V6 (graph-adjacency density) = V1's natural follow-up IF graph neighbor API exists (verify first).
4. V3 (PRESENCE persistence) / V4 (pure congestion mode) = higher-variance, med risk, try after V1/V2.
5. V5 (env-only retune + MAX negative control) = cheap insurance / mechanism validation, run alongside.

## Sweep note (per project rules)
dense = `--parallel 16 --threads 1`; fulfill = `--parallel 1 --threads 16` (SEPARATE commands).
All 10000 ticks. Median ≥3 (STEP noise; dynamic_hm iters showed single-run unreliable on rand/maze-B).
Isolate each variant vs shipped baseline (both layers on: stuck_lambda=3, dijkstra_lambda=6) by toggling
ONLY the new knob — don't co-vary λ. Decision metric: 3-run median, RANDOM subset + fulfill-A/B reported
separately (narrow maps gated/neutral by MAXNORM, watch they don't regress).
