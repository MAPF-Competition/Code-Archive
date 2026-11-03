# iter2 — LENS A: MULTI-STEP / PATH-AWARE PROGRESS metrics

Goal: scalar metrics computed offline on the EPIBTX replay stand (HM-only, after
`solve()`) that monotonically correlate with real lifelong throughput
(`numTaskFinished` over 10000 ticks), beating the current one-step
`get_score()`. This lens looks at the WHOLE chosen-op path (all `depth` cells),
not just the endpoint, and credits real motion toward goals while penalizing
unproductive standing — without rewarding the dropping of sacrificial backward
moves (the gold-separator failure mode from iter1).

ALL apis below were re-opened and verified against code (file:line cited). No
source file was modified.

---

## 0. Verified API surface (the ground every metric stands on)

### 0.1 What the stand has after `solve()` (tools/epibtx_replay.cpp:47-82, 247-278)
The replay constructs a local `straple::Robots robots` (`epibtx_fill_robots`), runs
`run_planner` (for `"EPIBTX"`: `solve()` + up to `solve_passes-1` score-gated extra
passes, lines 50-66), and currently prints only `solver.get_score()`. The metric
columns must be computed HERE, after the solver object still exists, per robot.

- `EPIBTX::get_desires()` → `std::vector<uint32_t> desires` (epibtx.hpp:342,
  epibtx.cpp:3131-3133). `desires[r]` = chosen op index for robot r. **Always a
  validated op** (build only ever assigns ops that passed `validate_path`; seed is
  op 0 = WWW which is also valid). VERIFIED below that a validated op ⇒ the whole
  nodes/poses path is non-zero.
- `EPIBTX::get_smart_dist_dp_ref()` → `const vector<vector<int64_t>>&`
  (epibtx.hpp:374-376). `smart_dist_dp[r][op]` for ALL ops. Entries for ops that
  fail `validate_path` are **0** (init_smart_dist_dp assigns 0 then skips,
  epibtx.cpp:2470-2476) — so do NOT scan all ops expecting "distance"; index it
  only at op indices you know are valid (e.g. `desires[r]`, and op 0).
- `EPIBTX::get_action_horizon()` → `vector<vector<ActionType>>`
  (epibtx.hpp:368, epibtx.cpp:3265-3274). Per robot = `desires[r]` unrolled to its
  *trimmed* depth via `expand_desires_to_action_horizon`
  (operations.cpp:206-224): length = `get_operation_depth(idx)` (trailing-WAIT
  trimmed; op 0 WWW → length-1 vector `[WAIT]`). NOT multiple ops.
- `EPIBTX::get_actions()` → first action per robot (epibtx.cpp:3251-3263).
- `robots[r]`: `.node` (uint32_t graph node), `.target` (uint32_t 1-based cell),
  `.priority` (uint32_t, -1 if disabled), `.pos` (Position), `.move_phase`,
  `.in_delay`, `.is_disable()` (priority==-1, robot.cpp:9-11),
  `.in_forward_primitive()` (robot.cpp:13-16). (robot.hpp:12-48.)
- `robot_power` is PROTECTED (epibtx.hpp:105). Two options confirmed feasible:
  (a) add a getter `get_robot_power_ref()` next to `get_smart_dist_dp_ref()`
  (epibtx.hpp:374), returning `const std::vector<double>&`. (b) recompute on the
  stand from priority via `recompute_order_and_power()`
  (epibtx.cpp:2003-2040): rank by priority ASC, `power0=(N+1-rank)/(N+1)`,
  `power = power0^exp`. **WARNING**: exp is map-gated (epibtx.cpp:2030-2038): on
  WAREHOUSE exp=2.0, on SIMPLE/RANDOM/ROOM/MAZE exp=`robot_power_exponent`
  (default 3.0), disabled → 0. To reproduce exactly, recompute must replicate the
  map-gate; the getter (option a) is strictly safer and is the recommended path.

### 0.2 Path geometry (operations_map.cpp:8-35, 60-76; verified)
- `get_operations_map().get_nodes_path(node, op)` → `Path` (vector<uint32_t>) of
  length `depth` (=3, config.hpp:1285). `path[d]` = graph node after the first
  `d+1` actions of op. `path.back() == path[depth-1]` = op endpoint node.
- `get_poses_path(node, op)` → length-`depth` vector of 1-based cells; `poses[d]`
  = cell of `path[d]`. `poses[d]==0` is the off-grid sentinel.
- **CRITICAL collapse rule** (get_paths, operations_map.cpp:17-33): if ANY action
  in the op leads to `!to_node` (FORWARD into a wall/edge), the WHOLE returned
  path is `Path(depth,0)` (all zeros). Therefore `validate_path` (epibtx.cpp:526-531)
  checking only `poses_path[0]>0` rejects ops blocked at ANY depth. ⇒ **For any
  validated op (incl. every `desires[r]`), all `nodes_path[d]` and `poses_path[d]`
  are non-zero, valid graph nodes/cells.** No per-cell zero-guard is needed for
  chosen ops; I still guard defensively against `node==0` and disabled robots.
- op 0 = WWW: `simulate(WAIT)` keeps pose valid (graph.cpp:35-49, WAIT/ROTATE
  never null `to_node`), so `nodes_path = [curr,curr,curr]`,
  `poses_path = [curr_cell, curr_cell, curr_cell]`. Hence
  `hm(node[d], target) == hm(curr, target)` for all d, and progress over a WWW op
  is exactly 0 (used as the "standing still" reference).

### 0.3 HM access (heuristic_matrix.hpp:136-306; verified)
- `get_hm().get(source_node, target_pos)` → uint32_t. Indexing: row by
  `target_pos`, then `source_node` directly. Stand prebuilds rows for the UNION of
  all tick targets (epibtx_replay.cpp:197-206 `epibtx_sync_targets`), so every
  active `target` has a built row; `source_node` is any valid node ⇒ always
  readable. Returns `HeuristicMatrix::kInvalidDist` (==65535, hm.hpp:104) if the
  source is unreachable from target (disconnected component). Must be guarded.
- On the stand pipeline is HM-ONLY (`DIJKSTRA_LAMBDA=0, STUCK_LAMBDA=0,
  OP_INHERIT=0` forced, epibtx_replay.cpp:188-190). So `get_hm().get(...)` is the
  pure backbone distance — exactly the signal these metrics consume.

### 0.4 The existing score (the proxy we must beat)
`get_score()` = `cur_score` (epibtx.cpp:3127-3129), accumulated in `update_score`
(epibtx.cpp:1137-1140):
`cur_score += Σ_r (smart_dist(r,0) − smart_dist(r,desires[r])) · robot_power[r]`.
`smart_dist(r,op) = (hm(endpoint,tgt)+depth)·ops_size − op` on warehouse (no
compression), endpoint = `nodes_path.back()`. So the one-step score uses ONLY the
op endpoint and is gameable: dropping a sacrificial backward move *raises* it
(endpoint moves closer) while real throughput collapses (iter1
THROUGHPUT_VERDICT.md: consider-gate fulfill-A score +1.8M, throughput
34669→2400; tunnels −95..−99%; mechanism = forbidding backward steps that clear
congestion). **Design constraint inherited from that finding: never reward an op
for having a closer endpoint if the robot then fails to MOVE; credit per-step
motion and goal arrivals, and do NOT make a sacrificial backward op score worse
than a WAIT — both are "non-forward", and only WAIT should be penalized as
unproductive standing.**

---

## How this lens beats the one-step score (shared rationale)

The one-step score = endpoint HM delta. Two robots that both end 1 cell closer
score identically even if one took a clean 3-forward run (high real throughput)
and the other spun ROTATE-ROTATE-FORWARD then will stall (low throughput). The
path-aware metrics below separate them by:
1. crediting *executed-forward motion* (cells actually advanced), which is what
   physically produces task arrivals, instead of crediting endpoint geometry that
   may never be reached on the contended horizon;
2. distinguishing a *productive WAIT-free path* from idle standing — a WWW op
   (pure standing) gets zero motion credit and is the thing we penalize, while a
   sacrificial BACKWARD-then-aside op (real movement that temporarily increases HM)
   still gets positive *motion* credit. This is the exact asymmetry the gate
   violated.

All metrics are FLEET-LEVEL scalars (sum or mean over robots) printed as extra
`REPLAY` columns; correlation vs throughput is computed offline across configs
(iter1 notes: real-sim is ~15 min/run, so one stand run must emit all columns).

---

## METRIC M1 — `path_progress_forward` (executed forward HM-reduction, fleet sum)

### Intuition
Throughput = goal arrivals = net forward cells delivered per tick. The endpoint
delta hides *how much real forward motion* happens, especially on a horizon where
only the first action executes this tick but the planner's whole 3-step path is a
commitment of intended motion. Sum, over the chosen op, of the per-step HM
reduction **but only across steps where the agent actually advances toward a
neighbour cell (FORWARD edges)** — rotations and waits contribute 0. This is the
literal "useful forward work" of the plan and should track motion_ratio (the
strong simple candidate from iter1).

### Formula
For robot r with op `o=desires[r]`, nodes path `P=[P0..P_{D-1}]`, `P_{-1}=node`,
target `T`, depth `D`:
```
per_step(r) = Σ_{d=0..D-1}  is_forward(o,d) · max(0, hm(P_{d-1},T) − hm(P_d,T))
M1 = Σ_r per_step(r)
```
- `is_forward(o,d)` = `get_operations()[o][d] == FORWARD`.
- `max(0, ·)` so a FORWARD that increases HM (sacrificial / detour) contributes 0,
  NOT a negative — it must not score below a WAIT. (Critical anti-gaming choice.)
- WWW op → all steps WAIT → per_step=0. Backward-sidestep op → its FORWARD steps
  that reduce HM still count; the ones that increase HM count 0 → it is never worse
  than standing.

Symbols: `hm` = `get_hm().get`, kInvalidDist guarded (treat unreachable step as 0
contribution). `D` = `get_config().planner.epibt.depth`.

### Pseudocode (verified APIs only)
```cpp
const auto& dp_unused = solver.get_smart_dist_dp_ref();   // not needed for M1
const std::vector<uint32_t> desires = solver.get_desires();
const auto& opmap = straple::get_operations_map();
const auto& ops   = straple::get_operations();
const auto& hm    = straple::get_hm();
const uint32_t D  = straple::get_config().planner.epibt.depth;
const uint32_t kInv = straple::HeuristicMatrix::kInvalidDist;

double m1 = 0.0;
for (uint32_t r = 0; r < robots.size(); r++) {
    if (robots[r].is_disable()) {
        continue;
    }
    const uint32_t target = robots[r].target;
    if (target == 0) {
        continue;
    }
    const auto& nodes = opmap.get_nodes_path(robots[r].node, desires[r]);
    const auto& op    = ops[desires[r]];
    uint32_t prev_node = robots[r].node;
    for (uint32_t d = 0; d < D; d++) {
        const uint32_t cur_node = nodes[d];
        if (cur_node != 0 && op[d] == straple::ActionType::FORWARD) {
            const uint32_t h_prev = hm.get(prev_node, target);
            const uint32_t h_cur  = hm.get(cur_node, target);
            if (h_prev != kInv && h_cur != kInv && h_prev > h_cur) {
                m1 += static_cast<double>(h_prev - h_cur);
            }
        }
        if (cur_node != 0) {
            prev_node = cur_node;
        }
    }
}
```

### Anti-gaming
- **All-WAIT planner**: every op is WWW → 0 forward steps → M1=0 (lowest). 
- **Thrash / fails plan**: a planner that can't commit forward ops leaves agents on
  WWW seed → M1 collapses toward 0. 
- **consider-gate (gold separator)**: the gate keeps endpoints closer by refusing
  sacrificial pushes, but the agents then DON'T move (planned_wait 0.11→0.90,
  motion_ratio 0.80→0.087, iter1). With sacrificial backward ops removed and agents
  parked on WAIT, M1 (forward-cell credit) DROPS — gate-ON ranks BELOW base. The
  one-step score does the opposite. This is the headline win.
- A robot stepping BACKWARD to clear a tunnel: its backward FORWARD step increases
  HM → contributes 0 (not negative), and the agent that passes gains forward HM
  → net M1 reflects the cleared throughput, not the local backward loss.

### Edge cases
- disabled robot (priority==-1): skipped.
- target==0 (no task): skipped.
- `hm==kInvalidDist` (disconnected source — Boston-like, MEMORY
  project_bos_disconnected_crash): step contributes 0, no crash.
- empty fleet: M1=0 (loop body never runs); print 0.
- forced-WAIT agents (in_delay / mid-primitive locked to op 0): op is WWW or a
  primitive-F continuation. If WWW → 0 (correct: physically waiting). If
  in_forward_primitive forced-F → that F reduces HM and is credited (correct: it
  IS moving). No special handling needed; the FORWARD test captures it.
- No division anywhere → no div-by-zero.

### Knobs
- None required (parameter-free is a virtue for a proxy). Optional: a fleet-size
  normalizer `M1 / max(1, active_robots)` printed as a second column
  `path_progress_forward_mean` so configs across different agent counts compare
  (warehouse fulfill-A 10k vs B 5k). Recommend printing BOTH (sum + mean).

---

## METRIC M2 — `path_progress_discounted` (γ-discounted monotone net progress)

### Intuition
The classic lens-A construction: discounted sum of per-step HM reduction over the
whole op, near-term steps weighted more (they are more likely to execute before
the plan is re-planned next tick). Unlike M1 it credits ANY motion direction's net
progress (forward via cell change OR rotation that is a no-progress step → 0), and
unlike the one-step score it rewards a *monotone* descent (3 steps each −1) over a
*lumpy* path (0,0,−3 ending same place) because early reductions are discounted
higher. γ<1 turns "where you end" into "how steadily you descend", which correlates
with sustained motion rather than one-shot endpoint geometry.

### Formula
```
prog_disc(r) = Σ_{d=0..D-1} γ^d · (hm(P_{d-1},T) − hm(P_d,T))
M2 = Σ_r prog_disc(r) · w_r          (w_r = robot_power[r], optional; see knobs)
```
- Here the per-step delta is signed (can be negative for a backward step), BUT the
  discount makes a *near* backward step cost more than a *far* one — which is wrong
  for sacrificial-move neutrality. **To keep gate-safety, clamp the per-step term
  at 0 from below when the step is a FORWARD that increases HM is NOT done here;
  instead M2 uses signed deltas but is intended as the "progress-shape" companion
  to M1.** Because the telescoping signed sum with γ=1 collapses to the endpoint
  delta (= the old score's core), γ MUST be <1 for M2 to differ from the one-step
  score; γ∈[0.5,0.8] recommended. For gate-safety we *also* offer the clamped
  variant M2c (below) which is the safer default.

M2c (clamped, recommended default):
```
prog_disc_c(r) = Σ_{d=0..D-1} γ^d · max(0, hm(P_{d-1},T) − hm(P_d,T))
M2c = Σ_r prog_disc_c(r)
```
M2c rewards every step of net descent (discounted), never punishes a backward step
below a WAIT (clamp), and is parameterized only by γ.

### Pseudocode (M2c, verified APIs)
```cpp
const std::vector<uint32_t> desires = solver.get_desires();
const auto& opmap = straple::get_operations_map();
const auto& hm    = straple::get_hm();
const uint32_t D  = straple::get_config().planner.epibt.depth;
const uint32_t kInv = straple::HeuristicMatrix::kInvalidDist;
const double gamma = 0.7;   // knob

double m2c = 0.0;
for (uint32_t r = 0; r < robots.size(); r++) {
    if (robots[r].is_disable() || robots[r].target == 0) {
        continue;
    }
    const uint32_t target = robots[r].target;
    const auto& nodes = opmap.get_nodes_path(robots[r].node, desires[r]);
    uint32_t prev_node = robots[r].node;
    double gpow = 1.0;
    for (uint32_t d = 0; d < D; d++) {
        const uint32_t cur_node = nodes[d];
        if (cur_node != 0) {
            const uint32_t h_prev = hm.get(prev_node, target);
            const uint32_t h_cur  = hm.get(cur_node, target);
            if (h_prev != kInv && h_cur != kInv && h_prev > h_cur) {
                m2c += gpow * static_cast<double>(h_prev - h_cur);
            }
            prev_node = cur_node;
        }
        gpow *= gamma;
    }
}
```

### Anti-gaming
- Same WWW=0 / thrash→0 behaviour as M1 (clamp + WAIT/ROTATE give 0 net descent).
- consider-gate: parked agents produce 0 discounted descent → ranks below base.
- γ<1 is what makes it NOT collapse to the endpoint score; verified telescoping:
  with γ=1 and no clamp, Σ(h_{d-1}−h_d) = h_{-1}−h_{D-1} = the endpoint delta (the
  old proxy). So γ<1 (or the clamp) is essential — without it M2 ≡ one-step score.

### Edge cases
- Identical to M1 (disabled / target==0 / kInvalidDist / empty fleet / forced-WAIT).
- γ∈(0,1): no overflow; doubles. γ=1 explicitly degenerate → forbid as a default.

### Knobs
- `gamma` (discount) ∈ [0.5, 0.8], default 0.7. Lower γ → more weight on the
  immediately-executing step (closer to motion_ratio); γ→1 → toward endpoint score.
- `use_power` (bool, default off): multiply per-robot term by `robot_power[r]`
  (from the getter). OFF keeps it a pure geometric/throughput proxy; ON matches the
  old score's priority weighting (useful as a 2nd column to A/B which weighting
  correlates better). Print both `path_progress_discounted` (no power) and
  `path_progress_discounted_pw` (power) — cheap.

---

## METRIC M3 — `detour_penalized_progress` (endpoint progress minus path wander)

### Intuition
The one-step score loves an op whose ENDPOINT is close even if the path *wandered*
(went away from goal mid-path then came back) — a wandering path is more likely to
collide / be invalidated on the contended horizon and signals the planner is being
shoved around. This metric takes the endpoint net progress (like the old score's
geometry) but SUBTRACTS the amount the path moved *away* from the goal at any
intermediate step (the "wasted excursion"). A clean monotone descent has zero
penalty; a there-and-back path is penalized. This separates "real directed
motion" from "geometry that happens to end close".

### Formula
```
endpoint_gain(r) = hm(node,T) − hm(P_{D-1},T)                 // net, signed
wander(r)        = Σ_{d=0..D-1} max(0, hm(P_d,T) − hm(P_{d-1},T))  // away-steps
detour_prog(r)   = endpoint_gain(r) − λ · wander(r)
M3 = Σ_r max(0, detour_prog(r))      // floor at 0 per robot (WAIT-equivalent)
```
- `wander` accumulates only steps that INCREASE HM (moving away). A monotone
  descent → wander=0 → detour_prog = endpoint_gain. A there-and-back op → endpoint
  small but wander large → detour_prog small/negative → floored to 0.
- per-robot `max(0,·)`: a net-away op scores 0, not negative — never worse than a
  WWW WAIT (anti-gaming neutrality for sacrificial moves: a backward step is a
  wander, but the *floor* makes the worst case 0 = same as standing, while the
  agent that benefits gains endpoint progress → fleet M3 rises with cleared
  congestion).

### Pseudocode (verified APIs)
```cpp
const std::vector<uint32_t> desires = solver.get_desires();
const auto& opmap = straple::get_operations_map();
const auto& hm    = straple::get_hm();
const uint32_t D  = straple::get_config().planner.epibt.depth;
const uint32_t kInv = straple::HeuristicMatrix::kInvalidDist;
const double lambda = 1.0;   // knob

double m3 = 0.0;
for (uint32_t r = 0; r < robots.size(); r++) {
    if (robots[r].is_disable() || robots[r].target == 0) {
        continue;
    }
    const uint32_t target = robots[r].target;
    const auto& nodes = opmap.get_nodes_path(robots[r].node, desires[r]);
    const uint32_t h0 = hm.get(robots[r].node, target);
    if (h0 == kInv) {
        continue;
    }
    uint32_t prev_node = robots[r].node;
    uint32_t h_prev = h0;
    double wander = 0.0;
    uint32_t h_end = h0;
    for (uint32_t d = 0; d < D; d++) {
        const uint32_t cur_node = nodes[d];
        if (cur_node == 0) {
            continue;
        }
        const uint32_t h_cur = hm.get(cur_node, target);
        if (h_cur == kInv) {
            prev_node = cur_node;
            continue;
        }
        if (h_cur > h_prev) {
            wander += static_cast<double>(h_cur - h_prev);
        }
        h_prev = h_cur;
        h_end  = h_cur;
        prev_node = cur_node;
    }
    const double endpoint_gain = static_cast<double>(h0) - static_cast<double>(h_end);
    const double detour_prog = endpoint_gain - lambda * wander;
    if (detour_prog > 0.0) {
        m3 += detour_prog;
    }
}
```

### Anti-gaming
- All-WAIT: endpoint_gain=0, wander=0 → 0 per robot → M3=0.
- Thrash: agents stuck → endpoint_gain≈0 → ≈0.
- consider-gate: the gate makes endpoints closer (raising the OLD score) but it
  does so by *not moving*; with M3 a non-moving agent has endpoint_gain=0 → 0
  contribution, so gate-ON does NOT inflate M3. Meanwhile base EPIBTX's sacrificial
  paths that clear congestion let the through-agents post real endpoint_gain → M3
  base > M3 gate. Correct ranking.
- λ controls how harshly wander is punished; with λ=0, M3 = Σ max(0, endpoint_gain)
  = the *positive part* of the per-agent old-score geometry (a strict, gate-safe
  cleanup of the old metric — already an improvement because it floors negatives).
  λ>0 adds the path-shape signal.

### Edge cases
- disabled / target==0 / h0==kInvalidDist (start unreachable) → skipped.
- intermediate kInvalidDist step → that step skipped (no wander/gain from it).
- empty fleet → 0.
- forced-WAIT → endpoint_gain 0 → 0 (correct).

### Knobs
- `lambda` (wander penalty weight) ≥ 0, default 1.0. Range [0,2]. λ=0 reduces to
  floored endpoint progress (safe baseline variant); λ=1 weights an away-cell as
  costly as a toward-cell.

---

## METRIC M4 — `forward_commit_ratio` (fraction of horizon steps that are net-forward)

### Intuition
iter1 named `motion_ratio` (fraction of agents that actually MOVE) as the strongest
simple throughput tracker. We can't observe execution on the stand, but we can
observe the planner's *committed* motion: the fraction of the whole fleet's horizon
steps that are FORWARD steps reducing HM. This is a normalized, scale-free [0,1]
proxy for "how much of the plan is productive forward motion" — directly analogous
to motion_ratio but computed from the plan. Scale-free means it compares across
maps/densities without a fleet-size normalizer.

### Formula
```
num   = Σ_r Σ_{d=0..D-1} [ op[d]==FORWARD AND hm(P_d,T) < hm(P_{d-1},T) ]
denom = Σ_r D'_r              // D'_r = number of *defined* steps for r (active, non-disabled)
M4 = num / max(1, denom)      // ∈ [0,1]
```
- Numerator counts productive-forward STEPS (boolean per step, not magnitude) →
  robust to a few far agents with huge HM dominating (the exact problem the old
  score has and `dist_compress` tries to fix).
- Denominator = total horizon steps over active robots (`D'_r = D` for active
  robots with a non-zero op; can use trimmed `get_operation_depth(desires[r])` to
  not punish a short op's trailing WAITs — see knobs).

### Pseudocode (verified APIs)
```cpp
const std::vector<uint32_t> desires = solver.get_desires();
const auto& opmap = straple::get_operations_map();
const auto& ops   = straple::get_operations();
const auto& hm    = straple::get_hm();
const uint32_t D  = straple::get_config().planner.epibt.depth;
const uint32_t kInv = straple::HeuristicMatrix::kInvalidDist;

long long num = 0, denom = 0;
for (uint32_t r = 0; r < robots.size(); r++) {
    if (robots[r].is_disable() || robots[r].target == 0) {
        continue;
    }
    const uint32_t target = robots[r].target;
    const auto& nodes = opmap.get_nodes_path(robots[r].node, desires[r]);
    const auto& op    = ops[desires[r]];
    uint32_t prev_node = robots[r].node;
    for (uint32_t d = 0; d < D; d++) {
        denom++;
        const uint32_t cur_node = nodes[d];
        if (cur_node != 0 && op[d] == straple::ActionType::FORWARD) {
            const uint32_t h_prev = hm.get(prev_node, target);
            const uint32_t h_cur  = hm.get(cur_node, target);
            if (h_prev != kInv && h_cur != kInv && h_cur < h_prev) {
                num++;
            }
        }
        if (cur_node != 0) {
            prev_node = cur_node;
        }
    }
}
const double m4 = denom > 0 ? static_cast<double>(num) / static_cast<double>(denom) : 0.0;
```

### Anti-gaming
- All-WAIT: num=0, denom>0 → M4=0. Strongest discriminator for the WAIT-spam config.
- Thrash: parked agents → num→0 → M4→0.
- consider-gate: parked agents (90% WAIT) → num crashes while denom stays → M4
  collapses; gate-ON ranks far BELOW base. This is the cleanest mirror of
  motion_ratio (which went 0.80→0.087 under the gate, iter1) — M4 reproduces that
  ratio from the plan.
- Sacrificial backward step: counted as a non-productive step in denom (op[d]==
  FORWARD but hm increases → not in num), so it slightly LOWERS M4 locally — BUT the
  agent it frees gets productive-forward steps → fleet M4 net rises. Because M4 is a
  *ratio* over the whole fleet, a single backward step among many freed-forward
  steps nets positive — unlike the old score where the backward op directly
  subtracts. Mild risk: on a pure tunnel where backward steps dominate one tick, M4
  could understate; mitigated by reporting M4 alongside M1 (magnitude) so a sweep
  picks the better correlate.

### Edge cases
- disabled / target==0 → excluded from both num and denom (don't dilute the ratio
  with parked disabled agents).
- kInvalidDist step → not counted in num (still in denom; defensible — an
  unreachable step is not productive).
- empty fleet / all-disabled → denom=0 → M4=0 (guarded).
- forced-WAIT primitive-F: op[0] FORWARD reduces HM → counts (correct, it moves).

### Knobs
- `denom_mode`: 0 = full depth D (default), 1 = trimmed `get_operation_depth`
  (don't count an op's trailing WAITs in the denominator → a 1-forward op
  `FWW` counts 1/1 not 1/3). Trimmed is arguably truer to "productive fraction".
  Print both columns to let the sweep choose.

---

## METRIC M5 — `goal_arrival_credit` (path reaches target = throughput event proxy)

### Intuition
Throughput is literally goal arrivals. The early-hit branch of `get_smart_dist_IMPL`
(epibtx.cpp:808-815) already knows an op-path that *reaches the target within the
horizon* is special (it overrides dist with the tiny `d`). We surface that directly:
count/credit agents whose chosen op-path STEPS ONTO the target cell within the
horizon — these are the agents about to finish a task. The one-step score buries
this (a reached-target op just has a small endpoint distance, indistinguishable in
magnitude from a near-miss). An explicit arrival count is the most throughput-shaped
signal and is a natural complement to the motion metrics.

### Formula
```
arrive(r)  = 1 if ∃ d∈[0,D): poses_path[d] == target   else 0
arrive_d(r)= min such d (steps-to-arrival), or D if none
M5_count   = Σ_r arrive(r)                                  // # imminent arrivals
M5_credit  = Σ_r arrive(r) · (D − arrive_d(r)) · w_r        // earlier arrival = more credit
```
- `(D − arrive_d)` rewards reaching the goal sooner in the horizon (an agent
  arriving at step 0 is "more done" than at step 2), mirroring `early_hit_bonus`
  semantics (epibtx.cpp:807-814). `w_r` optional (robot_power).
- Report `M5_count` (raw arrivals) and `M5_credit` (timing-weighted) as two columns.

### Pseudocode (verified APIs)
```cpp
const std::vector<uint32_t> desires = solver.get_desires();
const auto& opmap = straple::get_operations_map();
const uint32_t D  = straple::get_config().planner.epibt.depth;

long long m5_count = 0;
double    m5_credit = 0.0;
for (uint32_t r = 0; r < robots.size(); r++) {
    if (robots[r].is_disable() || robots[r].target == 0) {
        continue;
    }
    const uint32_t target = robots[r].target;
    const auto& poses = opmap.get_poses_path(robots[r].node, desires[r]);
    for (uint32_t d = 0; d < D; d++) {
        if (poses[d] == target) {
            m5_count += 1;
            m5_credit += static_cast<double>(D - d);   // × power[r] if use_power
            break;
        }
    }
}
```

### Anti-gaming
- All-WAIT: a WWW op stays on the current cell; only counts if the agent is ALREADY
  on its target (degenerate — those agents are about to be reassigned). In practice
  ≈0 → WAIT-spam config scores ≈0. 
- Thrash: no agent reaches its goal → ≈0.
- consider-gate: parked agents don't reach goals → M5≈0, gate ranks below base
  (base's moving agents do reach goals). Correct.
- NOT gameable by dropping sacrificial moves: arrivals can only be *fewer* if agents
  move less. There is no way to inflate arrivals by standing still.

### Edge cases
- agent already AT target (poses[?]==target at d where it's WWW): counts as an
  arrival-at-d. Slight over-count for agents sitting on a just-completed target
  awaiting reassignment; small and uniform across configs (doesn't bias the
  ranking). Could exclude `hm(node,target)==0` starts via a guard if it proves
  noisy (knob).
- disabled / target==0 → skipped.
- empty fleet → 0.
- No HM call → no kInvalidDist concern; no division → no div-by-zero.

### Knobs
- `use_power` (bool, default off): weight credit by `robot_power[r]`.
- `exclude_already_on_target` (bool, default off): skip agents whose
  `hm(node,target)==0` so only genuine *new* arrivals count (needs one HM call/agent).

---

## Recommended emission (single stand run, all columns)

Append to the `REPLAY` line in tools/epibtx_replay.cpp (after `solve_ms`):
`path_progress_forward(M1)  path_progress_forward_mean  path_progress_discounted(M2c, γ=0.7)
 detour_penalized_progress(M3, λ=1)  forward_commit_ratio(M4)  goal_arrival_count(M5)
 goal_arrival_credit(M5)`.
All are O(N·depth) = O(3N), negligible vs solve. Compute them in `worker` right
after `run_planner` returns (the solver must be exposed; currently `run_planner`
discards it — refactor `run_planner` to return the solver or accept a metrics
callback). Then correlate each column vs throughput offline across the
anti-gaming config battery (base, all-WAIT, thrash, consider-gate-ON).

## Ranking of candidates under this lens (my confidence)
1. **M4 `forward_commit_ratio`** — closest analytic to iter1's proven
   `motion_ratio`; scale-free; sharpest WAIT/gate discriminator. Highest prior.
2. **M1 `path_progress_forward`** — magnitude companion to M4; gate-safe by clamp.
3. **M5 `goal_arrival_count`** — most throughput-shaped, but sparse on the horizon
   (depth 3, few imminent arrivals) → may be noisy; strong as a secondary signal.
4. **M2c `path_progress_discounted`** — principled but γ-sensitive and, at γ→1,
   degenerates to the old endpoint score; keep as a shape probe.
5. **M3 `detour_penalized_progress`** — useful path-wander signal; λ tuning needed;
   at λ=0 it is just a floored cleanup of the old geometry (still a safe upgrade).

## Risks / notes for the lead
- `robot_power` getter does NOT exist yet (epibtx.hpp:374 has only smart_dist /
  robot_desires refs). To use power weighting, add `get_robot_power_ref()` — a
  one-line read-only getter. The default/recommended variants (M1, M4, M5_count) do
  NOT need power, so power can be deferred.
- `run_planner` (epibtx_replay.cpp:47-82) currently RETURNS only the score and lets
  the solver go out of scope. To compute these per-robot metrics the solver must
  outlive `run_planner` — minimal refactor: return the solver (or have it fill a
  `TickResult` metrics struct). This is plumbing, not a metric-design issue.
- All metrics consume `desires[r]` + `get_nodes_path/get_poses_path` + `get_hm`,
  which are the SAME quantities the planner used — so they reflect the plan the
  config actually produced on representative states, satisfying the
  "metric(config) = how well config plans" framing (task validation reality).
- M2 (unclamped, γ=1) is provably identical to the endpoint score core (telescoping
  sum) — DO NOT ship that as a "new" metric; only the clamped/discounted forms add
  signal. Flagged so the lead doesn't accidentally re-derive the old proxy.
- None of these look at collisions on the execution horizon (the stand has no
  multi-tick execution), so they measure *intended* productive motion, not realized.
  That is the correct ceiling for a one-tick stand and is exactly why a *ratio*/
  *count* of forward-committed steps (M4/M5) — robust to the plan being partially
  invalidated next tick — is preferred over a raw magnitude that a few far agents
  dominate.
