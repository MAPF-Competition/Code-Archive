# iter3 — LENS C: PATH-AWARE & ARRIVAL progress (LIVE objective terms)

Goal: reshape the **live** objective that `EPIBTX_LNS` hill-climbs (NOT an offline
replay metric — that was iter2/ideas_multistep.md, a *different* deliverable). I add
flagged terms inside `get_smart_dist_IMPL` (epibtx.cpp:579-1120) so that per-step
forward progress and explicit goal-arrival are credited, instead of the
endpoint-only HM distance. Every term is default-OFF (λ/bonus == 0 ⇒ the added
`static_cast<int64_t>(0.0 * ...)` == 0 ⇒ byte-identical flagship), matching the
existing knob pattern (early_hit_bonus, idle_tail_penalty, stuck_lambda, …).

ALL apis re-opened and verified against code (file:line cited). No source modified.

---

## 0. Verified mechanics this lens depends on

### 0.1 How the objective drives LNS (verified)
- `update_score(r, desired, sign)` (epibtx.cpp:1137-1140):
  `cur_score += sign * (get_smart_dist(r,0) - get_smart_dist(r,desired)) * robot_power[r]`.
  `get_smart_dist(r,x) == smart_dist_dp[r][x]` (epibtx.cpp:1122-1124), filled by
  `get_smart_dist_IMPL` in `init_smart_dist_dp` (epibtx.cpp:2475-2516).
- `EPIBTX_LNS::consider()` (epibtx_lns.cpp:50-55): accept iff
  `old_score - 1e-6 <= cur_score` ⇒ LNS hill-climbs `cur_score` to a local max.
- **Therefore: any change that LOWERS `smart_dist(r,desired)` for a "good" op
  RAISES the score diff for that op and makes LNS prefer it.** A progress BONUS =
  subtract from dist; a detour PENALTY = add to dist.

### 0.2 The WWW (op 0) self-reference — why path terms are gate-safe (verified)
- op 0 = WWW. `get_paths` (operations_map.cpp:8-35): WAIT never nulls `to_node`
  (graph.cpp WAIT/ROTATE keep pose), so for op 0 `nodes_path = [node,node,node]`,
  `poses_path = [cur_cell × 3]`. Hence every per-step forward-progress quantity is
  **0 for WWW** (no FORWARD steps; endpoint == start; never lands on target unless
  already there).
- The score uses `smart_dist(r,0) - smart_dist(r,desired)`. If I add term `T` into
  `dist` (which both ops pass through), `T(r,0) = 0` for WWW, so the score diff
  gains `-(T(r,desired) - 0)·(scale)·power = -T(desired)·…`. A progress-bonus
  `T<0` thus RAISES the diff vs standing still — exactly the wanted sign, and it is
  *automatically referenced against WWW=0*. **This is the structural reason a
  path-progress bonus cannot be gamed by dropping a sacrificial move the way the
  iter1 consider-gate was: WAIT is the zero floor, a moving op must beat it.**

### 0.3 Path geometry (operations_map.cpp:8-35, get_paths; verified)
- `get_nodes_path(node, op)` → `Path` (vector<uint32_t>) length **exactly depth**
  (depth=3, code comments epibtx.cpp:2192 etc.). `nodes_path[d]` = graph node after
  the first `d+1` actions. `path.back()` = endpoint. **The start `robots[r].node`
  is NOT in the path** — `path[0]` is already post-first-action. So a per-step loop
  must seed `prev_node = robots[r].node`, then walk `path[0..depth-1]`.
- `get_poses_path(node, op)` → length-depth 1-based cells; `poses[d]` = cell of
  `nodes[d]`; `poses[d]==0` = off-grid sentinel.
- **Collapse rule** (get_paths:22-24): if ANY action hits `!to_node`, the WHOLE
  path returns all-zeros. `validate_path` (epibtx.cpp:526-531) rejects an op iff
  `poses_path[0]==0`. BUT a FORWARD into a wall at depth 1 or 2 also zeroes the
  whole path → `poses_path[0]` would be 0 too (because the zero-fill is total).
  **⇒ For any op that `init_smart_dist_dp` actually scores (validate_path true),
  every `nodes_path[d]`/`poses_path[d]` is non-zero.** I still guard `node==0`
  defensively (matches existing code style at epibtx.cpp:980, 988).
- `get_operations()[op]` = `vector<ActionType>` length exactly depth (WAIT-padded,
  operations.cpp:129). `op[d]` valid ∀ d∈[0,depth). `is_forward(op,d)` =
  `op[d]==ActionType::FORWARD`. (Used verbatim by the gait/idle blocks at
  epibtx.cpp:1064, 1100-1116, so the pattern is proven.)

### 0.4 HM access (heuristic_matrix.hpp:128-136; verified)
- `get_hm().get(source_node, target_pos)` → uint32_t. `source_node` = graph node,
  `target_pos` = 1-based cell. Returns `HeuristicMatrix::kInvalidDist` if source
  unreachable from target (disconnected — MEMORY project_bos_disconnected_crash).
  **Must guard kInvalidDist** (do NOT subtract it; treat the step as 0 progress).
- `dist_hm = get_hm().get(path.back(), target)` is already computed at
  epibtx.cpp:591 — the endpoint distance. My per-step terms additionally need
  `get_hm().get(prev_node, target)` for each d — that is `depth` extra HM lookups
  per (r,op). HM `get` is an O(1) indexed load (header inline, hm.hpp:133-136).

### 0.5 The scale the term lives in — THE key design constraint (verified)
The return path (epibtx.cpp:756-1090):
1. `raw = base + depth` (base = HM endpoint dist on the test maps).
2. `dist = compress(raw)` — but **flagship has `dist_compress_random_only = true`**
   (config.hpp:1395). On the TEST set: `dense = maze/room/rand-A..D`, `tunel =
   tunnel-*`. Compression is gated `gate_ok = !random_only || map==RANDOM`
   (epibtx.cpp:765-766). ⇒ **On maze/room/tunnel: compression OFF → `dist = raw`
   (linear HM cells, ~0..200).** On rand-A..D (RANDOM): compression ON →
   `dist = 12·log1p(raw)` (~0..60).
3. early-hit override (epibtx.cpp:808-815): if op-path hits target at step d,
   `dist = d - early_hit_bonus·(depth-d)` (tiny integer ≤ depth). **This is an
   override, not additive — it discards the HM term.** So arrival is *already*
   special-cased; my arrival idea (C3) makes it a graded, power-weighted bonus.
4. final (epibtx.cpp:1088-1090): `dist = dist·ops_size - desired` (gait off) — the
   `·ops_size` (~|ops|≈100s) lifts dist into a coarse band, `-desired` is a sub-tie.

**Two distinct injection points, very different magnitudes:**
- **(A) into `base` BEFORE compress** (like stuck/congestion lifts, epibtx.cpp:668-741):
  term is in raw HM-cell units, gets `log1p`-compressed on RANDOM and stays linear
  elsewhere — *uniform treatment with the backbone*. This is the SAFE pattern and
  what I use for the progress bonus (C1) and detour penalty (C2): a bonus of "3
  cells of credited forward progress" reads the same as "3 cells closer endpoint"
  on every map family. **Subtract from `base`** for a bonus.
- **(B) into `dist` AFTER the `·ops_size` multiply** (like early_hit semantics): a
  term here is NOT multiplied by ops_size, so to move the coarse band it must be
  ~ops_size in magnitude. Only the arrival bonus (C3) wants this, mirroring how
  early_hit already lives pre-multiply as an integer ≤ depth — I instead make
  arrival a *post-multiply additive* so it co-exists with (not overrides) the HM
  ordering and is power-weighted via the score (see C3 for the exact reasoning).

### 0.6 robot_power & where the term is computed (verified)
- `robot_power[r]` (epibtx.cpp:2029-2066): rank by priority asc,
  `power0=(N+1-rank)/(N+1)`, `power=power0^exp` (exp map-gated: 2.0 on warehouse,
  `robot_power_exponent` default 3.0 on SIMPLE/RANDOM/ROOM/MAZE). The score
  multiplies the WHOLE dist-diff by `robot_power[r]` (epibtx.cpp:1139). So any term
  I fold into `dist` is *automatically* priority-weighted by the score — I do NOT
  re-multiply by power inside get_smart_dist_IMPL (would double-count).
- All terms computed inside `get_smart_dist_IMPL`, called O(N·|ops|) per
  init_smart_dist_dp and again whenever LNS reads `smart_dist_dp` (it's a cache —
  LNS does NOT recompute get_smart_dist_IMPL per iteration; it reads the DP filled
  once per solve, epibtx_lns.cpp uses get_smart_dist via the cache). **⇒ cost of my
  terms = O(N·|ops|·depth) ONCE per planner tick, NOT per LNS iteration.** Cheap.
  (Confirmed: try_build/consider call update_score which calls get_smart_dist =
  smart_dist_dp lookup, epibtx.cpp:1122-1124 — pure array read.)

### 0.7 Neighbor/reservation validity (for completeness; this lens does NOT use them)
`used_pos`/`used_edge` are partially filled during build (LENS B's substrate). LENS
C is purely single-agent HM geometry over the op-path — it reads ONLY
`get_hm`/`get_nodes_path`/`get_poses_path`/`get_operations`, all read-only and
fully valid at init_smart_dist_dp time (filled before any build). So NO post-pass
and NO neighbor-validity concern for any C-idea. (This is also why the terms can
live in the DP cache: they don't depend on other agents' chosen ops.)

---

## How this lens differs from the endpoint score (shared rationale)

The endpoint score = `(hm(endpoint)+depth)` collapses two very different ops to the
same value: a clean **F-F-F** run (3 cells of real motion) and a **R-R-F** spin
(rotate twice, 1 cell) can end the same HM distance away if geometry lines up — yet
the first physically delivers 3× the displacement and is far less likely to stall.
The endpoint also can't see a **there-and-back wander** (op goes away then back to a
close endpoint) which is collision-prone on the contended horizon. LENS C credits
the *shape* of the path:
1. **C1** credits per-step forward HM-reduction (the literal "forward work"),
2. **C2** penalizes wander (steps that move away from goal mid-path),
3. **C3** explicitly rewards an op-path that REACHES the target (throughput = arrivals).

Crucially all three are **gate-safe by construction** (§0.2): WWW=0 is the floor, a
sacrificial backward FORWARD contributes 0 (clamped), never negative — so the
iter1 failure mode (consider-gate rewarded *not moving* by keeping endpoints close,
throughput → 0) cannot recur: standing still scores 0 here, motion scores ≥ 0.

---

## IDEA C1 — `obj_path_progress` (per-step forward HM-reduction folded into base)

### What & why-throughput
Add, to the op's score, the sum over the op-path of per-step HM reduction across
FORWARD steps only — the "executed forward work" of the plan. Rotations/waits
contribute 0; a FORWARD that increases HM (sacrificial/detour) contributes 0 (clamp).
Maximizing this makes LNS prefer ops that *actually advance cells toward goals*
within the horizon over ops that merely END close (which may require an
unconvertible rotation, or be a lucky-geometry endpoint). On tunnels/dense, "net
forward cells committed per tick" is the physical substrate of throughput
(arrivals = delivered displacement), and crediting it directly biases the local max
LNS finds toward higher-flow configurations. It is the live-objective analogue of
iter2's M1 (which the iter2 ranking placed #2, behind only the ratio form).

### Where (exact insertion point)
epibtx.cpp, inside `get_smart_dist_IMPL`, in the BEFORE-compress region next to the
existing stuck/congestion lifts — insert **after line 674** (end of the
`congestion_lambda` block) and **before line 675** (the movement-heatmap comment),
so it modifies `base` and is then compressed uniformly with the backbone.

### Formula (define symbols)
For robot r, op `o=desired`, nodes path `P=[P_0..P_{D-1}]`, `P_{-1}=robots[r].node`,
target `T`, depth `D`:
```
progress(r,o) = Σ_{d=0..D-1}  [o[d]==FORWARD] · max(0, hm(P_{d-1},T) − hm(P_d,T))
base -= round(progress_lambda · progress(r,o))          // BONUS ⇒ subtract
```
- `[·]` = Iverson bracket; `max(0,·)` clamps sacrificial/detour FORWARD to 0
  (gate-safety, §0.2). `hm` = `get_hm().get`, kInvalidDist → step contributes 0.
- Subtract because lowering dist raises the score diff (§0.1). `progress` is in
  HM-cell units → same scale as `base` → compresses correctly on RANDOM (§0.5A).
- Clamp the result so `base` cannot go negative (raw=base+depth feeds log1p which
  needs ≥0; the existing code already does `std::max<int64_t>(0,raw)` at line 770,
  so a negative base is tolerated, but I clamp progress' subtraction to leave base
  ≥ 0 to avoid inverting the early-hit/ordering on near-goal agents).

### Default-off guard
`progress_lambda` default 0.0 ⇒ `round(0.0·…)==0` ⇒ `base -= 0` ⇒ byte-identical.

### Pseudocode (verified APIs only; C++-ish)
```cpp
// after the congestion_lambda block (epibtx.cpp:~674), before movement-heatmap.
if (cfg_epibtx.path_progress_lambda > 0.0) {
    const uint32_t target_cell = robots[r].target;          // robots[r].target (1-based)
    if (target_cell != 0) {
        const auto &nodes = path;                            // == get_nodes_path(node,desired)
        const auto &op    = get_operations()[desired];
        uint32_t prev_node = robots[r].node;
        const uint32_t depth_local = depth;                  // cfg_epibt.depth, already in scope
        double progress = 0.0;
        for (uint32_t d = 0; d < depth_local; d++) {
            const uint32_t cur_node = nodes[d];
            if (cur_node != 0u && op[d] == ActionType::FORWARD) {
                const uint32_t h_prev = get_hm().get(prev_node, target_cell);
                const uint32_t h_cur  = get_hm().get(cur_node, target_cell);
                if (h_prev != HeuristicMatrix::kInvalidDist
                    && h_cur != HeuristicMatrix::kInvalidDist
                    && h_prev > h_cur) {
                    progress += static_cast<double>(h_prev - h_cur);
                }
            }
            if (cur_node != 0u) {
                prev_node = cur_node;
            }
        }
        int64_t bonus = static_cast<int64_t>(cfg_epibtx.path_progress_lambda * progress);
        if (bonus > base) {                                  // keep base >= 0
            bonus = base;
        }
        base -= bonus;
    }
}
```
Cost: depth extra HM lookups per (r,op) ⇒ O(N·|ops|·depth) once per tick.

### Risk / how it could backfire
- **Double-counting the endpoint signal.** The base already encodes endpoint HM;
  C1 adds per-step forward credit on TOP. With λ too large, two near-goal agents
  that both end 1 cell closer but one via FFW vs one via FWW could be over-separated,
  pulling LNS budget toward "look busy with forward steps" even when the endpoint is
  identical. Mitigation: λ small (sweep {0.25, 0.5, 1.0}); the clamp keeps it ≥0 so
  it can only *add* preference for motion, never invert the backbone.
- **LNS over-optimizes the proxy.** Because the term is in the DP cache (fixed per
  tick), LNS reshuffles ops to maximize Σ over agents — it could pick a global
  config with high committed-forward-sum but more head-on conflicts (C1 is
  single-agent, blind to inter-agent flow). On a pure 1-wide tunnel where someone
  MUST step back to let a convoy pass, C1 gives that backward op 0 (not negative) so
  it's *neutral*, not punished — but it also doesn't *reward* the sacrifice, so LNS
  has no extra reason to pick it. Net: C1 should not *hurt* tunnels (backward = WAIT
  = 0), and helps where forward room exists (dense/rand). If a tunnel regression
  appears, gate via `*_RANDOM_ONLY` (allowed pattern) — but I expect it map-neutral.
- Magnitude on RANDOM is log1p-squashed (good — matches base), on maze linear (good).

### Knobs
- `path_progress_lambda` (double ≥0, default 0.0). Sweep {0.25, 0.5, 1.0}.
- Optional `path_progress_random_only` (bool, default false) if a maze/tunnel
  regression shows up — gate to RANDOM like dist_compress.

---

## IDEA C2 — `obj_detour_penalty` (penalize path wander away from goal)

### What & why-throughput
Penalize the op for any *intermediate* step that moves AWAY from the goal (HM
increases mid-path), even if the endpoint is close. A there-and-back / sideways-then-
forward path that ends near is more collision-prone on the contended horizon and is
a symptom of the planner being shoved; a clean monotone descent has zero wander. By
adding a wander penalty, LNS prefers *straight directed* committed motion, which
sustains corridor flow (fewer mid-horizon reversals that desync convoys). This is
the live-objective analogue of iter2's M3 wander term.

### Where
Same region as C1, BEFORE compress. Insert immediately AFTER the C1 block (so
progress-bonus and wander-penalty compose on `base` before log1p). If C1 not shipped,
insert after epibtx.cpp:674.

### Formula
```
wander(r,o) = Σ_{d=0..D-1} max(0, hm(P_d,T) − hm(P_{d-1},T))    // away-steps only
base += round(detour_lambda · wander(r,o))                      // PENALTY ⇒ add
```
- Counts only HM-increasing steps (any action, incl. a backward FORWARD or a
  rotation that doesn't change cell → 0). `max(0,·)` ⇒ a toward-step never gives a
  negative penalty. Add to base (penalty raises dist, lowers score diff).
- HM-cell units ⇒ compresses with base on RANDOM (§0.5A).

### Default-off guard
`detour_lambda` default 0.0 ⇒ `round(0.0·…)==0` ⇒ `base += 0` ⇒ byte-identical.

### Pseudocode (verified APIs only)
```cpp
if (cfg_epibtx.detour_lambda > 0.0) {
    const uint32_t target_cell = robots[r].target;
    if (target_cell != 0) {
        const auto &nodes = path;
        uint32_t prev_node = robots[r].node;
        uint32_t h_prev = get_hm().get(prev_node, target_cell);
        double wander = 0.0;
        for (uint32_t d = 0; d < depth; d++) {
            const uint32_t cur_node = nodes[d];
            if (cur_node == 0u) {
                continue;
            }
            const uint32_t h_cur = get_hm().get(cur_node, target_cell);
            if (h_prev != HeuristicMatrix::kInvalidDist
                && h_cur != HeuristicMatrix::kInvalidDist
                && h_cur > h_prev) {
                wander += static_cast<double>(h_cur - h_prev);
            }
            if (h_cur != HeuristicMatrix::kInvalidDist) {
                h_prev = h_cur;
            }
            prev_node = cur_node;
        }
        base += static_cast<int64_t>(cfg_epibtx.detour_lambda * wander);
    }
}
```
Cost: depth HM lookups per (r,op) — shares the walk with C1 if both on (can merge).

### Risk / how it could backfire
- **THIS IS THE GATE-DANGER IDEA OF THE LENS.** Penalizing away-steps directly
  punishes the *sacrificial backward step that clears a tunnel* — exactly the move
  the iter1 consider-gate killed (THROUGHPUT_VERDICT: forbidding backward steps that
  clear congestion → tunnels −95..−99%). A backward FORWARD increases HM ⇒ `wander`
  rises ⇒ that op is penalized ⇒ LNS avoids it ⇒ deadlock on 1-wide corridors. **So
  C2 must default OFF and, if ever enabled, be `detour_random_only`-gated to RANDOM
  only** (open maps where wander is genuinely wasteful and there's room to route
  around, vs maze/tunnel where a temporary back-step is the only way through). I
  flag this loudly: C2 is the *most likely to regress tunel* and should be A/B'd on
  rand-* in isolation first.
- Even on RANDOM, λ too large turns the planner conservative (avoids any detour even
  when the direct cell is blocked), reducing exploration. Sweep small {0.25, 0.5}.

### Knobs
- `detour_lambda` (double ≥0, default 0.0).
- `detour_random_only` (bool, default **true** when shipped — opposite of C1 — so
  even an accidental λ>0 won't touch tunnels). Sweep on rand-* only.

---

## IDEA C3 — `obj_arrival_bonus` (explicit graded reward for reaching the goal)

### What & why-throughput
Throughput is *literally* goal arrivals. The flagship already special-cases an
op-path that reaches target (early-hit override sets dist=d, epibtx.cpp:808-815),
but (a) it OVERRIDES the HM term (so among two arriving ops only `d` and op-index
break ties — fine) and (b) the *magnitude* of "arrived" vs "ended 1 cell away" in
the final `·ops_size` band is just the difference of small integers, so an arriving
op barely outscores a near-miss after power-weighting. C3 adds an explicit,
power-weighted, timing-graded bonus for an op whose path STEPS ONTO the target
within the horizon — making LNS actively trade other agents' minor progress to let
an about-to-finish agent finish. Directly shapes the local max toward arrivals (the
metric we score). Live analogue of iter2's M5.

### Where (exact insertion point + WHY post-multiply)
epibtx.cpp, AFTER the final `dist = dist·ops_size - desired` (the gait/else block,
line 1088-1091), and BEFORE the idle_tail/f_streak block (line 1098). Reason: the
arrival reward must move the *coarse* band (it should dominate a 1-cell endpoint
difference), so it lives in the post-multiply scale (~ops_size per "step earlier"),
mirroring how early_hit semantically sits at the integer-d scale but here amplified.
Placing it post-multiply also means it composes with (does not get overridden by)
the early-hit dist=d that fired upstream — for an arriving op early-hit already set
a tiny dist; C3 makes it tinier still (more negative) the earlier the arrival.

NOTE the interaction with early-hit: when the path hits target, line 808-815 sets
`dist` to a small `d`-based value and `break`s. C3 then reads the SAME arrival (re-
scan poses_path or reuse a flag) and subtracts a band-scale bonus. I recompute the
arrival step cheaply (one poses_path scan) to stay self-contained; alternatively
capture the early-hit `d` in a local. Both are O(depth).

### Formula
```
arrive_d(r,o) = min{ d∈[0,D) : poses_path[d] == T }   (or "none")
if arrived:
    dist -= round(arrival_bonus · (D − arrive_d) · ops_size)      // post-multiply
```
- `(D − arrive_d)` = "how early" (arrive at step 0 worth D, at step D−1 worth 1),
  matching early_hit_bonus semantics (epibtx.cpp:810-812). `·ops_size` lifts it into
  the band so an arrival decisively beats a non-arrival of similar endpoint.
- Subtract (bonus). Power-weighting is automatic via update_score's `·robot_power`.

### Default-off guard
`arrival_bonus` default 0.0 ⇒ `round(0.0·…)==0` ⇒ `dist -= 0` ⇒ byte-identical.
(Even though the early-hit branch runs regardless, with bonus=0 C3 adds nothing.)

### Pseudocode (verified APIs only)
```cpp
// AFTER: dist = dist * ops_size - desired;  (epibtx.cpp:~1090)
if (cfg_epibtx.arrival_bonus > 0.0) {
    const uint32_t target_cell = robots[r].target;
    if (target_cell != 0) {
        const auto &poses = get_operations_map().get_poses_path(robots[r].node, desired);
        for (uint32_t d = 0; d < depth; d++) {
            if (poses[d] == target_cell) {
                const int64_t ops_size = static_cast<int64_t>(get_operations().size());
                dist -= static_cast<int64_t>(
                        cfg_epibtx.arrival_bonus
                        * static_cast<double>(depth - d) * static_cast<double>(ops_size));
                break;
            }
        }
    }
}
```
Cost: one poses_path scan (depth) per (r,op), no HM call ⇒ cheapest C-idea.

### Risk / how it could backfire
- **Starving everyone else for one arrival.** If `arrival_bonus` is large, LNS will
  sacrifice large amounts of other agents' progress (because the bonus is band-scale
  and power-weighted) to secure ONE arrival — could *lower* aggregate throughput by
  jamming the corridor behind the finishing agent. Mitigation: bonus small enough
  that an arrival is worth ~1-2 HM-band steps, not 10 (sweep {0.5, 1.0, 2.0} where
  the `·ops_size` already provides the band lift; effective weight = bonus·(D−d)).
- **Over-counting "already on target" agents.** An agent sitting ON its just-
  completed target awaiting reassignment has `poses[d]==target` for a WWW op (d
  arbitrary) → gets the bonus for standing. That's a *spurious* reward for NOT
  moving — a (milder) echo of the gate failure. **Mitigation (recommended default):
  guard `if (get_hm().get(robots[r].node, target_cell) != 0)`** so only genuine
  *new* arrivals (start not already on goal) get the bonus — one extra HM lookup,
  kills the standing-on-goal exploit. I'd ship C3 *with* this guard, not without.
- Sparse signal on depth=3 (few agents are within 3 cells of goal each tick) → low
  variance contribution; safe but may be a small effect. Pairs well with C1.

### Knobs
- `arrival_bonus` (double ≥0, default 0.0). Sweep {0.5, 1.0, 2.0}.
- `arrival_exclude_on_goal` (bool, default **true**): the hm(start)!=0 guard above.

---

## IDEA C4 — `obj_progress_ratio` (forward-commit RATIO, scale-free, in base)

### What & why-throughput
iter1 named `motion_ratio` (fraction of agents that MOVE) the single strongest
simple throughput tracker; iter2 ranked its plan-side analogue M4 #1. C4 ports that
intuition into the live objective as a *bounded* per-agent bonus = fraction of the
op's steps that are productive-forward (FORWARD reducing HM), scaled to a small
constant HM-cell credit. Unlike C1 (magnitude — dominated by far agents with huge
HM deltas), C4 is bounded in [0,1] per agent before scaling, so it credits "this op
is mostly productive motion" uniformly across near- and far-goal agents — robust to
the far-agent-domination problem the endpoint score has (the very thing
dist_compress was added to fix, config.hpp:348-351). Maximizing the fleet sum of a
bounded forward-fraction biases LNS toward configs where *more agents are moving
productively*, the closest objective-side mirror of motion_ratio.

### Where
Same BEFORE-compress region as C1/C2 (after epibtx.cpp:674). Folds into base.

### Formula
```
fwd_steps(r,o)  = #{ d : o[d]==FORWARD AND hm(P_d,T) < hm(P_{d-1},T) }
ratio(r,o)      = fwd_steps / D                                   // ∈ [0,1]
base -= round(progress_ratio_lambda · ratio · D)                 // BONUS; ·D → cell-scale
```
- Multiplying the [0,1] ratio by `D` puts the bonus on a "0..depth cells" scale so
  it reads comparably to base/C1 (a fully-forward op gets ~depth cells of credit).
- Bounded per agent ⇒ a single far agent can contribute at most `λ·D`, can't
  dominate (the C1 risk). Clamp base ≥ 0 as in C1.

### Default-off guard
`progress_ratio_lambda` default 0.0 ⇒ subtract 0 ⇒ byte-identical.

### Pseudocode (verified APIs)
```cpp
if (cfg_epibtx.progress_ratio_lambda > 0.0) {
    const uint32_t target_cell = robots[r].target;
    if (target_cell != 0 && depth > 0) {
        const auto &nodes = path;
        const auto &op    = get_operations()[desired];
        uint32_t prev_node = robots[r].node;
        uint32_t fwd_steps = 0;
        for (uint32_t d = 0; d < depth; d++) {
            const uint32_t cur_node = nodes[d];
            if (cur_node != 0u && op[d] == ActionType::FORWARD) {
                const uint32_t h_prev = get_hm().get(prev_node, target_cell);
                const uint32_t h_cur  = get_hm().get(cur_node, target_cell);
                if (h_prev != HeuristicMatrix::kInvalidDist
                    && h_cur != HeuristicMatrix::kInvalidDist
                    && h_cur < h_prev) {
                    fwd_steps++;
                }
            }
            if (cur_node != 0u) {
                prev_node = cur_node;
            }
        }
        const double ratio = static_cast<double>(fwd_steps) / static_cast<double>(depth);
        int64_t bonus = static_cast<int64_t>(
                cfg_epibtx.progress_ratio_lambda * ratio * static_cast<double>(depth));
        if (bonus > base) {
            bonus = base;
        }
        base -= bonus;
    }
}
```
Cost: depth HM lookups per (r,op); identical walk to C1 (mergeable).

### Risk / how it could backfire
- **Near-degenerate with C1.** C4 and C1 credit the same FORWARD-reducing steps;
  shipping both risks double-weighting motion. Recommend A/B C1 vs C4 *separately*,
  keep the better single one (iter2 prior: ratio M4 > magnitude M1). Don't enable
  both at full λ.
- **Caps real magnitude.** Because it's bounded, a long clean 3-forward run toward a
  far goal gets the same ratio (1.0) as a short 3-forward run toward a near goal —
  C4 is deliberately blind to *how much* HM was reduced, only *how forward-pure* the
  op is. On dense where a few agents make big runs, that magnitude is throughput-
  relevant and C4 under-credits it; that's why it's offered alongside C1, not as a
  strict replacement. Sweep λ {0.5, 1.0, 2.0}.
- Same tunnel-neutrality as C1 (backward = 0, not negative) ⇒ should not regress
  tunel; if it does, `*_RANDOM_ONLY` gate.

### Knobs
- `progress_ratio_lambda` (double ≥0, default 0.0).
- `progress_ratio_random_only` (bool, default false) as a safety gate.

---

## Recommended A/B order (single-change isolation, per project loop protocol)
1. **C1 `path_progress`** — magnitude forward-credit, in base, gate-safe, map-neutral.
   Most defensible first try. Sweep λ {0.25,0.5,1.0} on tunel+dense.
2. **C3 `arrival_bonus`** (with `arrival_exclude_on_goal=true`) — most throughput-
   shaped, cheapest, orthogonal to C1 (different injection point). Try solo, then C1+C3.
3. **C4 `progress_ratio`** — only if C1 disappoints (it's the ratio rival); A/B
   C1-vs-C4, keep one.
4. **C2 `detour_penalty`** — LAST, `detour_random_only` ONLY, rand-* in isolation;
   highest tunel-regression risk (it punishes the corridor-clearing backstep).

## Cross-cutting correctness / adversarial review
- **Scale audit redone (§0.5):** on tunel/maze/room compression is OFF (random_only
  gate) ⇒ base is linear HM; C1/C2/C4 fold into base in HM-cell units ⇒ correct
  magnitude. On rand-* compression is ON ⇒ base+term get log1p'd together ⇒ term is
  squashed consistently with backbone. No map sees a raw-vs-compressed mismatch. ✓
- **kInvalidDist:** every HM read guarded; disconnected-component agents (Boston-
  like) contribute 0, no crash (MEMORY project_bos_disconnected_crash). ✓
- **node==0 / off-grid:** guarded defensively though validated ops never produce it
  (§0.3). ✓
- **WWW reference:** all four terms are 0 for op 0 ⇒ score auto-references standing;
  a moving op must beat 0 (no gate-style "reward for not moving") EXCEPT the C3
  on-goal-WWW exploit, killed by `arrival_exclude_on_goal`. ✓
- **Cost:** all O(N·|ops|·depth) ONCE per tick (terms live in smart_dist_dp cache,
  not recomputed per LNS iteration — §0.6). depth=3 ⇒ ~3 HM loads/op extra. ✓
- **Default-off proof:** each term's λ/bonus default 0.0 makes
  `static_cast<int64_t>(0.0·…)==0`, so `base±0` / `dist-0` ⇒ byte-identical
  flagship — same idiom as early_hit_bonus/idle_tail_penalty/stuck_lambda already in
  the file. ✓
- **Overflow:** progress/wander ≤ depth·max_HM (~3·65534) fits int64 trivially;
  ops_size·(depth)·bonus in C3 ~ 100·3·2 = 600, negligible vs the existing
  dist·ops_size (~200·100). No signed overflow. ✓
- **`robots[r].target` access:** used directly at epibtx.cpp:586 (`const uint32_t
  target = robots[r].target;`) — confirmed valid member, 1-based cell, 0 = no task.
  My guard `target!=0` matches existing skips. ✓

## Config wiring needed (for the implementer — verified pattern)
Each knob = (1) field in `struct EpibtxConfig` (config.hpp near line 357-393), (2)
default in the flagship literal (config.hpp near line 1393-1437), (3)
`parse_*_env` line in config.cpp (near line 330-356). Env names:
`LORR_EPIBTX_OBJ_PATH_PROGRESS_LAMBDA`, `LORR_EPIBTX_OBJ_DETOUR_LAMBDA`,
`LORR_EPIBTX_OBJ_DETOUR_RANDOM_ONLY`, `LORR_EPIBTX_OBJ_ARRIVAL_BONUS`,
`LORR_EPIBTX_OBJ_ARRIVAL_EXCLUDE_ON_GOAL`, `LORR_EPIBTX_OBJ_PROGRESS_RATIO_LAMBDA`
(+ `_RANDOM_ONLY` gates). Use `parse_nonneg_double_env` for λ/bonus (≥0 keeps the
sign monotone-safe), `parse_bool_env` for gates — same helpers as the existing
epibtx knobs at config.cpp:330-356.
