# iter3 — LENS B: INTER-AGENT FLOW / FOLLOW / ANTI-HEADON objective terms

Goal: add terms to the EPIBTX objective (`cur_score`, which `EPIBTX_LNS::consider`
hill-climbs) that reward COORDINATED motion — convoy / follow-the-leader, agents in
a corridor moving the same way — and penalize HEAD-ON / cross conflicts and stepping
into cells that are about to be blocked. This is what turns tunnels/dense from
deadlock into flow. Every term is behind an env flag, default OFF ⇒ byte-identical to
the current flagship.

ALL APIs below were re-opened and verified against code (file:line cited). No source
file was modified.

---

## 0. THE CENTRAL TIMING / VALIDITY PROBLEM (solved explicitly)

The task warns: "score each agent in isolation… think carefully about WHEN neighbor
info is valid." Here is the verified resolution — it dictates the whole design.

### 0.1 Two clocks, two tables

- **`smart_dist_dp[r][op]`** is filled ONCE in `init_smart_dist_dp()`
  (epibtx.cpp:2475-2516, parallel worker calling `get_smart_dist_IMPL`) and then
  cached. It is read by `get_smart_dist` (epibtx.cpp:1122-1124). At that moment the
  reservation tables `used_pos` / `used_edge` are **completely empty** (they are
  reset in `init_used_pos_edge_and_order` / cleaned in `cleanup_used_via_prev_paths`
  before any build). VERIFIED: build/LNS run AFTER `init_smart_dist_dp` in both
  `EPIBTX::solve` (init order epibtx.cpp:2424-2427) and `clear()`
  (epibtx.cpp:2660-2674). ⇒ **A flow term placed inside `get_smart_dist_IMPL` that
  reads `used_pos`/`used_edge` would always see -1 (no neighbors), AND would be
  frozen into the DP — never re-evaluated as LNS moves neighbors.** So
  `get_smart_dist_IMPL` is the WRONG place for any term depending on *planned*
  neighbor paths.
  - The ONLY neighbor signal available in `get_smart_dist_IMPL` is `pos_to_robot_`
    (epibtx.cpp:2483-2488): cell(1-based) → robot id of the agent **currently
    standing** there this tick (static, pre-solve). The existing blocker-penalty
    (epibtx.cpp:971-1033) already uses exactly this. Useful for "is my op-path
    endpoint a cell a *currently-standing* agent is vacating" but NOT for
    coordinating with neighbors' *chosen ops*.

- **`update_score(r, desired, sign)`** (epibtx.cpp:1137-1140) is called from
  `add_path` (epibtx.cpp:1198, AFTER r's own cells/edges are written into the tables)
  and `remove_path` (epibtx.cpp:1240, AFTER r's own cells/edges are wiped). It mutates
  `cur_score` directly. **This is the hook**: `used_pos`/`used_edge` here hold the
  CURRENTLY-COMMITTED ops of every other agent in the build, and any delta we add to
  `cur_score` here is automatically what `consider()` (epibtx_lns.cpp:50-55,
  `old_score - 1e-6 <= cur_score`) accepts/rejects against — i.e. LNS hill-climbs it.

### 0.2 The reversibility hazard (and the rule that fixes it)

`cur_score` today is a clean **state function**: `cur_score = Σ_r g(r)` where
`g(r) = (smart_dist(r,0) − smart_dist(r,desires[r]))·robot_power[r]` depends ONLY on
`desires[r]` — independent of every other agent. `add_path` adds `g(r)`, `remove_path`
subtracts `g(r)`; perfectly reversible, so the deep recursive push/undo in
`try_build` (epibtx_lns.cpp:57-120) leaves `cur_score` exact when a branch is rolled
back.

A flow term `flow(r)` that depends on NEIGHBORS' reservations breaks this UNLESS it
is computed identically at the +1 and −1 calls for the same `(r, desired)`. The
ordering is **asymmetric**:
- `add_path`: writes r's cells → THEN `update_score(+1)` (r IS in the table).
- `remove_path`: wipes r's cells → THEN `update_score(−1)` (r is NOT in the table).

**THE RULE (correctness invariant):** `flow(r)` MUST exclude r's own cells/edges from
the neighbor scan (`if (occ == r) continue;` — the blocker-penalty already does this,
epibtx.cpp:989). Then `flow(r)` is a pure function of (r's op geometry, the OTHER
agents' reservation state), identical whether r's own cells are present or not. Within
a single `add_path`/`remove_path` pair inside one `try_build` step, the *other* agents'
state is unchanged between the matching +1/−1, so the term telescopes exactly and undo
stays exact. This is the same contract the tables themselves rely on (`get_used`
epibtx.cpp:533-577 also reports only `other != r`).

There is ONE residual subtlety: in a chain push (`try_build` recursion), neighbor B is
removed/re-added *between* r's add and r's later remove. With a neighbor-dependent
term, `flow(r)` could differ across that span, so a rolled-back chain might not restore
`cur_score` to the bit. Mitigations, in order of safety:
1. **Symmetric pairwise form (idea 1 & 2):** make `flow` a sum of *pairwise* terms
   `φ(r, j)` that are **symmetric** — when we add r's interaction with j we add the
   SAME quantity that j's path would contribute to j's own score w.r.t. r. Then the
   global `cur_score` is path-order-independent (it equals `Σ_{unordered pairs} φ`),
   and any sequence of reversible add/remove that ends in the same desires-set yields
   the same score regardless of intermediate order. (We DOUBLE-count: add φ(r,j) to
   the score when scoring r AND when scoring j; that's fine — it just scales λ.)
2. **Post-pass (idea 4):** don't touch the incremental score at all; recompute a
   single global flow bonus over FINAL desires once after `solve()`. Bit-exact,
   zero hazard, but does NOT steer LNS (only re-ranks incumbents / re-accepts).
3. **best_incumbent guard:** `LORR_LNS_BEST_INCUMBENT` (epibtx_lns.cpp:31-34,
   208-239) already snapshots best desires and rebuilds tables from them — a flow
   term combined with this is robust to any small score drift, because the final
   state is rematerialized from `best_desires`.

### 0.3 Geometry primitives available at `update_score` time (verified)

- r's op-path: `get_operations_map().get_nodes_path(robots[r].node, desired)` and
  `get_poses_path(...)` → length-`depth` (=3) vectors; `poses[d]` = 1-based cell after
  d+1 actions, `nodes[d]` = graph node (carries direction). `poses[d]==0` = off-grid
  sentinel. For a validated op ALL entries are non-zero (collapse rule, verified in
  iter2 notes §0.2). (operations_map.hpp:29-33.)
- `used_pos(pos, d)` = robot id whose op occupies cell `pos` at depth d, or -1.
  `used_edge(directed_edge_id, d)` = robot id, or -1. Members of EPIBTX
  (epibtx.hpp:121-124), `Matrix<uint32_t>`.
- Direction / adjacency: `get_graph().get_pos(node)` → `Position` with `.get_pos()`
  (cell), `.get_dir()` (0=E,1=S,2=W,3=N — action_model.hpp:21-26), `.get_row()`,
  `.get_col()` (position.cpp:30-44). `Position::move_forward()` (position.cpp:50-63)
  steps one cell in `dir`. `(dir+2)%4` = opposite; `(dir±1)%4` = perpendicular
  (forward_edges6 doc, graph.hpp:40-53). `get_graph().get_node(pos, dir)` →
  node (graph.hpp:76). `get_graph().get_to_directed_edge(node, action)` (graph.hpp:82)
  / `get_forward_edges6(node)` (graph.hpp:84) give edge ids.
- `robots[occ]`: `.node`, `.pos`, `.target`, `.priority`, `.in_delay`,
  `.is_disable()`, `.in_forward_primitive()` (robot.hpp:12-48). So once we know a
  neighbor id `occ` from a table, we can read its heading and whether it is stuck.
- `robot_power[r]` ∈ (0,1] (epibtx.hpp:105; recompute_order_and_power
  epibtx.cpp:2029-2060). Reused to weight flow contributions consistently with the
  base objective.

### 0.4 Config / flag wiring (verified pattern)

Two equally-valid patterns exist in this file:
- **Config field + env parse**: add `double obj_*` to `EpibtxConfig`
  (config.hpp:325-703), default `0.0` in `CONFIG_DEFAULT` (config.cpp:1380-1503), parse
  with `parse_nonneg_double_env("LORR_EPIBTX_OBJ_*", …)` (config.cpp:330-380 style).
  Read via `get_config().planner.epibtx.obj_*`. PREFERRED (matches dist_compress,
  stuck, dijkstra).
- **Raw file-static `std::getenv`** like the existing blocker-penalty
  (epibtx.cpp:959-970). Lighter, but read once → not test-sweepable per-run without a
  fresh process (fine here: run_remote starts a fresh binary per env). Acceptable for
  a throwaway A/B but use the config pattern for anything shipped.

Default `0.0` ⇒ the whole block is skipped (guarded by `if (λ > 0.0)`), so
`update_score` reduces to the exact two-line flagship form ⇒ byte-identical. Map-gate
(if a term helps tunel/dense but not warehouse) via a `*_RANDOM_ONLY`-style bool
mirroring `dist_compress_random_only` (config.cpp:332) — but our TEST is tunel+dense,
which are NOT MapType::RANDOM (tunel→?, dense→RANDOM? verify per-scenario; gate on the
*target* map types, not a blanket RANDOM-only).

---

## IDEA 1 — `follow_bonus`: reward stepping into a cell a neighbor VACATES (convoy)

**Flag:** `LORR_EPIBTX_OBJ_FOLLOW_LAMBDA` (double, default 0.0 → off).
Optional companion `LORR_EPIBTX_OBJ_FOLLOW_SAMEDIR` (bool, default 1) to require the
neighbor to be heading the same way (true convoy) vs any vacate (looser).

**Where:** `EPIBTX::update_score`, epibtx.cpp:1137-1140 — append a guarded block AFTER
the existing `cur_score += sign * diff * robot_power[r];`. (Same function the whole
objective lives in; `sign` carries the add/remove polarity so the term auto-reverses.)

**Intuition (the core flow signal):** in a corridor, throughput happens when agent r
moves INTO the cell that the agent ahead is LEAVING the same tick — a convoy shifts
forward as a unit. Encode: for each step d≥1 of r's op, if r ENTERS cell C at depth d
(C = poses[d], and r actually moved there, poses[d]≠poses[d-1]), and some neighbor j≠r
occupied C at depth d−1 but does NOT occupy C at depth d (j vacated C), award a bonus.
Optionally require j's heading at the relevant step ≈ r's heading (same-direction
convoy, not a perpendicular cross).

**Formula (added to objective, summed over r):**
```
follow(r) = Σ_{d=1..depth-1}  [ r moved into C=poses[d] ]
                              · [ ∃ j≠r : used_pos(C,d-1)=j  ∧  used_pos(C,d)≠j ]
                              · same_dir_ok(r,j,d)
                              · robot_power[r]
cur_score += sign · FOLLOW_LAMBDA · follow(r)
```
`same_dir_ok` = (heading of r's move at step d) == (heading j had when it sat at C);
r's heading at step d is derivable from `get_graph().get_pos(nodes[d]).get_dir()`,
j's from `robots[j].pos.get_dir()` (its current/committed heading). With
`FOLLOW_SAMEDIR=0`, `same_dir_ok≡1`.

**Pseudocode (C++-ish, verified APIs, default-off guard):**
```cpp
void EPIBTX::update_score(uint32_t r, uint32_t desired, int sign) {
    const int64_t diff = get_smart_dist(r, 0) - get_smart_dist(r, desired);
    cur_score += sign * diff * robot_power[r];

    const double follow_lambda = get_config().planner.epibtx.obj_follow_lambda;
    if (follow_lambda > 0.0) {
        const uint32_t depth = get_config().planner.epibt.depth;
        const auto &poses = get_operations_map().get_poses_path(robots[r].node, desired);
        const auto &nodes = get_operations_map().get_nodes_path(robots[r].node, desired);
        const bool same_dir_only = get_config().planner.epibtx.obj_follow_samedir;
        double follow = 0.0;
        for (uint32_t d = 1; d < depth; d++) {
            const uint32_t cell = poses[d];
            if (cell == 0 || cell == poses[d - 1]) {       // didn't move into a new cell
                continue;
            }
            const uint32_t was = used_pos(cell, d - 1);     // who sat there one step earlier
            if (was == static_cast<uint32_t>(-1) || was == r) {
                continue;                                   // RULE 0.2: never count r itself
            }
            const uint32_t now = used_pos(cell, d);
            if (now == was) {                               // neighbor still there -> NOT a vacate
                continue;
            }
            bool dir_ok = true;
            if (same_dir_only) {
                const uint32_t my_dir = get_graph().get_pos(nodes[d]).get_dir();
                const uint32_t nb_dir = robots[was].pos.get_dir();
                dir_ok = (my_dir == nb_dir);
            }
            if (dir_ok) {
                follow += 1.0;
            }
        }
        cur_score += sign * static_cast<int64_t>(follow_lambda * follow * robot_power[r]);
    }
}
```
(Cast to int64 keeps `cur_score` integral-ish like the base term; or keep `cur_score`
as the `double` it already is — epibtx.hpp:63 — and drop the cast. The base term is
`int64·double`, so leaving it double is cleaner.)

**Why this raises throughput (not just the number):** the base objective is
indifferent between "r advances into empty space" and "r advances into a cell freed by
the leader." Both give the same HM progress. But only the latter is a *sustainable*
convoy step — it means the corridor is shifting as a unit instead of r driving into a
spot that will re-fill. Rewarding vacate-follow biases LNS toward the moves that keep a
tunnel flowing tick-after-tick, which is exactly the difference between a tunnel that
drains and one that jams. Same-dir gate prevents crediting a perpendicular crosser that
happens to vacate.

**Reversibility / validity:** excludes `occ==r` (RULE 0.2). The term reads only
`used_pos` at depths d−1 and d of OTHER agents → symmetric across the +1/−1 of r.
Within a chain push it is NOT strictly pairwise-symmetric (j's reservation can change
between r's add and remove), so pair with `LORR_LNS_BEST_INCUMBENT=1` (rematerializes
final state) or accept tiny score drift (the `1e-6` slack in `consider()` already
tolerates float noise; drift only risks a marginally-suboptimal accept, never a crash —
tables stay consistent because the term never WRITES them).

**Cost:** O(depth) extra per `update_score` call → O(N·depth·iters) overall, same order
as the base. ~2 table reads + 2 dir lookups per step. Cheap.

**Risk / backfire:** (a) Gameable like the old gate? NO — it ADDS reward for real
forward motion into freed cells; it cannot be raised by *dropping* a sacrificial move
(a WAIT op moves into no cell → contributes 0), so it does not recreate the
deliberate-wait collapse from iter1 (THROUGHPUT_VERDICT.md). (b) Over-reward could make
agents queue tightly behind a leader even when a parallel empty lane is faster — cap
the per-agent contribution at 1 step (only count the first vacate-follow per op) if
sweeps show convoy over-packing. (c) `robots[was].pos.get_dir()` is the neighbor's
CURRENT heading, not its heading after its op — a cheap proxy; acceptable because over
the 3-tick horizon heading rarely flips, but if same-dir is too strict on rotation-heavy
maps, set `FOLLOW_SAMEDIR=0`.

---

## IDEA 2 — `headon_penalty`: punish head-on / swap reservations a neighbor holds

**Flag:** `LORR_EPIBTX_OBJ_HEADON_LAMBDA` (double, default 0.0 → off).

**Where:** `EPIBTX::update_score`, epibtx.cpp:1137-1140 (same appended block, or a
second guarded block).

**Intuition:** the reservation model already makes a hard head-on (r and j wanting the
same directed swap) INFEASIBLE — `get_used` (epibtx.cpp:556-572) returns the conflicting
robot via `used_edge`, so a true swap is rejected at build time and never reaches
`update_score`. What it does NOT capture is the SOFT pressure: r choosing an op whose
forward motion points DIRECTLY at an oncoming neighbor one cell ahead (they will collide
the tick after the horizon, or force a future re-plan into deadlock). Penalize ops that
drive r head-to-head into a neighbor moving the opposite way, so LNS prefers the op that
sidesteps or yields.

**Formula:**
```
headon(r) = Σ_{d=0..depth-1} [ r's action at d is FORWARD into cell C=poses[d] ]
                            · [ ∃ j≠r occupying the OPPOSING directed edge of C at d
                                OR j standing in C at d with heading == opposite of r ]
cur_score -= sign · HEADON_LAMBDA · headon(r) · robot_power[r]
```
Detect via the directed-edge table: when r does FORWARD A→B at depth d, the
`get_forward_edges6(A)[1]` entry is the **counter (swap) edge (B→A)**
(graph.hpp:48-51). If `used_edge(that_edge, d)` holds some j≠r, a head-on is being set
up. Hard-conflict cases are already filtered by `get_used`; this term catches the
near-miss / soft cases that slip through (e.g. j's FORWARD is at a different depth, or j
sits still facing r).

**Pseudocode:**
```cpp
const double headon_lambda = get_config().planner.epibtx.obj_headon_lambda;
if (headon_lambda > 0.0) {
    const uint32_t depth = get_config().planner.epibt.depth;
    const auto &op    = get_operations()[desired];
    const auto &nodes = get_operations_map().get_nodes_path(robots[r].node, desired);
    uint32_t prev_node = robots[r].node;
    double headon = 0.0;
    for (uint32_t d = 0; d < depth; d++) {
        if (op[d] == ActionType::FORWARD) {
            const auto &e6 = get_graph().get_forward_edges6(prev_node);
            const uint32_t swap_edge = e6[1];               // (B->A) counter edge
            if (swap_edge != 0) {
                const uint32_t occ = used_edge(swap_edge, d);
                if (occ != static_cast<uint32_t>(-1) && occ != r) {  // RULE 0.2
                    headon += 1.0;
                }
            }
        }
        prev_node = nodes[d];
    }
    cur_score -= sign * static_cast<int64_t>(headon_lambda * headon * robot_power[r]);
}
```

**Why throughput:** head-on setups are the seed of corridor deadlock — two agents
nose-to-nose in a 1-wide tunnel force a long, expensive chain of yields (or a stall).
Penalizing the *soft* head-on geometry steers LNS, when it has a choice, toward the
op that lets one agent tuck aside or wait at a junction, which is precisely the
"tunnels flow instead of deadlock" behavior the task wants. It complements the hard
edge-conflict rejection (which only fires on exact-tick swaps).

**Reversibility:** excludes `occ==r`; reads only OTHER agents' `used_edge`. Symmetric
across +1/−1 of r. Same chain-push caveat as idea 1 → pair with BEST_INCUMBENT or
tolerate `1e-6` drift.

**Cost:** O(depth) with a 6-edge array fetch only on FORWARD steps. Cheap.

**Risk / backfire:** (a) Could double-penalize a conflict the model already rejected —
but rejected ops never call `update_score`, so we only see the soft cases (no
double-count). (b) Too-large λ makes r over-yield, dropping its own HM progress for a
ghost collision 3+ ticks out → throughput loss. Keep λ small relative to the base
(base step ≈ `robot_power·(progress)`; a single HM step of progress is O(ops_size)=O(12)
in raw units before compression, so λ in the 1–8 range on the post-compression scale —
SWEEP, start ~2). (c) On open dense maps head-on is rare and detours are cheap, so the
term may be near-neutral there; its value is concentrated on tunel — consider gating
it to the tunnel map type if it hurts dense.

---

## IDEA 3 — `soon_blocked_penalty`: penalize moving into a cell occupied by a STUCK neighbor

**Flag:** `LORR_EPIBTX_OBJ_SOONBLOCK_LAMBDA` (double, default 0.0 → off).
This is a sharpened, flow-aware variant of the existing blocker-penalty — but it lives
in `update_score` (sees PLANNED neighbor paths via `used_pos`), not in
`get_smart_dist_IMPL` (which only sees static `pos_to_robot_`). The distinction matters:
the existing penalty (epibtx.cpp:971-1033) asks "is a robot standing there NOW"; this
asks "will a cell on my path STILL be held at that depth by a neighbor who cannot leave."

**Where:** `EPIBTX::update_score`, epibtx.cpp:1137-1140 (appended guarded block).

**Intuition:** the worst flow-killer is committing to advance into a cell that a
neighbor will still be occupying at that depth because the neighbor is itself blocked
(in_delay, disabled, or chose WAIT and has no exit). Such a move is a guaranteed future
stall. Penalize r's op for each path-cell that, at the matching depth, is held by a
neighbor whose own op keeps it there (its `used_pos` at d equals its position — it isn't
moving) AND who is hard-stuck. This nudges LNS to route r around the frozen agent.

**Formula:**
```
soonblock(r) = Σ_{d=0..depth-1} [ r enters C=poses[d], C≠current ]
                              · [ ∃ j≠r : used_pos(C,d)=j  ∧  j is frozen-at-C ]
                              · (depth - d)                      // sooner = worse
cur_score -= sign · SOONBLOCK_LAMBDA · soonblock(r) · robot_power[r]
```
"frozen-at-C" = `robots[j].is_disable() || robots[j].in_delay ||
(used_pos(C, d) == j && used_pos(C, d') == j for all d'≥d)`. Cheapest sufficient test:
j is disabled or in_delay (hard-frozen) — same boost condition the blocker-penalty uses
(epibtx.cpp:1008-1009). NOTE: if `used_pos(C,d)=j` then by `get_used`'s own rule r's op
that lands on C at d would have been REJECTED (vertex conflict, epibtx.cpp:547-554) — so
a *direct* collision can't reach `update_score`. The useful, reachable signal is the
ADJACENT one: r's path runs alongside / just behind a frozen agent. Reformulate to scan
the cell r is about to ENTER and check whether a frozen neighbor sits in a cell that
blocks r's NEXT step (the cell `poses[d]` would forward into). This makes it a
genuine look-ahead the table doesn't already forbid (see pseudocode).

**Pseudocode (adjacency look-ahead form, the reachable one):**
```cpp
const double soonblock_lambda = get_config().planner.epibtx.obj_soonblock_lambda;
if (soonblock_lambda > 0.0 && !pos_to_robot_.empty()) {
    const uint32_t depth = get_config().planner.epibt.depth;
    const auto &nodes = get_operations_map().get_nodes_path(robots[r].node, desired);
    const uint32_t target = robots[r].target;
    double soonblock = 0.0;
    for (uint32_t d = 0; d < depth; d++) {
        const uint32_t node_d = nodes[d];
        if (node_d == 0) { continue; }
        if (get_graph().get_pos(node_d).get_pos() == target) { break; }  // we win, no penalty
        // the cell directly ahead of r at step d (where r's momentum points):
        const uint32_t ahead_node = get_graph().get_to_node(node_d, static_cast<uint32_t>(ActionType::FORWARD));
        if (ahead_node == 0) { continue; }
        const uint32_t ahead_cell = get_graph().get_pos(ahead_node).get_pos();
        if (ahead_cell == 0 || ahead_cell >= pos_to_robot_.size()) { continue; }
        // is the agent there (planned at depth d, else currently) hard-frozen?
        const uint32_t occ_planned = used_pos(ahead_cell, d);
        const uint32_t occ = (occ_planned != static_cast<uint32_t>(-1)) ? occ_planned
                                                                        : pos_to_robot_[ahead_cell];
        if (occ == static_cast<uint32_t>(-1) || occ == r) { continue; }   // RULE 0.2
        if (robots[occ].is_disable() || robots[occ].in_delay) {
            soonblock += static_cast<double>(depth - d);
        }
    }
    cur_score -= sign * static_cast<int64_t>(soonblock_lambda * soonblock * robot_power[r]);
}
```

**Why throughput:** committing the corridor's leading agent to crawl up behind a
frozen (delayed/disabled) agent wastes the whole convoy behind it. Penalizing
"advancing into a dead-end held by someone who can't move" pushes LNS to pick the op
that diverts r (and thus the convoy) around the obstruction earlier, keeping the lane
productive. `(depth-d)` weights imminent blocks heavier, matching the blocker-penalty's
own linear-depth shape (epibtx.cpp:1021-1023).

**Reversibility / validity:** excludes `occ==r`. Uses `used_pos` (planned) with a
`pos_to_robot_` fallback (static, pre-solve, constant) → the only LNS-varying part is
`used_pos` of OTHERS → symmetric across +1/−1. Same chain caveat → BEST_INCUMBENT pair.

**Cost:** O(depth) with one `get_to_node` + one table read per step. Cheap.

**Risk / backfire:** (a) Overlaps the existing blocker-penalty conceptually — do NOT
enable both at once in a sweep or you double-count (run them as separate A/B arms). (b)
On dense (open) maps "frozen ahead" is usually side-steppable, so the term may add noise
with little gain — concentrate validation on tunel. (c) If λ too high, r refuses to
queue at all and idles — but idling earns 0 base progress, so the base objective fights
back; keep λ moderate. (d) Like the blocker-penalty it cannot be gamed by dropping a
backward move (a WAIT advances into no cell ahead → 0).

---

## IDEA 4 — `flow_postpass`: global convoy/anti-headon bonus over FINAL desires (robust, non-incremental)

**Flag:** `LORR_EPIBTX_OBJ_FLOW_POSTPASS_LAMBDA` (double, default 0.0 → off).

**Where:** END of `EPIBTX::solve` (after the build loop, around epibtx.cpp:2980+, before
the diag dump) AND/OR in `EPIBTX_LNS::solve` right before the `best_incumbent` restore
(epibtx_lns.cpp:~205). Computed ONCE over final `desires` + fully-populated tables.

**Intuition / role:** this is the SAFE fallback for any flow signal too expensive or too
hazard-prone to make incremental. It scans the final plan once and computes a single
scalar = (Σ convoy-follow steps) − (Σ soft head-on setups), then either (a) just LOGS it
as a quality metric, or (b) ADDS it to `cur_score` so the `best_incumbent` comparison
(epibtx_lns.cpp:208, `cur_score > best_score`) prefers the more flow-coherent of two
incumbents with equal base score. Because it runs after LNS, it does NOT steer the
hill-climb (a limitation, stated honestly) — its value is as (1) a validated throughput
PROXY for the incremental terms (idea 1–3) measured offline, and (2) an incumbent
tie-breaker that is 100% reversibility-safe (no add/remove interaction at all).

**Formula:** reuse idea 1 + idea 2 kernels but as one batch sweep:
```
flow_global = Σ_r [ convoy_follow_steps(r) − HEADON_W · headon_setups(r) ] · robot_power[r]
cur_score  += FLOW_POSTPASS_LAMBDA · flow_global         // applied once, no `sign`
```

**Pseudocode (one-shot, end of solve):**
```cpp
const double pp_lambda = get_config().planner.epibtx.obj_flow_postpass_lambda;
if (pp_lambda > 0.0) {
    const uint32_t depth = get_config().planner.epibt.depth;
    double flow_global = 0.0;
    for (uint32_t r = 0; r < robots.size(); r++) {
        if (r < skipped_init_.size() && skipped_init_[r]) { continue; }
        if (robots[r].is_disable()) { continue; }
        const auto &poses = get_operations_map().get_poses_path(robots[r].node, desires[r]);
        const auto &nodes = get_operations_map().get_nodes_path(robots[r].node, desires[r]);
        const auto &op    = get_operations()[desires[r]];
        double f = 0.0;
        uint32_t prev_node = robots[r].node;
        for (uint32_t d = 0; d < depth; d++) {
            // convoy follow (d>=1): entered a cell a neighbor vacated this step
            if (d >= 1 && poses[d] != 0 && poses[d] != poses[d - 1]) {
                const uint32_t was = used_pos(poses[d], d - 1);
                if (was != static_cast<uint32_t>(-1) && was != r
                    && used_pos(poses[d], d) != was) {
                    f += 1.0;
                }
            }
            // soft head-on: FORWARD into a counter-edge held by a neighbor
            if (op[d] == ActionType::FORWARD) {
                const uint32_t swap_edge = get_graph().get_forward_edges6(prev_node)[1];
                if (swap_edge != 0) {
                    const uint32_t occ = used_edge(swap_edge, d);
                    if (occ != static_cast<uint32_t>(-1) && occ != r) {
                        f -= get_config().planner.epibtx.obj_flow_postpass_headon_w;
                    }
                }
            }
            prev_node = nodes[d];
        }
        flow_global += f * robot_power[r];
    }
    cur_score += pp_lambda * flow_global;
}
```

**Why throughput:** identical mechanism to ideas 1–2 but measured on the settled plan;
as an incumbent tie-breaker it lets LNS keep the flow-coherent local max among
score-ties. Its primary use in THIS iteration is as the throughput-correlation PROBE:
log `flow_global` alongside real `numTaskFinished` across the tunel/dense sweep — if
higher `flow_global` tracks higher throughput, that *validates* shipping idea 1–3 as
incremental drivers. (iter1's lesson, THROUGHPUT_VERDICT.md: never trust a proxy without
real-sim correlation — this term is built to be that correlation test, cheaply.)

**Reversibility:** N/A — applied exactly once, after all add/remove are done, never
inside a push/undo. Zero hazard. Byte-identical when λ=0.

**Cost:** O(N·depth) ONCE per solve (not per iter). Negligible vs the LNS loop.

**Risk / backfire:** (a) As a steering signal it is WEAK (post-LNS) — do not expect it
alone to move throughput; its job is validation + tie-break. (b) If used as a tie-break
with a large λ it can flip the `best_incumbent` choice toward a high-flow-but-
lower-base-score plan → throughput regression; keep λ small so it only breaks genuine
base-score ties. (c) Reading `used_edge`/`used_pos` at solve-end is valid ONLY if the
tables still reflect `desires` — TRUE at end of `EPIBTX::solve` (build left them
populated) and at the stated LNS hook BEFORE the best_incumbent rematerialize; do NOT
place it after `clear()`/cleanup.

---

## 5. RANKING & TEST PLAN (for the reviewer)

Priority for real-sim A/B on **tunel + dense, 10000 ticks, EPIBTX_LNS** (the only valid
judge — iter1 proved the offline one-step score anti-correlates):

1. **IDEA 1 `follow_bonus`** — the cleanest, most on-mission convoy reward; cannot be
   gamed by dropping sacrificial moves; lives in the hill-climbed `update_score`. Sweep
   `LORR_EPIBTX_OBJ_FOLLOW_LAMBDA ∈ {0(base),1,2,4,8}`, both `FOLLOW_SAMEDIR=1/0`.
2. **IDEA 2 `headon_penalty`** — directly targets tunnel deadlock; complements the hard
   edge model. Sweep `LORR_EPIBTX_OBJ_HEADON_LAMBDA ∈ {0,1,2,4}`. Run SEPARATELY from
   idea 1 first, then a 2×2 if both help.
3. **IDEA 4 `flow_postpass`** — implement EARLY as the logging probe; run it (λ tiny,
   metric-only) alongside idea-1/2 arms to get the flow_global↔throughput correlation
   that validates the whole lens.
4. **IDEA 3 `soonblock_penalty`** — overlaps the existing blocker-penalty; lowest
   priority, and must be A/B'd in isolation (never with the static blocker-penalty on)
   to avoid double-counting.

All four default OFF ⇒ flagship byte-identical (each block guarded by `λ > 0.0`; the
two base lines of `update_score` are untouched). Recommend pairing the incremental arms
(1–3) with `LORR_LNS_BEST_INCUMBENT=1` to neutralize the chain-push float-drift caveat
(§0.2) and isolate the term's true effect.

**Threading per CLAUDE.md:** tunel + dense are small maps → `--parallel 16 --threads 1`.
