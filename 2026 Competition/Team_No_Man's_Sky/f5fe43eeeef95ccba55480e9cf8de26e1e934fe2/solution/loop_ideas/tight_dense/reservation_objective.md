# LENS B — reservation / objective levers for TIGHT / NON-RAND dense maps (TUNNEL, MAZE, ROOM)

Date: 2026-06-29. Author lens: novel reservation/objective angle, broad-dense, NOT rand-specific
(rand is exhausted, see STATE / `loop_ideas/compound_uniform/`). Target = eval-scored maze-A/B,
room-A/B and tunnel. Mechanism MUST differ from sacrificial-flatten (`obj_uniform_power`, which
HURTS tight maps -14..-16% and is RANDOM-only). All ideas default-off, map-gated to
`{MAZE,ROOM}` via `get_map_type()` and/or tunnel via `get_test_type()==TUNNEL`.

Everything below was traced against the ACTUAL function bodies (epibtx_score.cpp,
epibtx_build.cpp, epibtx.cpp, config.hpp/cpp), not comments. Two of the three "obvious" LENS-B
candidates turned out DEAD on tight maps and are dropped with the data that kills them.

---

## DROPPED before proposing (verified dead / already-present on tight maps)

### (LENS-B item 2) f_edge reservation mask refinement — DEAD on tight maps
`f_edge_mask` (config.hpp:873, default 51) is baked into `Graph::forward_edges`. The full sweep
already covered maze/room/tunnel (`readme/planners/results.md:246-340`):
- The *uniform* sweep m1/m3/m15/m51/m63: tight maps already sit at the optimum (move+swap+one
  perp pair). m63 (loosest, all 6) was the baseline that 51 beat; going looser is worse.
- The *depth-mask* sweep (drop perp-exit B on depth>=2) — the only "tighter on tight maps"
  direction — gives **tunnel -59%, room -2..-10%, maze noisy** while random +4.4%. Verdict
  (results.md:334-339): "узким/структурным (tunnel/room/warehouse) перп-выезд НУЖЕН"
  (tight/structural maps NEED the perp edges; move-edge(0)+swap(1) critical at any depth).
- `reserve_lookahead` (depth+1 reservation): -10% everywhere.

So both tightening and loosening the mask on tight maps is mapped and strictly negative. There is
no untested map-gated mask that helps tight maps. **Drop.**

### congestion via collision-relaxation — already disproved (EPIBTX2)
Letting agents share congested cells on tight maps = EPIBTX2 (`results.md:planning-13`):
maze -88%, room -66%, tunnel -99.6% without a stuck-gate; parity at best with one. Tight maps are
coordination-dependent; relaxing reservations to "spread load" is the wrong direction. This kills
the naive reading of LENS-B item 1 ("let LNS spread load") on tight maps — but a *penalty*-based
(not relaxation-based) congestion term is still untested on tight maps (see Idea 2, honest risk).

---

## IDEA 1 — Convoy / follow-the-leader objective, map-gated to {MAZE, ROOM, TUNNEL}  ★ lead

**TITLE:** `obj_follow_lambda` map-gated to corridor maps (LORR_EPIBTX_OBJ_FOLLOW_TIGHT_ONLY).

**Anchor:** `epibtx_score.cpp:675-712` (the `obj_follow` block inside `EPIBTX::update_score`).
Config field `obj_follow_lambda` / `obj_follow_samedir` at config.hpp:933-934, default
`0.0`/`true` (config.cpp:2045-2046), env parse `LORR_EPIBTX_OBJ_FOLLOW_LAMBDA` /
`_SAMEDIR` (config.cpp:383-384).

**Exact mechanism (traced):** `update_score` adds, per accepted op,
`sign * obj_follow_lambda * follow * robot_power[r]` where `follow` = count of horizon cells
(d in [0,depth)) the op MOVES INTO that are currently occupied by another agent
(`pos_to_robot_[cell] != -1`), optionally only when that neighbour faces the same direction
(`follow_samedir`). `pos_to_robot_` is a pre-solve static snapshot (epibtx.cpp:1279-1285), so
`follow(r,desired)` is a pure function of (r,desired) -> telescopes byte-exact on
add(+1)/remove(-1) -> LNS rollback-safe. WAIT contributes 0 (`cell==prev_cell` continue, line
691) so it is gate-safe (cannot be gamed by dropping a move). It feeds `cur_score`, i.e. the LNS
`consider()` accept gate (epibtx_lns.cpp:152-157) and the greedy-build score — it is an OBJECTIVE
term, NOT a `robot_desires` reordering (those sort by `get_smart_dist`, epibtx.cpp:1351).

**Why it targets corridors (maze/tunnel/room):** in a 1-wide corridor the throughput-optimal
behaviour is single-file convoy flow — the agent behind should step into the cell the agent ahead
just vacated, so the whole column advances one cell per tick. The pure distance objective
(`smart_dist(0)-smart_dist(desired)`) does not reward "move into a cell that a leader is
vacating" any more than "move into open space", so the LNS has no gradient toward forming
convoys; it can settle on a config where agent N+1 takes a side-step instead of following agent N,
breaking the column. `obj_follow` adds exactly that gradient (+lambda per "step into an occupied
neighbour's cell, same heading"), nudging LNS toward coordinated single-file flow. This is the
OPPOSITE mechanism from sacrificial-flatten: it does not touch `robot_power`, does not ask a
near-goal blocker to yield — it rewards followers for staying on the leader's heels. So it should
NOT carry the maze/room harm that uniform-power does.

**Distinct from existing knobs:** `obj_follow` exists but is default-0 and has NEVER been
benchmarked (grep of readme/loop_ideas: 0 hits except a concept mention; results.md has no
obj_follow row). Currently it is ALSO un-gated (applies to all maps when on) — which is risky on
open rand/warehouse (clustering agents = MORE congestion in open space). The proposal is the
map-gate that makes it shippable: enable the reward ONLY where convoy flow is structurally good.

**EXACT code change (sketch):**
- config.hpp: add `bool obj_follow_tight_only;` next to `obj_follow_samedir` (line 934).
- config.cpp: default `.obj_follow_tight_only = false,` (in the OBJ_* defaults block ~2046);
  env `cfg.planner.epibtx.obj_follow_tight_only = parse_bool_env("LORR_EPIBTX_OBJ_FOLLOW_TIGHT_ONLY", ...)`.
- epibtx_score.cpp:676, change the guard to gate on map type when tight_only set:
  ```cpp
  // current: if (obj_follow_lambda > 0.0 && !pos_to_robot_.empty()) {
  const MapType follow_mt = get_map_type();
  const bool follow_gate = !cfg_epibtx.obj_follow_tight_only
          || follow_mt == MapType::MAZE || follow_mt == MapType::ROOM
          || (follow_mt == MapType::SIMPLE && get_test_type() == TestType::TUNNEL);
  if (obj_follow_lambda > 0.0 && follow_gate && !pos_to_robot_.empty()) {
  ```
  (`get_test_type()` lives in environment/info.hpp:389; TUNNEL/SIMPLE share `MapType::SIMPLE`,
  split by name in `infer_test_type`, info.cpp:365-367 — so SIMPLE+TUNNEL test gate is the only
  way to hit tunnel.) Note the telescoping invariant still holds: the gate is constant within a
  solve (map type / test type fixed), so add(+1)/remove(-1) see the same branch.

**Target maps + predicted magnitude:** maze-A/B, room-A/B, tunnel. Predict **+2..6% on
tunnel/maze, +1..3% on room** at `obj_follow_lambda ~ 0.5..2.0` (sweep {0.25,0.5,1,2}; the term
is in raw-`cur_score` units where one "HM-cell of progress * power" is the natural scale, so
O(1) lambda is comparable per the OBJ_ARRIVE scale comment, score.cpp:721). Confidence the gate
is correct & rollback-safe: 8. Confidence it gives a real win: 5 (untested mechanism; convoy
reward could also over-cluster and self-congest even in corridors — needs the A/B).

**RISK / edge cases:** (1) over-clustering: rewarding "move into occupied cell" could pull agents
into a jam even in maze if lambda too high — mitigate with samedir=true (default) so only true
same-heading convoys score, and keep lambda small. (2) `pos_to_robot_` is the START snapshot, so
"occupied neighbour" = where agents were at solve start, not where they'll be — for a leader that
will vacate, this is exactly the cell we want the follower to take, so the staleness is
*intentional* and correct for convoy. (3) Must verify it does not regress open rand (gate handles
that — rand excluded) and warehouse (excluded). (4) one extra `get_map_type()`/`get_test_type()`
call per update_score invocation — negligible (both are `static` lookups).

---

## IDEA 2 — Cross-tick congestion-EMA penalty, map-gated to {MAZE, ROOM} (NOT tunnel)

**TITLE:** `congestion_lambda` map-gated to maze/room (LORR_EPIBTX_CONGESTION_TIGHT_ONLY).

**Anchor:** read-lift `epibtx_score.cpp:102-108` (the `congestion_lambda` block in
`get_smart_dist_IMPL`); commit `epibtx_solve.cpp:314-338`; accumulator `g_epibtx_congestion`
(epibtx_internal.hpp:411-443). Config `congestion_lambda`/`congestion_decay` config.hpp:504-505,
default `0.0`/(decay 0.99), env `LORR_EPIBTX_CONGESTION_LAMBDA`/`_DECAY` (config.cpp:314).

**Exact mechanism (traced):** at end of each real tick (stamp-gated, solve.cpp:314-315) the
accumulator decays (`decay_epibtx_congestion`) and every accepted non-WAIT plan adds +1 to each
visited cell (`g_epibtx_congestion[cell] += 1.0f`, solve.cpp:333). In `get_smart_dist_IMPL`,
`base += congestion_lambda * g_epibtx_congestion[end_cell]` (score.cpp:105) — added to `base`
**BEFORE** the concave compression block (score.cpp:226-262). KEY interaction: compression is
`dist_compress_random_only=true` (config.cpp:1881), so on MAZE/ROOM/TUNNEL the compression gate
`gate_ok` is FALSE (score.cpp:235-237) -> `dist = raw` LINEAR. So on tight maps the congestion
term stays **un-compressed / full-strength** (whereas on rand it would be squashed by log1p).
This is a per-cell historical-load penalty in `get_smart_dist_IMPL`, i.e. it reshapes
`robot_desires` ordering AND `smart_dist_dp` (the LNS objective) — broader than Idea 1.

**Why maze/room (and why NOT tunnel):** in maze/room there exist alternative corridors/rooms; a
historical-congestion penalty steers the HM-greedy choice and the LNS toward less-trafficked
detours, smoothing hot spots — this is the EPIBT15/34 mechanism that gave dense-map wins there.
Crucially this is a PENALTY in the cost (avoid the jam), NOT a reservation relaxation (the
EPIBTX2 failure) — agents still reserve strictly, they just prefer to route around historically
hot cells. **Exclude tunnel:** a tunnel has no alternative route (1 corridor); penalizing the
only path just adds noise / can induce WAIT — high regression risk (mirrors the depth-mask
tunnel -59%). So gate to `{MAZE, ROOM}` only.

**Distinct from existing knobs:** `congestion_lambda` exists but is default-0 and currently
UN-gated (applies to all maps when on). It has been studied as a porting target (`EPIBT15/34`,
readme/ideas.md / epibt_series_sweep.md) but there is no shipped tight-map A/B and no map-gate.
The `stuck_lambda` movement-heatmap (config.hpp:592, default 3.0 ON) is a DIFFERENT signal — it
counts where agents BUCKSUE (WAIT/no-progress), not where they DRIVE; `stuck_random_only=false`
so it is already active on tight maps. congestion-EMA = "where flow is" (every move), a denser/
earlier signal than "where agents got stuck".

**EXACT code change (sketch):**
- config.hpp: add `bool congestion_tight_only;` near line 505.
- config.cpp: default `.congestion_tight_only = false,`; env
  `parse_bool_env("LORR_EPIBTX_CONGESTION_TIGHT_ONLY", ...)`.
- The read-lift (score.cpp:102) and the commit (solve.cpp:314) BOTH currently fire on
  `congestion_lambda > 0.0`. Add the map gate to BOTH so they stay symmetric (read & commit must
  agree, else accumulator fills but is never read or vice-versa):
  ```cpp
  // helper (epibtx_internal.hpp): bool congestion_map_ok():
  //   const MapType mt = get_map_type();
  //   return !cfg.congestion_tight_only || mt==MapType::MAZE || mt==MapType::ROOM;
  // score.cpp:102:  if (cfg_epibtx.congestion_lambda > 0.0 && congestion_map_ok()) {
  // solve.cpp:314:  if (cfg_epibtx.congestion_lambda > 0.0 && congestion_map_ok() && stamp...) {
  ```
  Gate is constant per solve -> the read-lift is a pure fn of (r,desired) within the solve, so
  smart_dist_dp stays consistent and LNS rollback-safe (smart_dist_dp is read-only during LNS).

**Target maps + predicted magnitude:** maze-A/B, room-A/B. Predict **+1..4% on room, 0..+3% on
maze** at `congestion_lambda ~ 0.3..0.8` (EPIBT15 optimum ~0.5), `decay 0.99`. Confidence gate
correct & symmetric: 8. Confidence real win: 4 (honest: tight maps have limited reroute room;
the EPIBT2 collision result shows tight maps punish ANY coordination relaxation, but a *cost
penalty* is not a relaxation, so the prior is not directly damning — still, room-for-detour is the
make-or-break, and maze may be too tight to benefit -> hence room is the better bet).

**RISK / edge cases:** (1) tunnel MUST be excluded (no detour). (2) un-compressed term on tight
maps means lambda is in raw HM units (dist 50..200) not compressed (0..60) — so lambda must be
SMALL (0.3..0.8), an over-large lambda inverts far-agent ordering and collapses (mirror of the
stuck_post_compress caveat, config.hpp:573-578). (3) read & commit gate MUST match exactly or the
accumulator desyncs. (4) global accumulator is process-static — fine (one map per scenario run).

---

## IDEA 3 — Near-goal arrival bonus, map-gated to {MAZE, ROOM, TUNNEL}

**TITLE:** `obj_arrive_bonus` map-gated to tight maps (LORR_EPIBTX_OBJ_ARRIVE_TIGHT_ONLY).

**Anchor:** `epibtx_score.cpp:726-735` (the `obj_arrive` block in `update_score`). Config
`obj_arrive_bonus` config.hpp:935, default 0.0 (config.cpp:2047), env
`LORR_EPIBTX_OBJ_ARRIVE_BONUS` (config.cpp:385).

**Exact mechanism (traced):** `update_score` adds
`sign * obj_arrive_bonus * arrive_scale * robot_power[r]` (arrive_scale =
`ops.size()*32`, score.cpp:732 — magnitude of "one HM-cell of progress" in the gait-scaled
`dist*ops*kGaitLevels` space, score.cpp:614) WHEN the op's endpoint actually reaches the goal
(`get_hm(arrive_path.back(),target)==0`) AND the agent is not already on the goal
(`not_at_goal_now`, score.cpp:730). Pure fn of (r,desired); WAIT-on-goal excluded by the guard
-> telescopes byte-exact, LNS rollback-safe. Feeds `cur_score` (consider gate), like Idea 1.

**Why tight maps:** throughput = task COMPLETIONS, and the pure distance objective barely
distinguishes "agent ends 1 cell from goal" from "agent ends ON goal" (one HM-cell of diff), yet
only the latter frees the agent and spawns a new task. In a tight corridor an agent sitting one
cell short of its goal also BLOCKS the corridor for everyone behind — so the marginal value of
actually finishing (vs parking near-goal) is far higher in maze/tunnel/room than in open rand
where a near-goal agent blocks little. `obj_arrive` gives LNS an explicit "snap the last step in"
gradient, which should both raise completions and unjam corridors faster. Distinct from
sacrificial-flatten: it rewards the agent that CAN finish, it does not reweight tail agents.

**Distinct from existing knobs:** `obj_arrive_bonus` exists, default-0, and was tested
**rand-only** (rand-C ~ -0.14%, ideas.md:187,196 / loop_ideas/epibtx_snap iter4) and judged
"near-zero on saturated rand-C". It was NEVER tested on tight maps, where the unjam-corridor
effect (absent in open rand) could bite. The map-gate is the new, shippable idea.

**EXACT code change (sketch):** identical pattern to Idea 1 — add
`bool obj_arrive_tight_only;` (config.hpp ~935), default false + env parse, and gate
score.cpp:727:
```cpp
const MapType arrive_mt = get_map_type();
const bool arrive_gate = !cfg_epibtx.obj_arrive_tight_only
        || arrive_mt == MapType::MAZE || arrive_mt == MapType::ROOM
        || (arrive_mt == MapType::SIMPLE && get_test_type() == TestType::TUNNEL);
if (obj_arrive_bonus > 0.0 && arrive_gate && robot_power[r] > 0.0) {
```

**Target maps + predicted magnitude:** maze-A/B, room-A/B, tunnel. Predict **+1..3%** (smaller
than Idea 1: the signal is structurally sparse — only ops whose endpoint hits the goal, rare on
depth-3, and on saturated maps few agents are within depth-3 of their goal per tick). Sweep
`obj_arrive_bonus ∈ {0.25,0.5,1,2}`. Confidence gate correct & rollback-safe: 8. Confidence real
win: 4 (sparse signal; rand-zero result is weak evidence against tight maps but tempers
expectation). Lower priority than Idea 1 (denser convoy signal) and Idea 2.

---

## Summary (per surviving idea, one line)

- Convoy/follow objective map-gated to corridors — epibtx_score.cpp:675-712 — maze/tunnel/room —
  +2..6% tunnel/maze, +1..3% room (lead; untested convoy gradient, OPPOSITE mechanism to
  flatten) — confidence 5.
- Congestion-EMA penalty map-gated to maze/room (excl. tunnel) — epibtx_score.cpp:102-108 +
  epibtx_solve.cpp:314-338 — maze/room — +1..4% room, 0..+3% maze (cost-penalty NOT relaxation,
  so EPIBTX2 failure doesn't apply; reroute-room is the risk) — confidence 4.
- Near-goal arrive bonus map-gated to tight maps — epibtx_score.cpp:726-735 — maze/room/tunnel —
  +1..3% (unjam-corridor effect, sparse signal, rand-only-tested before) — confidence 4.

DROPPED: f_edge mask refinement (item 2) — comprehensively swept on maze/room/tunnel, tighter
hurts (-59% tunnel), looser=baseline — DEAD. congestion-via-relaxation — EPIBTX2 already
disproved on tight maps (-88%/-66%/-99.6%).
