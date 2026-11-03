# LENS B — EPIBTX_LNS convergence speed & low-budget robustness

Raw analysis. Goal: raise `avg_replay_score` on the snapshot bench at FIXED budget
(esp. 50ms, and the negative fulfill-A) for EPIBTX_LNS (and the MT wrapper which
reuses the same loop). All proposals flag-gated, default-off / no-op.

All claims below traced to actual code (epibtx.cpp, epibtx_lns.cpp,
pepibtx_lns2.cpp, config.hpp, tools/epibtx_replay.cpp). Confidence stated per claim.

---

## 0. How the bench invokes LNS (tools/epibtx_replay.cpp run_planner, conf 10/10)

- `EPIBTX` column: `solver.solve()` then up to `solve_passes-1 = 3` extra
  score-gated passes (stop when `cur_score <= prev + 1e-9`). So standalone EPIBTX
  gets **up to 4 full multi-passes**, all under the same wall-clock `end_time`.
- `EPIBTX_LNS` column: `solver.solve(0xC0FFEE)` — ONE `EPIBTX::solve()` then the
  destroy/repair `while` loop until `end_time`. **Only 1 base pass**, then LNS.
- `PEPIBTX_LNS2`: `solve_mt(threads)` — one master `EPIBTX::solve()`, then K
  worker threads until `end_time` (if `remaining_ms >= min_worker_budget_ms`,
  default 5). K<=1 falls back to `EPIBTX_LNS::solve`.
- budget = per-tick wall-clock (`budget_ms` from snapshot, override via `--budget-ms`).

This asymmetry is the root of the LNS@50 < EPIBTX anomalies (see §2).

## 1. The negative fulfill-A score — root cause (conf 9/10)

`update_score(r, desired, sign)` (epibtx.cpp:1137):
```
diff = get_smart_dist(r,0) - get_smart_dist(r,desired);   // dp[r][0] - dp[r][desired]
cur_score += sign * diff * robot_power[r];
```
- op 0 = WAIT, `get_smart_dist(r,0)` = dist when standing still. So per-agent
  contribution = `(dist_if_wait - dist_if_chosen) * power`. NEGATIVE iff chosen op
  routes the agent FURTHER from goal than waiting. All-WAIT = exactly 0. ✓
- `robot_power[r] = power0^exp`, `power0 = (max_weight - rank)/max_weight ∈ (0,1]`,
  exp **gated to 2.0 on WAREHOUSE** (recompute_order_and_power, epibtx.cpp:2030-2037),
  so power ∈ (0,1]. On warehouse dist_compress is random-only → smart_dist = raw HM
  (dijkstra/stuck forced off in replay harness, lines 188-190). So a single op's
  |diff| is bounded by how far depth=3 ops can route — yet -163557/10000 = **-16/agent**.
  This is NOT a single bad step; it is the accumulation of **deep push chains**:
  build_impl pushes blockers with NO global score gate (see below), and a pushed
  agent is FORCED onto a moving op (WAIT op 0 is NOT in robot_desires for free
  agents — see §1b), so it can be routed far off-route, and chains cascade.

### 1a. build_impl has NO score gate on pushes (conf 10/10)

`build_impl` (epibtx.cpp:1467-1795): agent `r` iterates `robot_desires[r]`
(sorted by smart_dist ascending). On conflict with `to_r` (line 1641+):
`remove_path(to_r); add_path(r); build_impl(to_r)` (lines 1715-1728). The push is
ACCEPTED the moment the recursive `build_impl(to_r)` returns ACCEPTED (line 1730)
— purely by feasibility/priority, **never checking whether the global score went
down**. So forced displacement drives the global score net-negative under density.
This is the pure-PIBT greediness the task describes.

### 1b. WAIT (op 0) is NOT a fallback for displaced agents (conf 9/10)

`init_robot_desires` (epibtx.cpp:2492-2557): the loop starts at `desired = 1`
(line 2510), so **op 0 (WAIT) never enters robot_desires** except the explicit
fallbacks for in-primitive (line 2534) and in_delay (line 2542) agents. Therefore
a *free* agent that gets pushed in build_impl cannot choose to WAIT — it must move,
even if every feasible move increases its distance. A displaced agent's best
"do no harm" option (stay put, contribute 0) is unavailable to the greedy pass.
LNS `try_build` inherits the exact same `robot_desires` (it iterates the same
list, epibtx_lns.cpp:70), so LNS *also* cannot park an agent on WAIT during repair.
=> a structural reason LNS struggles to fully neutralize bad displacements at low
budget: it can only swap one moving op for another, never "undo to WAIT".

## 2. Why LNS@50 < EPIBTX on fulfill-B / dense at low budget (conf 8/10)

- LNS runs base `EPIBTX::solve()` exactly ONCE (epibtx_lns.cpp:146), then the loop.
  Standalone EPIBTX runs up to 4 score-gated passes. The extra EPIBTX passes are
  themselves a cheap, effective refinement (each re-runs build() on every agent,
  WAIT_RETRY post-pass included, monotone-ish via score gate in the harness).
- At 50ms on fulfill-B (5000 agents) the base solve dominates the window; the LNS
  loop gets very few shuffled passes (`call_epibtx` is a full O(N·|ops|) sweep).
  So LNS@50 (71461) lands far below EPIBTX's 4-pass result (427501). At 200ms the
  LNS loop finally runs enough sweeps to overtake (683998). This is the
  budget-allocation problem, not an algorithm defect.
- `LNS@10` everywhere is the wall-clock artifact (base solve bails on
  `get_now() >= end_time` before/inside building) — do not chase.

## 3. The LNS loop today (epibtx_lns.cpp solve()) — what it does (conf 9/10)

```
solve(seed):
  EPIBTX::solve();                              // 1 base pass
  (op_inherit/double_base — off in harness)
  best_score = cur_score; best_desires = desires;
  while (!skip_loop && now < end_time):
     if (!no_shuffle) shuffle(order);           // full random order
     call_epibtx();                             // for r in order: if !visited try_build(r)
     if (best_incumbent && cur_score>best_score) snapshot
  if (best_incumbent && best_score>cur_score) restore best
```
- `try_build(r)` (line 122): `old_score=cur_score; remove_path(r); try_build(r,ctr)`;
  recursive push-chain identical to build_impl BUT gated by `consider()`
  (line 50): non-worsening (`old_score - 1e-6 <= cur_score`). So **cur_score is
  monotone non-decreasing** across the whole loop already (each accepted chain has
  delta >= -1e-6; the -1e-6 slack can leak a hair, see idea D).
- Because cur_score is monotone, `best_incumbent` snapshot/restore is **almost
  always a no-op** here (final == best). Its only value is guarding the -1e-6 slack
  drift. So enabling it by default is safe but ~free (idea A — low value alone).
- `call_epibtx` walks the *shuffled full order* and only visits agents not yet
  visited this sweep. It does NOT prioritize the agents that are dragging the score
  down. On fulfill-A, the negative contributors are a minority but huge; a random
  sweep spends most try_build calls on already-fine agents. **This is the main
  convergence-speed lever** (idea B).

## 4. Proposals (all flag-gated, default-off / no-op)

### B (PRIMARY) — worst-contributor-first destroy order (conf 8/10)

Mechanism: before each LNS sweep, instead of `std::shuffle(order)`, build the
visit order sorted by per-agent score contribution ASCENDING (most-negative first):
```
contrib[r] = (smart_dist_dp[r][0] - smart_dist_dp[r][desires[r]]) * robot_power[r];
```
Both `smart_dist_dp` and `robot_power` are materialized members; `desires` is live.
O(N) to compute + O(N log N) to sort — same cost class as the shuffle, done once
per sweep. Then `call_epibtx` over that order. Each `try_build` on a worst agent
removes its bad path and lets it (a) pick a better op now the table changed, or
(b) push others to free its best op, accepting only if global non-worsening
(consider()). This directly attacks the deep negative displacements that make
fulfill-A = -163557, and does it in the FIRST few sweeps instead of waiting for a
random sweep to stumble onto them.

Refinements that fit the same flag:
- Mix: first sweep = worst-first (fast repair), later sweeps = shuffle (diversify).
  Or every Kth sweep worst-first. Avoids getting stuck re-trying the same worst set.
- Optionally only re-run try_build on the worst `M = ceil(frac*N)` agents per sweep
  (a "destroy set"), then shuffle-sweep the rest — segment LNS (overlaps idea E).

Flag: `LORR_LNS_DESTROY_ORDER` (0=shuffle [default], 1=worst-contrib-first,
2=worst-first-then-shuffle-alternate). Default 0 → byte-identical
(`std::shuffle` path untouched). Implemented in `EPIBTX_LNS::solve` around
lines 202-212, reading contrib from existing members. No new data structures
beyond one `std::vector<uint32_t>` reordering buffer (can reuse `order`).

Why it helps the bench:
- fulfill-A (negative): the few catastrophic displacements get repaired in sweep 1,
  not sweep 50 — turns the LNS@50 column from 30106 toward the LNS@200 416585 range
  by spending budget where it matters. Highest-value single change for the stated
  goal ("ESPECIALLY eliminate the negative fulfill-A base score").
- dense (room/rand): worst-contributors there are the agents stuck against
  congestion; worst-first lets them re-plan earlier. Should help or be neutral
  vs shuffle at equal budget.
- simple/tunel: tiny N, the loop already converges; reordering is harmless
  (still bounded by end_time). Default-off so flagship unaffected anyway.

Risk: if the same worst agent cannot improve (no feasible better op), worst-first
could re-try it every sweep and starve others — mitigated by the alternate mode
(2) and by `visited` guard within a sweep (each agent tried once per sweep). LOW.

### C — budget split: do extra base EPIBTX passes before the LNS loop (conf 7/10)

Mechanism: the standalone EPIBTX gets `solve_passes` score-gated passes that LNS
throws away (it does exactly one base `solve()`). On big instances those passes are
a cheaper, higher-yield refinement than the first few LNS sweeps (they re-run the
full build() incl. the on-by-default WAIT_RETRY post-pass). Add an optional small
number of *score-gated* extra base passes between `EPIBTX::solve()` and the LNS
loop:
```
solve(seed):
  EPIBTX::solve();
  for (p=1; p < lns_pre_passes && now<end_time; ++p) {
     double prev = cur_score; EPIBTX::solve();
     if (cur_score <= prev + 1e-9) break;        // converged
  }
  ... existing LNS loop ...
```
`EPIBTX::solve()` here re-enters with the existing reservation state (it does NOT
clear desires — clear() is separate), so calling it again is the same multi-pass
the harness does for the EPIBTX column. This recovers the LNS@50<EPIBTX gap on
fulfill-B / dense by giving LNS the same strong starting incumbent the plain EPIBTX
column enjoys, while still spending leftover budget on destroy/repair.

Flag: `LORR_LNS_PRE_PASSES=N` (default 1 → no extra passes → byte-identical, since
the loop already does exactly one `EPIBTX::solve`). N=4 mirrors `solve_passes`.
Implemented at epibtx_lns.cpp ~146.

Caveat / why conf only 7: this is essentially "LNS should be at least as good as
EPIBTX multi-pass". It clearly fixes the *regressions* (LNS@50 on fulfill-B/dense),
but on fulfill-A the base passes are what PRODUCE the negative, so extra base
passes alone won't help fulfill-A — they must be combined with idea B (repair).
Best framed as: C closes the "LNS worse than EPIBTX at low budget" gap; B drives
the absolute fulfill-A win. They stack.

### D — strict accept criterion (no -1e-6 slack) (conf 6/10)

`consider()` (line 50) accepts `old_score - 1e-6 <= cur_score`. The 1e-6 slack lets
a chain that *worsens* the score by up to 1e-6 be accepted. Over thousands of
accepted chains this can leak a slow downward drift, and it admits lateral churn
(equal-score swaps) that wastes budget without progress. `LORR_LNS_STRICT_CONSIDER`
already exists (line 27) and flips to `old_score <= cur_score`. Proposal: not a new
flag — just A/B whether STRICT helps the bench at fixed budget, esp. fulfill-A/-B
(strict = fewer no-progress accepts = more budget on real improvements). Pair with
B. conf 6 because the slack also allows escaping flat plateaus by lateral moves;
strict could reduce diversification. Pure experiment, zero code change. Keep
default = current (slack).

### A — best_incumbent default-on (conf 5/10, low value)

`LORR_LNS_BEST_INCUMBENT` (line 31) snapshots the best `desires` and restores it at
the end. Because cur_score is monotone non-decreasing (consider() is non-worsening),
best == final in the current loop, so this is a near-no-op TODAY — its only effect
is guarding the cumulative -1e-6 slack drift (idea D). It DOES become valuable
*once we add a diversifying / non-monotone move* (e.g. accept occasional worsening
to escape plateaus, or worst-first restart that temporarily drops score): then
best_incumbent guarantees we never return worse than the best seen. Recommend:
keep default-off as a standalone, but turn it on automatically *whenever* a
non-monotone mode (future) is enabled. The restore cost is O(N) twice (lines
221-238) — negligible vs a 50-200ms budget. Low standalone value; cheap insurance.
NB: enabling it changes nothing on the bench today (scores identical) → cannot be
the win on its own.

### E — segment / partial-restart LNS on huge instances (conf 6/10)

On fulfill-A (10000 agents) a single `call_epibtx` sweep is O(N·|ops|) and may not
even finish within 50ms. Idea: partition the agent set into S contiguous segments
(by `order` index, or spatially via robots[r].node region) and run the
destroy/repair only within a rotating segment each sweep, so each sweep is
O(N/S · |ops|) and many more "rounds" fit in the budget — finer-grained progress on
the worst pockets. Combined with B (worst-first within the segment) this becomes a
focused local search. Flag: `LORR_LNS_SEGMENTS=S` (default 1 → whole-instance →
byte-identical). conf 6: correctness is easy (try_build already only touches the
agents it pushes), but the win is uncertain vs plain worst-first (B), and spatial
partitioning needs a cheap region key. Lower priority than B/C; mention as the
"huge instance" lever the task asked for.

## 5. Recommended stack & ranking
1. **B** (worst-contributor-first destroy order) — primary, attacks fulfill-A
   negative directly, cheap, default-off. Highest confidence + impact.
2. **C** (LNS pre-passes) — closes LNS@50 < EPIBTX regressions on fulfill-B/dense;
   stacks with B. Default-off (N=1 = current).
3. **D** (strict consider) — pure experiment via existing flag; pair with B.
4. **E** (segment LNS) — huge-instance lever; lower confidence, default-off.
5. **A** (best_incumbent on) — cheap insurance, ~zero standalone effect today;
   only enable alongside a future non-monotone move.

## 6. Adversarial review / what could break
- B worst-first starvation: same worst agent retried every sweep → alternate mode
  (2) and per-sweep visited guard. Empty robot_desires[r] agents are skipped (loop
  body no-ops). Skipped_init agents already guarded in call_epibtx (line 186).
- C double base pass: `EPIBTX::solve()` re-entered without clear() — verified solve()
  does NOT reset desires (clear() is the reset, separate fn). Re-entry is exactly
  what the EPIBTX column does, so safe. Must keep the score-gate `break` to avoid
  wasting budget on a converged pass.
- All flags read once via static env (matches existing lns_* gate style,
  epibtx_lns.cpp:17-46). Default values chosen so the OFF path is the current code
  path → flagship byte-identical. MT wrapper: B/C live in EPIBTX_LNS::solve which
  solve_mt calls only for K<=1; for K>1 the MT loop (worker_loop_mt) is separate —
  the same worst-first idea would need a parallel port (out of scope for this lens,
  note it).
- get_now()>=end_time checks remain the loop bound; no change to termination.
