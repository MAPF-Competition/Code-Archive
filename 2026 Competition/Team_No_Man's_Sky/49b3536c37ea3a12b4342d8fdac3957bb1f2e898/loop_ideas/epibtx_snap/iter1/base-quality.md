# LENS C — base EPIBTX greedy quality (iter1, snapshot bench)

Focus: raise the **base EPIBTX::solve() score** (the warm-start the LNS family
builds on), especially on dense/warehouse, and KILL the negative fulfill-A score.
All claims below verified against actual code (epibtx.cpp / epibtx_lns.cpp),
not comments.

## Bench facts (epibtx_experiments/lns_budget_sweep_p16t2/compare.txt)
```
fulfill-A WAREHOUSE 10000:  EPIBTX = -163557.5   LNS@200 = +416585.5   (+354.7%)
fulfill-B WAREHOUSE  5000:  EPIBTX = +427501.7   LNS@200 = +683998.5   (+60.0%)
rand-A    RANDOM    1500:   EPIBTX = +31505.6    LNS@200 = +33868.8    (+7.5%)
room-A    ROOM       200:   EPIBTX =  +8008.7    LNS@200 =  +8886.9   (+11.0%)
maze-A    MAZE        50:   EPIBTX = +10745.3    LNS@200 = +10884.3    (+1.3%)
simple/tunnel small N:      EPIBTX positive; LNS@50 +0..+20%.
```
all-WAIT plan scores EXACTLY 0 → fulfill-A base is producing a plan **strictly
worse than standing still** by 163k. This is the headline defect.

## Score definition (VERIFIED, epibtx.cpp:1137-1140, 3127-3129)
```cpp
void EPIBTX::update_score(uint32_t r, uint32_t desired, int sign) {
    const int64_t diff = get_smart_dist(r, 0) - get_smart_dist(r, desired);
    cur_score += sign * diff * robot_power[r];
}
double EPIBTX::get_score() const { return cur_score; }
```
- `get_smart_dist(r,x) == smart_dist_dp[r][x]` (O(1) lookup, epibtx.cpp:1122-1124).
- The bench metric `get_score()` IS `cur_score` — the SAME quantity the greedy /
  LNS optimize incrementally. So raising `cur_score` in the base solve directly
  raises the bench number. (No separate "raw HM" recompute; the prompt's formula
  is exactly `update_score` with smart_dist_dp.)
- op 0 (WWW) baseline `smart_dist_dp[r][0]` is ALWAYS computed: `validate_path(r,0)`
  only checks `poses_path[0] > 0` (epibtx.cpp:526-531); a WAIT keeps the robot in
  place so its cell is always >0. So the per-agent term `dist(0)-dist(desired)` is
  well-defined; the WAIT baseline is solid (no sentinel corruption of op-0).
- On WAREHOUSE: `dist_compress_random_only=true` (config default, config.hpp:365,
  1395) → compression OFF → smart_dist ≈ raw HM·ops_size − desired. robot_power
  map-gated to exponent 2.0 on warehouse (epibtx.cpp:2030-2038) → power ∈ (0,1].

## ROOT CAUSE of the negative fulfill-A score (VERIFIED)
Base `EPIBTX::build_impl` (epibtx.cpp:1467-1795) is **greedy PIBT with NO global
score gate at any accept point**:

1. **Free-op direct accept** (epibtx.cpp:1506-1519): for each op in
   `robot_desires[r]` (pre-sorted by smart_dist ASC), if `get_used(r)==-1`
   (feasible) it does `add_path(r); return ACCEPTED;` — accepts the FIRST feasible
   op unconditionally. Because robot_desires is sorted ASC, the first feasible op
   is the best-for-r-in-isolation, but isolation ≠ global: a free op can still be
   worse than WAIT only via push (below); on its own the free accept is fine.

2. **Push accept** (epibtx.cpp:1715-1749) — THIS is the defect. On conflict the
   blocker `to_r` is displaced (`remove_path(to_r); add_path(r);`, line 1715-1716),
   `to_r` is recursively rebuilt (line 1728), and if the child returns ACCEPTED the
   parent returns ACCEPTED (line 1730-1749) **without ever checking whether the net
   global score went up**. The displaced blocker can be forced onto an op FARTHER
   from its goal than WAIT (i.e. `dist(0) < dist(new_op)` → negative term
   `(dist(0)-dist(new_op))·power_blocker < 0`). If that loss exceeds the pusher's
   gain, the push is net-negative — yet it is committed.

3. **Multi-pass does NOT undo** (tools/epibtx_replay.cpp:54-66): the EPIBTX replay
   path runs `solve()` + up to `solve_passes-1` extra passes, stopping when
   `cur_score <= prev_score + 1e-9`. But each `build(r)` inside a pass does
   remove_path+build_impl+add_path with NO score gate, so a pass CAN lower
   `cur_score`; the score check only stops the NEXT pass — it does not roll back the
   damage. So base EPIBTX has zero per-move score protection.

Under 10000-agent warehouse density, net-negative forced displacements accumulate
to −163557. fulfill-B (5000, looser) stays positive because contention is lower.

## Why LNS does NOT have this problem (VERIFIED, epibtx_lns.cpp:50-132)
LNS `try_build` gates EVERY accept by `consider()`:
```cpp
bool EPIBTX_LNS::consider() { return old_score - 1e-6 <= cur_score; }  // non-worsening
```
- Free-op leaf (epibtx_lns.cpp:73-81): `add_path(r); if (consider()) ACCEPTED; else
  {remove_path(r); restore; REJECTED;}`.
- Push (epibtx_lns.cpp:99-113): pushes, recurses; the recursion bottoms out at a
  consider()-gated free accept measured against the `old_score` captured ONCE in the
  outer `try_build(r)` (epibtx_lns.cpp:123). So the WHOLE push chain is accepted only
  if net global score did not worsen. `cur_score` is monotone non-decreasing across
  the LNS loop.

→ The single missing mechanism in base EPIBTX is exactly this `consider()` gate at
the accept points. That is the highest-confidence, most-aligned fix.

## old_score availability for a base-solve gate (VERIFIED)
In `EPIBTX::build()` (epibtx.cpp:1797-1850): `old_score = cur_score;` (line 1819) is
set BEFORE `remove_path(r)` (line 1846). So at build_impl entry, `old_score` = full
plan score WITH r's prior op; after remove_path, `cur_score` = full − r_old. This is
identical to the LNS setup → a base-solve `consider()` (`old_score - eps <= cur_score`
after add_path) is semantically valid and reuses the existing `old_score` member.
build() already restores on non-accept via `add_path(r)` (line 1848-1850), so a
gate that turns a worsening accept into REJECTED is clean.

---

# Flag-gated ideas (all default-off / byte-identical flagship when off)

## IDEA 1 — SCORE-GATED ACCEPT in base build_impl (port LNS consider() to the root) ★ best
**Target:** ALL (EPIBTX directly; EPIBTX_LNS/MT inherit a better warm-start).
**Mechanism.** Add `LORR_EPIBTX_SCORE_GATE` (config `planner.epibtx.score_gate`,
default false). When on, in `build_impl`:
  - Free-op branch (epibtx.cpp:1518): after `add_path(r)`, if
    `cur_score + 1e-6 < old_score` → `remove_path(r); desires[r]=old_desired;
    continue;` (try next op) instead of returning ACCEPTED.
  - Push branch (epibtx.cpp:1730, `res==ACCEPTED`): after the child accepts, if
    `cur_score + 1e-6 < old_score` → roll back exactly like the REJECTED arm
    (`remove_path(r); add_path(to_r); desires[r]=old_desired;`) and `continue` to
    the next op (or return REJECTED to mirror LNS — see risk).
`old_score` is already maintained at the root build (line 1819). Gate compares the
running `cur_score` against the pre-build full-plan score → identical to LNS
`consider()`. Default false → branch never taken → byte-identical.
**Bench mechanism.** Directly forbids net-negative pushes/accepts → eliminates the
−163557 fulfill-A loss (worst case the agent stays WAIT = 0, never negative).
fulfill-A goes from −163557 toward the LNS-baseline construction quality (LNS@200
reaches +416585, but that includes the destroy/repair loop; the gated *base* alone
should land strongly positive and lift the LNS warm-start too). Should also help
dense (rand/room) where greedy pushes shave score.
**Risk.** Greedy with a per-move gate can REFUSE a locally-worsening move that
enables a globally-better chain on a later op/pass (consider() is myopic per root
build, same as LNS). Mitigate: on gate-fail `continue` to next op (let r find a
non-worsening op) rather than hard-return; and the existing multi-pass / WAIT_RETRY
loops give later recovery. Watch tunnel/maze where a temporary worsening side-step
is the only escape — that is why default-off + bench A/B per map. Confidence: 8.

## IDEA 2 — SCORE-GATE but only on WAREHOUSE (`*_WAREHOUSE` map-gate) — risk-bounded variant
**Target:** EPIBTX (and warm-start for LNS/MT) on warehouse only.
**Mechanism.** Same gate as Idea 1, but additionally gated by
`get_map_type()==MapType::WAREHOUSE` (pattern mirrors `dist_compress_random_only` /
`dijkstra_warehouse`). Flag `LORR_EPIBTX_SCORE_GATE_WAREHOUSE` (config
`score_gate_warehouse`, default false). The negative score is a *warehouse-density*
artifact (fulfill-A −163557; small/tunnel/dense are already positive), so confining
the behavior change to WAREHOUSE removes all regression risk on simple/tunnel/dense
while fixing the one map that is catastrophically negative.
**Bench mechanism.** Fixes fulfill-A (and tightens fulfill-B) with provably zero
change on every non-warehouse snapshot (gate short-circuits on map type → those
columns byte-identical). This is the *surgical* version of Idea 1 and the safest way
to claim the negative-score win without touching dense/tunnel.
**Risk.** Lower ceiling than Idea 1 (gives up potential dense gains), but near-zero
regression risk. Map-gate-by-type is the project-blessed pattern (NOT a planner
dispatch). Confidence: 8.

## IDEA 3 — BEST-OF-FEASIBLE root op selection (accept the max-Δscore op, not first) 
**Target:** ALL.
**Mechanism.** `LORR_EPIBTX_ROOT_BEST_OF_K=K` (config `root_best_of_k`, default 0 =
off). In `build_impl`, ONLY at the ROOT (`cur_push_chain_depth_ == 0`), instead of
accept-first-feasible, scan the first K feasible DIRECT-accept ops (`get_used==-1`,
i.e. no push) of `robot_desires[r]`, compute each one's score delta cheaply as
`(get_smart_dist(r,0) - get_smart_dist(r,op))·robot_power[r]` (O(1), no add/remove —
it equals the `update_score` term, epibtx.cpp:1138), and accept the op with the
MAX delta (tie → existing order, which is smart_dist ASC). Push ops keep current
first-feasible behavior (best-of-K over push chains is too costly). Default K=0 →
loop unchanged → byte-identical.
**Bench mechanism.** robot_desires is sorted by smart_dist ASC, and the score term
is monotincreasing in `dist(0)-dist(op)`, so for DIRECT accepts the first feasible
op is ALREADY the max-Δ among feasible-without-push ops — making pure best-of-K a
near-no-op for the direct case. The REAL value is as scaffolding for Idea 1's gate
(pick the best non-worsening op) and for cases where smart_dist ASC ordering is
perturbed by tie-break knobs (gait_tiebreak, op-shape) so first-feasible ≠ max-Δ.
**Risk.** Marginal on its own (ordering already ~optimal for direct accepts); main
benefit is combined with the gate. Slight per-agent cost O(K). Confidence: 5.

## IDEA 4 — PUSH-CHAIN NET-Δ GATE (gate only the push branch, keep free accepts free)
**Target:** ALL (most impactful on warehouse where pushes dominate the loss).
**Mechanism.** `LORR_EPIBTX_PUSH_SCORE_GATE` (config `push_score_gate`, default
false). Narrower than Idea 1: leave the free-op accept (line 1518) UNGATED (those are
never the negative source on their own), and gate ONLY the push-accept (line 1730):
after the displaced chain returns ACCEPTED, if `cur_score + 1e-6 < old_score` roll
back the push exactly like the REJECTED arm (epibtx.cpp:1750-1761) and `continue` to
r's next op. Default false → byte-identical.
**Bench mechanism.** Targets the EXACT mechanism of the −163557 loss (net-negative
forced displacement, root-caused above) while preserving greedy's free-accept
aggressiveness — so it should fix fulfill-A with smaller behavior drift than the
full gate (Idea 1), reducing tunnel/maze regression risk (those escapes are usually
free side-steps, not pushes). Cleanest minimal fix for the headline defect.
**Risk.** A worsening push is sometimes the only way to unjam a near-goal agent
(the WAIT_RETRY block at epibtx.cpp:2865-2946 even forces top-priority pushes on
purpose). Gating pushes could re-strand those — but WAIT_RETRY runs AFTER the main
loop and would still get its chance (and could be exempted from the gate via
`g_force_top_inheritance`). Default-off + per-map A/B. Confidence: 7.

## Notes / rejected
- NOT proposed: warm-start/horizon-memory/time-shifted seed; hybrid planner dispatch
  by map_type; disabling asserts; silent rollback. (Map-gate-by-TYPE for an effect,
  as in Idea 2, is allowed and is the blessed `*_WAREHOUSE` pattern.)
- Do NOT chase the LNS@10 column — it is a wall-clock budget artifact
  (EPIBTX::solve bails on get_now()>=end_time before building at tiny budgets),
  not an algorithm bug.
- Ordering/power tweaks (order weighting, exponent) already heavily explored
  (robot_power_exponent map-gated; STUCK_TIEBREAK; HIGH_PRI_PREPASS) and are not the
  root cause of the NEGATIVE score — the missing score gate is. Prioritize Idea 1/2.
