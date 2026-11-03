# S-track scheduler — history + data archaeology (2026-06-28)

Lens: **what has already been tried on the scheduler (avoid dead-ends) + resurrectable /
under-explored ideas + ideas implied by the per-map data**. Every code claim here was opened
and verified file:line this pass; where a doc made a code claim I re-checked it (several docs
are now STALE — flagged below). Source of truth = code, not the docs.

Companion docs: `01_scheduler_inventory.md`, `02_orz_gap.md`, `03_warehouse_gap.md`,
`04_strack_history.md`, `../../readme/scheduler/strack_gap_analysis.md`,
`../../readme/todo/02_s_track.md`.

---

## 0. The S-track frame (re-verified, decisive for what's even possible)

On the Scheduling track the eval server overwrites `src/MAPFPlanner.cpp`, `src/Executor.cpp`,
`src/Entry.cpp` with the **stock** start-kit versions (`timing_and_tracks.md` §3.5.3, cross-checked
against `Evaluation_Environment.md`). Verified consequences:

- Stock `src/Executor.cpp:17` → `DefaultPlanner::execute_next_command(...)`. It NEVER calls our
  `collect_movement_heatmap_from_execution` (that lives in our `executor_dispatch.cpp:4347`, inside
  our `Executor::next_command`, which is NOT compiled on S-track).
- Stock `src/MAPFPlanner.cpp` → `DefaultPlanner::plan(...)`. EPIBTX never runs, so the OTHER
  heatmap writer (`epibtx_solve.cpp:355`) is also dead on S-track.
- The DEFAULT planner (`default_planner/planner.cpp`) takes `goal_locations.front()` as a FIXED
  goal (lines ~130/204) and only congestion-ROUTES (bounded Frank-Wolfe + multi-step PIBT). It
  cannot re-pick a destination.
- The DEFAULT scheduler we must beat (`default_planner/scheduler.cpp`): persistent free sets,
  **agent-first** in `unordered_set` hash order, picks min-makespan task = `Σ get_h(c_loc→loc)`
  over the errand chain (sw=1 effectively), **never reassigns**.

**The only variable on S-track is the scheduler (its algorithm + every `LORR_SCHEDULER_*` /
`LORR_TOPK_HUNGARIAN_*` knob + mode/reassign/cap/guard).** Anything that depends on changing the
planner, the executor, or on the movement-heatmap being populated does NOT transfer to S-track.

### 0.1 The movement-heatmap is DEAD on S-track — corrects multiple docs (HIGH confidence)
`strack_gap_analysis.md` §6, `todo/02_s_track.md` step 2, and `02_orz_gap.md` §7.1 all propose
"scheduler-DHM (movement-heatmap-weighted Dijkstra, already exists, gate RANDOM-only)" as the
congestion candidate for orz/warehouse. **But `recompute_congestion`
(`topk_hungarian_greedy_scheduler.cpp:160-229`) reads `get_movement_heatmap()` (line 219-220),
which on S-track is never written by anyone** → `congestion_active` stays false → `dyn_or_hm`
(line 130-138) always falls back to plain `get_hm()`. So `LORR_TOPK_HUNGARIAN_DHM_LAMBDA` is a
**no-op on S-track no matter what you set it to**. The scheduler-DHM iter0 (`scheduler_dhm/iter0_results.md`)
was measured ONLY with the EPIBTX flagship planner (which feeds the heatmap), and the author
explicitly wrote "S-track НЕ мерить (planner only EPIBTX)". **Any congestion signal for S-track
must be built by the scheduler itself from data it actually has** (robot positions, assigned-task
target density, the static graph) — NOT the execution heatmap. This is the single most important
correction in this writeup.

---

## 1. The three reference points (eval, one max_global, 2026-06-28)

| Map | DEFAULT(stock) | OUR #14 (TOPK_HUN) | Competitor | our−stock | our−comp |
|---|---|---|---|---:|---:|
| bos       | 6535/0.533  | 7599/0.620  | 7378/0.602  | +0.087 | +0.018 |
| fulfill-A | 11060/0.478 | 8370/0.362  | 12093/0.522 | **−0.116 (lose to stock)** | −0.160 |
| fulfill-B | 18871/0.259 | 21563/0.296 | 28070/0.386 | +0.037 | −0.090 |
| fulfill-C | 5584/0.320  | 4642/0.266  | 6248/0.358  | **−0.054 (lose to stock)** | −0.092 |
| iron      | 15490/0.169 | 17171/0.188 | 14692/0.161 | +0.019 | +0.027 |
| maze-A    | 83/0.421    | 137/0.695   | 114/0.579   | +0.274 | +0.116 |
| maze-B    | 143/0.567   | 161/0.639   | 212/0.841   | +0.072 | **−0.202** |
| orz       | 2947/0.245  | 2825/0.235  | 8586/0.715  | −0.010 | **−0.480 (elephant)** |
| rand-A    | 5609/0.304  | 6817/0.370  | 7720/0.419  | +0.066 | −0.049 |
| room-A    | 287/0.301   | 315/0.331   | 434/0.456   | +0.030 | −0.125 |
| room-B    | 358/0.367   | 538/0.552   | 607/0.623   | +0.185 | −0.071 |
| TOTAL     | 66967/3.967 | 70138/4.554 | 86154/5.661 | +0.587 | −1.107 |

Gap to competitor ranked: **orz −0.480, maze-B −0.202, fulfill-A −0.160, room-A −0.125,
fulfill-C −0.092, fulfill-B −0.090, room-B −0.071, rand-A −0.049.** We BEAT competitor on maze-A,
iron, bos.

### 1.1 Which regime each map runs in (code-verified, `solve()` line 911-918, threshold=2000)
`if (n>0 && n<threshold) solve_topk_hungarian else solve_greedy_heap`. n = free robots this tick.
- **Hungarian-capable (small N):** rand-A (1500), room-A/B (200), maze-A/B (50). These are the maps
  where the flagship's *matching* actually differs from greedy.
- **Always greedy-heap (N≥2000):** bos (2000 — `2000<2000` is FALSE, confirmed), orz (4000),
  fulfill-B (5000), fulfill-A/C (10000), iron (10000). On these the flagship ≡ `GreedyScheduler`
  with sw=5 + the dispatch wrapper. The "Hungarian" is dead code on every big map where we have a
  gap. Even bos (where we win) is greedy-heap, not Hungarian.

So the per-map gap splits cleanly:
- **orz / fulfill / iron / bos** = greedy-heap regime → lever = greedy ordering, sw, congestion,
  candidate quality, reassign policy.
- **rand-A / room / maze** = Hungarian regime → lever = matching objective, sw, lookahead, refine.

---

## 2. WHAT HAS ALREADY BEEN TRIED (so we don't repeat it)

Legend: **DEAD** (data-rejected, don't re-try as-is) / **STALE-DOC** (doc says X, code says Y) /
**UNTESTED-ON-STRACK** (tried only under EPIBTX, never under stock DEFAULT planner) / **GATE**
(methodology blocker, not an idea).

### 2.1 Schedulers built and their fate
- **GREEDY** (#5): edge-first heap, sw. NEUTRAL vs DEFAULT total, huge per-map spread. Reference.
- **HUNGARIAN_GREEDY** (#13): dense JV, N<300 else heap. Small win, S-track best-of-its-time.
  N≥300 → identical to greedy fallback on big maps.
- **TOPK_HUNGARIAN_GREEDY** (#14 ★): sparse top-K JV (N<2000) else heap. Current S-track best
  (5.310). On big maps = greedy heap sw=5.
- **CONGESTION_GREEDY**: **DELETED 2026-06-19** (commit `6a3c778` "удалить мёртвый CONGESTION_GREEDY").
  The files `congestion_greedy_scheduler.{cpp,hpp}`, the enum, the config, env-parse, dispatch were
  all removed. **CRITICAL: the docs are stale here.** `improve.md` (§B, §"что попробовать"),
  `large_map_congestion_dispersion.md` (whole doc), `02_orz_gap.md` §7.1-7.2, `03_warehouse_gap.md`
  Fix #2, and `strack_gap_analysis.md` §6.2 ALL still say "CongestionGreedyScheduler exists as a
  ready reference impl to resurrect/submit". **It no longer exists in the tree.** The deletion
  commit message says congestion now "lives in TOPK via DHM" — but per §0.1 the DHM is dead on
  S-track, so there is currently **NO working congestion-aware scheduler path on S-track at all**.
  The zone-load mechanism (`pos_to_zone`, `path_zones_between` straight-line raster, `stamp_path`,
  lazy re-pricing heap) only survives in git history (`git show 6a3c778^:...congestion_greedy_scheduler.cpp`).
  Why it was considered buggy even before deletion: `path_zones_between` rasterizes a **straight
  line** between waypoints (ignores walls) → on orz/warehouse it stamps zones the agent never
  enters (mis-aimed signal); zone_size=16 is too coarse for 1-2-cell aisles.
- **SSP_GREEDY**: min-cost-flow, N<2000 else heap. Never benched. Same optimum class as TOPK, slower.
- **MULTI_GREEDY**: queue lookahead, qd=1 default = greedy sw=5. qd≥2 DEAD (over-reservation).
- **LNS / LNS2** (#15/#16): anytime improver, persistent warm-start. **FAIL on S-track**
  (#15=6.538 < #14; #16 PARALLEL=6.389, thread overhead on fast reschedules). Helps only where
  there's lots of budget (action_cost-5 maps). New EPIBTX-era defaults (SUM/sw=5/full_budget, +8%
  on dense) were tuned under EPIBTX, never re-validated on S-track DEFAULT planner.

### 2.2 Cross-cutting machinery
- **BACKGROUND mode + reassign + cap=3000 + guard=6**: the current flagship default
  (`config.hpp:2005,2126-2137`). HUGE win UNDER EPIBTX (dense +17%, fulfill-A +63%) — but
  **#35 on S-track (BG+reassign, DEFAULT planner) = 5.005 < #14 plain = 5.310**. The win is
  **EPIBTX+BG+reassign synergy**, not the scheduler alone. On the stock DEFAULT planner, reassign
  churns goals the window-based PIBT can't absorb → warehouse regresses (fulfill-A 0.432→0.370,
  B 0.320→0.235, C 0.266→0.211). **DEAD on S-track as a default; this is the self-inflicted loss.**
- **Synchronous reassign** (no BG): DEAD (−63% rand-A; budget-bloat — whole fleet free → rebuild_dp
  times out → garbage fallback).
- **reassign on/off table (2026-06-18, `readme/scheduler/results.md`)**: shows reassign helps ALL
  schedulers — **but measured under EPIBTX planner**. Does NOT contradict the S-track regression;
  the planner is the difference.
- **lookahead pool** (claim-only steering, adaptive K=pct%): +5.6% raw-task SUM on
  simple+tunel+dense at threads=1 — **but UNVALIDATED on capped per-map eval score, on real eval
  maps, under eval threading** (GATE: the +5.6% is rand-dominated, 5/11 eval overlap, hides a
  4.5-6.75× scheduler slowdown). Never shipped. lookahead in BG = DEAD (−8%, stale snapshot).
- **lookahead queue_depth≥2**: DEAD (over-reservation, −3…−10%; helps only maze-A).
- **lookahead offset_weight>1**: map-split tradeoff (maze/room +, random −); global = DEAD.
  **The non-RANDOM-gated re-run is the half-done experiment.**
- **stability_bonus**: trade-off, mostly superseded by about-to-open guard.
- **regret-ordered greedy heap** (`greedy_regret_order`, scheduling-14, 2026-06-27): **THE most
  important under-explored item.** Tried ONLY with EPIBTX(3) STEP + BACKGROUND + reassign
  (`scheduler_regret/iter1_results.md`, `readme/scheduler/results.md`). Verdict
  "ACTIVE but throughput-NEUTRAL (+0.12-0.17%, within noise)". **But read the WHY:** the author
  attributes neutrality explicitly to "the BACKGROUND scheduler re-runs assignment every window
  with reassignment (the shipped +56% fulfill-A lever), so any myopic greedy choice is continuously
  corrected over the run — regret-ordering only changes which near-equivalent assignment happens
  this window, which the next reassignment window would fix anyway." **On S-track the conditions are
  the OPPOSITE:** our best S-track config is plain TOPK_HUN, **sync, reassign-OFF** (#14) — there is
  NO continuous reassignment correcting greedy myopia. So the one mechanism that masked regret's
  effect is absent on S-track. Regret-ordered greedy is **genuinely untested under the conditions
  where it should matter most.** The flag already exists (default-off, byte-identical) → free A/B.
- **scheduler-DHM congestion**: see §0.1 — no-op on S-track (heatmap dead).
- **DpScheduler refactor / build-once**: byte-identical, no behavior change.
- **refine() bounded-LNS pass** (`refine_iters`, `topk_…:736-892`): exists, default-off, never
  swept on S-track. REPLACEMENT+SWAP local search on top-K-worst assigned, strictly SUM-improving.

### 2.3 source_weight history (key for greedy-regime)
sw sweep (DEFAULT planner × 8 scn, `improve.md:90-95`): w=5 best bos/rand-A; w=2 best
orz/room/maze/fulfill-C; w=1 best fulfill-A/B. **sw changes regime, doesn't interpolate — no global
optimum.** The flagship ships sw=5 GLOBALLY. The stock scheduler uses sw=1. On the greedy-heap maps
where we lose (fulfill-A/C), the data says w=1/w=2 is better — but the flagship forces 5 because 5
helps bos/rand-A. **There is no per-regime sw split today** (the `solve_greedy_heap` and Hungarian
paths share one `source_weight`, read once in `update()` at line 370).

### 2.4 Methodology gates (do before any default-on)
1. Score is `min(1, my/max_global)` summed over 11 maps — NOT raw task sum. rand-dominated SUM wins
   can be worthless on capped score.
2. dense bench overlaps eval only 5/11; iron/orz/bos/fulfill have ZERO scheduler-bench data.
3. **S-track gains MUST be measured with `--planners DEFAULT` (+ `--executors DEFAULT --guidances
   DISABLE`)** — EPIBTX-flagship wins do not transfer (the central cautionary tale, #35 vs #14).

---

## 3. RESURRECTABLE / UNDER-EXPLORED ideas (the deliverable)

Ranked by value/risk. Each tied to code + the history reason it stalled.

### R1 — Per-regime source_weight (greedy-heap sw=1, Hungarian keeps sw=5). [cheapest, highest confidence]
**History:** sw is known to be regime-not-interpolating (`improve.md:90-95`); fulfill-A/C want sw=1
(stock value), bos/rand-A want sw=5. Today both code paths share one sw=5 (`update()` reads
`cfg.source_weight` once, line 370; both `solve_greedy_heap` and `solve_topk_hungarian` use it via
`get_dist`). **Never split.** This is "two regimes of one class" (allowed; same as the N-gate that
already exists). New field `greedy_source_weight` (default = `source_weight`, byte-identical), used
only in the N≥threshold branch. Directly targets the self-inflicted fulfill-A −0.116 / fulfill-C
−0.054 (we LOSE to stock there largely because sw=5 ≫ stock sw=1). Risk to bos/rand-A: none (bos is
greedy-heap and wants sw=5 → keep greedy sw=5? **No** — bos wants 5, fulfill wants 1, both
greedy-heap → this is NOT separable by regime alone).
**Refinement (important):** bos and fulfill are BOTH greedy-heap but want opposite sw. They ARE
separable by **N**: bos N=2000, fulfill N=5000/10000. An N-based sub-gate inside the greedy branch
(`sw = (n >= big_n_threshold) ? sw_large : sw`) is allowed ("two regimes of one class", N-gating is
sanctioned). Default `sw_large = source_weight` (=5, no-op). Set `sw_large=1` to recover fulfill
without touching bos/rand-A/orz. orz (N=4000) sits between — sweep it.

### R2 — Regret-ordered greedy heap, re-tested on S-track (DEFAULT planner, reassign-OFF). [free A/B]
**History:** flag `greedy_regret_order` EXISTS and works mechanically (scheduling-14 proved it's
active: solve_ms drops), but was judged neutral — **only because EPIBTX+reassign was correcting
greedy myopia every window** (`scheduler_regret/iter1_results.md` explicit). On S-track our best is
plain TOPK_HUN **sync reassign-OFF** → no such correction → the myopic edge-first greedy commits
bad early grabs that are never fixed. Regret-ordering (assign high-regret robots first, RMCA/GRAND-
style — the most-cited guess for the competitor) is exactly the fix for one-shot greedy. **Zero new
code** (just sweep the existing flag) under the right conditions. This is the cleanest "abandoned
too early under the wrong conditions" candidate. Targets all greedy-heap maps: orz, fulfill, bos,
iron.

### R3 — A scheduler-side, self-induced-congestion term in the greedy heap (replaces the dead DHM/CONGESTION path). [main prize, medium effort]
**History:** CONGESTION_GREEDY DELETED; scheduler-DHM dead on S-track (§0.1, §2.1). So the congestion
idea that EVERY doc points at as the orz/warehouse prize has **no working implementation on S-track**.
But the mechanism is sound (orz is congestion-blind assignment manufacturing chokepoint demand a
fixed-goal router can't dissolve, `02_orz_gap.md` §4 — verified: planner takes goals as fixed). The
revival must use a signal the scheduler OWNS, computed within the solve:
- During `solve_greedy_heap`, after each `add(r,t)`, stamp a load counter along the assigned task's
  route, and lazily re-price remaining heap candidates by `base + W·load` (the lazy-deletion PQ
  pattern that survives in git `6a3c778^`). KEY FIX over the deleted impl: stamp the route via an
  **HM-gradient walk** (step toward target along decreasing `get_hm`) instead of a straight line, so
  the load lands on the real corridor (walls respected) — this was the deleted impl's core bug.
  Coarse zone bucket keeps it cheap.
- New field `greedy_zone_weight` (default 0 = byte-identical). Targets orz (−0.480) AND warehouse.
- This is "self-induced same-tick funneling" (orthogonal to the cross-tick heatmap DHM, which is
  dead anyway) — `large_map_congestion_dispersion.md` describes exactly this port, but it was never
  done and its reference (CONGESTION_GREEDY) is now gone.
- Risk: O(route) per assignment under deadline at N=10000. Watch solve_ms; cap zones or gate by N.
  Honest: magnitude unproven (DHM iter0 only moved rand-C, on the Hungarian path, under EPIBTX).

### R4 — Spatial candidate cap in rebuild_dp (defensive speed + enables honest matching on big maps). [medium]
**History:** `rebuild_dp_row_default` (`dp_scheduler.cpp:107-114`) builds `dp[r]` over **ALL**
free_tasks and sorts (`O(|free_tasks|·log)` per robot). On fulfill |free_tasks| ~15-25k. This wastes
budget that could go to more robots / to a real Hungarian. Cap `dp[r]` to the K nearest tasks via a
coarse zone bucket before sorting (only the nearest ~k matter for the heap/top-K anyway). Pure
speed/robustness (top-K result unchanged) → frees budget. **Prerequisite for R5.** Never done.

### R5 — Zone-decomposed Hungarian for N≥threshold (make matching actually run on big maps). [highest ceiling, high effort]
**History:** proposed in `improve.md` §D and `02_orz_gap.md` §7.3, NEVER implemented. The flagship's
Hungarian is dead on exactly the maps with the gap (orz/fulfill/iron). Raising `threshold` just
triggers anytime-truncation (JV O(n³)). Instead: partition free robots into spatial zones (e.g.
the same coarse grid), run honest top-K JV inside each zone where N_zone ≪ 2000, in parallel
(threads available on eval). This gives near-optimal matching AND localizes assignment so
cross-chokepoint demand drops out naturally (a partial congestion fix for free). Reversible via a
`greedy_zone_hungarian` flag (default off → current greedy heap). Highest ceiling, highest effort;
pairs with R4 (candidate cap) for the per-zone cost build.

### R6 — Margin-gated lookahead claim + horizon/map-gated K, re-scored on S-track capped score. [config-mostly]
**History:** lookahead +5.6% is a raw-SUM, threads=1, 5/11-overlap result — never re-scored on
capped per-map eval, and the one regression (room-A −1.7%) plus the fulfill over-claim (pct20→K1000
= −1.4%) were left unfixed. Two existing-but-unswept levers: (a) `claim_margin` (NOT yet a field →
add it; a busy lookahead agent keeps a claimed task only if it beats the best FREE robot by Δ —
fixes the one-tick claim waste and room collapse, principled reassign revival); (b) horizon-gate K
by `remaining ≤ H` (the `remaining` qty is already computed, `topk_…:261-265`) instead of a flat
pct, and gate `lookahead_pct` by RANDOM via the sanctioned `*_RANDOM_ONLY` pattern (like the
existing `bg_reassign_guard_random`). All config/small-code, reversible, targets rand-A/room maps
(Hungarian regime). Lower priority because it touches the maps where we're already ahead-ish; main
value is finally turning a measured-but-unshipped win into a real default.

### R7 — refine() bounded-LNS pass on the Hungarian-regime maps, swept on S-track. [free A/B]
**History:** `refine()` (`topk_…:736-892`) exists (REPLACEMENT+SWAP local search, strictly
SUM-improving, anytime), default-off, **never swept on S-track**. On the small-N maps (room/maze/
rand-A) the Hungarian already runs and there's spare budget under the stock planner; a few refine
passes could tighten the matching (room-A −0.125, maze-B −0.202 are real gaps where matching
quality matters). Zero new code, just sweep `refine_iters`/`refine_k`. Honest: LNS-as-scheduler
already FAILED on S-track (#15), so the ceiling is modest — but refine is a cheap bounded variant,
not the full LNS, and is untested here.

---

## 4. Ideas implied by the data (per-map regime differences)

- **orz (−0.480, ×3 by tasks, ~43% of total gap).** Stock 2947 ≈ us 2825; competitor 8586. Both
  greedy-heap, both congestion-blind, fixed-goal router downstream. The competitor MUST do
  congestion/flow-aware OR much smarter (regret/decomposed) assignment. → R2 (regret), R3
  (self-congestion), R5 (zone-Hungarian). Highest prize, hardest. NOT a regression vs stock (don't
  chase a phantom self-inflicted loss here).
- **fulfill-A (−0.116 vs stock) + fulfill-C (−0.054 vs stock).** We LOSE TO STOCK. Cheapest,
  highest-confidence recovery. Causes: greedy-regime sw=5 ≫ stock sw=1 (→ R1 N-gated sw), and the
  shipped BG+reassign churn (→ S-track build must force sync reassign-OFF; this alone is the #35→#14
  delta). fulfill-A is action_cost-5/5000ms (lots of budget), fulfill-C is cost-10/3000ms.
- **fulfill-B (−0.090).** Greedy-heap (N=5000), task-surplus → movement-bound, spreading lever (R3)
  + sw (R1). 900ms budget → watch solve_ms (R4).
- **maze-B (−0.202) + room-A (−0.125) + room-B (−0.071).** Small-N → Hungarian regime. Matching
  quality + refine (R7) + margin-gated lookahead (R6) + maybe sw=2 (data: room/maze want w=2).
  These are where exact matching can actually move the needle (the competitor's maze-B 212 vs our
  161 is a matching/anti-churn gap, not a congestion gap).
- **rand-A (−0.049).** Hungarian regime, already close. Lookahead/refine marginal.
- **bos (+0.087 vs stock, +0.018 vs comp) / iron (+0.027) / maze-A (+0.116).** We're ahead — protect
  these (any default-on must not regress bos's greedy-heap sw=5 or maze-A's Hungarian).

**Cross-cutting data implication:** the gap is bimodal. Big maps (orz/fulfill/iron/bos) are a
**greedy-heap quality** problem (ordering/sw/congestion/decomposition). Small maps
(maze-B/room/rand-A) are a **matching quality + anti-churn** problem. A single set of global knobs
can't serve both → the leverage is in regime-specific (N-gated) knobs, all of which are
sanctioned-pattern and reversible.

---

## 5. Explicit dead-ends — do NOT re-propose
1. **Resurrect CONGESTION_GREEDY as a class** (deleted; and its zone path was wall-blind). If
   congestion, do it as a scheduler-internal term with HM-gradient route stamping (R3).
2. **scheduler-DHM (`dhm_lambda>0`) for S-track** — no-op (movement heatmap never populated on
   S-track, §0.1).
3. **BG + reassign as the S-track default** — measured regression #35<#14 (warehouse churn under
   stock planner).
4. **Synchronous reassign** — budget-bloat collapse (−63% rand-A).
5. **Global lookahead queue_depth≥2 / global offset_weight>1** — over-reservation / map-split kill.
6. **LNS / PARALLEL_LNS as the S-track scheduler** — #15/#16 both lost (overhead on fast
   reschedules). refine() (bounded) is the only LNS-flavored thing worth a cheap S-track A/B (R7).
7. **map_type if/else dispatch** — forbidden. (N-gating and `*_RANDOM_ONLY` are allowed.)
8. **Raising `threshold` to force JV on big maps** — anytime-truncation negates it; do zone-decomp
   (R5) instead.

---

## 6. Doc-vs-code corrections found this pass (report separately)
1. **CONGESTION_GREEDY is DELETED** (commit `6a3c778`, 2026-06-19). `improve.md`,
   `large_map_congestion_dispersion.md`, `02_orz_gap.md` §7, `03_warehouse_gap.md` Fix #2,
   `strack_gap_analysis.md` §6.2 all still describe it as a ready reference impl to submit/port. It
   no longer exists; only git history has it. There is currently **no working congestion-aware
   scheduler on S-track**.
2. **scheduler-DHM is a no-op on S-track** (movement heatmap never populated; only EPIBTX/our
   executor write it, both stock-overwritten on S-track). `strack_gap_analysis.md` §6.2 and
   `todo/02_s_track.md` step 2 list it as a live S-track congestion candidate — it isn't.
3. **`large_map_congestion_dispersion.md`** cites `solve()` at line 872 and `config.hpp:801/1489`
   for the threshold — current code is `solve()` line 911-918 and `config.hpp:2057`
   (`.threshold=2000`). The mechanism claim is right; the line numbers drifted.
4. **bos is greedy-heap, not Hungarian.** Several docs imply bos benefits from Hungarian; bos N=2000,
   `2000<2000` is FALSE → greedy heap (sw=5). Its win is greedy-heap+sw=5, not matching.
5. The flagship default is BG+reassign+guard6+cap3000 (not "plain, all-off") — already flagged in
   `04_strack_history.md` Part C; re-confirmed at `config.hpp:2005,2126-2137`.

---

## 7. Confidence / what I did NOT verify
- **Verified in code:** S-track unmodifiable set; stock Executor.cpp → DefaultPlanner (no heatmap
  collect); the N<threshold gate → greedy-heap on all big maps incl. bos; get_dist has no congestion
  term except dead DHM; rebuild_dp builds dp over all free_tasks; CONGESTION_GREEDY deletion commit;
  all config defaults (sw=5, thr=2000, k=100, lookahead off, dhm_lambda=0, refine 0,
  greedy_regret_order 0, mode=BACKGROUND, reassign on, cap 3000, guard 6, guard_random 0); regret
  experiment conditions (EPIBTX+BG+reassign) and its stated WHY.
- **NOT verified (inferred):** the competitor's actual algorithm (inferred congestion/flow/regret
  from the fixed-goal-router + congestion-blind-assignment paradox); exact magnitude of any proposed
  fix on S-track (no S-track congestion/regret bench exists — all such data was EPIBTX-only); that
  free_robots ≥ 2000 every orz tick (structurally near-certain). orz endpoint clustering unverified.
