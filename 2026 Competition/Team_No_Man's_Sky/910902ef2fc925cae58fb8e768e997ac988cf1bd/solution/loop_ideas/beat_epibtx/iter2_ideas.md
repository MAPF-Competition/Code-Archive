# Iter2 ideas — beat EPIBTX_LNS on dense (non-tick)

> Synthesis of 4 lenses (L1 recursion/enum, L2 LNS strategy, L3 objective/scoring,
> L4 perf/sweeps). Every claim below verified against the actual code on
> 2026-06-29. Baseline to beat (dense d3 SYNC_STEP, 10k, real pDelay):
> **EPIBTX 94801 / EPIBTX_LNS 110158** (numTaskFinished). Fair A/B: same
> scheduler/executor/guidance, only `--planners` differs.
>
> **HARD CONTEXT THAT KILLS MOST OF THE RAW IDEAS:**
> 1. `readme/planners/epibtx/improvement_backlog.md` (autoresearch iter1, verified)
>    states the **dense-scoring / free-op / build_impl-push axis is EXHAUSTED**:
>    "priority-PIBT у локального оптимума на open rand 37%", 3 principled
>    dense-scoring attempts (zero-predict −40%, congestion-band flat/neg, inter-pass
>    yield flat) ALL missed. Verdict on file: "идеи в осях dense-scoring / free-op /
>    build_impl-push → доказанно low-EV". → **L1 (build-order tweaks) and L3
>    (scoring-lambda tuning) are on a proven-dry axis.**
> 2. Memory `project_epibtx_lns_speedup_occ_gate.md` (verified): occ-bitset
>    fast-reject in `get_used` was **NEUTRAL in prod** (SYNC_STEP reuse), `get_used`
>    is memory-bound/in-cache, "SIMD/prefetch/bitset — все мимо", density-gate of
>    LNS sweeps actively HURT throughput. → **L4 perf ideas face the exact tradeoff
>    that already failed.**
> 3. The score path is already SATURATED with knobs: `robot_power_exponent=3.0`
>    (NOT 1.0 as L1/L3 claim — config.hpp:1982, already map-gated), `obj_path_progress_lambda`,
>    `stuck_lambda`+5 sub-modes, `dist_compress` (3 modes), `early_hit_bonus`,
>    `gait_tiebreak`, `obj_uniform_power`, `obj_power_floor`, `stuck_tiebreak`. Most
>    L3 ideas are "tune an existing knob".
>
> **The ONE axis NOT in the exhausted backlog and NOT already-knobbed is L2: LNS
> destroy-neighborhood / diversification / restart.** That is where to bet.

---

## TOP recommendation (single best bet for next implement step)

### Spatial-cluster destroy in EPIBTX_LNS sweeps — `LORR_LNS_CLUSTER_DESTROY`

**What.** Today each LNS sweep calls `try_build(r)` per single agent in (shuffled)
`order` (epibtx_lns.cpp:322-337). `try_build(r)` removes only agent `r`'s path, then
greedily re-pushes via the recursive chain (epibtx_lns.cpp:268-278, 159-266).
Destroy is **single-agent**; the push-chain may incidentally move neighbors, but the
*destroy set* is one agent. On dense maps a stuck agent is usually entangled with a
small spatial cluster of mutual blockers — single-agent repair keeps hitting the same
local minimum because it can never relax two entangled agents *simultaneously* from a
clean slate.

**Mechanism.** When `try_build(r)` FAILS (returns non-ACCEPTED, i.e. the `add_path(r)`
restore branch at epibtx_lns.cpp:276), opportunistically build a small destroy-set:
agent `r` plus up to `K-1` agents whose current cell is within Chebyshev radius `R` of
`r`'s cell (cell = `get_graph().get_pos(robots[a].node).get_pos()` — the exact pattern
used at epibtx_score.cpp:293,344). Snapshot `cur_score`+desires, `remove_path` the
whole set, then re-insert them one-by-one via the existing `try_build(a, counter)`
recursion (reuse as-is — no new solver). Accept the multi-destroy only if `consider()`
holds on the final state (reuse epibtx_lns.cpp:152-157); otherwise roll back to the
snapshot (same two-phase remove/add restore already written at epibtx_lns.cpp:380-396
for best_incumbent — mirror it). Cap cluster attempts per sweep (e.g. `≤ N/8`) so the
budget cost stays bounded.

**Why this and not the others.** It is the only idea that (a) is on the
un-exhausted LNS-diversification axis, (b) introduces a genuinely new neighborhood
operator (the current LNS has hill-climb + anneal-escape + shuffle + rand_op_order +
prune + priority_gate + best_incumbent, but **no multi-agent destroy** — verified by
reading the whole solve loop epibtx_lns.cpp:297-400), and (c) reuses 100% of the
existing recursion/consider/rollback machinery, so the port is small and the
correctness surface is the already-tested transactional path.

**Flag / safety.** `LORR_LNS_CLUSTER_DESTROY` (bool, default-off → byte-identical:
the new block only runs when the flag is set AND `try_build(r)` failed). Params
`LORR_LNS_CLUSTER_K` (default 3) and `LORR_LNS_CLUSTER_RADIUS` (default 2). Reversible.

**Concrete plan (smallest correct step).**
1. In `EPIBTX_LNS::solve()` `call_epibtx` lambda (epibtx_lns.cpp:322-337): after
   `try_build(r)`, if cluster flag on and agent still has `desires[r]==0`/no-progress
   (cheap proxy for "failed to improve"), invoke a new `try_cluster_destroy(r)`.
2. `try_cluster_destroy(r)`: gather neighbors by scanning `order` once for cells within
   radius (O(N) per trigger — bounded by the per-sweep attempt cap; or precompute a
   coarse cell→agents bucket once per sweep if profiling demands). Snapshot, remove set,
   re-insert via `try_build(a, counter)`, `consider()`-gate, rollback on reject.
3. Gate the trigger to dense map families only via the existing `get_map_type()` pattern
   if open-rand regresses (mirror `dist_compress_random_only` style), but first measure
   ungated.

**Honest odds it beats the flagship out of noise:** ~25-35%. Multi-agent destroy is the
textbook LNS lever and the codebase genuinely lacks it, so the *mechanism* is sound and
new. BUT the flagship LNS is heavily tuned and the dense gap that single-agent repair
leaves may be small; cluster-destroy spends more budget per accepted move, so on
budget-bound dense it must *find better optima per unit budget*, not just explore more.
Plausible outcome is +1-3% on the tightest maps (maze/room) and within-noise on open
rand. Worth one real A/B because it is the only fresh axis.

---

## Ranked shortlist

| rank | title | lens | impact | effort | risk | flag | already-exists? | one-line mechanism |
|------|-------|------|--------|--------|------|------|-----------------|--------------------|
| 1 | **Spatial-cluster destroy** | L2 | med-high | med | med | `LORR_LNS_CLUSTER_DESTROY` | **No** (single-agent destroy only) | on try_build fail, destroy r + nearby agents, re-insert via existing recursion, consider-gate+rollback |
| 2 | Restart-to-incumbent + orthogonal re-order | L2 | med | med | med | `LORR_LNS_RESTART` | **No** (anneal-escape exists, restart does not) | after stall, restore best_incumbent, re-sort order by a deterministic-orthogonal key, continue |
| 3 | Reverse-power sweep phase | L2 | low-med | low | low | `LORR_LNS_REVERSE_SWEEP` | **No** (shuffle/no_shuffle exist; reverse phase does not) | after strict-converge, one sweep in ascending-power order so tail agents repair first |
| 4 | smart_dist cache across sweeps | L4 | med | med | med-high | `LORR_EPIBTX_SMART_DIST_CACHE` | partial (smart_dist_dp exists) | memoize (r,desired)→smart_dist; skip recompute in stable sweeps — BUT see occ-bitset precedent |
| 5 | True recursion-depth param for adaptive prune | L2 | low-med | low | low | `LORR_EPIBTX_LNS_ADAPTIVE_PRUNE` | partial (prune_prob exists; depth param does NOT) | thread real depth (not the global `counter`) into try_build; prune harder deep |
| 6 | Candidate-order rotation in EPIBTX build | L1 | low | low | low | `LORR_EPIBTX_CAND_ROTATE_PROB` | LNS analogue exists (`rand_op_order`); EPIBTX build does not | rotate robot_desires start offset in build_impl — but on EXHAUSTED build-order axis |
| 7 | multi_conflict forced-on in phase 0 | L1 | low-med | med | med-high | (reuse `multi_conflict` + phase gate) | multi_conflict exists; phase-0 gate does not | enable multi-blocker resolution during the no-push pre-pass |
| 8 | sticky-blocker hint in get_used | L4 | low | low | low | `LORR_EPIBTX_STICKY_BLOCKER` | **No** | cache last blocker per agent — BUT get_used proven memory-bound/uncacheable |
| 9 | Soft-accept threshold in consider() | L2 | low | low | high | `LORR_LNS_SOFT_ACCEPT` | yes (== `anneal_tol`, epibtx_lns.cpp:97,156) | accept slightly-worse — already implemented as anneal_tol |
| 10 | Adaptive revisit by chain length | L2 | low | low | low | `LORR_EPIBTX_LNS_ADAPTIVE_REVISIT` | partial (`rand_revisit` exists; depth-scaling does not) | scale revisit by depth — but `counter` is op-budget not depth (bug in raw idea) |

Everything below rank 5 is **likely within-noise** given the two exhaustion findings.
Ranks 6-10 are listed for completeness; do not implement them ahead of 1-3.

---

## Full findings (verified, with honest noise assessment)

### L2 — LNS destroy / diversification (THE live axis)

**1. Spatial-cluster destroy — NEW, top pick.** Verified: `try_build` destroys exactly
one agent (epibtx_lns.cpp:273 `remove_path(r)`; the recursion at :219-233 only swaps
blockers in/out, it does not pre-destroy a set). `collect_conflicts`/`build_multi_conflict`
(epibtx_lns.cpp:242-258) is a *different* mechanism — it resolves a `to_r==-2`
multi-blocked op transactionally, default-off, and it is reactive to one op, not a
spatial destroy-neighborhood. `robots[r].node` + `get_graph().get_pos(...).get_pos()`
confirmed as the cell accessor (epibtx_score.cpp:293,344). **Noise:** real mechanism,
plausibly out-of-noise on maze/room; budget cost is the risk. See TOP section.

**2. Restart-to-incumbent + orthogonal re-order — NEW.** Verified: the solve loop has
strict hill-climb → on plateau (`cur_score <= prev_sweep_score + 1e-6`, epibtx_lns.cpp:366)
flips to `anneal_tol_` escape, and keeps `best_incumbent` (epibtx_lns.cpp:362-365,
restore at :373-398). There is **no restart**: the loop never re-seeds order from the
incumbent with a *different* deterministic ordering — it only `std::shuffle`s
(epibtx_lns.cpp:358). Proposal: on K stalled sweeps, restore best_desires AND re-sort
`order` by an orthogonal deterministic key (e.g. ascending power, or by current cell
congestion) before continuing. **Noise:** shuffle already provides stochastic
diversification, so a deterministic-orthogonal restart may not add much beyond it →
medium odds, likely +0-2%. Cheaper to fold into idea 3 first.

**3. Reverse-power sweep phase — NEW, cheapest L2 probe.** Verified: order is
power-descending (recompute_order_and_power epibtx_lns/epibtx.cpp:790-792, near-goal
high-power first), and sweeps either shuffle or keep that order. A single
ascending-power sweep (tail/far/stuck agents repair first, then cascade upward) is not
present. Tiny diff (`std::reverse(order)` for one call_epibtx after strict converge).
**Noise:** low effort makes it a good first cheap experiment, but on its own likely
within-noise (±1%) since shuffle already breaks the power-order symmetry across sweeps.
Best used as a quick signal-check before investing in idea 1.

**Already-exists / reject within L2:**
- "Soft-accept threshold" == `anneal_tol_` exactly (`old_score - anneal_tol_ - 1e-6 <=
  cur_score`, epibtx_lns.cpp:156; env `LORR_LNS_ANNEAL_TOL`, :97). Not new.
- "Adaptive revisit/prune by recursion depth": the `counter` threaded through
  `try_build(r, counter)` is **not** recursion depth — it is a global op-budget that
  `++`s on every blocker push across siblings (epibtx_lns.cpp:160,222). So the raw
  ideas' "depth-scaling" is mis-specified. A *real* depth param could be added (cheap),
  but `prune_prob`/`rand_revisit` already exist and the depth-adaptive variant is a
  second-order tweak → low EV. Listed rank 5/10 only.

### L1 — recursion & enumeration (on the EXHAUSTED build-push axis)

- **"Biased ordering by consec_wait" — ALREADY EXISTS** as `stuck_tiebreak`
  (epibtx.cpp:800-816, env `LORR_EPIBTX_STUCK_TIEBREAK` + `_THR`, default-off,
  config.hpp:964-965/2043-2044). Exactly the proposed mechanism (qualified stuck agents
  bubble up in `order`, DESC by consec_wait). **Reject as not-new.**
- **"Decaying robot_power exponent" / "adaptive power"** — `robot_power_exponent`
  already exists (default **3.0**, not 1.0; config.hpp:1982; map-gated to
  SIMPLE/RANDOM/ROOM/MAZE at epibtx.cpp:772-779), plus `obj_uniform_power` and
  `obj_power_floor` (config.hpp:936-937). Re-weighting mid-solve is a variation on an
  existing, already-tuned knob, on the exhausted axis. **Low EV.**
- **"Candidate-order rotation in build"** — genuinely absent in EPIBTX build (only the
  LNS `rand_op_order` exists, epibtx_lns.cpp:177-181). Mechanically clean (rotate
  `robot_desires[r]` start offset in build_impl). BUT it lives squarely on the
  build_impl-push axis the backlog marks low-EV, and EPIBTX build is the greedy seed
  that LNS then reworks — diversifying the seed rarely survives LNS. **Likely
  within-noise; rank 6.**
- **"multi_conflict forced-on in phase 0"** — `multi_conflict` exists in EPIBTX build;
  forcing it during the phase-0 no-push pre-pass (epibtx_solve.cpp:127-151) is not
  currently done. Plausible but medium-risk (phase 0 is the exploratory no-push pass;
  enabling multi-blocker resolution there changes its character) and still on the
  push/build axis. **Rank 7, behind L2.**
- **"Seed in-prim side-step before forced-F"** — high risk: forced-F spine exists for a
  physics reason (action-in-flight), `primitive_lock_allows` (epibtx.cpp gates this);
  flipping it risks invalid plans. **Reject (high risk, low upside).**
- **"Revisit-limit boost on first attempt"** — second-order tweak to the revisit gate
  (epibtx_build.cpp); `revisit` is already a tuned config. **Low EV.**
- **"Op-pool pruning by map type"** — `verify_operation` (operations.cpp:29-74) is
  universal and the pool is small (depth-3); pruning a handful of WW*/RRR ops will not
  meaningfully change recursion time, and it risks the LNS multi_conflict op-counting.
  Note: the project already gates map-specific effects via `*_RANDOM_ONLY` config, not
  by editing the op pool. **Low EV.**

### L3 — objective / scoring (SATURATED with knobs, on the EXHAUSTED axis)

Every L3 idea is "tune a knob that already exists", and dense-scoring is the explicitly
exhausted axis. Verified knob inventory in epibtx_score.cpp:
- `congestion_lambda` (:102-108), `obj_path_progress_lambda` + `obj_path_progress_random_only`
  (:114-144, default 0, RANDOM-gated; comments record +1..2.5% rand / −3..−11% maze),
  `stuck_lambda` + path_mode/norm_mode/threshold/apply_mode/post_compress (:152-212),
  `dist_compress_mode` ×3 + scale + random_only (:213-262, comments: +18% rand /
  −30..−47% non-rand).
- `early_hit_bonus` (config.hpp:465/1874, default 0.0).
- `gait_tiebreak` (config.hpp:832/2003, default false; the kGaitLevels/kGaitOffset are
  `constexpr`, so the "scale by depth" idea needs a constexpr→config change — minor, but
  still a tie-break knob on the dry axis).
- `robot_power_exponent` (covered in L1).

**"Inverse congestion reward" and "empty-cell bonus"** are the only L3 items that aren't
literally an existing field, but both are additive scoring terms on the
dense-scoring axis that the backlog proved low-EV (congestion-band was tried and came
back flat/negative). **All L3: low EV / likely within-noise.** Do not start here.

The raw finding correctly self-flags `compress_scale` tuning as "NOT RECOMMENDED" —
agreed (gated random-only, diminishing returns on log-compressed distance).

### L4 — perf / sweeps (faster→finished only on budget-bound dense; precedent is bad)

Budget-bound is real (solve loop runs `while (... get_now() < end_time)`,
epibtx_lns.cpp:350), so in principle a faster inner loop = more sweeps = better dense
score. BUT:
- **smart_dist cache (rank 4, best L4):** `smart_dist_dp` already caches the
  *base* per-(r,desired) distance once per boundary (epibtx.cpp:1287); the per-op
  `get_smart_dist_IMPL` re-applies the congestion/stuck/compress terms on top. A
  full-result cache must be invalidated whenever those dynamic terms or the agent's
  desire-context change — correctness-fragile. **Precedent:** the directly analogous
  occ-bitset cache in `get_used` was NEUTRAL in prod because the added memory traffic ≈
  the savings (memory note, verified). A smart_dist cache risks the same wash. Medium
  odds at best, medium-high risk. Only worth it if a direct timer shows
  `get_smart_dist_IMPL` is a real hot fraction in SYNC_STEP reuse mode.
- **sticky-blocker (rank 8):** the occ-bitset experiment already concluded `get_used` is
  memory-bound with data usually in cache and "трудно ускорить структурно; SIMD/
  prefetch/bitset — все мимо". A sticky-hint is the same class of micro-opt. **Reject /
  very low EV.**
- **batch add_path/remove_path writes:** journaling must stay per-slot for undo
  (epibtx.cpp:483-616 ASSERT-invariants on add/remove); batching fights the journal.
  Low upside, real correctness risk. **Low EV.**
- **prune-backtrack-ops / lazy-desires-refresh / defer-recent-accept / inline-wrapper:**
  micro reductions; on dense the candidate pool is tiny (depth-3) and the wrapper is
  thin (epibtx_lns.cpp:268-278). Sub-1% structural tweaks. **Low EV.**

**L4 verdict:** the one defensible L4 bet is the smart_dist cache *if and only if*
profiling first proves the recompute is hot in reuse mode — otherwise it repeats the
occ-bitset null result. Do not implement blind.

---

## Rejected (tick / param-wait / out-of-scope / already-tried)

- **All per-tick reservation / EPIBTX_TICK / param-wait / variable-WAIT** — DEAD per
  `loop_ideas/tick_param_wait/iter1_results.md` (fixed per-tick −19%, param-wait
  −66..−98%, STEP-mode for tick refuted). None of the 4 lenses proposed these (good).
- **Map-type hybrids** (different planner/scoring branch *chosen* by map type as the
  core idea) — forbidden; the project only allows `*_RANDOM_ONLY` *gating of a single
  flagship's* effects, not dispatch-by-map. (Cluster-destroy idea 1 stays within this:
  one planner, optional random-only gate on the *effect*, default ungated.)
- **Warm-start / horizon-memory / cross-boundary seed** — forbidden (memory
  `feedback_no_warm_start`). Note: the existing `op_inherit`/`recompute_objective_unbiased`
  (epibtx_lns.cpp:316-318) is *intra-boundary* pass1→LNS bias removal, NOT cross-boundary
  memory — do not extend it into horizon memory.
- **Scheduler / executor / guidance changes** — out of scope (planner-internal only).
  None proposed.
- **Already-existing knobs presented as new:** `stuck_tiebreak` (L1 consec_wait order),
  `anneal_tol` (L2 soft-accept), `robot_power_exponent`/`obj_uniform_power`/`obj_power_floor`
  (L1/L3 power), `obj_path_progress`/`stuck_lambda`/`dist_compress`/`early_hit_bonus`/
  `gait_tiebreak` (L3). All verified in config.hpp + score/order code.
- **occ-bitset / SIMD / sticky get_used speedups** — already tried, NEUTRAL in prod,
  `get_used` memory-bound (memory `project_epibtx_lns_speedup_occ_gate.md`). Do not retry.
- **LNS density-gate of sweeps** — already tried, HURT throughput (~−4.4% fulfill-A),
  removed. Do not retry.
