# iter1_E — DHM coverage vs overhead economics on fulfill (warehouse)

Agent E. Focus: maximize `finished` on fulfill-A (WAREHOUSE, 10000 agents, action_cost 5)
and fulfill-B (WAREHOUSE, 5000 agents, action_cost 3). 10000 ticks, `--parallel 1 --threads 16`.
Baseline = flagship, GRAPH GUIDANCE ENABLED, DHM on (`dijkstra_warehouse=true`).
Secondary: don't regress dense.

All claims below verified against code (recompute(), warehouse gate, async_step_planner
scheduling, apply path in epibtx.cpp, movement_heatmap.cpp). Comments cross-checked vs bodies.

---

## VERIFIED MECHANICS (code, not comments)

### Shipped defaults (config.hpp:1421-1437, kDefaults)
`dijkstra_lambda=6, dijkstra_scale=4, dijkstra_recompute_every=5, dijkstra_max_targets=0
(uncapped), dijkstra_budget_ms=40, dijkstra_apply_mode=0 (REPLACE), dijkstra_warehouse=true,
dijkstra_recompute_after_solve=false (PRE-solve), dijkstra_partition=false`.
stuck (heatmap collector) defaults — must read separately, but collector runs on fulfill
because `dijkstra_active` includes `dijkstra_warehouse && WAREHOUSE` (executor_dispatch.cpp:442-446).

### ★ CRITICAL FINDING 1 — `dijkstra_budget_ms` is a NO-OP on fulfill.
async_step_planner.cpp:443-451: `warehouse_uncap = dijkstra_warehouse && map==WAREHOUSE`.
When true, the `budget_ms` cap is **skipped** — recompute always gets `compute_budget =
max(30ms, remaining/3)`. So on fulfill the recompute deadline is ALWAYS `now + remaining/3`,
regardless of `dijkstra_budget_ms`. The prompt's premise "budget_ms=40 cap → only a fraction
of rows rebuilt" is FALSE on warehouse — the cap is bypassed. The real coverage limiter on
fulfill is `remaining/3` (≈ one third of the per-boundary slack) AND per-row build cost
(~20ms/row on fulfill per partition_dhm FINAL harness numbers). Sweeping `budget_ms` alone
will do NOTHING on fulfill unless we change this gate. → variants below either widen the
real budget (`remaining/3` fraction) or cut per-row cost / target count.

### CRITICAL FINDING 2 — normalization saturation kills the gradient (dynamic_heuristic_matrix.cpp:222-239).
`field_max = heatmap.read_max()` (published max cell). `norm = heatmap.get(cell)/field_max ∈ [0,1]`.
`penalty = round(λ·norm·scale)` = round(6·norm·4) = round(24·norm), integer. With ADD-mode
accumulation + 5-10k agents, a few hot aisle cells dominate `field_max`; the bulk of cells
sit at norm≪1 → penalty rounds to 0 or 1 → **flat congestion field everywhere except a
handful of cells**. The reroute signal is binary-ish. This is the SAME saturation the decay
agent flagged. Raising `scale` (finer integer resolution) OR capping `field_max` (so mid-traffic
cells get a real norm) restores a usable gradient. NOTE: bigger `max_penalty` widens Dial's
bucket-ring (`max_edge_weight = graph_max_weight + max_penalty`, :240-241) → more buckets →
each `build_row` slightly costlier. Trade-off is real but small (ring is cleared per row).

### Parallel build path — CONFIRMED genuinely parallel, minor serial tail.
recompute() :289-300: `launch_threads(config.threads, …)` stride-partitions `batch` across
threads; rows pre-inserted single-thread (:279-283, fixes map structure, no rehash race);
each thread writes only its own `Row::dists` (thread_local Dial scratch in build_row) → race-free.
On `--threads 16` ≈ 16× rows/recompute. SERIAL parts that do NOT scale with threads:
(a) `penalty_by_cell` precompute O(map_size) at :228-238 — for warehouse map_size this is a
fixed per-recompute tax; (b) priority sort O(T log T) at :259; (c) the `counts` build +
eviction scan O(T) at :176-193. On fulfill T≈#distinct goals (thousands) and map_size large,
so (a)+(b) are a few ms of pure overhead PER recompute that buys zero coverage. Lowering
recompute frequency directly reclaims this serial tax too (not just solve budget).

### Coverage dynamics (priority = importance × staleness, :243-263).
New target (no row) → built_pass=0 → staleness=pass_ (max) → built first. importance =
#agents heading to that target (dedup via `counts`). Crowded+stale first; no starvation.
Uncovered target → empty row → `get()` returns kInvalidDist → HM fallback (epibtx.cpp:642-644
keeps base=HM). Rows PERSIST across recomputes (`rows_` not cleared, only evicted when target
gone). So coverage is cumulative — a staler recompute schedule still grows total coverage,
it just refreshes each row less often.

### Apply (epibtx.cpp:626-658) — REPLACE goes THROUGH concave compression.
mode 0 REPLACE: `base = dyn` then base is concave-compressed downstream. On warehouse
compression is OFF (per comment + dijkstra_warehouse comment config.hpp:578) → REPLACE gives
full route-aware congestion distance. So on fulfill REPLACE is NOT crushed (unlike RANDOM).
Good — means a stronger gradient (Finding 2 fix) translates directly to routing.

---

## VARIANTS (env sweeps; fulfill-A + fulfill-B; --parallel 1 --threads 16)

All are env-overridable in ONE build via `--env-sweep KEY=v1,v2`. Baseline arm = ship values.
Always include the baseline value in each axis so the sweep self-anchors. Run fulfill ONLY
(`--scenario fulfill-A fulfill-B` or the project's fulfill group), 10000 ticks, `--parallel 1
--threads 16`. dense regression check is a SEPARATE command (`--parallel 16 --threads 1`).

### V1 — Restore gradient: raise `dijkstra_scale` (finer penalty resolution). ★ TOP PICK
- Knobs: `LORR_EPIBTX_DIJKSTRA_SCALE=4,8,12,16` (ship=4). λ stays 6.
- Mechanism: penalty=round(λ·norm·scale). At scale=4 max penalty=24 and mid-traffic cells
  round to 0/1 (Finding 2). scale=12 → max penalty 72, mid cells get 5-15 → real gradient
  between "busy aisle" and "empty aisle" instead of binary. Compression is OFF on warehouse
  so the finer signal reaches routing un-crushed. Cost: bigger Dial ring (max_edge_weight grows)
  → marginally slower build_row, fewer rows/recompute — but coverage was already partial, and
  a sharper signal per covered row may beat more flat rows.
- Expected Δ finished: fulfill-A +1..+5%, fulfill-B +1..+4% (B has denser agents → more
  saturation to fix → could be larger). Plausible neutral if congestion is already
  well-separated, but unlikely given 5-10k agents.
- Difficulty 1. Risk low (pure env, no code). Default-off: ship scale=4 unchanged; only flip
  if a value beats baseline outside noise (3-run median).

### V2 — Cap `field_max` to de-saturate norm (SMALL CODE) — pairs with V1, attacks root cause.
- Mechanism: norm = h/field_max where field_max is dominated by a few peak cells. If we
  normalize by a CLAMPED reference (e.g. a percentile or a fixed multiple of median) instead
  of the raw max, mid-traffic aisles get norm closer to 1 → real penalties. movement_heatmap
  already has a per-cell `cap` in accumulate() (movement_heatmap.cpp:65-67) driven by
  `stuck_cap` (config) — so capping ACCUMULATED cell values is ALREADY supported with no code.
  - V2a (NO code): `LORR_EPIBTX_STUCK_CAP=<small>` sweep, e.g. `0,2,4,8` (0=no cap=ship).
    Capping cell badness clamps the peaks → field_max drops → surviving cells' norm rises →
    de-saturated gradient. This is the cheapest way to test Finding 2's hypothesis.
    BUT stuck_cap also affects the stuck-penalty path if stuck_lambda>0 — verify stuck_lambda
    on fulfill first (collector runs regardless; if stuck_lambda=0 on warehouse, cap only
    touches DHM normalization → clean test).
  - V2b (small code, if 2a wins): add `dijkstra_field_cap_ratio` — divide by
    `min(field_max, ratio·median_or_fixed)` inside recompute() penalty loop. Flag-gated,
    default ratio=0 → use raw max (byte-identical). ~10 lines in recompute().
- Expected Δ: fulfill-A +1..+4%, fulfill-B +2..+5% (denser → more saturated → bigger win).
- Difficulty 2 (2a=1). Risk low/med (2a couples to stuck path — gate by checking stuck_lambda).
  Default-off: stuck_cap=0 / field_cap_ratio=0 = ship behavior.

### V3 — Lower recompute frequency to reclaim solve+serial budget. ★ TOP PICK (economics)
- Knobs: `LORR_EPIBTX_DIJKSTRA_RECOMPUTE_EVERY=5,8,12,20` (ship=5).
- Mechanism: heatmap decays at 0.99/tick (very smooth) → congestion geography barely moves
  over ~10 boundaries. Recompute steals `remaining/3` of the worker boundary PLUS the serial
  O(map_size)+O(T log T) tax (Finding: parallel-build tail). On fulfill that tax is non-trivial.
  Rows PERSIST → staleness just grows, coverage doesn't reset. Hypothesis: a staler DHM still
  steers well (smooth field) while handing the reclaimed slice back to solve → more finished.
  This directly tests the prompt's core question.
- Expected Δ: fulfill-A 0..+4%, fulfill-B 0..+3%. Risk of NEGATIVE if every-5 freshness is
  load-bearing (agent goals churn fast on action_cost 3 fulfill-B → staleness hurts more there).
  So expect fulfill-A more positive than fulfill-B.
- Difficulty 1. Risk low (env). Default-off: ship every=5; flip only on clean win.
  Pairs naturally with V1/V2 (sharper field tolerates staleness better).

### V4 — Combined: sharper field + staler recompute (interaction sweep). ★ where the win likely is
- Knobs (2-axis): `LORR_EPIBTX_DIJKSTRA_SCALE=4,12` × `LORR_EPIBTX_DIJKSTRA_RECOMPUTE_EVERY=5,12`.
- Mechanism: a smoother+sharper field (V1) should make staleness (V3) cheaper — the gradient
  is informative even when a few boundaries old. The 2×2 isolates whether the two levers are
  additive or whether sharpening unlocks the freq reduction. This is the highest-value single
  experiment for the prompt's exact question (heatmap shape ↔ required recompute).
- Expected Δ: best cell fulfill-A +2..+6%, fulfill-B +1..+5%.
- Difficulty 1. Risk low. Default-off: best cell becomes a ship candidate, else revert.

### V5 — Re-enable the budget cap on warehouse as a LOWER bound to free solve (SMALL CODE).
- Mechanism: Finding 1 — on fulfill recompute eats `remaining/3` unconditionally. That is a
  LOT on action_cost-5 fulfill-A (big boundaries). If a sharper field (V1) makes a smaller
  recompute slice sufficient for steering, we can REINTRODUCE a cap to give solve more time.
  - V5 (small code): change `warehouse_uncap` (async_step_planner.cpp:443-451) so that when
    `dijkstra_budget_ms>0` it STILL caps on warehouse (i.e. drop the warehouse exemption,
    gated behind a new `dijkstra_warehouse_budget` bool default-false to stay byte-identical).
    Then sweep `LORR_EPIBTX_DIJKSTRA_BUDGET_MS=0(uncap),60,100,150` with the new flag on.
  - Note: the slack_floor at :363-365 ALSO branches on budget_ms>0 (8ms vs 50ms) — re-enabling
    cap changes floor behavior; account for it (8ms floor ≈ 6 rows min, fine).
- Hypothesis: uncapped recompute over-spends on fulfill where solve is the bottleneck; a 100ms
  cap + sharper field nets more finished. CONTRA: the shipped +24%/+13% was measured WITH
  uncap (remaining/3), so uncap is known-good — capping risks regressing coverage. Test only
  AFTER V1/V4 show a sharper field works.
- Expected Δ: fulfill-A −2..+3% (genuinely uncertain — could free solve OR starve coverage),
  fulfill-B −2..+2%. This is the riskiest lever; run last.
- Difficulty 3 (touches budget gate + floor). Risk med/high. Default-off: new
  `dijkstra_warehouse_budget=false` → exemption stays → byte-identical to ship.

### V6 — Cap targets to drop the rare long tail (importance-first already orders crowded first).
- Knobs: `LORR_EPIBTX_DIJKSTRA_MAX_TARGETS=0(uncap),256,512,1024` (ship=0).
- Mechanism: priority already sorts importance×staleness DESC, so a cap keeps the CROWDEST
  targets and drops the long tail of rare singleton goals (importance=1) that serve few
  routing queries. With a cap, every covered row is high-value AND the serial sort still runs
  but the parallel build does fewer, more-useful rows → faster recompute → reclaim solve. On
  fulfill thousands of distinct goals exist but a Pareto few carry most agents. The question
  the prompt asks: "is the long tail worth covering at all?" — this answers it directly.
- Expected Δ: fulfill-A −1..+3%, fulfill-B −1..+3%. Risk: agents whose (rare) goal is dropped
  fall back to HM (no congestion routing) — fine if they're few, bad if fulfill goals are
  uniformly spread. Likely neutral-to-slightly-positive; main value is freeing budget to pair
  with V3/V5.
- Difficulty 1. Risk low (env, graceful HM fallback). Default-off: ship max_targets=0.

---

## dense regression note + gating
None of V1/V3/V4/V6 touch warehouse-specific code — they change `dijkstra_*` knobs that ALSO
apply on RANDOM/dense (DHM is on for dense via the shipped flagship). So a global env flip of
scale/recompute_every/max_targets WOULD move dense too. Per project rule, map-type if-dispatch
is banned but FLAG-gating an effect is allowed:
- If a value helps fulfill but hurts dense (e.g. scale=12 over-penalizes tight RANDOM where
  compression already crushes signal), introduce a warehouse-gated variant of the knob:
  e.g. `dijkstra_scale_warehouse` (default 0 → fall back to `dijkstra_scale`), read in
  recompute() ONLY when `dijkstra_warehouse && map==WAREHOUSE`. Mirrors the existing
  `dijkstra_warehouse` / `*_RANDOM_ONLY` gating pattern. ~6 lines, default-off = byte-identical.
- V2b (`dijkstra_field_cap_ratio`) and V5 (`dijkstra_warehouse_budget`) are ALREADY effectively
  warehouse-scoped (field saturation is a 5-10k-agent phenomenon; budget gate is in the
  warehouse_uncap branch) → natural gating.
- PROTOCOL: every fulfill sweep is paired with a dense check (`simple+tunel+dense`,
  `--parallel 16 --threads 1`) before declaring a winner. If dense regresses, move the knob
  behind a `*_warehouse` flag rather than shipping globally.

## Recommended order
1. V4 (2×2 scale×recompute_every) — biggest single info gain, pure env, both top levers at once.
2. V1 (scale axis alone) + V3 (recompute_every alone) — fall out of V4's marginals.
3. V2a (stuck_cap de-saturation, env) — test root-cause of Finding 2 cheaply.
4. V6 (max_targets cap) — free budget for V3/V5.
5. V5 (re-enable warehouse budget cap) — riskiest, only after a sharper field is shown to work.

## Open items to verify before running
- Confirm `stuck_lambda` value on warehouse: if >0, the heatmap also feeds a stuck-penalty
  post-compress term (epibtx.cpp:683+), so stuck_cap (V2a) and any field change couples to it.
  If stuck_lambda=0 on fulfill, V2a is a clean DHM-only test. (Not verified here — check
  kDefaults stuck_lambda + any warehouse gate.)
- Per-row build cost on fulfill (~20ms cited from partition_dhm FINAL harness, threads=1
  per-row; with threads=16 wall ≈ 20ms but 16 rows in parallel). Validates that recompute is
  coverage-limited, not get()-limited. Re-confirm with `LORR_EPIBTX_STUCK_DEBUG=1`
  ([DIJKSTRA] rebuilt/rows_total/this_ms log, async_step_planner.cpp:398-424) during V4 run.
