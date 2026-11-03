# iter1 — Focus D: heat→penalty MAPPING (resolution / strength / shape)

Idea-gen agent output. Lens: HOW the movement-heatmap maps to the congestion penalty
that (a) the DHM congestion-Dijkstra adds to forward edges and (b) the additive
`get_smart_dist_IMPL` stuck-penalty adds to `base`. Goal: maximize `finished` on
dense (RANDOM: maze/room/rand-A/B/C/D) + fulfill-A/B (WAREHOUSE), 10000 ticks.
Baseline = flagship, GRAPH GUIDANCE ENABLED.

## VERIFIED-BY-CODE GROUND TRUTH (read, not from comments)

### Shipped defaults (config.hpp kDefaults, lines ~1389-1439) — CONFIRMED by reading
- DHM (congestion-Dijkstra): `dijkstra_lambda=6`, `dijkstra_scale=4`,
  `dijkstra_apply_mode=0` (REPLACE), `dijkstra_excess_lambda=0`,
  `dijkstra_recompute_every=5`, `dijkstra_budget_ms=40`, `dijkstra_max_targets=0`,
  **`dijkstra_random_only=FALSE`**, `dijkstra_warehouse=TRUE`, `dijkstra_partition=FALSE`.
- Additive stuck: `stuck_lambda=3`, `stuck_norm_mode=2` (MAXNORM), `stuck_threshold=0`,
  `stuck_apply_mode=0` (LINEAR), `stuck_post_compress=TRUE`, `stuck_signal_mode=1`
  (PRESENCE), `stuck_decay=0.99` MULT, `stuck_wait_weight=1.0`, `stuck_path_mode=0`
  (END), `stuck_radius=0`, `stuck_cap=0`.
- Compression: `dist_compress_mode=2` (LOG1P), `dist_compress_scale=12`,
  **`dist_compress_random_only=TRUE`**.

### ⚠ CONTRADICTION WITH PRIOR NOTES — load-bearing for every idea below
iter13/iter16 docs (`loop_ideas/dynamic_hm/iter13_workflow_findings.md`) conclude the
ship is `dijkstra_random_only=true` (REPLACE only on RANDOM). **The actual kDefaults
has `dijkstra_random_only=false`** (config.hpp:1426) — comment at :1424 says it was
later flipped for the "combined-track submission" to enable on ALL maps except iron.
Code is truth: **REPLACE is LIVE on maze/room/tunnel in the shipped baseline.** The
"#1 correctness risk" (narrow-corridor REPLACE collapse) is therefore not hypothetical
— it is shipped. Re-confirm with a baseline `dijkstra off` (l0) reference in every run.

### Map-type routing — CONFIRMED (info.cpp:286-346, epibtx.cpp:627-659, 765-766)
- `MapType::MAZE` and `MapType::ROOM` are SEPARATE enum values, **NOT** `RANDOM`.
- rand-A..D live on `random64.domain` → `MapType::RANDOM` (benchmark.py:490).
- Apply gate (epibtx.cpp:629-630): DHM REPLACE fires when `!dijkstra_random_only`
  (=true since flag=false) → on EVERY non-iron map. So:
  - **rand-A/B/C/D**: REPLACE base=dyn, THEN LOG1P compression (gate_ok=RANDOM) →
    congestion squashed for far agents.
  - **maze/room**: REPLACE base=dyn, NO compression (`dist_compress_random_only=true`
    → gate_ok=false → linear) → full uncompressed congestion inflation of the single
    corridor. THIS is the narrow regression vector, and it is uncompressed → worst case.
  - **fulfill (WAREHOUSE)**: REPLACE base=dyn (gated on via `dijkstra_warehouse`),
    NO compression → full route-aware detour. iter18 measured fulfill-B +24.4%,
    fulfill-A +12.8% from exactly this. Compression OFF on warehouse CONFIRMED.

### Heat distribution — CONFIRMED (executor_dispatch.cpp:430-554, movement_heatmap.hpp)
- Signal = PRESENCE: every active agent emits weight 1.0 into its cell each tick.
- Decay MULT 0.99 → a continuously-occupied cell saturates toward `1/(1−0.99)=100`.
  `read_max()` = busiest cell's accumulated presence (≈ up to ~100 on a jammed cell).
- `published_[cell]` is float; the DHM reads it via `heatmap.get(cell)` (NOT the
  thresholded additive path — DHM penalizes ANY nonzero heat, dynamic_heuristic_matrix.cpp:230).

### THE QUANTIZATION (dynamic_heuristic_matrix.cpp:226-241) — exact math
```
norm   = heat[cell] / field_max            ∈ [0,1]   (MAXNORM, field_max=read_max)
pen    = lambda * norm * scale = 6*4*norm  = 24*norm
pen_i  = round(pen) = (uint32)(pen + 0.5)            ∈ {0,1,...,24}
max_penalty = round(24*1.0) = 24
ring size (Dial) = graph_max_weight + max_penalty    → cost ∝ ring length
```
**Consequences (the core of this focus):**
1. **Dead-zone:** pen_i≥1 requires `24·norm ≥ 0.5` → `norm ≥ 0.0208`. Every cell with
   heat < 2.08% of the busiest cell is INVISIBLE to the DHM (penalty 0). On dense RANDOM
   with one very hot jam, the *moderately* congested cells (norm 0.01-0.02) carry zero
   steering signal — they look as cheap as empty corridor.
2. **Coarse mid-range:** only 24 integer buckets over [0,1]. norm 0.04→1, 0.08→2,
   0.10→2, 0.125→3. A 2× change in congestion (norm 0.04→0.08) is a 1-unit edge
   difference — easily lost against `graph_max_weight` (rotation/forward costs) and the
   `depth` term. Gradient discrimination of the *open congested zone* is weak.
3. **Ring cost:** `max_penalty=24` already ~doubles a small graph_max_weight. Raising
   the product λ·scale to sharpen resolution grows the ring linearly → recompute slower
   (steals solve budget). Any "finer gradient" idea must trade ring cost vs resolution.

### Reframing knobs (CONFIRMED via config.cpp:358-366 env parse)
- DHM penalty product is `λ·scale`. **λ and scale are redundant for max_penalty** —
  only their product matters for the quantizer (`pen=λ·norm·scale`). Tuning ONE of them
  is enough; sweeping both independently is wasted unless `excess_lambda` is in play
  (excess uses `dyn−HM`, unaffected by scale-vs-λ split). So sweep the PRODUCT.
- There is **NO `dijkstra_threshold` knob** (grepped config.cpp:358-369). The additive
  path has `stuck_threshold` (eff=max(0,norm−thr), epibtx.cpp:724-726); the DHM path
  has no analog. Adding one is the only NEW-CODE idea here (Variant D3).

---

## VARIANTS

### D1 — DHM product sweep (finer gradient via higher λ·scale), RANDOM-gated [CODE-FREE]
**Change (env only):** keep apply REPLACE, sweep the penalty PRODUCT on RANDOM only to
avoid touching the live narrow-map regression. Run a clean l0 baseline + variants:
```
# baseline (DHM off)            : LORR_EPIBTX_DIJKSTRA_LAMBDA=0
# ship product 24               : LAMBDA=6 SCALE=4   (=current)
# product 48 (finer, 48 buckets): LAMBDA=6 SCALE=8   DIJKSTRA_RANDOM_ONLY=1
# product 72                    : LAMBDA=6 SCALE=12  DIJKSTRA_RANDOM_ONLY=1
# product 12 (coarser, deride)  : LAMBDA=6 SCALE=2   DIJKSTRA_RANDOM_ONLY=1
```
Set `DIJKSTRA_RANDOM_ONLY=1` so maze/room are held byte-identical to baseline (isolates
the resolution effect on the open RANDOM maps; protects narrow). Keep `BUDGET_MS=40`.
**Hypothesis (mechanism + math):** product 48 halves the dead-zone (norm≥0.0104 now
visible vs 0.0208) and doubles bucket count (48 vs 24) → moderately-congested open cells
in rand maps gain a nonzero, discriminable edge cost → DHM steers around the *forming*
jam, not only the saturated one. iter15 showed coverage is NOT the bottleneck on rand
(rand-B/D have full coverage yet ~0), so the residual loss is plausibly *resolution*
(B/D congestion lives in the mid-norm band the quantizer kills) — directly this variant's
target. Risk: product 72 → max_penalty 72, ring ~3× → recompute slower; on tight rand-A
(ac=5) the extra ms may eat solve budget and net-negative. That is why 48 is the primary
pick and 72 the stress point.
**Expected Δ finished:** dense (RANDOM subset) +1..+4% concentrated on rand-B/D (the
loose-budget maps REPLACE currently can't move); rand-A/C ≈0..+2% (already captured).
maze/room exactly 0 (gated). fulfill: untouched (this run is RANDOM_ONLY).
**Difficulty 1. Risk LOW** (RANDOM-gated, narrow maps frozen). default-off: env-only,
kDefaults unchanged.

### D2 — fulfill product boost (compression OFF → full detour, headroom for higher scale) [CODE-FREE]
**Change (env only, WAREHOUSE run, --parallel 1 --threads 16):**
```
# baseline ship                 : (defaults; wh=1 already on)
# product 48 on warehouse       : LORR_EPIBTX_DIJKSTRA_SCALE=8
# product 72                    : LORR_EPIBTX_DIJKSTRA_SCALE=12
# product 96                    : LORR_EPIBTX_DIJKSTRA_SCALE=16
```
(SCALE is global; on a warehouse-only run it only affects fulfill since that is the
scenario set. To avoid perturbing the RANDOM ship, ship-time this becomes a
warehouse-gated scale if it wins — see default-off plan.)
**Hypothesis (math):** on warehouse, compression is OFF (confirmed: gate_ok=false for
non-RANDOM) so REPLACE base=dyn enters the cost linearly — the congestion signal is NOT
squashed. BFS-median path on warehouse_long_corridor_large ≈196 (iter18). With product
24, a fully-saturated aisle adds at most 24 to a ~196-cell route = **+12% inflation max**,
and a half-busy aisle (norm 0.5) adds 12 = +6%. Parallel aisles exist (≈70 width-4
verticals, iter18) → a 6-12% relative detour signal may be too weak to flip the route to
the parallel aisle when the alternative is longer in raw cells. Product 48 → up to +24%
inflation on a saturated aisle → sharper push to the parallel lane. The fulfill +24%/+12%
already came from product 24; the marginal aisle-discrimination headroom is the bet.
**Expected Δ finished:** fulfill +1..+5% (fulfill-A has more agents/contention → larger;
fulfill-B already +24% so closer to saturation, smaller). Risk: over-detour — if product
≥72 pushes too many agents onto the same "parallel" aisle it can re-jam it (whack-a-mole).
schedErr must stay flat (fulfill-A schedErr was 413→370 with wh on; watch it).
**Difficulty 1 (env) / 2 (if warehouse-gated scale flag needed for ship). Risk LOW-MED**
(warehouse only, narrow maps untouched; over-detour is the downside). default-off: ship
only if win, behind a `dijkstra_scale_warehouse` override (new field, default = scale).

### D3 — NEW KNOB: `dijkstra_threshold` (ignore light traffic on the DHM path) [NEW CODE]
**Change (code):** add a DHM-side threshold mirroring `stuck_threshold`. In
`dynamic_heuristic_matrix.cpp` `recompute()` penalty loop (lines 226-238):
```cpp
// current:  const double norm = heat * inv_max;  if (norm > 0.0) { pen = λ*norm*scale; ... }
// new:      double eff = norm - dijkstra_threshold; if (eff > 0.0) { pen = λ*eff*scale; ... }
```
Plumb `double dijkstra_threshold` into config.hpp (default 0.0 → byte-identical),
env `LORR_EPIBTX_DIJKSTRA_THRESHOLD`, pass it into `recompute(...)` (signature already
takes lambda/scale → add one param) from the call site in async_step_planner/collector.
**Hypothesis (mechanism):** currently the DHM penalizes ANY nonzero heat (dynamic_…cpp:230
`if (norm > 0.0)`). On **narrow maps**, the single forced corridor accumulates heat from
every agent that must traverse it → norm there is high BUT there is no alternative, so the
penalty is pure inflation (the collapse). A threshold of e.g. 0.15-0.30 means "only treat
a cell as congested once it exceeds 15-30% of peak presence" → light/uniform traffic
(which a forced corridor at low fleet may register) below thr is ignored → the corridor's
edge cost is NOT inflated unless it is *genuinely* the hot spot, AND for open maps it
focuses the penalty on TRUE jams (same logic that made `stuck_threshold` protect narrow in
the additive path). Because narrow maps are SHIPPED-LIVE under REPLACE (random_only=false),
this is the cleanest lever to de-risk them WITHOUT a map-type gate. NOTE: GG-ENABLE already
biases routes along guidance ribbons, so on narrow maps the heat is concentrated on the
ribbon corridor — exactly where a threshold helps most.
**Sweep (env):** `LORR_EPIBTX_DIJKSTRA_THRESHOLD ∈ {0, 0.1, 0.2, 0.3}` on FULL set
(simple+tunel+dense) — the whole point is the narrow maps, which are absent from dense.
Run with current `dijkstra_random_only=false` (as shipped) + an l0 baseline.
**Expected Δ finished:** maze/room/tunnel **+0..+8%** (recover REPLACE collapse — the big
upside; tunnel-22/24 collapse to 111-195 in prior runs, headroom is large); rand −1..+1%
(thr≤0.2 should preserve the hot-jam steering that drives rand-C; thr too high erases it).
fulfill: thr on warehouse may slightly reduce the aisle signal (light aisles ignored) →
−0..−2% — so the ship form should keep thr=0 on warehouse or pick thr that is net-positive
across both. Component-localize: watch rand-C (must not crater) vs maze-B/tunnel (must lift).
**Difficulty 2 (small, localized, default-no-op). Risk MED** (touches the live narrow-map
path; but default 0.0 is byte-identical, and it is the *targeted fix* for the #1 risk).
default-off: `dijkstra_threshold=0.0` in kDefaults → no behavior change until swept.

### D4 — DHM penalty CAP (bound any single cell's inflation) [NEW CODE, tiny]
**Change (code):** clamp per-cell penalty so no edge can be inflated beyond K, decoupling
"resolution in the mid-range" from "explosion at the peak". In the penalty loop:
```cpp
uint32_t pen_i = (uint32)(λ*norm*scale + 0.5);
if (dijkstra_penalty_cap > 0u) pen_i = std::min(pen_i, dijkstra_penalty_cap);
```
Combine with a HIGHER product: e.g. `scale=12` (product 72) for fine low/mid-range
gradient, but `dijkstra_penalty_cap=24` so the *ring* stays at graph_max_weight+24 (cheap
recompute) AND a saturated forced corridor can't be inflated past 24 (narrow protection).
**Hypothesis (math):** the product controls slope `dpen/dnorm = λ·scale`; the cap controls
the ceiling. With product 72 + cap 24: norm 0.01→1 (was 0 at product 24 — dead-zone gone),
norm 0.02→1, 0.10→7, 0.33→24 (capped), 1.0→24 (capped). So the mid-norm band (0.01-0.33)
gets a STEEPER, finer gradient (more buckets where dense congestion actually lives) while
the peak is clamped to today's max → ring length unchanged → recompute cost ≈ flat. This
is the "finer gradient WITHOUT exploding the Dial ring" ask, done exactly. On narrow maps
the saturated corridor is capped at 24 (same as today) rather than inflating to 72 → no
*worse* than ship, and the cap can be set below 24 to actively de-inflate.
**Sweep (env):** product fixed at 72 (`SCALE=12`), `DIJKSTRA_PENALTY_CAP ∈ {12,18,24,36}`,
full set + l0 baseline.
**Expected Δ finished:** dense RANDOM +1..+3% (finer mid-range → better open-jam steering,
esp. rand-B/D); maze/room ≈0..+3% (cap≤24 holds inflation flat-or-lower vs ship); recompute
cost flat (ring bounded). fulfill +0..+3% (steeper aisle gradient, bounded). Best risk-
adjusted of the resolution ideas because it raises resolution and bounds the worst case
simultaneously.
**Difficulty 2 (one config field + one min() + plumb cap into recompute). Risk LOW-MED**
(cap≤24 → narrow no worse than ship; default cap=0 → byte-identical). default-off:
`dijkstra_penalty_cap=0` (0 = disabled) in kDefaults.

### D5 — additive stuck shape: SQRT/LOG1P concave map on RANDOM [CODE-FREE]
**Change (env only):** the additive stuck path (post-compress, λ=3, MAXNORM) currently uses
`stuck_apply_mode=0` LINEAR. Sweep concave maps:
```
# ship             : LORR_EPIBTX_STUCK_APPLY_MODE=0  (LINEAR, f(eff)=eff)
# sqrt             : LORR_EPIBTX_STUCK_APPLY_MODE=1   STUCK_LAMBDA=? (see below)
# log1p            : LORR_EPIBTX_STUCK_APPLY_MODE=2
```
Because `stuck_post_compress=true`, the penalty `λ·f(norm)` is added AFTER LOG1P
compression (epibtx.cpp:736-737, 797), so on RANDOM it lands on a `dist` already in ~0..60.
With MAXNORM norm∈[0,1]: LINEAR f=norm∈[0,1]→λ·f∈[0,3]; SQRT f=√norm∈[0,1] but CONVEX-up
for small norm (√0.04=0.2 vs lin 0.04) → AMPLIFIES low/mid congestion 5×; LOG1P
f=ln(1+norm)∈[0,0.69] → COMPRESSES (ln(1.04)=0.039≈lin). So for this [0,1] domain "SQRT"
is actually the *spike-amplifier for the mid-range*, and LOG1P ≈ linear-but-smaller.
**Hypothesis:** dense has MANY medium-congestion cells (norm 0.05-0.3). SQRT lifts those
into a meaningful additive penalty (√0.1=0.32 → λ·0.32≈1 post-compress, vs linear 0.3) →
sharper repulsion from forming jams on open maps, which is where the additive tiebreaker
(END cell, depth≤3 horizon) can actually relocate an agent between adjacent lanes. Since
the additive penalty is a LOCAL ≤3-step tiebreaker (iter18 caveat), amplifying the mid-band
is the right shape to make it bite. Pair with λ adjustment: SQRT inflates magnitude, so
co-sweep `STUCK_LAMBDA ∈ {2,3}` to hold peak penalty ~constant.
**Expected Δ finished:** dense RANDOM +0..+2% (mid-band amplification helps open lane-split);
maze/room ~0 (additive is post-compress and small; concave shape barely changes the
already-tiny penalty); fulfill +0..+1% (END-cell local tiebreaker, small per iter18).
Modest but cheap and stackable with D1/D4.
**Difficulty 1. Risk LOW** (additive path is post-compress, bounded, never inverts far-agent
ordering; worst case neutral). default-off: env-only.

### D6 — split λ/scale to isolate ring cost (diagnostic, NOT a ship) [CODE-FREE]
**Change (env):** verify the "λ and scale are redundant for the quantizer" claim and find
whether throughput depends on the *product* alone or there's a hidden interaction:
```
# A: LAMBDA=6  SCALE=4   (product 24, max_pen 24)
# B: LAMBDA=3  SCALE=8   (product 24, max_pen 24)  → MUST equal A within noise
# C: LAMBDA=12 SCALE=2   (product 24, max_pen 24)  → MUST equal A within noise
```
**Hypothesis:** A≡B≡C (penalty=λ·norm·scale depends only on product; excess_lambda=0 so
no other λ use). If they DIFFER beyond STEP noise → there is an un-audited λ/scale use
elsewhere (bug) — flag it. This is a cheap correctness gate before trusting D1/D2 product
sweeps. Run RANDOM-only, median 2-3 (STEP noise).
**Expected Δ:** ~0 across A/B/C (that's the pass condition). Any systematic spread is a bug
signal, report it.
**Difficulty 1. Risk LOW.** Diagnostic only, nothing ships.

---

## RANKING (impact × safety, for the RANDOM+fulfill goal)
1. **D4 (penalty cap + high product)** — the cleanest "finer gradient without ring blow-up,
   narrow no worse than ship" lever; addresses the dead-zone AND the collapse in one knob.
2. **D3 (dijkstra_threshold)** — the targeted fix for the SHIPPED-LIVE narrow-map REPLACE
   collapse (random_only=false is real); biggest single upside is maze/room/tunnel recovery.
3. D1 (RANDOM product sweep) — cheapest, isolates resolution on open maps, zero narrow risk.
4. D2 (fulfill product) — warehouse headroom (compression off), straightforward.
5. D5 (additive SQRT) — small, stackable, cheap.
6. D6 (λ/scale redundancy gate) — diagnostic, run FIRST to validate D1/D2 sweeps.

## TEST PROTOCOL NOTES (per project rules)
- ALWAYS l0 (`DIJKSTRA_LAMBDA=0`) baseline in the SAME run (random_only docs were stale →
  must re-measure the true shipped baseline, which has REPLACE live on narrow).
- dense/narrow (maze/room/rand/simple/tunel): `--parallel 16 --threads 1`. fulfill:
  `--parallel 1 --threads 16`. NEVER mix sizes in one command. 10000 ticks. Real pDelay
  (no `--delay disable`). Median ≥2-3 reps (STEP noise; maze-B/tunnel swing ±15-20% per
  single run — do not trust 1 rep on narrow).
- Component-localize: track rand-C (REPLACE win driver, must not crater) separately from
  maze-B/tunnel (collapse maps, the recovery target) — never judge on TOTAL alone.
- D3/D4 need a build (new field). D1/D2/D5/D6 are env-only on the current binary.
