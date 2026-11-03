# Spatial-spread active set — refinements (orz S-track, scheduling-21)

Code-grounded refinements to the CONFIRMED-POSITIVE `spread_active_zone` mechanism
(R5/R6: +5.8–8.3% @ANF=0.35). Every claim below verified against source, not the
handoff description.

## Verified anatomy of the current mechanism

Anchor: `solution/src/scheduler/hungarian/topk_hungarian_greedy_scheduler.cpp`,
`apply_active_nearest_throttle()` (**lines 739–868**), spread branch **793–856**.

Pipeline (verified via `solve()` L1342–1431 + base `get_impl`): `update` →
`rebuild_dp` (fills sorted `dp[r]`, ascending by cost) → `solve` → inside solve:
`remove` all → preclaim → **`apply_active_nearest_throttle()` (L1373)** → Hungarian/greedy
→ fallback (parked skipped, L1408).

Scope of spread (L757–783): only **newcomers** — free robots that are NOT lookahead
(kept, L761) and NOT owners of a reassignable task (`robot_prev_task[r] != kNoTask`,
kept, L765). So spread only redistributes the `allowed_newcomers = active_cap −
fixed_taken − kept` slots among genuinely idle agents. Owners/lookahead are immune.

Mechanism (L799–845): bucket each newcomer by grid zone of its **source cell**
`robots[r].pos.get_pos()` (1-based, `row*cols+col+1`, verified `position.cpp:30`);
zone key `zone_row*zone_stride + zone_col`, `zone_stride = cols/zsize + 2`. Sort by
(zone, cost) → assign per-zone `rank` (0 = cheapest in zone, 1 = 2nd, …) → re-sort by
(rank, cost) → keep first `allowed_newcomers`, park the rest (`active_eligible_=0`,
removed from `free_robots`). Net effect: **round-robin that maximizes the number of
distinct zones holding ≥1 active agent** before piling a 2nd into any zone → spatial
dispersion of the active fleet.

### Correctness audit (item 6) — no critical bug, minor notes

- **Zone key injectivity / overflow: OK.** `zone_col ≤ (cols−1)/zsize ≤ cols/zsize <
  zone_stride` always → no row/col aliasing. For orz (656×1491) max key ≈ 273. Overflow
  only if `rows*cols` approaches 4.29e9 (zsize=1) — impossible for these maps. **Note as
  a latent portability caveat, not a live bug.**
- **`allowed_newcomers == 0`: safe.** Outer guard `allowed_newcomers < newcomers.size()`
  → parks all; if `newcomers` empty, `0 < 0` false → skipped.
- **Empty `dp[r]` newcomer:** cost = `UINT32_MAX` (L779–781) → sorts last within its
  rank, so only kept at the boundary; still, being sole newcomer in its zone it becomes
  rank-0 and can occupy an active slot while being unassignable by Hungarian/greedy
  (it can only catch a fallback task). Real but rare on orz (task pool never empty).
  **Capacity-weighting (idea 2) also mitigates this** (1-free-cell zones get ~0 slots).
- **Tie-breaks (rank AND cost equal):** `std::sort` not stable → which robot is parked
  at the boundary is arbitrary/nondeterministic. Sim is already run-to-run
  nondeterministic aggregate-only, so acceptable; note it, don't fix.
- **`cols == 0` degenerate:** all zone=0 → reduces to nearest-order. Safe, never happens.

Conclusion: the spread code is correct. Refinements below are quality/tuning, not fixes.

---

## Idea 1 — Zone-size sweep (do FIRST, zero code, zero risk)

**(a) Anchor:** `spread_active_zone` field `config.hpp:1878`, default `config.hpp:3440`,
env `config.cpp:567` (`LORR_SCHEDULER_SPREAD_ACTIVE_ZONE`). No code change.

**(b) What:** 64 was a first guess. The zone is a square in **grid** coords; round-robin
maximizes distinct-zones-covered, so `zsize` sets the spatial resolution of dispersion.
Mechanically: two agents in the SAME zone → at most one kept first; parallel corridors
that fall inside one zone are NOT separated (spread can't disperse within a zone). So to
separate *parallel* corridors, `zsize` should be near the **spacing between parallel
corridors**, plausibly ≤ their width (14–48), i.e. likely SMALLER than 64. But too small
(≪ corridor width) over-fragments a single long corridor into many zones → keeps agents
too sparse, starving productive corridors and keeping far/high-cost isolated agents.

**Sweep:** `SPREAD_ACTIVE_ZONE ∈ {16, 24, 32, 48, 64, 96, 128}` at fixed ANF=0.35
(2-run each per orz ±10% rule). Hypothesis: optimum in 24–64; confirm 64 isn't just the
one lucky sample. This is the highest-ROI next step — it may already beat 3770.

**(c) Impact:** potentially large (the mechanism is proven; only its one knob is
untuned). **(d) Cost/risk:** none (env only). **(e) Rank: #1.**

---

## Idea 2 — Capacity-weighted spread (slots ∝ free-cell count per zone)

**(a) Anchor:** rank assignment loop L827–835 + final sort L836–842 in
`apply_active_nearest_throttle()`.

**(b) What:** round-robin currently gives every zone the same weight (1 slot per rank
level), regardless of how much room the zone has. Thesis: wider corridors (more FREE
cells in the zone) can absorb more active agents before gridlocking; a 1-free-cell zone
should get ~0 active agents. Weight each zone's slot allocation ∝ its free-cell count.

Free-cell-per-zone is cheaply computable ONCE (map static; verified `map.cpp` — free ≙
`is_free(pos)==true`). Cache in a new member, guard on `zsize`/emptiness so it's built at
most once. Precompute is O(rows·cols) ≈ 9.8e5 for orz, negligible amortized (spread runs
every BACKGROUND get()).

**Sketch** (new member + one-time build, then replace integer rank with capacity-scaled
rank):
```cpp
// header: std::vector<uint32_t> spread_zone_free_; uint32_t spread_zone_grid_cols_=0, spread_zone_cache_zsize_=0;
void TopkHungarianGreedyScheduler::ensure_spread_zone_capacity(uint32_t zsize) {
    if (spread_zone_cache_zsize_ == zsize && !spread_zone_free_.empty()) {
        return;
    }
    const uint32_t cols = get_map().get_cols();
    const uint32_t rows = get_map().get_rows();
    spread_zone_grid_cols_ = (cols + zsize - 1) / zsize;
    const uint32_t zone_rows = (rows + zsize - 1) / zsize;
    spread_zone_free_.assign(static_cast<size_t>(spread_zone_grid_cols_) * zone_rows, 0u);
    for (uint32_t row = 0; row < rows; row++) {
        for (uint32_t col = 0; col < cols; col++) {
            if (get_map().is_free(row * cols + col + 1)) {
                spread_zone_free_[(row / zsize) * spread_zone_grid_cols_ + (col / zsize)]++;
            }
        }
    }
    spread_zone_cache_zsize_ = zsize;
}
```
Then, gate under a sub-flag; when on, replace the integer `rank` key by a capacity-scaled
key so a high-capacity zone advances its rank slower (water-fill ∝ capacity):
```cpp
// per entry, using a proper 2D zone index for capacity lookup:
const uint32_t zfree = std::max(1u, spread_zone_free_[zone_row * spread_zone_grid_cols_ + zone_col]);
entry.scaled_rank = static_cast<double>(within_zone_index) / static_cast<double>(zfree);
// final sort by (scaled_rank, cost); park tail beyond allowed_newcomers
```

**New flag:** `LORR_SCHEDULER_SPREAD_CAPACITY_WEIGHT` (bool, default-off), no-op unless
`spread_active_zone>0` AND flag set → fully reversible.

**(c) Impact:** medium-high; directly encodes the parallel-corridors thesis (wide
corridors carry more), and fixes the "sole agent in a tiny dead zone wastes a slot"
subtlety. **(d) Cost/risk:** low compute (one-time O(cells)); risk = if the widest
corridors are the congested trunks, loading them more could backfire → must A/B.
**(e) Rank: #3.**

---

## Idea 4 — Destination-zone spread (disperse by task TARGET, not just source)

**(a) Anchor:** zone computation L810–818 (currently keys on source `pos`). Task target
available as `task_target[dp[r][0].second]` — `dp[r]` is built and sorted before
throttle (verified), `dp[r][0].second` = nearest candidate task; `task_target[t]`
populated in `update()` L472.

**(b) What:** congestion on orz concentrates at destination corridors
(`congestion_share≈0.98`, R1/R4). R4's `sched_cong` failed because it penalized *cost*
(reroute, no bypass exists) — but **throttling the active COUNT per destination zone is a
different, working lever** (throttle is the only thing that helps). Bucket newcomers by
the zone of their likely destination `task_target[dp[r][0].second]` (or a source⊕dest
composite) so we don't keep many active agents all funneling into the same target
corridor.

**Sketch:** add `LORR_SCHEDULER_SPREAD_KEY` (uint, default 0):
`0 = source (current)`, `1 = destination`, `2 = composite`. For dest mode, replace the
zone-source cell with `dp[nc.second].empty() ? robots[nc.second].pos.get_pos() :
task_target[dp[nc.second][0].second]` before the existing zone_row/zone_col math (reuse
the same key formula). Composite = `source_zone * BIG + dest_zone` (risk: over-fragments,
keep BIG modest). Default 0 = byte-identical.

**(c) Impact:** medium-high; attacks the endpoint gridlock that `sched_cong` couldn't
(throttle vs reroute) and is completely untried. **(d) Cost/risk:** ~free (`dp[r][0]`
already computed); risk = dest of an idle agent is speculative (its assigned task may
differ from `dp[r][0]`), so dispersion is approximate. **(e) Rank: #2** (highest-upside
new mechanism, near-zero cost).

---

## Idea 5 — Anti-flap stability (sticky active set)

**(a) Anchor:** whole spread branch runs every `solve()`; BACKGROUND worker calls get()
more often than sim ticks (verified comment L57–64 + `snapshot_system_timestep_` logic).

**(b) Concern (verified-bounded):** churn is **already largely contained** — owners
(`robot_prev_task[r]!=kNoTask`) are immune (L765), so only truly-idle agents oscillate.
But among idle newcomers the (rank,cost) ordering shifts as agents drift across zone
boundaries and as costs change, so a newcomer kept this call may be parked next call
(gets task → -1 → stock planner sends it home) before it ever starts moving. Refinement:
hysteresis — persist `prev_active_eligible_` and give last-call-active newcomers a small
tie-bonus in the final sort (subtract a constant from their effective cost) so the active
membership is sticky.

**New flag:** `LORR_SCHEDULER_SPREAD_STICKY_BONUS` (uint cost units, default 0 = off).
Persist a `std::vector<char> prev_active_eligible_` member across calls; apply the bonus
only inside the spread branch.

**(c) Impact:** low-medium (only if churn is material; measure `throttle_parked` variance
first). **(d) Cost/risk:** low compute, adds one persistent vector; over-stickiness could
degrade dispersion quality. **(e) Rank: #4** — but cheap to measure churn first before
implementing.

---

## Idea 9 — Soft cost/zone blend (recover throughput lost to strict round-robin)

**(a) Anchor:** the two-level lexicographic sort L820–842.

**(b) What:** current keep-order is strict (ALL rank-0 before ANY rank-1) → can keep a
very-far isolated rank-0 agent over a very-cheap rank-1 agent in a dense-but-productive
zone. Blend into a single key `score = rank * W + cost` (or `+ normalized_cost`) so a
cheap higher-rank agent can outrank an expensive lower-rank one. `W` tunes the
dispersion↔productivity tradeoff; `W→∞` = current behaviour.

**New flag:** `LORR_SCHEDULER_SPREAD_RANK_WEIGHT` (uint, default 0 → treat as ∞ =
current). **(c) Impact:** medium (reclaims throughput the pure round-robin sacrifices).
**(d) Cost/risk:** trivial; risk = wrong W erodes the dispersion that helped.
**(e) Rank: #5.**

---

## Idea 3 — Farthest-point / max-dispersion selection — REJECT

**(a) Anchor:** would replace L793–845. **(b)** True k-center/farthest-point sampling
(maximize min pairwise distance) is O(k·n) per solve (k≈allowed_newcomers~1e3,
n≈newcomers~2–3e3 → millions of dist evals) EVERY BACKGROUND get() — far costlier than
the current O(n log n) sort — and it is **cost-blind** (ignores task distance). Grid
bucketing is already a cheap Poisson-disk approximation of spatial dispersion that ALSO
respects cost (within-zone cheapest-first). **(c/d)** No expected upside over grid at much
higher cost. **(e) Rank: reject** — grid IS the right cheap approximation; tune it
(ideas 1/2) instead.

---

## Ranked summary

| # | Refinement | Flag (default-off) | Cost | Expected impact |
|---|---|---|---|---|
| 1 | **Zone-size sweep 16–128** | (existing `SPREAD_ACTIVE_ZONE`) | none | high — only knob, unvalidated |
| 2 | **Destination-zone spread** | `SPREAD_KEY` | ~free | med-high — untried endpoint-throttle lever |
| 3 | **Capacity-weighted (∝ free cells)** | `SPREAD_CAPACITY_WEIGHT` | low (1× O(cells)) | med-high — encodes wide-corridor thesis |
| 4 | Sticky anti-flap | `SPREAD_STICKY_BONUS` | low | low-med — measure churn first |
| 5 | Soft cost/zone blend | `SPREAD_RANK_WEIGHT` | trivial | med — reclaim throughput |
| — | Farthest-point selection | — | high | REJECT — grid already approximates, cost-blind |

**Notes for the runner:** compiled orz default is `active_nearest_fraction=0.30`
(`config.hpp:2467`); R5/R6 pinned ANF=0.35 explicitly (env overrides the per-map
override). Keep ANF=0.35 fixed while sweeping spread knobs to stay comparable to R5/R6,
then run R7 (ANF×spread joint sweep) as already planned in `results.md`.
