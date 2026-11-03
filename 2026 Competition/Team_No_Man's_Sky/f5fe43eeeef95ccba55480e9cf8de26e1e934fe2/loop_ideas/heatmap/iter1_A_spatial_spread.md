# iter1_A — Spatial spread of the heatmap heat contribution (DHM steering lever)

Focus: the SPATIAL SPREAD of `emit()` in
`solution/src/executor/executor_dispatch.cpp:485-505`. Today each active agent
(shipped `stuck_signal_mode=1` PRESENCE, `stuck_radius=0`) stamps **only its own
cell** with `weight=1.0`. The DHM (`dijkstra_*`, the live steering mechanism on
BOTH dense RANDOM and fulfill WAREHOUSE) reads this field via
`heatmap.get(cell)` and normalizes by `read_max()` (MAXNORM), then
`penalty(cell)=round(λ·heat[cell]/field_max·scale)` is added to the forward edge
ENTERING that cell (`dynamic_heuristic_matrix.cpp:219-241`). So today the
congestion field DHM sees is a sum of **point masses** — every busy cell is an
isolated 1×1 spike. There is no gradient between spikes, so the Dijkstra has no
smooth ridge to steer a *wide* detour around; it only sees pixel-thin walls it
can route through the single-cell gap of.

## VERIFIED FACTS (read from code, not comments)

- `emit()` signature: `auto emit = [&](int loc0, float contribution)` at
  `executor_dispatch.cpp:487`. `radius`/`radius_falloff`/`cols`/`rows`/
  `obstacle_map`/`map_cells`/`add_mode`/`cap` captured by ref from enclosing
  scope (lines 470-483).
- Current spread (`:489-504`): if `radius>=1 && radius_falloff>0 && cols>0`,
  inject `contribution·radius_falloff` into the 4 ORTHOGONAL neighbors, each
  individually bounds-checked AND wall-checked `obstacle_map[neighbor]==0`
  (0 = FREE; walls are non-zero — verified vs `map.is_free` usage). So at
  radius 1 there is **no wall-bleed** (each neighbor is wall-tested). Diagonals
  are NOT injected today.
- `MovementHeatmap::accumulate(cell_1based, weight, add_mode, cap)` —
  `movement_heatmap.cpp:52`. `add_mode 0 SUM` (default) → `+=`; `1 MAX` →
  `max`. `cap>0` clamps after. Cells are 1-based (`loc0+1`).
- DHM normalization (`dynamic_heuristic_matrix.cpp:223-239`): `field_max =
  heatmap.read_max()`, `norm = heat[cell]/field_max ∈ [0,1]`, `penalty =
  round(λ·norm·scale)`. **This is the load-bearing coupling**: spreading mass
  to neighbors RAISES those cells' `norm` (carving a wider ridge) but also can
  RAISE `field_max` (the peak), re-scaling the whole field. Mass-normalization
  variants below keep the *peak* roughly invariant so λ/scale stay comparable.
- Shipped defaults (config.hpp:1389-1439 kDefaults, NOT the lying comments):
  `stuck_lambda=3, stuck_signal_mode=1, stuck_radius=0, stuck_radius_falloff=0.5,
  stuck_add_mode=0(SUM), stuck_cap=0, stuck_decay=0.99`; `dijkstra_lambda=6,
  dijkstra_scale=4, dijkstra_recompute_every=5, dijkstra_budget_ms=40,
  dijkstra_warehouse=true`. Both layers ON dense+fulfill.
- Cost site: `emit()` runs on the **main thread**, once per active agent per
  real tick (`:539-592`). fulfill has up to 10000 agents
  (`agents/fulfill-example_10000.agents`). Every neighbor added = an extra
  `accumulate()` (a bounds check + 1 float op) ON THE MAIN THREAD. A naive
  `(2r+1)²` kernel at r=2 is 25 accumulate calls/agent → 250k ops/tick on
  fulfill; at r=3 → 490k. Must keep kernels small or precompute offsets.
- fulfill geometry (VERIFIED `warehouse_long_corridor_large.map`, 140×500):
  shelf blocks `@@@` = **3 cells wide**, aisles `....` = **4 cells wide**,
  plus full-width all-`.` cross-corridors. Implication: a radius-1 orthogonal
  blob never crosses a 3-wide shelf (1<3). A **naive row/col radius-2 blob
  reaches offset 2 — still inside the 3-wide shelf → wall-blocked on the axis**,
  but an L-shaped/diagonal radius-2 step can clear a shelf corner into the
  parallel aisle = WALL-BLEED → over-penalizing the only parallel route. This
  is the central fulfill risk and the reason BFS-spread (variant V4) exists.

## DESIGN: one new env knob family, default = current behavior byte-identical

All variants are gated behind a new `stuck_spread_mode` (default 0 = current
code path, no-op) plus optional `stuck_spread_sigma`. At defaults
(`stuck_radius=0` already) `emit()` injects only the center cell exactly as
today → flagship byte-identical. Add to `config.hpp` struct (near line 514,
after `stuck_radius_falloff`):

```cpp
    // Пространственная форма разлёта heat в emit() (executor collector).
    //   0 ORTHO_FLAT (default): текущий код — radius=0 центр, radius=1 +4 орт.
    //     соседа с весом falloff. Байт-в-байт flagship при дефолтах.
    //   1 ORTHO_RINGS: многокольцевой ортогональный разлёт до stuck_radius с
    //     falloff^d по кольцу d (наивный offset, per-neighbor wall-check).
    //   2 CHEBYSHEV_RINGS: то же, но 8-связность (вкл. диагонали), кольцо =
    //     Chebyshev-расстояние max(|dr|,|dc|).
    //   3 GAUSSIAN: вес соседа = exp(-(dr²+dc²)/(2·sigma²)), окно ±stuck_radius,
    //     8-связность, per-cell wall-check (naive offset).
    //   4 BFS_GEODESIC: BFS по СВОБОДНЫМ клеткам до глубины stuck_radius, вес =
    //     falloff^geodesic_depth — heat не течёт сквозь стену (узкие проходы).
    uint32_t stuck_spread_mode;
    // σ для GAUSSIAN-ядра (mode 3). 1.0 (default). Env LORR_..._SPREAD_SIGMA.
    double stuck_spread_sigma;
    // Сохранять суммарную инжектируемую массу при росте radius (нормировать
    // ядро так, чтобы Σвесов==1, т.е. центр+соседи дают тот же total, что
    // одиночный stamp). false (default) — масса растёт с radius (как сейчас при
    // radius=1). true — λ/scale остаются сопоставимы между радиусами.
    bool stuck_spread_mass_normalize;
```

Env parse (add in `config.cpp` after line 351, mirroring `stuck_radius_falloff`):

```cpp
    cfg.planner.epibtx.stuck_spread_mode           = parse_nonneg_uint_env  ("LORR_EPIBTX_STUCK_SPREAD_MODE",           cfg.planner.epibtx.stuck_spread_mode);
    cfg.planner.epibtx.stuck_spread_sigma          = parse_positive_double_env("LORR_EPIBTX_STUCK_SPREAD_SIGMA",        cfg.planner.epibtx.stuck_spread_sigma);
    cfg.planner.epibtx.stuck_spread_mass_normalize = parse_bool_env         ("LORR_EPIBTX_STUCK_SPREAD_MASS_NORMALIZE", cfg.planner.epibtx.stuck_spread_mass_normalize);
```

kDefaults (config.hpp ~:1402, after `stuck_radius_falloff = 0.5,`):

```cpp
                        .stuck_spread_mode            = 0u,
                        .stuck_spread_sigma           = 1.0,
                        .stuck_spread_mass_normalize  = false,
```

`stuck_spread_mode` is sweepable in ONE build via `--env-sweep
LORR_EPIBTX_STUCK_SPREAD_MODE,LORR_EPIBTX_STUCK_RADIUS,LORR_EPIBTX_STUCK_SPREAD_SIGMA`.

### Shared precomputed-offset machinery (mass guard)

To keep `emit()` cheap and avoid recomputing weights/wall-tests per agent, all
ring/kernel variants build a static **offset table** once (first call, map dims
fixed per process): a `std::vector<std::pair<int,int>> offsets` (Δrow,Δcol) and a
parallel `std::vector<float> offset_w` (already包含 falloff/Gaussian weight,
optionally mass-normalized). Then `emit()` loops the table doing only
bounds+wall-check+`accumulate`. This is the "separable/precomputed offset
tables" the prompt asks for — O(K) per agent with K = kernel size, no
`exp()`/`pow()` in the hot loop. Sketch (replace `:489-504`):

```cpp
    // built once; sigma/radius/mode fixed per process via env at startup
    static std::vector<std::pair<int,int>> spread_offsets;
    static std::vector<float> spread_weights;
    static bool spread_inited = false;
    if (!spread_inited) {
        spread_inited = true;
        build_spread_kernel(spread_mode, radius, radius_falloff,
                            spread_sigma, spread_mass_normalize,
                            spread_offsets, spread_weights);   // free fn, see below
    }
    ...
    auto emit = [&](int loc0, float contribution) {
        if (spread_offsets.empty()) {                 // mode 0 / radius 0 fast path
            heatmap.accumulate((uint32_t)loc0 + 1u, contribution, add_mode, cap);
            return;
        }
        const int col = loc0 % cols;
        const int row = loc0 / cols;
        for (size_t k = 0; k < spread_offsets.size(); ++k) {
            const int nr = row + spread_offsets[k].first;
            const int nc = col + spread_offsets[k].second;
            if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) { continue; }
            const int neighbor = nr * cols + nc;
            if (obstacle_map[(size_t)neighbor] != 0) { continue; }  // wall-check
            heatmap.accumulate((uint32_t)neighbor + 1u,
                               contribution * spread_weights[k], add_mode, cap);
        }
    };
```

`build_spread_kernel` is a small free function (put in executor_dispatch.cpp
above the collector): for mode 1/2 enumerate offsets with ring distance d≤radius
(d = |dr|+|dc| Manhattan for ORTHO, max(|dr|,|dc|) for CHEBYSHEV), weight =
`pow(falloff, d)`; for mode 3 enumerate the ±radius box, weight =
`exp(-(dr²+dc²)/(2σ²))`; ALWAYS include (0,0) with weight 1.0. If
`mass_normalize`, divide all weights by their sum. Mode 4 (BFS) can't use a
static offset table (geometry-dependent) — see V4.

> NOTE for implementer: the existing `radius==1 && spread_mode==0` path is the
> shipped behavior and must be preserved exactly. Simplest: when
> `spread_mode==0` keep the literal current `:489-504` block (orthogonal-4,
> single falloff) and only enter the kernel path for `spread_mode>=1`. That
> guarantees byte-identity at defaults without relying on kernel-table
> equivalence.

---

## VARIANT V1 — Multi-ring orthogonal spread (radius≥2, falloff^d)

**(1) Change.** `stuck_spread_mode=1`, `stuck_radius=2` (or 3). Offset table =
all cells with Manhattan distance d∈{1,2} from center, weight `falloff^d`
(diamond). Reuses per-neighbor wall-check (naive offset → mild wall-bleed at
d=2 only where an L-path is blocked but the straight offset cell happens free;
on dense RANDOM rare, on fulfill the axis-2 cell is inside the 3-shelf so
wall-blocked → low bleed). Env:
`LORR_EPIBTX_STUCK_SPREAD_MODE=1 LORR_EPIBTX_STUCK_RADIUS=2
LORR_EPIBTX_STUCK_RADIUS_FALLOFF=0.5`.

**(2) Hypothesis.** A diamond blob (radius 2) turns each busy-cell point-spike
into a ~13-cell mound. Adjacent busy cells' mounds OVERLAP → the DHM field
becomes a smooth congestion *plateau* with a gradient on its flanks, instead of
isolated 1-px spikes. Dijkstra entering-edge penalties now form a graded barrier
the size of the actual jam, so the heuristic steers agents onto a detour that
clears the WHOLE blob, not one that threads between spikes and re-enters the jam
one cell over. Wider, smoother detour corridor on open maps.

**(3) Expected Δ finished.**
- dense (RANDOM): **+0.5%…+2%**, positive. Open maze/room/rand maps have
  parallel alternative routes; a smoother ridge lets DHM commit to a real
  bypass. rand-B/D (loose budget) likely largest.
- fulfill (WAREHOUSE): **−1%…+1%**, roughly neutral-to-slightly-negative. 4-wide
  aisles partly absorb the blob, but radius-2 spreads ~2 cells of the 4-wide
  aisle → can over-penalize the aisle the agent must use, and full-width
  cross-corridors get a thick band. Bounded because axis-2 cells fall inside
  3-shelves (wall-blocked).

**(4) Difficulty.** 2 (offset table + one new branch).

**(5) Risk.** med. Wall-bleed: low at d=2 on these maps (axis cells inside
shelves blocked; only corner-L cases leak, and those are still wall-checked per
cell so a leaked cell must itself be free — it just may be topologically far).
Main-thread cost on fulfill: r=2 diamond = 13 accumulate/agent → ~130k/tick at
10k agents, modest. maze single-corridor over-penalty: handled by
`stuck_random_only`/`dijkstra_random_only` already; on RANDOM detours exist.

**(6) Default-off.** `stuck_spread_mode=0` default → current path. λ/scale
unchanged. Revert = unset env.

---

## VARIANT V2 — Gaussian kernel exp(−d²/2σ²), 8-neighbor (smoothest ridge)

**(1) Change.** `stuck_spread_mode=3`, `stuck_radius=2`, `stuck_spread_sigma=1.0`.
Offset table = ±2 box (≤25 cells), weight `exp(-(dr²+dc²)/(2σ²))` precomputed
once; per-cell wall-check. σ controls blob softness (σ=1 → effective radius ~1.5;
σ=1.5 → fills the box). Env: `LORR_EPIBTX_STUCK_SPREAD_MODE=3
LORR_EPIBTX_STUCK_RADIUS=2 LORR_EPIBTX_STUCK_SPREAD_SIGMA=1.0`.

**(2) Hypothesis.** The Gaussian is the canonical smoothing kernel: convolving
the point-mass presence field with it yields a continuous density estimate of
"where the crowd is", with a differentiable gradient everywhere. DHM's
entering-edge penalty then varies smoothly cell-to-cell, so Dijkstra produces a
gracefully curved bypass (no zig-zag from step discontinuities) and the detour
width scales with σ. Diagonals included → the ridge isn't axis-biased, so the
carved corridor is isotropic (better on rand maps where jams aren't axis-aligned).

**(3) Expected Δ finished.**
- dense: **+1%…+2.5%**, positive; best-case of the spread family on open maps
  because the smooth isotropic ridge gives DHM the cleanest gradient to descend.
  Sweep σ∈{0.8,1.0,1.5}.
- fulfill: **−1.5%…+0.5%**, neutral-to-negative and the RISKIEST for fulfill —
  diagonal injection at the corner of a 3-shelf CAN deposit into the parallel
  aisle (true wall-bleed), over-penalizing the only alternative lane. Mitigate
  with `dijkstra_random_only` semantics OR a warehouse-gated small σ.

**(4) Difficulty.** 3 (kernel precompute + sigma knob + box enumeration).

**(5) Risk.** med-high. Wall-bleed: **highest of all variants** because
8-connectivity + naive offset lets a diagonal hop clear a shelf corner. On
fulfill's 3-wide shelves a (±1,±2)/(±2,±1) offset can land in the next aisle.
This is exactly the "blob across an aisle wall over-penalizes the only route"
failure. Main-thread cost: ±2 box = up to 25 accumulate/agent → ~250k/tick on
fulfill — borderline; precomputed weights (no `exp` in loop) keep it to bounds+
mult. Recommend testing dense-first, fulfill behind a warehouse σ-cap or skip.

---

## VARIANT V3 — BFS geodesic spread over FREE cells (wall-respecting)

**(1) Change.** `stuck_spread_mode=4`, `stuck_radius=2` (BFS depth). Heat spreads
by BFS over FREE neighbors only, weight `falloff^depth` at BFS depth. CANNOT use
the static offset table (path depends on local walls) → a tiny per-emit BFS with
a thread-local visited stamp-array (reused, O(map) alloc once; stamp = current
agent index or a monotonic counter to avoid clearing). Sketch (replaces kernel
path for mode 4):

```cpp
    // thread-local; collector is single (main) thread → fine
    static std::vector<uint32_t> bfs_stamp;        // size map_cells, lazy
    static uint32_t bfs_gen = 0;
    static std::vector<int> bfs_frontier, bfs_next;
    ...
    // inside emit(), mode 4:
    bfs_gen++;
    bfs_frontier.clear(); bfs_frontier.push_back(loc0);
    bfs_stamp[loc0] = bfs_gen;
    heatmap.accumulate((uint32_t)loc0+1u, contribution, add_mode, cap);
    float ring_w = contribution;
    for (uint32_t depth = 1; depth <= radius; ++depth) {
        ring_w *= radius_falloff;
        bfs_next.clear();
        for (int cur : bfs_frontier) {
            const int c = cur % cols, r = cur / cols;
            const int nb[4] = { c>0?cur-1:-1, c<cols-1?cur+1:-1,
                                r>0?cur-cols:-1, r<rows-1?cur+cols:-1 };
            for (int nbr : nb) {
                if (nbr < 0 || nbr >= map_cells) continue;
                if (obstacle_map[(size_t)nbr] != 0) continue;   // wall stops BFS
                if (bfs_stamp[nbr] == bfs_gen) continue;
                bfs_stamp[nbr] = bfs_gen;
                heatmap.accumulate((uint32_t)nbr+1u, ring_w, add_mode, cap);
                bfs_next.push_back(nbr);
            }
        }
        std::swap(bfs_frontier, bfs_next);
    }
```

Env: `LORR_EPIBTX_STUCK_SPREAD_MODE=4 LORR_EPIBTX_STUCK_RADIUS=2`.

**(2) Hypothesis.** BFS makes heat respect TOPOLOGY: it never bleeds through a
wall into a geometrically-near-but-topologically-far aisle. On fulfill this is
the *correct* blob — the jam in aisle X spreads only WITHIN aisle X (and into
the cross-corridor it opens onto), never into parallel aisle X±1 behind the
shelf. So DHM penalizes the congested lane without poisoning the alternative
lane that is the whole point of routing around. On dense RANDOM it behaves like
the diamond V1 in open areas but correctly hugs around obstacles. This is the
variant most likely to be net-positive on BOTH families simultaneously.

**(3) Expected Δ finished.**
- dense: **+0.5%…+2%**, positive (≈V1 in open regions, better near obstacles).
- fulfill: **0%…+2%**, the ONLY spread variant expected reliably non-negative
  on fulfill, because zero wall-bleed → the parallel aisle stays a cheap
  detour. Realistically the biggest fulfill upside in this set.

**(4) Difficulty.** 4 (per-emit BFS, stamp-array lifecycle, swap buffers — must
be correct & alloc-free in steady state).

**(5) Risk.** med. Correctness: stamp-gen overflow (uint32 wraps after 4B
emits; at 10k agents/tick that's ~119h sim — safe for 10k ticks, but reset gen
to 1 and clear stamps if `bfs_gen==0` after ++ to be safe). Perf: BFS at depth 2
visits ≤13 free cells/agent but with branching overhead vs a flat loop → ~2-3×
the constant of V1; on fulfill 10k agents → still ~few-hundred-k cheap ops/tick,
acceptable but the heaviest main-thread variant. NO wall-bleed by construction
(walls stop BFS) → safest on maze single corridor (blob can't escape the
corridor, but also can't over-reach laterally because there's nowhere to go).

---

## VARIANT V4 — Mass-normalized diamond (decouple radius from λ/scale)

**(1) Change.** V1 (or V3) PLUS `stuck_spread_mass_normalize=true`: kernel
weights divided by their sum so total injected mass per agent == 1.0 regardless
of radius. Env: `LORR_EPIBTX_STUCK_SPREAD_MODE=1 LORR_EPIBTX_STUCK_RADIUS=2
LORR_EPIBTX_STUCK_SPREAD_MASS_NORMALIZE=1`.

**(2) Hypothesis.** Without mass-normalization, growing radius INFLATES total
field energy and raises `field_max` (`read_max()`), which re-scales DHM's MAXNORM
divisor — so the *effective* penalty per congested cell shifts when you change
radius, confounding any radius sweep AND drifting the tuned λ6/scale4 operating
point. Normalizing mass keeps the peak ≈invariant: a blob redistributes the SAME
unit of heat over a neighborhood, so `field_max` tracks crowd DENSITY (overlap
of many agents' blobs) rather than blob size. This makes the shipped λ/scale stay
valid as radius grows, and makes the field a true crowd-density estimator
(overlapping normalized kernels = Parzen-window density). Expected to make larger
radii SAFE rather than over-penalizing.

**(3) Expected Δ finished.**
- dense: **+0.5%…+2%**, positive AND more robust across radius (less λ
  re-tuning). May slightly underperform un-normalized V1's raw magnitude but
  more stable.
- fulfill: **−0.5%…+1%**, less negative than un-normalized because the field no
  longer balloons in the cross-corridors and wide aisles; peak stays tied to
  genuine density. Pairs well with V3-BFS for a fulfill-safe combo.

**(4) Difficulty.** 1 (one division in `build_spread_kernel`, on top of V1/V3).

**(5) Risk.** low. Pure rescale of the injected weights; no new bleed surface
beyond the base variant. Only caveat: with `add_mode=0 SUM`, density still
accumulates across agents (intended — that's the crowd signal); normalization is
per-agent-stamp, not per-cell. Verify `field_max>1e-6` guard in DHM unaffected
(it is — `dynamic_heuristic_matrix.cpp:226`).

---

## VARIANT V5 — Chebyshev (8-neighbor) ring, radius 1, falloff (cheap isotropy)

**(1) Change.** `stuck_spread_mode=2`, `stuck_radius=1`,
`stuck_radius_falloff=0.5`. Adds the 4 DIAGONAL neighbors to today's 4
orthogonal, each `contribution·falloff` (or `falloff²` for diagonals if you want
distance-true; mode 2 ring uses Chebyshev d=1 for all 8 → same falloff). Env:
`LORR_EPIBTX_STUCK_SPREAD_MODE=2 LORR_EPIBTX_STUCK_RADIUS=1`.

**(2) Hypothesis.** The cheapest upgrade over today: a 3×3 blob (9 cells) instead
of a 5-cell plus-sign. Fills the diagonal gaps so two diagonally-adjacent busy
cells' blobs connect into one ridge (the plus-sign leaves a diagonal hole, so a
diagonal chain of jammed cells reads as disconnected spikes today). Minimal cost,
captures most of the "connect the spikes into a ridge" benefit for DHM.

**(3) Expected Δ finished.**
- dense: **+0.3%…+1.5%**, positive; smaller magnitude than radius-2 variants but
  near-free. Good first probe / cheap default candidate.
- fulfill: **−0.5%…+0.5%**, roughly neutral. Diagonals at radius 1 reach a
  3-shelf corner cell — but that cell is a shelf (wall) → wall-checked out, so on
  THIS warehouse geometry the diagonal lands either in-aisle or on a shelf
  (blocked). Low bleed risk specifically because shelves are ≥3 wide and the
  diagonal of radius 1 only reaches the immediately adjacent shelf cell.

**(4) Difficulty.** 1 (add 4 diagonal offsets to the table).

**(5) Risk.** low. Wall-bleed: minimal at radius 1 (diagonal reaches shelf-edge
cell which is a wall → filtered). Main-thread cost: 9 vs 5 accumulate/agent →
+80% of a tiny number, negligible even at 10k agents. maze: diagonals can't
escape a 1-wide corridor (no free diagonal) → no new over-penalty.

---

## RANKING / RECOMMENDATION for orchestrator

| V | mode | radius | dense Δ | fulfill Δ | diff | risk | note |
|---|------|--------|---------|-----------|------|------|------|
| V3 | 4 BFS | 2 | +0.5..2% | **0..+2%** | 4 | med | wall-safe BOTH families |
| V1 | 1 diamond | 2 | +0.5..2% | −1..+1% | 2 | med | simplest real spread |
| V2 | 3 gauss | 2 | **+1..2.5%** | −1.5..+0.5% | 3 | med-high | best dense, worst fulfill bleed |
| V4 | 1+massnorm | 2 | +0.5..2% | −0.5..+1% | 1 | low | stabilizes λ across radius |
| V5 | 2 cheby | 1 | +0.3..1.5% | ~0 | 1 | low | cheapest probe |

- **Best dense-upside:** V2 (Gaussian) — smoothest isotropic ridge for DHM.
- **Best both-families / safest fulfill:** V3 (BFS geodesic) — only variant with
  zero wall-bleed, so it can lift dense WITHOUT regressing fulfill aisles.
- Suggested sweep order: V5 (cheap sanity) → V1 → V3 on dense `--parallel 16
  --threads 1`; then V3 + V4-massnorm on fulfill `--parallel 1 --threads 16`,
  10000 ticks. Keep V2 dense-only unless a warehouse σ-cap is added.

## Adversarial notes / gotchas (verified)
- **Byte-identity at default:** guaranteed only if `spread_mode==0` keeps the
  literal current `:489-504` block (do NOT route defaults through the kernel
  table — floating-point order of the 4 accumulate calls would differ).
- **`add_mode=1 MAX` interaction:** shipped is SUM(0), fine. But if anyone
  sweeps MAX, a blob with falloff weights means neighbors get `max(cur, w·fall)`
  — spreading then mostly raises the floor, not additive density. Spread is
  designed for SUM; note in any MAX sweep.
- **`field_max` recompute:** DHM reads `read_max()` only at `recompute` (every 5
  boundaries). Spread changes the field shape between recomputes via decay; the
  peak used for MAXNORM is the published one — consistent, no race (single
  collector thread writes `badness_`, publish copies). V4 mass-norm is the clean
  way to keep that peak meaningful as radius grows.
- **fulfill main-thread budget:** `emit()` is on the critical path before solve.
  At 10k agents, keep kernel ≤13 cells (radius-2 diamond/BFS) — avoid the full
  ±2 box (25) of V2 on fulfill unless σ small. Precomputed offset/weight table
  (no `pow`/`exp` in loop) is mandatory for r≥2.
