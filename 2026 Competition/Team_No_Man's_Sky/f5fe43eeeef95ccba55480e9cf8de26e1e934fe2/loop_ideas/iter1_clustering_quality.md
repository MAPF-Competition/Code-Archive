# iter1 — ClusterPDB CLUSTER-SHAPE quality (iron, finished-tasks)

Lens: **the SHAPE of each cluster**, holding cell-budget (`cluster_size`) fixed.
Sibling files own the other axes — do NOT re-derive them:
- `iter1_memory_partitions.md`: sparse near-store, `cluster_size` sweep, var-res, hierarchical.
- `iter1_within_and_correctness.md`: within-cluster c2r (`max(manhattan,|c2r diff|)`), validate, OOB guard.

My claim: at a **fixed** partition count N (= fixed memory/build), the cross-cluster
`block_dist` underestimate is governed by cluster **diameter**, and the current
raster-seed BFS-grow produces high-diameter, stringy clusters. Making clusters
**compact (low diameter)** tightens `block_dist` for free — no extra memory, no
hotpath change.

---

## The core mechanism (traced to code, this is what every idea below exploits)

`block_dist_[A][B]` = `min` over `(a∈A, b∈B)` walls-only BFS dist
(`heuristic_matrix.cpp:452-463`). `get()` returns `max(manhattan, block_dist)`
for cross-cluster (`heuristic_matrix.hpp:178-185`).

For a true source cell `s∈A` and target `t∈B`, the realized min is between the
*closest* boundary cells `a*∈A`, `b*∈B`. The underestimate is:

```
true_dist(s,t)  −  block_dist[A][B]
  =  dist(s,t) − dist(a*,b*)
  ≤  dist(s,a*) + dist(a*,b*) + dist(b*,t) − dist(a*,b*)   (triangle)
  =  dist(s,a*) + dist(b*,t)
  ≤  diam(A) + diam(B)
```

where `diam(X)` = max walls-only path distance between any two cells of cluster X.
**So the worst-case cross-cluster slack is bounded by `diam(A)+diam(B)`.** This is
the SAME wall-collapse the "finer=better" lever fights (handoff: bs6→bs4 +36%),
but expressed through diameter instead of cell-count. Two clusters of equal SIZE
(16 cells) can have very different diameter:

- a **3×5 blob** (compact): diameter ≈ 6 (Chebyshev-ish, path ≈ 6).
- a **1×16 corridor tendril** (stringy): diameter = 15.

The raster-seed greedy BFS-grow systematically produces the tendril near corridors
(see "weakness" below), so it BLOATS the slack ~2.5× vs a compact cluster of the
same size. **Lowering mean diameter at fixed N is a pure-win lever on the same
metric (finer MOVES gradient) that already gave +36%, with ZERO memory cost.**

A second, subtler effect — **tie reduction**: `get()` is a greedy priority signal
for EPIBTX (NOT an A* bound; handoff is emphatic). A stringy cluster makes many
distinct (s,t) pairs collapse to the *same* `block_dist` (because the realizing
`a*,b*` are fixed per cluster-pair), producing TIES that flatten the navigation
gradient. Compact clusters reduce the per-cluster cell spread → fewer pairs share
the same min → finer gradient → agents make decisive moves → arrive → score up.
This is the documented causal chain for why finer wins (handoff §"Почему меньше
блок = лучше"), and diameter is the lever that improves it without spending bytes.

---

## WEAKNESS of the current builder (heuristic_matrix.cpp:296-339), code-anchored

The loop scans seeds in raster order (`for seed=1..matrix_size_`, :306), and grows
each cluster with a **single shared FIFO queue** (`grow_q`, :305) capped by a
per-neighbor `block_cells[cid].size() < cluster_size` test (:315, :320).

Three concrete defects this creates:

1. **Raster seeds land on cluster edges, not centers.** The first unassigned free
   cell in raster order is, by construction, the *top-left-most* remaining cell —
   it is on the boundary of the region, never the interior. BFS-grow from a corner
   seed is inherently lopsided (grows down-right only, since up/left are walls or
   already-claimed) → elongated, non-centroidal clusters.

2. **Shared-FIFO grow follows corridors into tendrils.** A plain FIFO BFS expands
   strictly by hop-distance from the seed, but with a hard cell-count cap it stops
   mid-frontier. When the seed sits at a corridor mouth, the queue drains the
   corridor cells (they enqueue first as the only free neighbors) and the cap fires
   while the cluster is still a 1-wide string down the corridor — exactly the
   max-diameter case. There is no compactness or frontier-balancing term.

3. **`cluster_size` is a CELL COUNT, not a spatial cap.** A 16-cell cap in an open
   3×3-wide area yields a ~4×4 blob (diam ~6, good), but the SAME cap in a 1-wide
   corridor yields a length-16 string (diam 15, terrible). The cap does not adapt
   to local width, so corridors — the very place wall-collapse matters most — get
   the worst-shaped clusters. (iter1_memory_partitions Idea 4 varies the cap
   *magnitude* by openness; that is orthogonal — here I fix the GROWTH ORDER /
   SHAPE for whatever cap is chosen. They stack.)

4. **Order-dependence makes neighbor cluster pairs noisy.** Because growth is
   raster-FIFO, the partition boundary between two adjacent clusters is an
   artifact of scan order, not geometry. Two physically-close cells can land in
   clusters whose realizing `a*,b*` are far apart → `block_dist` is noisier than
   the geometry warrants. Compact, locally-coherent clusters make the boundary
   geometric → `block_dist` reflects true local structure.

All four reduce to: **diameter is uncontrolled and biased high.** Every idea below
attacks diameter while keeping the build inside the ~30-min preprocess budget and
the existing `cell_cluster_` + triangular `block_dist_` machinery (so `get()` is
byte-for-byte unchanged — zero hotpath risk).

---

## Idea 1 — Centroid-frontier (compactness-first) grow: expand the cell nearest the running centroid, not FIFO  ★ BEST

**(1) Name:** `LORR_HM_CLUSTER_COMPACT_GROW` (centroid-nearest frontier expansion).

**(2) Code location:** the grow loop body `heuristic_matrix.cpp:315-335`. Replace
the `std::queue<uint32_t> grow_q` (:305) FIFO with a **min-heap keyed by squared
distance of the candidate cell to the cluster's running centroid**. Everything
else (seed pick :306-314, cap test :315/:320, `cell_cluster_` assignment :329-332,
queue-drain :336-338) stays. `cell_cluster_` / `get()` untouched.

**(3) Mechanism (why it tightens `block_dist`).** FIFO grows by hop-order, which
follows corridors. A centroid-nearest frontier instead always absorbs the
*spatially closest* unclaimed free neighbor, so the cluster fills outward as a
compact disk and only enters a corridor after the local blob is exhausted. This
directly **minimizes diameter for a fixed cell budget** (a disk is the min-diameter
shape for fixed area). Smaller `diam(A)+diam(B)` → tighter `block_dist` per the
bound above → finer MOVES gradient → higher iron score. Concretely:

```
// per-cluster running sums (reset at each new seed):
double sum_r = seed_r, sum_c = seed_c; uint32_t cnt = 1;
// frontier = min-heap of (dist2_to_centroid, pos)
// on pop: assign pos, update sum_r/sum_c/cnt, push its unclaimed free 4-neighbors
// keyed by (nr-cx)^2+(nc-cy)^2 with cx=sum_r/cnt, cy=sum_c/cnt
```

The centroid drifts as cells are added, so the heap key is approximate (a popped
cell's key was computed against an older centroid). That is fine — it is a
*priority signal*, not a metric; the ordering only needs to prefer-compact, not be
exact. (Re-keying the whole heap each step would be O(size·log) per pop = too slow;
the stale-key approximation is the standard cheap centroidal-grow trick and is
sufficient because cluster_size is small, ≤~25.)

**(4) Cost.** Build: heap ops are `O(F·log(cluster_size))` total instead of
`O(F)` FIFO — at cluster16, log term ≈ 4, so ~4× the grow-phase constant. But the
grow phase is NOT the build bottleneck — the `block_dist` build (N multi-source
BFS sweeps × O(F) + O(N²·size) aggregation, :395-476) dominates by orders of
magnitude (handoff: bs4 build 434 s, the cluster partition itself is sub-second).
So **build-time delta is negligible.** Memory: the heap is bounded by the cluster
frontier (tiny, ≤ a few × cluster_size); `block_dist_` size unchanged (same N).
Hotpath: **zero** — `get()` and `cell_cluster_` identical. Complexity: one heap
replaces one queue, ~15 lines.

**(5) Risk + gate.** Risk: centroid-grow could merge across a thin wall finger and
produce a U-shape anyway if the wall is 1 cell thick and the centroid sits on it —
but this is strictly *rarer* than FIFO (FIFO has no compactness pressure at all),
and the within-cluster c2r idea (sibling file A1) is the complementary fix for any
residual U. Gate `LORR_HM_CLUSTER_COMPACT_GROW=1` (default false), reuse
`LORR_HM_CLUSTER_PDB` + `LORR_HM_CLUSTER_SIZE`. iron-only (BlockPDB is iron-only).
Wire in `config.cpp` next to :436-437 with `parse_bool_env` (helper exists,
config.cpp:212).

**(6) Confidence it raises iron score: 7/10.** The diameter→slack bound is exact
and the FIFO-tendril pathology is real and frequent on iron corridors. The
mechanism is the SAME lever (finer MOVES, fewer ties) that gave the validated +36%,
applied at zero memory cost. Main uncertainty: how much of iron's cell mass is in
corridors narrow enough that *no* grow order can avoid a tendril (there, compact
grow can't help — the cells are physically 1-wide). On those, Idea 4 (radius cap)
or the within-c2r fix carry it. Highest expected value of the shape ideas.

---

## Idea 2 — Centered re-seeding: seed each cluster from the most-interior unclaimed cell, not raster-first  ★ DO TOGETHER WITH 1 (cheap, stacks)

**(1) Name:** `LORR_HM_CLUSTER_CENTER_SEED` (interior-first seeding).

**(2) Code location:** the seed selection `heuristic_matrix.cpp:306-314`. Instead
of "first raster cell with `kNoCluster`", pick the unclaimed free cell with the
**highest local free-degree** (most free neighbors in a 3×3 or 5×5 window) as the
next seed. Implement as a one-time O(F) pre-pass computing a `free_degree[pos]`
field, then maintain a max-priority over unclaimed cells (or simpler: bucket cells
by degree 0..24 and pop highest non-empty bucket).

**(3) Mechanism.** A raster-first seed is always a region *corner* (defect #1
above), forcing lopsided one-directional growth. An interior (high-degree) seed
sits in the *middle* of an open patch, so BFS/centroid-grow can expand
symmetrically in all directions → lower diameter, more centroidal clusters. It
also makes corridors get seeded *last* (low degree), so they are absorbed as tails
of adjacent open clusters rather than spawning their own pure-string clusters —
fewer max-diameter clusters overall. Tighter `block_dist`, same N.

**(4) Cost.** Build: +O(F) degree pre-pass (5×5 window = 25·F ≈ 55M ops on iron,
trivial) + bucketed seed selection O(F). Negligible vs `block_dist` build.
Memory: one `uint8_t free_degree[F]` scratch (iron ~2.2 MiB), freed after
partition. Hotpath: **zero**. Complexity: ~25 lines.

**(5) Risk + gate.** Risk: bucket-by-degree changes the *order* clusters are
formed, which interacts with the cap — a high-degree-first sweep could leave a
ring of corridor cells stranded into many tiny clusters. Mitigation: after the
main pass, the existing fall-through (raster scan still runs to catch any
`kNoCluster` leftovers) guarantees full coverage (sibling file verified every cell
gets a cluster, :306-339). Gate `LORR_HM_CLUSTER_CENTER_SEED=1` (default false),
combine with Idea 1. iron-only.

**(6) Confidence it raises iron score: 6/10.** Strictly improves seed placement
(corner→interior is unambiguously better for diameter), and it is the natural
partner to Idea 1 (compact grow from a centered seed is far more effective than
compact grow from a corner). Slightly lower standalone confidence because its
upside overlaps Idea 1's; the two together are the real package.

---

## Idea 3 — Lloyd-style centroidal relaxation: 1–2 reassignment passes after the initial grow  ★ strongest diameter reduction, moderate cost

**(1) Name:** `LORR_HM_CLUSTER_LLOYD_PASSES` (uint, default 0 = off).

**(2) Code location:** a new post-pass appended after the grow loop
(`heuristic_matrix.cpp:339`, before `num_blocks_` is set :340). Operates on the
already-built `cell_cluster_` + `block_cells`. `get()` unchanged.

**(3) Mechanism (Lloyd / k-means on the grid graph).** Given the initial
partition, run `P` relaxation passes:
  - **Recompute each cluster's centroid** (geometric mean of its cells; or, better,
    the cell minimizing max intra-cluster path distance — the 1-center — but the
    arithmetic centroid snapped to the nearest free cell is the cheap proxy).
  - **Multi-source BFS from all centroids simultaneously** over the free grid
    (one O(F) sweep using the SAME walls-only BFS already in the file, :418-447),
    labeling each free cell by its nearest centroid → new `cell_cluster_`.
  - Repeat P times.

This is exactly Lloyd's algorithm with grid-graph (walls-aware) distance instead
of Euclidean. Its fixed point is a **centroidal Voronoi tessellation**, which
*provably minimizes the within-cluster variance* and drives clusters toward
compact, equal-diameter Voronoi cells. **It is the single scheme that most
directly minimizes mean diameter at fixed N.** Tighter `block_dist` everywhere,
biggest reduction of the four ideas.

Constraint to preserve: clusters must stay ≤ `cluster_size`. Voronoi cells from
F/cluster_size centroids average exactly `cluster_size` cells, but variance means
some exceed it. Handle by splitting any over-cap cluster (re-seed its farthest
cell as a new centroid for the next pass) and merging under-cap fragments — or
simply accept a soft cap (the `block_dist` build and `get()` impose no hard size
limit; only memory does, and a 2× spread on a few clusters is harmless). I
recommend the **soft-cap** variant for simplicity: it keeps N ≈ F/cluster_size and
the code minimal.

**(4) Cost.** Build: **+P full-map multi-source BFS sweeps**, each O(F)=2.2M.
At P=2 that is 2 extra O(F) sweeps = ~4.4M·(branch factor) ≈ a few hundred ms
total (these are SINGLE multi-source sweeps over ALL centroids at once, NOT N
separate sweeps — far cheaper than the `block_dist` build's N sweeps). So even
P=2 adds <1 s. Centroid recompute is O(F) per pass. Memory: one extra
`cell_cluster_`-sized relabel buffer (iron 14 MiB), freed after. Hotpath: **zero**.
Complexity: ~60 lines (the multi-source BFS already exists as a pattern to copy
from :411-447). Most code of the four, but self-contained and reversible.

**(5) Risk + gate.** Risk A: soft-cap lets a few clusters grow large → their
diameter (and memory) rises; mitigate by capping P=1–2 (one pass already captures
most of the compactness gain; k-means converges fast). Risk B: a centroid can land
in a different physical component than some of its claimed cells if the BFS
relabel crosses a wall gap — but the BFS is walls-only so it *cannot* assign a cell
to an unreachable centroid (unreached cells keep their old label or seed a new
cluster). Gate `LORR_HM_CLUSTER_LLOYD_PASSES=N` (default 0), reuse
`LORR_HM_CLUSTER_PDB`/`_SIZE`. iron-only. Wire with `parse_positive_uint_env`
(config.cpp:187).

**(6) Confidence it raises iron score: 7/10.** Theoretically the best
diameter-minimizer (CVT is the optimum for fixed N), and the cost analysis shows
it fits the budget easily (P=2 ≈ +1 s). Tied with Idea 1 on confidence: Idea 1 is
cheaper/simpler and gets most of the way; Lloyd squeezes the residual but adds the
soft-cap wrinkle. **Recommend: ship Idea 1 first, then stack Idea 3 with P=1 if
Idea 1 shows the shape lever moves iron.**

---

## Idea 4 — Diameter/radius cap instead of cell-count cap (corridor-aware shape)  ★ targets the corridor pathology directly

**(1) Name:** `LORR_HM_CLUSTER_RADIUS` (uint cells, default 0 = use cell-count cap).

**(2) Code location:** the cap test `heuristic_matrix.cpp:315` & `:320`. Replace
(or AND-combine with) the `size < cluster_size` test by a **BFS-radius cap**: stop
adding a neighbor once its grow-depth from the seed exceeds `radius`. This needs
the c2r depth that the sibling within-file (A1) already proposes to record during
grow — so the two SHARE the `c2r[pos] = c2r[parent]+1` write. Cap becomes
`c2r[npos] <= radius` instead of (or in addition to) the count test.

**(3) Mechanism.** A cell-count cap of 16 produces diameter-6 blobs in the open
but diameter-15 strings in 1-wide corridors (defect #3). A *radius* cap of R
bounds `diam ≤ 2R` **regardless of local width** — in a corridor it simply makes a
shorter (≤2R-long) cluster instead of a long string. This caps the WORST-CASE
`block_dist` slack uniformly (`diam(A)+diam(B) ≤ 4R`), which is exactly the term
the bound says drives the underestimate. It directly fixes the place where
wall-collapse is most damaging (corridors), at the cost of more clusters there
(smaller clusters in corridors = more partitions = more memory in corridors, which
is the RIGHT place to spend it, echoing var-res Idea 4 from the sibling file but as
a SHAPE cap not an openness heuristic).

A hybrid `min(count_cap, radius_cap)` is the safe form: open regions stay
count-capped (blobs already compact), corridors get radius-capped (shorter
strings). This is strictly ≤ the current diameter everywhere.

**(4) Cost.** Build: identical grow cost (the c2r write is already needed for the
within-c2r idea; here it gates the cap). Memory: radius-capped corridors produce
MORE clusters than count-capped (a long corridor splits into ⌈len/2R⌉ pieces) →
N rises → `block_dist` triangle grows. This is the only idea here with a memory
cost. Quantify before shipping: if corridors are ~30% of iron's 2.2M cells and R=4
(diam≤8) splits them ~2× finer than count16, N could rise ~15-30% → from 21 GB
(cluster16) toward ~30 GB — still well within 128 GB. Hotpath: **zero**.

**(5) Risk + gate.** Risk: N-blowup if R is set too small in a maze-like region;
bounded by the `cluster_size` count cap in the hybrid form (a cluster never exceeds
`cluster_size` cells even if radius would allow more). Gate `LORR_HM_CLUSTER_RADIUS=R`
(default 0 = disabled = today's pure count cap), combine with `LORR_HM_CLUSTER_PDB`.
iron-only. parse_positive_uint_env.

**(6) Confidence it raises iron score: 6/10.** Directly bounds the diameter term
the theory implicates, and it targets corridors specifically (where finer provably
helps). Lower than Ideas 1/3 because it COSTS memory (the others are free) and adds
a tunable (R); its win over a plain smaller `cluster_size` (which the sibling
sweep already tests) is the *shape* benefit of capping diameter rather than count —
real but smaller than the grow-order fixes. Best used stacked: radius cap +
compact grow + interior seed.

---

## Idea 5 — Post-pass fragment merge: absorb tiny (≤2-cell) singleton clusters into their best neighbor  ★ cheap cleanup, modest upside

**(1) Name:** `LORR_HM_CLUSTER_MERGE_TINY` (uint min_size, default 0 = off).

**(2) Code location:** new post-pass after grow `heuristic_matrix.cpp:339`. Scan
`block_cells`; for any cluster with `size <= min_size` (e.g. singletons /
2-cell fragments stranded by the FIFO order), reassign its cells to the adjacent
cluster with the smallest resulting diameter (or simply the adjacent cluster with
the fewest cells, to balance). Re-pack `cell_cluster_` ids to stay contiguous in
`[0, num_blocks_)`. `get()` unchanged.

**(3) Mechanism.** Raster-FIFO grow strands fragments: when a cluster fills its cap
mid-corridor, the 1-2 cells just past the cap become orphan seeds → tiny clusters.
Tiny clusters are pure overhead: they ADD to N (memory, build O(N²) aggregation)
without improving the gradient (a 1-cell cluster's `block_dist` row is just that
cell's distances — redundant with its neighbor's). Merging them into a coherent
neighbor REDUCES N (frees memory/build budget to spend on `cluster_size`) and
removes degenerate partition boundaries. Net: same or finer effective resolution
at lower N → can afford a smaller `cluster_size` elsewhere.

**(4) Cost.** Build: one O(N) scan + O(fragments · neighbor-degree) reassignment +
O(F) id re-pack. Trivial. Memory: REDUCES `block_dist` (smaller N). Hotpath:
**zero**. Complexity: ~40 lines (adjacency from `cell_cluster_` of 4-neighbors).

**(5) Risk + gate.** Risk: merging can PUSH a neighbor over `cluster_size` →
raises that cluster's diameter (defeats the purpose). Mitigate: only merge a
fragment if the target cluster stays ≤ `cluster_size` after; else leave the
fragment (it is rare and harmless). Gate `LORR_HM_CLUSTER_MERGE_TINY=K` (default
0). iron-only. parse_positive_uint_env.

**(6) Confidence it raises iron score: 4/10.** Real but second-order: it cleans up
degenerate clusters and frees a little N, but the count of true singletons on iron
is probably small (most cells have free neighbors). Its value is mostly as a
build/memory tidy that lets `cluster_size` go one step finer — overlaps the
sibling sweep. Lowest of the five; ship only if Ideas 1-4 leave visible fragment
noise in the partition histogram.

---

## Idea 6 — Recursive-bisection partitioning is DOMINATED here (negative result, documented to save the next agent)

**(1) Name:** balanced recursive graph bisection (REJECTED on cost analysis).

**(2/3) Why it loses.** Recursive bisection (repeatedly split the free-cell graph
along a min-cut/balanced cut until pieces ≤ `cluster_size`) produces beautifully
balanced, low-diameter clusters — BUT a graph bisection on F=2.2M cells down to
size-16 leaves is `O(F log(F/size))` *cut* computations, each a min-cut or
spectral step (expensive: spectral needs an eigenvector of a 2.2M-node Laplacian;
flow-based min-cut is super-linear). That is minutes-to-hours of preprocess on
iron — blows the 30-min budget on the PARTITION alone, before the `block_dist`
build (already 434 s) even starts. Lloyd (Idea 3) gets ~the same compactness for
P·O(F) ≈ a couple seconds. **Bisection's quality edge over Lloyd is small and its
cost is 100-1000×.** Strictly dominated by Idea 3 on the cost/quality frontier.

**(7) Confidence it raises iron score: 2/10** (would help shape, but un-shippable
on the preprocess budget). Listed so iteration N+1 does not re-propose it; if a
faster bisection (e.g. the linear-time "balanced graph partitioning by recursive
geometric splits" — just bisect the bounding box recursively, NO min-cut) is
wanted, that degenerates to geometric blocks, which is exactly the bs4 baseline we
already beat conceptually with wall-respecting clusters. So: skip bisection.

---

## Ranking (best first)

1. **Idea 1 — Centroid-frontier compact grow** (conf 7): zero memory, negligible
   build cost, zero hotpath; directly minimizes diameter → tightens `block_dist`
   via the proven finer-MOVES lever. Highest expected value, cleanest port.
2. **Idea 3 — Lloyd centroidal relaxation, P=1-2** (conf 7): theoretically the best
   diameter-minimizer (CVT optimum); cost is only P extra O(F) sweeps (<1 s).
   Stack ON TOP of Idea 1 if the shape lever proves out. Soft-cap variant keeps it
   simple.
3. **Idea 2 — Interior-first seeding** (conf 6): corner→center seed is an
   unambiguous diameter win and the natural partner to Idea 1 (ship together).
4. **Idea 4 — Radius/diameter cap (hybrid with count cap)** (conf 6): the only
   idea that bounds worst-case diameter uniformly and targets corridors directly;
   costs some memory (N rises in corridors — the right place to spend it).
5. **Idea 5 — Tiny-fragment merge** (conf 4): cheap cleanup, reduces N/build,
   removes degenerate partitions; second-order, ship if fragments are visible.
6. **Idea 6 — Recursive bisection** (conf 2): REJECTED, preprocess-budget killer;
   documented to prevent rework — Lloyd dominates it.

**Shared enabler across 1/2/3:** all three are *zero-hotpath, near-zero-memory,
near-zero-build* shape fixes — they change only the partition, leaving
`cell_cluster_` + triangular `block_dist_` + `get()` byte-identical, so they carry
no regression risk to the validated bs4/cluster16 numbers and A/B cleanly behind
default-off flags. **The package "interior seed (2) + compact grow (1) + 1 Lloyd
pass (3)" is the recommended first experiment** — together they should drive mean
cluster diameter down substantially at the SAME N as cluster16, which by the
`diam(A)+diam(B)` bound tightens `block_dist` everywhere wall-collapse currently
inflates the slack. If the finer-MOVES law holds (it gave +36% on cell-count),
diameter reduction at fixed N is the same lever pulled for free.
