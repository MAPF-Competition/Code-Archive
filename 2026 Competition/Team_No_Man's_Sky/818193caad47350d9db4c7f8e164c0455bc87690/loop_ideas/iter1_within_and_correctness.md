# iter1 — ClusterPDB within-cluster accuracy + correctness audit

Goal: maximize `finished tasks` on IRON_HARVEST (10000 ticks) via the ClusterPDB
heuristic distance matrix (`LORR_HM_CLUSTER_PDB=1`).

Source of truth = code. All claims below traced to function bodies in
`solution/src/environment/heuristic_matrix.{cpp,hpp}`, `position.cpp`, `map.cpp`,
`graph.cpp`, `config.{cpp,hpp}`. Comments/todo.md were NOT trusted for behavior.

---

## BUGS

### No crash-class or out-of-bounds bug found in the ClusterPDB path.

I adversarially audited the full ClusterPDB construct→get() chain for the failure
modes named in the brief (kNoCluster leak, double-assign, off-by-one cap, free-set
mismatch, OOB index). **All of them are provably absent in the current code.** The
trace is below so a reviewer can re-verify rather than trust this text. The two
"findings" worth flagging are not crashes but **silent-degradation / missing-safety**
issues (B1, B2); they are real but lower severity than a memory bug.

---

### B1 — `cell_cluster_` is sized `matrix_size_` but rows beyond `rows*cols` are never written; harmless today, but the within-cluster guarantee rests on an *unenforced* invariant. (severity: LOW, confidence it's a real *bug*: 2/10 — it's a latent fragility, not a present defect)

- File: `heuristic_matrix.cpp:302` (`cell_cluster_.assign(matrix_size_, kNoCluster)`),
  read in `heuristic_matrix.hpp:163` (`b_src = cell_cluster_[source_pos]; b_tgt = cell_cluster_[target_pos]`).
- Mechanism: `get()` indexes `cell_cluster_[source_pos]` and `cell_cluster_[target_pos]`.
  If either pos were a **wall** (kNoCluster = `UINT32_MAX`), the subsequent
  `block_dist_[block_dist_index(b_src,b_tgt)]` would index with `lo=...UINT32_MAX...`
  → `block_dist_index` does `static_cast<size_t>(lo)*num_blocks_ - ...` → astronomically
  out of bounds → segfault/garbage. **This does NOT happen today** because:
  - `source_pos = graph_->get_pos(source_node).get_pos()` and graph nodes exist only
    for free cells (`graph.cpp` builds `pos_to_node`/`node_to_pos` over valid cells), so
    `source_pos` is always free → has a cluster.
  - `target_pos` is always a task target / goal cell. `verify_agents_tasks_connected`
    (`heuristic_matrix.cpp:1711`, called once at `planner_dispatch.cpp:1140`) plus the
    fact that targets come from `env.task_pool` ensure targets are free reachable cells.
  - So in practice `b_src`/`b_tgt` are never kNoCluster. Not a live bug.
- Why I still flag it: the safety net is *only* the runtime ASSERTs, and `ASSERT`
  compiles to `(false)` (no-op) unless `ENABLE_ASSERT` is defined (`utils/assert.hpp:16/22`).
  `ENABLE_ASSERT` defaults ON in `CMakeLists.txt:82` and `compile.sh:29`, so the standard
  bench build is protected — **but a stripped submission build with asserts off has zero
  guard**: a single malformed target (wall/oob pos) would index `cell_cluster_` with a
  wall value (kNoCluster) and `block_dist_` out of bounds → undefined behavior, not a
  clean fallback. The geometric-block path is *also* unguarded but its index math
  (`br1/block_size_`) saturates to in-range block ids, so it degrades to a wrong-but-bounded
  read; the cluster path degrades to an **unbounded** read because kNoCluster=UINT32_MAX.
- Concrete fix (cheap, defensive, no perf cost on the happy path): in the cluster branch
  of `get()`, guard the lookup:
  ```cpp
  if (cluster_mode_) {
      b_src = cell_cluster_[source_pos];
      b_tgt = cell_cluster_[target_pos];
      if (b_src >= num_blocks_ || b_tgt >= num_blocks_) {
          return manhattan;   // wall/oob pos → manhattan fallback, never index block_dist_
      }
  }
  ```
  (kNoCluster = UINT32_MAX ≥ num_blocks_ catches it; a valid cluster id is always
  `< num_blocks_`.) This makes the cluster path as crash-safe as the kInvalidDist path.
- Impact on iron score: none expected (the branch never triggers on well-formed iron).
  Value is robustness for the submission build / malformed-scenario hardening.

---

### B2 — `validate_blockpdb_against_exact` is silently a no-op for clusters; there is currently **no** correctness check that cluster `get()` is right. (severity: MEDIUM for *development confidence*, not for runtime; confidence it's a real gap: 9/10)

- File: `heuristic_matrix.cpp:486` (`if (!cluster_mode_) run_block_pdb_diagnostics(...)`),
  and `heuristic_matrix.cpp:777-937` (`validate_blockpdb_against_exact`), which rebuilds
  `block_cells` GEOMETRICALLY (`bid = (r/block_size_)*num_block_cols_ + c/block_size_`,
  line 794) — wrong for cluster mode, and `num_block_cols_==0` in cluster mode (line 342)
  so the formula divides into a degenerate grid. Also `init_hm` only ever constructs the
  validation BlockPDB without setting cluster mode (line 1700), and the validate harness
  is only invoked when the global kind is Precomputed (line 1695), which never holds for iron.
- Mechanism: there is **zero** automated check that ClusterPDB's `get()` returns sane
  numbers. The geometric BlockPDB path was validated on random (todo §1.1-RESULT: `pdb>exact=0,
  pdb>grid=0`), but ClusterPDB reuses the *same* `block_dist_` build and triangular index —
  except partitioning is via `cell_cluster_`. A regression in cluster partition/index would
  pass unnoticed: it would just silently produce a worse heuristic → fewer finished tasks,
  with no anomaly printed.
- Concrete fix: add a `cell_cluster_`-aware validation so we can sanity-check cluster `get()`
  on random maps (where Precomputed exists, `LORR_HM_FORCE_BLOCKPDB=1 LORR_HM_CLUSTER_PDB=1
  LORR_HM_BLOCKPDB_VALIDATE=1`). Minimal change:
  1. Persist the cluster partition for validation. Either store `block_cells` as a member at
     construction (cheap on random; on iron it is large but validation is never run on iron),
     or rebuild it inside validate from `cell_cluster_`:
     ```cpp
     std::vector<std::vector<uint32_t>> block_cells(num_blocks_);
     if (cluster_mode_) {
         for (uint32_t pos = 1; pos < matrix_size_; pos++) {
             if (!map.is_free(pos)) continue;
             block_cells[cell_cluster_[pos]].push_back(pos);   // cluster-correct
         }
     } else {
         /* existing geometric formula */
     }
     ```
  2. Gate `run_block_pdb_diagnostics` / validate to use this partition. The per-pair grid
     BFS, exact-HM compare, and `BlockPdbGapStats` invariant (`pdb ≤ grid ≤ exact`) are
     partition-agnostic and work unchanged once `block_cells` is cluster-correct.
  3. In `init_hm` (line 1700), build the validation BlockPDB with the same cluster config as
     the live one so the comparison is apples-to-apples.
- Impact: no runtime score change; gives us the ability to catch cluster-index/partition
  regressions and to *measure* the within-cluster manhattan error directly (it shows up as
  `aggregation_gap` + a within-cluster term), which de-risks every idea in section A below.

---

### Verified-NOT-bugs (traced end-to-end; do not re-investigate)

1. **Every free cell gets a cluster id (no kNoCluster leak).** `heuristic_matrix.cpp:306-339`.
   The outer `for (seed=1; seed<matrix_size_; seed++)` visits every pos. Any free cell still
   `== kNoCluster` becomes a fresh seed (307-314). A cell is assigned `cell_cluster_[npos]=cid`
   *at the moment it is pushed* to `grow_q` (329-332) — never pushed before assignment. The
   queue-drain at 336-338 only clears leftover *already-assigned* cells; it cannot leave a
   cell unassigned. An isolated singleton (4 wall neighbors) becomes its own 1-cell cluster as
   a seed. → every free cell ends with a valid cid in `[0, num_blocks_)`. Confidence 10/10.

2. **No double-assignment / double-count.** A cell is pushed only after the
   `cell_cluster_[npos] == kNoCluster` check immediately followed by assignment (329-330),
   so it cannot be claimed by two clusters or pushed twice. Confidence 10/10.

3. **Cap is not off-by-one; clusters never exceed `cluster_size`.** `block_cells[cid].size() <
   cluster_size` gates both the while-loop (315) and the neighbor for-loop (320); each push is
   conditional on `size < cluster_size`, so size reaches at most `cluster_size`. `cluster_size`
   is clamped `max(2u, ...)` (300). Confidence 10/10.

4. **`pos_to_row_` (built from `Position(pos,0).is_valid()`) and `cell_cluster_` (built from
   `map.is_free(pos)`) cover the SAME free-cell set — no mismatch.** `Position::is_valid()`
   (`position.cpp:46-50`) = `row<rows && col<cols && map.is_free(get_pos())`. For any
   `pos in [1, rows*cols]` (the loop range, since `matrix_size_ = get_size() = rows*cols+1`)
   the row/col bounds always hold, so `is_valid()` ≡ `map.is_free(pos)`. The two free-sets are
   identical. The brief's hypothesized "kNoCluster leaks into a pos that pos_to_row_ thinks is
   free" cannot occur. Confidence 9/10.

5. **Triangular index does not overflow.** `block_dist_index` (`heuristic_matrix.hpp:407-413`)
   uses `static_cast<std::size_t>` (64-bit) before multiplying; `block_dist_.assign` takes a
   `uint64_t` count (`block_dist_entries`, cpp:369-384). iron cluster16 ≈ 146737 clusters →
   ~1.08e10 entries fits size_t. Confidence 9/10.

6. **Cross-cluster `kInvalidDist` → manhattan fallback is benign on iron.** `get()` returns
   manhattan when `block_dist == kInvalidDist` (`heuristic_matrix.hpp:179-184`). That only
   happens for cross-physical-component pairs. `verify_agents_tasks_connected`
   (`heuristic_matrix.cpp:1764/1786`, ASSERT 200/201) aborts the run if any agent or task
   sits in a foreign component — and `ENABLE_ASSERT` is ON in the bench build
   (`CMakeLists.txt:82`, `compile.sh:29`). So on a well-formed iron scenario, no agent ever
   queries a cross-component target; the manhattan-across-components branch is dead. (Caveat:
   if asserts are stripped in a submission build, a cross-component query would return a
   meaningless manhattan; see B1 for the defensive guard.) Confidence 8/10.

7. **The c2r / representative within-block machinery described in todo.md §1.6–§1.10 was
   NEVER COMMITTED.** `git log` on `heuristic_matrix.cpp` shows the last HM change is
   `3f10826` ("configurable BlockPDB block_size"); no `block_rep_`/`c2r`/rep-to-rep symbols
   exist in the current `.cpp`/`.hpp` (grep returns only one *comment* at cpp:394 describing
   the rejected approach). Within-cluster `get()` today is **plain manhattan, wall-blind**
   (`heuristic_matrix.hpp:175-177`). So the §1.7 "within-block c2r fix" is NOT wired for
   clusters or blocks — it lives only in todo.md prose. This is the headroom section A exploits.
   Confidence 10/10.

---

## A) WITHIN-CLUSTER ACCURACY IDEAS

Recap of the exact code path (`heuristic_matrix.hpp:162-185`):
```cpp
b_src = cell_cluster_[source_pos];  b_tgt = cell_cluster_[target_pos];
if (!block_rotation_aware_) {
    if (b_src == b_tgt) return manhattan;                 // ← WITHIN-CLUSTER: wall-blind
    bd = block_dist_[block_dist_index(b_src,b_tgt)];
    if (bd == kInvalidDist) return manhattan;
    return max(manhattan, bd);                            // ← CROSS-CLUSTER
}
```
Within a cluster `get()` is plain `|dr|+|dc|`, ignoring walls. Quantifying the error:

**When within-cluster error is ~0:** a BFS-grown cluster is 4-connected through free cells,
so any two cluster cells have a free path. For *convex* / blob-shaped clusters the manhattan
and path distance coincide → error 0. With `cluster_size=25` the worst manhattan span is
small (a 25-cell blob has diameter ~7), so the absolute error is bounded by a few cells.

**When it is NOT ~0 (the pathology):** the BFS-grow does not enforce convexity — growth order
is raster-seed FIFO, so a cluster can wrap around a thin wall finger ("U" / "C" shape). Two
cells on opposite arms of the U are manhattan-adjacent (e.g. dr=2,dc=0 → manhattan 2) but
path-far (must go around the wall → true dist 8-12). On iron's corridor structure this is the
*common* case, not the exception: clusters grown along an L-corridor bend put the two ends
1 cell apart in manhattan but the full corridor length apart by path. The error is then
`true_dist - manhattan`, which can approach `2*(cluster_size)` worst case. **This is exactly
the same wall-collapse the whole "smaller partition helps" lever is fighting (handoff: bs6→bs4
= +36%), but it is currently UNADDRESSED inside a cluster.** Smaller `cluster_size` shrinks it
(fewer cells → smaller wrap), which is why cluster16 (97% of bs4) is *close* but the brief's
data shows finer always wins.

### A1 (TOP PICK) — per-cluster cell-to-representative (c2r) within-cluster estimate. Confidence 8/10 it helps; cheap; admissible.

- Idea: pick one representative cell per cluster (the seed is the natural, free choice — it's
  the first cell, already known). During the cluster's BFS-grow, record the BFS depth of each
  cell from the seed: `c2r[pos] = grow-distance(seed → pos)` (this is a *within-cluster*,
  wall-respecting path distance because grow only steps to free 4-neighbors). Store `c2r` as a
  `std::vector<uint16_t>` sized `matrix_size_` (iron: 3.4M × 2B ≈ 6.6 MiB — negligible vs the
  ~21 GB block_dist).
- Within-cluster `get()` becomes:
  ```cpp
  if (b_src == b_tgt) {
      const uint32_t within = (c2r[source_pos] > c2r[target_pos])
                              ? c2r[source_pos] - c2r[target_pos]
                              : c2r[target_pos] - c2r[source_pos];
      return manhattan > within ? manhattan : within;   // max → admissible, wall-aware
  }
  ```
  `|c2r[s] - c2r[t]|` is a triangle-inequality lower bound on the true s→t path distance
  (both measured from the same seed), and `max(manhattan, |c2r diff|)` is still admissible
  (never overestimates) — critical, because the handoff/todo is emphatic that this planner
  (EPIBTX, greedy PIBT ranker) *regresses on any overestimate* (todo §1.10, §1.11-RESULT:
  rotation overestimate → −23..−35%). `|c2r diff|` only *raises* the within estimate toward
  the truth for U/C-wrapped clusters, exactly where plain manhattan under-reads. todo §1.7-RESULT
  reports this technique cut within-block error 6.8%→2.3% (rand) / 24.6%→4.0% (maze) when it
  was prototyped for *blocks* — and it was then dropped uncommitted. Re-wiring it for clusters
  is the highest-confidence within improvement.
- BUT note the asymmetry: `|c2r[s]-c2r[t]|` is a *lower* bound and can still under-read when s
  and t are on opposite arms equidistant from the seed (both c2r≈d → diff≈0 though path≈2d).
  A tighter (still admissible? NO — `c2r[s]+c2r[t]` overestimates via the seed detour) variant
  is rejected: `c2r[s]+c2r[t]` routes through the seed and overestimates → forbidden for this
  planner. So stick with `max(manhattan, |c2r diff|)`. It strictly dominates today's plain
  manhattan and never overestimates → it can only help or no-op the greedy ranker.
- Build cost: zero extra passes — `c2r[npos] = c2r[pos] + 1` is recorded at the push site
  inside the existing grow loop (the seed's grow IS a BFS, so depth is free). The only change
  is one `c2r` array + one write per cell during grow.
- Memory: +matrix_size_×2B (iron ≈ 6.6 MiB). Within budget by 3 orders of magnitude.
- Complexity: O(1) extra in `get()` (two array reads + abs); O(F) extra space; O(0) extra build.
- Gate it default-off behind the existing cluster flag plus a sub-flag (e.g.
  `LORR_HM_CLUSTER_C2R_WITHIN`, default false) so it's reversible and A/B-able, per the
  project's reversible/default-off rule.

### A2 — make `c2r` double as a tighter CROSS-cluster bound (stretch; lower confidence 5/10).

- Once `c2r` exists, the cross path can also tighten: `block_dist_[A][B]` is `min` over the
  *cell pairs that realized the min*, i.e. the closest boundary cells of A and B. For a
  specific (s,t), the true distance is ≥ `bd_seedpair`-style corrections. A safe admissible
  refinement: `max(manhattan, block_dist[A][B] - c2r[s] - c2r[t])` is a *looser* lower bound
  (triangle from the seeds) and would only *lower* the estimate — wrong direction, hurts. So
  the *additive* `+c2r` corrections that todo §1.6 tried are overestimating and rejected for
  this planner. Net: c2r helps WITHIN (A1) but does NOT safely help CROSS here. Document as a
  dead-end to avoid a future agent re-deriving the rejected §1.6 additive correction.

### A3 — shape the clusters to be convex (reduce the pathology at the source). Confidence 6/10.

- Root-cause alternative to A1: the within error exists because BFS-grow produces non-convex
  (U/C) clusters. A growth policy that prefers compact/centroidal clusters (e.g. cap by
  bounding-box area, or seed from a coarse grid so clusters stay blob-like) would shrink the
  manhattan-vs-path gap directly, making the wall-blind within estimate accurate again.
  todo §"СЛЕДУЮЩИЕ ШАГИ"·4 already flags "farthest-point / centroidal / recursive-bisection"
  seeds. This is more invasive than A1 and harder to keep cheap, so A1 (accept current shapes,
  fix the estimate) is the better first move; A3 is the follow-up if A1's residual is still big.

---

## Ranked recommendation

1. **A1 — per-cluster c2r `max(manhattan, |c2r[s]-c2r[t]|)` within-cluster** (default-off
   sub-flag). Cheap (≈6.6 MiB, zero extra build pass), admissible (safe for EPIBTX's greedy
   ranker), and it targets the one within-cluster term that is currently wall-blind. Proven
   ~6.8%→2.3% within-error reduction when prototyped for blocks (todo §1.7), then dropped
   uncommitted — re-wire it for clusters.
2. **B2 — cluster-aware `validate_blockpdb_against_exact`** so A1 (and cluster correctness
   generally) is measurable on random before any iron run. De-risks everything else.
3. **B1 — defensive `b_src/b_tgt >= num_blocks_ → manhattan` guard** in the cluster `get()`
   branch. Pure robustness for asserts-off builds; no score effect.

Everything else from the brief's bug list (kNoCluster leak, double-assign, cap off-by-one,
free-set mismatch, OOB index) is **verified absent** — see "Verified-NOT-bugs". Do not
re-investigate those.
