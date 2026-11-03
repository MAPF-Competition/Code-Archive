# iter1 — MEMORY → PARTITIONS efficiency (iron, ClusterPDB)

Lens: fit MORE useful partitions (finer resolution) into the 128 GB budget, or
spend the budget smarter. The proven lever (handoff + todo.md §286): **finer
partitioning monotonically raises iron score** (bs6 13146 → bs5 15818 → bs4
17834, zero_task 18.8→7.0%). So every idea below is judged by: how many USEFUL
partitions does it unlock within 128 GB, and does the monotone trend predict a win.

## Verified code facts (read, not from comments)

- **Memory of the matrix** = `num_blocks·(num_blocks+1)/2 · 2 bytes`. Triangular
  storage confirmed (`heuristic_matrix.cpp:369-371`, `block_dist_index` in
  `.hpp:407-413` with `size_t` arithmetic — safe past uint32 for N≈215k).
- **`get()` cluster branch** (`.hpp:158-208`): `b_src = cell_cluster_[source_pos]`,
  `b_tgt = cell_cluster_[target_pos]` (two O(1) array loads into a
  `matrix_size_`-sized `uint32_t` vector, iron 13 MiB), then
  `if (b_src==b_tgt) return manhattan; else return max(manhattan, block_dist_[idx])`.
  Within-partition is **pure manhattan (wall-blind)**.
- **Cluster build** (`.cpp:296-343`): BFS-grow from raster-order seeds, capped at
  `cluster_size` cells, 4-connected over free cells. ALL clusters are non-empty
  (≈ F/cluster_size of them). Geometric blocks waste ~36% as empty (iron 215100
  blocks but only ~137k non-empty per handoff).
- **block_dist build** (`.cpp:395-476`): for each partition A, ONE multi-source
  walls-only BFS over the whole map (O(F) = 2.2M), then for every B≥A scan B's
  cells for the min. Cost = `O(num_blocks · F)` for the BFS sweeps PLUS
  `O(num_blocks² · avg_cells_per_block)` for the min-over-pairs aggregation.
- **u16 storage**, iron max dist ≤ map diameter ≈ 3712 (DISABLE guidance), ASSERT
  on overflow (`.cpp:422-423`). u16 has huge headroom (65535).
- iron ≈ 2.2M free cells; clusters: cluster16→146737 (~21 GB), the proven
  monotone-finer trend says cluster10/8/7 (more partitions) should score higher
  IF they fit and IF granularity is the only driver.

The central tension: **the min-over-pairs aggregation cost is O(num_blocks² · cells)**,
which at cluster7 (314k partitions) is ~314000² · 7 ≈ 6.9e11 inner ops on top of
314000 full-map BFS sweeps (6.9e11) — build-time, not memory, becomes the wall.
Every idea is scored against BOTH walls (128 GB AND ≤30 min preprocess).

---

## Idea 1 — Sparse near-pair matrix: store exact block_dist only for partition pairs within graph-radius R, manhattan-fallback for far pairs  ★ BEST

**(1) Name:** `LORR_HM_SPARSE_PDB` (sparse near-neighbour distance store).

**(2) Code location:**
- Build: new branch alongside the cluster build in `HeuristicMatrix` ctor
  (`heuristic_matrix.cpp:276-499`). Reuse the per-A multi-source BFS that already
  computes `dist_from_A[every cell]` (`.cpp:411-447`); instead of writing the full
  triangle, write only entries where the partition-to-partition distance ≤ R into a
  flat CSR-style adjacency (`std::vector<uint32_t> near_offsets_` size N+1,
  `std::vector<uint32_t> near_ids_`, `std::vector<uint16_t> near_dist_`).
- Hotpath: `get()` BlockPDB branch (`.hpp:173-185`) — replace the
  `block_dist_[block_dist_index(b_src,b_tgt)]` load with a lookup in the per-cluster
  sorted near-list (binary search over `near_ids_[near_offsets_[b_src] .. +1]` for
  `b_tgt`); miss → `return manhattan` (exactly today's cross-component fallback).

**(3) Mechanism + MEMORY MATH.** The full triangle stores a distance for EVERY
pair, but for distant open pairs `block_dist ≈ manhattan` already (walls only
collapse paths for NEARBY pairs across corridor mouths). So storing exact
block_dist only for pairs within graph-distance R and falling back to manhattan
for far pairs loses almost nothing where it matters.

Cost = `O(N · m)` where m = avg near-partitions per partition within radius R,
instead of `O(N²)`. Per stored entry: 4 B (near id) + 2 B (dist) = 6 B (CSR; the
offsets array is N+1 · 4 B, negligible). Memory ≈ `N · m · 6 B`.

iron estimate of m: a cluster of ~16 cells spans roughly a 4×4 corridor patch.
"Within graph-radius R" measured in *cells*; partitions reachable within R cells
≈ (free cells within R) / cluster_size. iron corridors are narrow (that is WHY
walls collapse): take R = 64 cells (covers a corridor neighbourhood where
wall-collapse is real; beyond ~64 cells manhattan and block_dist converge for
open pairs). Free cells within radius 64 in a corridor of width ~3–8 ≈ a few
thousand; with cluster_size 16 that is m ≈ 200–600 near-partitions. Take m = 400
as a working midpoint (must be measured — see risk).

Now the unlock: with the O(N·m) budget, pick cluster_size to hit ≤ 110 GB
(leave 18 GB for graph/agents/scratch):

| cluster_size | N (≈F/size) | dense triangle (N²/2·2B) | sparse N·400·6B |
|---|---|---|---|
| 16 | 146737 | 21 GB | **0.35 GB** |
| 8  | 275000 | 75 GB | 0.66 GB |
| 4  | 550000 | 300 GB (NO) | 1.3 GB |
| 3  | 733000 | 537 GB (NO) | 1.8 GB |
| **2** | **1100000** | 1.2 TB (NO) | **2.6 GB** |

Even at m = 2000 (pessimistic, very wide R), cluster_size 4 = 550000·2000·6B =
6.6 GB and cluster2 = 13 GB — both fit with room to spare. **Sparse storage
decouples memory from N²**, so the finest possible clustering (cluster2, the
hard floor since clusters need ≥2 cells per `.cpp:300`) becomes memory-feasible.

**(4) Finest partition count unlocked within 128 GB:** ~1.1M partitions
(cluster2) on memory grounds — vs the dense floor of 215100 (bs4) / ~275000
(cluster8). That is **4–7× finer** than anything tried. Per the monotone
"finer=better" law this is the single largest resolution jump available.

**(5) Build & hotpath cost.** Build: the BFS sweeps are unchanged
(`O(N·F)`), and they DOMINATE — at cluster2 N=1.1M sweeps × 2.2M cells = 2.4e12
BFS ops. **This is the real wall, not memory.** Mitigation: cap R during the
write phase so the per-A inner loop only touches partitions whose representative
cell has `dist_from_A ≤ R` (skip the rest), turning the aggregation from O(N²)
into O(N·m). But the N BFS *sweeps* themselves are still O(N·F). At ~30 cores
and ~1e9 cell-relaxations/s/core, 2.4e12 / 3e10 ≈ 80 s for cluster16, but
cluster2 (×7.5 partitions) ≈ 600 s — under the 30-min budget but tight. **Sweep
early-termination:** stop each BFS once it has expanded R cells in every
direction (a bounded BFS, frontier ≤ R-ball), making each sweep O(R-ball) not
O(F). With R=64 the R-ball is a few thousand cells → each sweep ~1e4 ops → N·1e4
= 1.1M·1e4 = 1.1e10 total ≈ <1 s. **Bounded-BFS makes even cluster2 cheap to
build.** Hotpath: one binary search over m≈400 sorted ids = ~9 comparisons,
vs today's single array load — measurably slower per call but still ns-scale;
gate-able and the navigation win should dwarf it.

**(6) Risk + gate.** Risk A: m could be larger than estimated in OPEN regions of
iron (where the R-ball holds many cells) → memory blows up there. Mitigation: cap
near-list length per partition (keep the R closest; beyond the cap, far pairs use
manhattan — which is exactly correct for open regions). Risk B: binary-search
hotpath cost. Both gated behind `LORR_HM_SPARSE_PDB=1` (default off) +
`LORR_HM_SPARSE_RADIUS` (cells, default 64) + reuse `LORR_HM_CLUSTER_SIZE`. iron-only
(BlockPDB is already iron-only). First experiment: measure actual m at
cluster16/R64 via a one-line cerr histogram before committing to finer.

**(7) Confidence it raises iron score: 7/10.** The monotone finer-trend is
strong and well-validated; sparse storage is the only lever that reaches
cluster≤4. Main uncertainty: whether far-pair manhattan-fallback degrades the
gradient enough to offset the finer near-field (handoff warns EPIBTX is
hypersensitive to HM perturbation — but here far pairs already ≈ manhattan, so
the perturbation is near-zero by construction). Highest expected value of all ideas.

---

## Idea 2 — cluster_size sweep to the memory frontier (cluster10 → cluster8 → cluster7)  ★ DO FIRST (cheapest)

**(1) Name:** finest-dense-cluster sweep (no new code, just `LORR_HM_CLUSTER_SIZE`).

**(2) Code location:** none — `cluster_pdb` + `cluster_size` already wired
(`config.cpp:436-437`, build `.cpp:296-343`). Pure A/B via env.

**(3) Mechanism + MEMORY MATH.** Clusters are all non-empty, so N = ceil(F /
cluster_size) exactly. Triangular bytes = `N·(N+1)/2 · 2 ≈ N²`:

| cluster_size | N (F=2.2M) | N²·... triangle | fits 128 GB? |
|---|---|---|---|
| 16 (tested 17259) | 146737 | 21 GB | yes |
| 10 | 220000 | 48 GB | yes |
| 8  | 275000 | 75 GB | yes |
| **7** | **314000** | **~99 GB** | yes (tight) |
| 6  | 366000 | 134 GB | **NO** |

So **cluster7 (~314000 partitions, ~99 GB) is the finest dense-cluster that fits**,
and it has MORE partitions than bs4 (215100, 46 GB) — the densest geometric option.
Per the monotone law, cluster7 > cluster8 > cluster10 > cluster16, and cluster7
should beat bs4 (more partitions AND wall-respecting).

**(4) Finest partition count unlocked:** 314000 (cluster7), ~46% finer than bs4.

**(5) Build & hotpath cost.** Hotpath identical to today (two array loads + one
triangle load). Build: N BFS sweeps × O(F) + O(N²·size) aggregation. cluster7 has
~46% more partitions than bs4 → build ~1.4× the bs4 434 s ≈ ~600 s, plus the
O(N²) aggregation at N=314000 is 314000²/2 · 7 ≈ 3.4e11 — within budget but the
build-time growth is the first thing to watch as size shrinks. (This is exactly
why Idea 1's bounded-BFS matters beyond cluster7.)

**(6) Risk + gate.** Risk: cluster7 at 99 GB + graph/agents/scratch may approach
the 128 GB eval ceiling (handoff notes bs4 92 GB was "near-OOM" historically;
99 GB triangle + ~13 MiB index + graph is the real concern). Mitigation: test
cluster8 (75 GB, safe) first; only push to cluster7 if cluster8 wins and RSS has
headroom. All via `LORR_HM_CLUSTER_PDB=1 LORR_HM_CLUSTER_SIZE=N`, default off.

**(7) Confidence it raises iron score: 7/10** (that cluster8 ≥ cluster16; the
monotone trend is robust). Lower for cluster7 specifically (6/10) due to the OOM
risk at 99 GB. This is the **fastest, lowest-risk** confirmation of the trend and
should run before Idea 1 to anchor the "dense-cluster best" baseline.

---

## Idea 3 — Two-level hierarchical PDB: fine clusters + exact intra-super-cluster, coarse super-cluster table for far pairs

**(1) Name:** `LORR_HM_HIER_PDB` (two-level coarse/fine PDB).

**(2) Code location:** new ctor branch + new `get()` sub-branch
(`.hpp:158-208`). Two partitionings: fine clusters C (target ~size 4–6) grouped
into super-clusters S (each S = a connected bundle of ~K fine clusters). Two
matrices: `super_dist_[S_a][S_b]` (dense, small N_S) and, per super-cluster, a
local fine-cluster distance block `fine_dist_S[c_i][c_j]` for clusters within or
adjacent to S.

**(3) Mechanism + MEMORY MATH.** For a near pair (same or adjacent super-cluster)
use the exact fine distance; for a far pair combine
`fine→border + super_dist + border→fine` (or just super_dist + manhattan inside
S, admissible). This cuts the N² blow-up: dense cost is only N_S² (coarse) +
Σ_S |C_in_S|² (block-diagonal fine), not N_fine².

Concretely: fine cluster_size 5 → N_fine = 440000; group K = 64 fine clusters per
super → N_S = 6875. Coarse table: 6875²/2 · 2 B = 47 MB. Fine block-diagonal:
N_S super-clusters × (64²/2 · 2 B) = 6875 · 4096 B = 28 MB. Add adjacency fine
blocks (each super stores fine-dist to clusters in neighbouring supers, ~×6
neighbours): ~170 MB. **Total ~0.25 GB for N_fine = 440000 partitions** — finer
than bs4 at <1% of bs4's memory.

**(4) Finest partition count unlocked:** N_fine 440000+ (cluster_size 5), bounded
by build-time not memory; could push fine size to 2–3 (1.1M) if the
block-diagonal stays sparse. Comparable resolution to Idea 1.

**(5) Build & hotpath cost.** Build: needs a fine→super assignment (a second
BFS-grow over clusters, cheap) + N_S coarse BFS sweeps (6875 sweeps × O(F) =
1.5e10, fast) + per-super local fine BFS (bounded to the super's cells, cheap).
**Build is far cheaper than dense cluster7** because the expensive O(N²)
aggregation is replaced by O(N_S²) + block-diagonal. Hotpath: more branches —
look up super of src/tgt, decide near vs far, combine — ~3–4 array loads + a
compare. Slower than today's single load; gate-able.

**(6) Risk + gate.** Risk A: the far-pair estimate `fine→border + super +
border→fine` can OVER-estimate if borders are chosen poorly → handoff shows
EPIBTX breaks on over-estimate (−66% in the rep-to-rep experiment). Must keep it
admissible: use `max(manhattan, super_dist)` for far pairs (never adds a
non-admissible term), accepting it is looser than Idea 1's exact near-store.
Risk B: implementation complexity (two partitionings, border bookkeeping) — the
heaviest port of the three. Gate `LORR_HM_HIER_PDB=1`, default off, iron-only.

**(7) Confidence it raises iron score: 5/10.** Strong on memory/build, but the
far-pair approximation is exactly the kind of HM perturbation EPIBTX punishes,
and it is strictly looser than Idea 1 (which keeps far pairs at clean manhattan
and near pairs exact). Idea 1 dominates it on accuracy for similar memory; this
is the fallback if Idea 1's sweep-cost or m-blowup proves unworkable.

---

## Idea 4 — Variable-resolution clustering: fine clusters in corridors (high wall-collapse), coarse in open regions

**(1) Name:** `LORR_HM_VARRES_PDB` (corridor-fine / open-coarse clustering).

**(2) Code location:** the cluster-grow loop (`.cpp:299-339`) — make the
per-seed `cluster_size` cap depend on local openness instead of a constant.
`cell_cluster_` and `get()` are unchanged (they already index by arbitrary
partition id).

**(3) Mechanism + MEMORY MATH.** The finer-is-better win comes from *corridors*
(where walls collapse the min-over-pairs and create ties). Open regions waste
partitions: there manhattan ≈ true distance regardless of granularity. So spend
the partition budget where it pays: cap cluster growth at e.g. 4 cells when the
seed's local free-neighbour degree is low (corridor) and 32+ cells in open
regions. Local openness = count of free cells in a 5×5 window around the seed
(cheap, one pass).

Memory: suppose 30% of iron's 2.2M cells are "corridor" (fine, size 4 → 165000
partitions) and 70% open (coarse, size 32 → 48000 partitions). N = 213000 ≈ bs4's
215100 → **same ~46 GB**, but the partitions are CONCENTRATED where they matter.
Equivalently, hold N fixed at the cluster8 budget (275000) but make the corridor
partitions as fine as cluster3 while open stays cluster32 — strictly more useful
resolution per byte than uniform clustering.

**(4) Finest partition count unlocked:** same N as uniform (memory-neutral), but
effective corridor resolution = cluster3–4 (the part that drives score) at the
memory cost of cluster16. Decouples "useful fineness" from total N.

**(5) Build & hotpath cost.** Build: + one O(F) openness pre-pass (5×5 window =
25·F = 55M ops, trivial). Same BFS sweeps / aggregation as uniform clustering at
the resulting N. Hotpath: identical to today's cluster mode (no extra branches —
the variable cap only affects which partition a cell lands in at build time).
**Zero hotpath cost** — the cleanest of all ideas on the hot path.

**(6) Risk + gate.** Risk: the openness threshold is a new tunable; a bad split
could under-resolve a corridor that the 5×5 window misclassifies (e.g. a wide
junction). Mitigation: conservative — only coarsen when openness is high with
margin; default to fine. Gate `LORR_HM_VARRES_PDB=1` +
`LORR_HM_VARRES_OPEN_SIZE` / `_CORRIDOR_SIZE`, default off. Stackable with Idea 1
(variable-res clusters as the partitioning, sparse near-store on top).

**(7) Confidence it raises iron score: 6/10.** The hypothesis (fineness only
matters in corridors) is well-supported by WHY finer wins (handoff: min-over-pairs
collapse around walls). Zero hotpath cost and memory-neutral make it low-risk to
try. Slightly behind the sweep/sparse ideas because it needs threshold tuning and
its upside vs uniform-cluster7 is unproven.

---

## Idea 5 — Asymmetric-quantization u16 reclaim is NOT worth it (negative result, documented to save the next agent)

**(1) Name:** quantize large distances to free bytes (REJECTED on analysis).

**(2/3) Why it fails the memory math.** The entries are ALREADY u16 and iron max
dist ≈ 3712 < 65535 (`.hpp:91-100`, ASSERT `.cpp:422`). To shrink per-entry you'd
go to u8 (max 255) which cannot hold 3712 → you'd need a non-linear quantization
(e.g. store `min(255, dist>>4)` for far, exact for near). But that only halves
memory (2 B→1 B), i.e. one cluster_size step (cluster7→ roughly cluster10-memory),
while INTRODUCING quantization error into the HM — exactly the perturbation EPIBTX
punishes (handoff: +1 L_turn cost = −9.6%). Idea 1's sparse store gets a 50–200×
memory reduction (not 2×) with ZERO error on near pairs and clean manhattan on far
pairs. **Quantization is strictly dominated.** Delta-from-manhattan storage has the
same problem: deltas are small for far pairs (where you'd save) but those are
exactly the pairs Idea 1 drops entirely for free.

**(7) Confidence it raises iron score: 1/10.** Listed only so the next iteration
does not re-derive it. The byte-level lever is the wrong axis; the partition-count
lever (Ideas 1/2/4) is where the score lives.

---

## Ranking (best first)

1. **Idea 1 — Sparse near-pair store** (conf 7): only lever reaching cluster≤4
   (~1.1M partitions) within memory; bounded-BFS build keeps it cheap; far pairs
   ≈ manhattan so near-zero HM perturbation. Highest expected value.
2. **Idea 2 — cluster_size sweep to cluster8/cluster7** (conf 7): zero new code,
   confirms the monotone trend at the dense-memory frontier (cluster7 = 314000
   partitions, finest dense option, > bs4). RUN FIRST as the anchor.
3. **Idea 4 — Variable-resolution clustering** (conf 6): memory-neutral, zero
   hotpath cost, concentrates partitions in corridors where fineness actually pays.
   Stacks with Idea 1.
4. **Idea 3 — Two-level hierarchical PDB** (conf 5): great memory/build, but
   far-pair approximation is looser than Idea 1 and risks EPIBTX over-estimate
   sensitivity. Fallback if Idea 1's m blows up.
5. **Idea 5 — Quantization** (conf 1): rejected; documented to prevent rework.

Build-time, not memory, is the real wall past cluster7 — Idea 1's **bounded-BFS
sweep** (stop each BFS at the R-ball) is the key enabler that makes ultra-fine
clustering both memory- AND time-feasible; it is the most important sub-mechanism
across all ideas.
