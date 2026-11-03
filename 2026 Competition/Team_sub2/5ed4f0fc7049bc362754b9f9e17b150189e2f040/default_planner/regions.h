// Session 18: hierarchical region-decomposed heuristic.
//
// Partitions the map into a grid of square regions, picks a centroid per
// region (free cell closest to region centre), then BFS-computes
// distances between every centroid pair. At query time:
//
//   h(src, tgt) = max(0,
//                     region_dist(R_src, R_tgt)
//                     - dist_to_centroid(src)
//                     - dist_to_centroid(tgt))
//
// Admissible by triangle inequality: true distance ≥ centroid-to-centroid
// distance minus the two intra-region detours. On obstacle-heavy maps
// (orz) or very large open maps (iron) where Manhattan ignores walls,
// this gives the planner a tight lower bound at O(1) query cost.
//
// Memory: O(L^2) for region_dists + O(V) for dist_to_centroid + O(V) for
// region_of_cell. For iron (3.4M cells, region_side=128, L=~210):
//   region_dists  : 210^2 * 2B   = 88 KB
//   dist_to_centroid : 3.4M * 2B = 7 MB
//   region_of_cell   : 3.4M * 2B = 7 MB
// Vastly cheaper than ALT's 272 MB.

#ifndef REGIONS_H
#define REGIONS_H

#include "SharedEnv.h"

namespace DefaultPlanner {
namespace regions {

// Build the region grid + distance tables. Idempotent — second call with
// same env->map_name is a no-op. region_side picks the partition
// granularity in cells (e.g. 128 = 128x128 regions). Smaller side =
// more regions = tighter heuristic but more init/memory cost.
void init(const SharedEnvironment* env, int region_side);

// Lower-bound distance from src to tgt. Returns 0 if regions disabled,
// cells out of range, or if src/tgt are in the same region (caller
// should fall back to manhattan/landmark for intra-region).
int h(int src, int tgt);

// True iff init() has loaded data for the current map.
bool available();

}  // namespace regions
}  // namespace DefaultPlanner

#endif  // REGIONS_H
