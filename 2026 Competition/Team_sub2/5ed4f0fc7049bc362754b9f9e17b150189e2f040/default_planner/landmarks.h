// Session 14: ALT (A* with Landmarks and Triangle inequality) heuristic.
//
// Picks L well-spread landmarks at init time and BFS-distances each one
// to every map cell. At query time:
//     h(u, v) = max_L |d(L, u) - d(L, v)|
// is admissible by triangle inequality and is typically 2-5× tighter
// than Manhattan on obstacle-heavy maps.
//
// Use case in this codebase: the task scheduler's task_cost_exact calls
// get_h(env, src, tgt). On is_large_map maps get_h returns Manhattan,
// which mis-ranks tasks behind walls (orz, iron). With landmarks loaded,
// heuristics.cpp uses max(Manhattan, landmark_h) so the scheduler sees
// a better signal without changing its top-K shape.
//
// Memory: L * V * sizeof(uint16). For orz (978K cells, L=20) ~39MB.
// For iron (3.4M, L=20) ~136MB. Init cost: L * BFS_cost. ~hundreds of ms.

#ifndef LANDMARKS_H
#define LANDMARKS_H

#include "SharedEnv.h"

namespace DefaultPlanner {
namespace landmarks {

// Build landmark distance tables for this map. Idempotent — second call
// with the same env->map_name is a no-op. Pass num_landmarks <= 0 to
// disable. Selection uses farthest-first from a deterministic seed.
void init(const SharedEnvironment* env, int num_landmarks);

// Session 15 attempted an init_far_from_walls() variant (restrict
// candidates to top quartile by BFS-distance to nearest wall, then
// farthest-first). Tested on orz with L=40: 392, 399, 399 vs regular
// L=40 393, 394, 403 — noise, no improvement. Removed.

// Lower-bound distance from src to tgt. Returns 0 if no landmarks
// loaded or if cells are unreachable from all landmarks.
int h(int src, int tgt);

// True iff init() has loaded landmarks for the current map.
bool available();

}  // namespace landmarks
}  // namespace DefaultPlanner

#endif  // LANDMARKS_H
