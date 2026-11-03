#pragma once
// Exact per-endpoint distance fields for the scheduler (S1, SCHED_EXACT=1).
//
// On orz-scale maps (90000 < rows*cols < 2000000) the ALT oracle is only a
// lower bound and can misrank near-tied candidates. Task endpoints repeat
// across the cyclic task file, so one BFS field per endpoint (uint16 over
// compacted free cells) converges to exact O(1) lookups for every scoring
// query. Fields are built lazily under a per-tick build budget and a global
// memory budget; unbuilt endpoints fall back to DistOracle::dist meanwhile.
// Iron-scale maps are excluded: full fields there would need hundreds of GB
// (use SCHED_EXACT_TAILS with bidir_dist instead).
//
// sched-v7: compiled default for the orz/XL gate (500000 < cells < 2000000,
// orz-example_1800 at 978096 cells being the only tracked instance in that
// window) is SCHED_EXACT=1 with SCHED_FIELD_BUILDS_PER_TICK=150; everywhere
// else the defaults below are unchanged. An explicit env var always wins.
//
// Env knobs (read in initialize):
//   SCHED_EXACT                  activation, default off except orz/XL gate
//   SCHED_FIELD_MEM_MB           field cache memory budget, default 4096
//   SCHED_FIELD_BUILDS_PER_TICK  BFS builds/plan(), default 100 (150 orz/XL)

#include "SharedEnv.h"

namespace ExactDist {

// reads knobs; builds the free-cell compaction when activation applies
void initialize(SharedEnvironment* env);

// true when SCHED_EXACT=1 and the map is in the supported size range
bool active();

// eagerly builds the free-cell compaction (+ bidir scratch) for callers that
// will use bidir_dist on maps where active() is false (SCHED_EXACT_TAILS on
// iron-scale maps): the ~50-150ms build belongs in initialize()'s preprocess
// budget, not inside the first 20ms tail slice. Idempotent; the lazy build
// inside bidir_dist stays as a safety net.
void prepare(SharedEnvironment* env);

// refills the per-tick BFS build budget and arms the build deadline (call
// once per plan()): first-touch field builds are unpreemptible (~0.3-1ms
// each), so past `deadline` they stop and dist() answers via the ALT
// fallback — otherwise a full build budget could overshoot a small
// SCHED_TIME_CAP_MS several-fold during field warmup.
void begin_plan(TimePoint deadline);

// distance from `from` to `endpoint` via the endpoint's field — the grid is
// undirected, so dist(from, endpoint) = field_endpoint[from]. Falls back to
// DistOracle::dist while the field is unbuilt or budgets are exhausted;
// `exact_out` (optional) reports whether the returned value is exact.
int dist(SharedEnvironment* env, int from, int endpoint, bool* exact_out = nullptr);

// exact point-to-point distance via early-exit bidirectional BFS over the
// compacted free graph; returns -1 when `max_pop` expansions are exceeded
// before the meeting is proven optimal (or the pair is unreachable).
// On a cap miss, `approx_out` (optional) receives the best deterministic
// bound available: the cheapest meeting found so far (the length of a real
// path, an upper bound usually within one of optimal), else the proven
// frontier lower bound; -1 when nothing is known (non-free endpoints).
// Any bound b satisfies max(ALT, b) <= truth-or-real-path, so callers can
// uniformly take max(DistOracle::dist, approx) as the leg estimate.
// Used for SCHED_EXACT_TAILS on iron-scale maps.
int bidir_dist(SharedEnvironment* env, int a, int b, int max_pop,
               int* approx_out = nullptr);

// S1b one-shot ALT accuracy audit (SCHED_DIST_AUDIT=1): BFS ground truth vs
// DistOracle::dist on sampled (endpoint, free-cell) pairs; prints error and
// misranking stats to stderr, then returns. Cost is map-size-dependent (one
// ground-truth BFS is ~1ms on orz but tens of ms over iron's 2.2M free
// cells), so the ground-truth phase is time-boxed to ~150ms — fewer
// endpoints on huge maps rather than an unbounded bite out of the first
// tick's scheduler slice.
void audit(SharedEnvironment* env);

}
