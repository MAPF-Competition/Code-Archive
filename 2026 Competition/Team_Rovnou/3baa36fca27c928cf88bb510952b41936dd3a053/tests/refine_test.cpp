// Unit test for the flow-aware destroy-repair parallel refine gates + reduce
// (refine.h, LORR_REFINE, default OFF) — the winner-class neighborhood
// destroy-repair layer (project_winner_core_lns / project_winner_parallel_racing
// "the prize = neighborhood destroy-repair"). The throughput VALUE is a dense
// iron A/B question, NOT unit-testable: the 2026-07-01 material gate showed the
// flow-aware FULL-ROLLOUT refine (restart racing) does not convert score gains
// to throughput on random (K8==K1, p=1.0 = the selection ceiling); the ONE
// untested cell is flow-aware DESTROY-REPAIR, and this layer IS that blind bet,
// default-OFF and A/B-revertible against the shipped 5.688.
//
// This test pins the CORRECTNESS + SAFETY contracts that make the layer
// revertible and incident-safe:
//   (1) R3 gate: LORR_REFINE default OFF => the eval box (no env) runs the
//       byte-identical incumbent path => the 5.688 submission is unaffected.
//   (2) NO-WORSE-THAN-BASE: pick_best returns -1 (keep incumbent) unless a
//       candidate is BOTH feasible AND strictly beats the base score. A refine
//       that could commit a worse/infeasible plan is the -42% LNS / invalid-
//       action failure mode; this makes the layer provably no-worse-than-base.
//   (3) best-of-K: among feasible strict-improvers the HIGHEST score wins,
//       lowest index breaking ties (deterministic reduce).
//   (4) knob plumbing: refine_k / refine_par_enabled / refine_threads honour
//       their env overrides and safe defaults.
//
// Standalone (no framework headers, like restart_racing_test): the gates and
// reduce are pure. Env-arm pattern (cached getenv => separate procs): no arg =>
// default OFF; "on" (LORR_REFINE=on) => enabled.
#include <cassert>
#include <cstdio>
#include <cstring>
#include <cmath>
#include <vector>

#include "../src/dp_fork/refine.h"

namespace Refine = DPFork::Refine;

int main(int argc, char** argv) {
    const bool on_arm = argc > 1 && std::strcmp(argv[1], "on") == 0;

    // (1) R3 gate: default OFF (regression-lock) / on-arm ON.
    if (on_arm) {
        assert(Refine::enabled() && "LORR_REFINE=on must enable");
    } else {
        assert(!Refine::enabled() &&
               "LORR_REFINE unset must be OFF (regression-lock: 5.688 unaffected)");
    }

    // (2)+(3) pick_best: no-worse-than-base + best-of-K.
    {
        // No candidate strictly beats the base => keep the incumbent (-1).
        const std::vector<Refine::RefineCandidate> c1 = {
            {90, true}, {100, true}, {80, false}};
        assert(Refine::pick_best(100, c1) == -1 &&
               "no strict-improver => keep base (no-worse-than-base)");

        // A feasible strict-improver exists => pick the highest.
        const std::vector<Refine::RefineCandidate> c2 = {
            {90, true}, {150, true}, {120, true}};
        assert(Refine::pick_best(100, c2) == 1 && "best feasible improver wins");

        // An infeasible high scorer is NEVER committed.
        const std::vector<Refine::RefineCandidate> c3 = {
            {999, false}, {120, true}};
        assert(Refine::pick_best(100, c3) == 1 &&
               "infeasible candidate never committed");

        // Ties among improvers: lowest index wins (deterministic).
        const std::vector<Refine::RefineCandidate> c4 = {
            {150, true}, {150, true}};
        assert(Refine::pick_best(100, c4) == 0 && "lowest index breaks ties");

        // No candidates => keep base.
        const std::vector<Refine::RefineCandidate> c5;
        assert(Refine::pick_best(100, c5) == -1 && "no candidates => keep base");
    }

    // (5) cells_conflict_free: the feasibility gate (vertex + swap), the
    //     incident-class guard that fills RefineCandidate.feasible.
    {
        // Parallel disjoint paths => conflict-free.
        assert(Refine::cells_conflict_free({{0, 1, 2}, {10, 11, 12}}) &&
               "parallel disjoint paths are conflict-free");
        // Vertex conflict: both agents on cell 5 at step 1.
        assert(!Refine::cells_conflict_free({{0, 5, 6}, {4, 5, 9}}) &&
               "two agents on one cell = vertex conflict");
        // Swap conflict: agent0 1->2 while agent1 2->1 across step 0->1.
        assert(!Refine::cells_conflict_free({{1, 2}, {2, 1}}) &&
               "agents exchanging cells = swap conflict");
        // Following into a just-vacated cell is ALLOWED (not a swap).
        assert(Refine::cells_conflict_free({{1, 2}, {0, 1}}) &&
               "following a vacated cell is allowed");
        // Stays are not swaps: agent0 stays on 3, agent1 stays on 4.
        assert(Refine::cells_conflict_free({{3, 3}, {4, 4}}) &&
               "parallel stays are conflict-free");
        // Undefined (-1) tail slots are ignored (deadline-truncated worker).
        assert(Refine::cells_conflict_free({{0, -1}, {5, -1}}) &&
               "undefined slots ignored");
        // Empty / single agent trivially feasible.
        assert(Refine::cells_conflict_free({}) && "empty plan feasible");
        assert(Refine::cells_conflict_free({{0, 1, 2, 3}}) &&
               "single agent feasible");
        // Ragged rows = malformed = infeasible.
        assert(!Refine::cells_conflict_free({{0, 1}, {2}}) &&
               "ragged plan rejected");
    }

    // (6) neighborhood_jitter: the destroy-repair operator (localized
    //     re-solve). Deterministic, class-preserving, neighborhood-scoped.
    {
        std::vector<double> base(20);
        for (int i = 0; i < 20; ++i) base[i] = i + 0.5;  // class i, fraction .5

        const auto a = Refine::neighborhood_jitter(base, 12345u, 4);
        const auto b = Refine::neighborhood_jitter(base, 12345u, 4);
        // determinism (R5): same seed => identical output.
        assert(a == b && "neighborhood_jitter is deterministic in seed");

        // Integer priority CLASS is preserved for every agent (semantics intact).
        for (int i = 0; i < 20; ++i)
            assert(std::floor(a[i]) == std::floor(base[i]) &&
                   "priority class preserved");

        // At most neighbor_size agents changed (localized destroy, not full).
        int changed = 0;
        for (int i = 0; i < 20; ++i)
            if (a[i] != base[i]) ++changed;
        assert(changed >= 1 && changed <= 4 &&
               "only the ~neighbor_size neighborhood is perturbed");

        // A different seed perturbs a (generally) different neighborhood.
        const auto c = Refine::neighborhood_jitter(base, 999u, 4);
        assert(c != a && "different seed => different candidate");

        // Empty base is a no-op (guard).
        assert(Refine::neighborhood_jitter({}, 1u, 4).empty());
    }

    // (4) knob plumbing (default arm only — the getenv reads are cached static).
    if (!on_arm) {
        assert(Refine::refine_k() == Refine::kMaxRefine && "default K == kMaxRefine");
        assert(!Refine::refine_par_enabled() && "default PAR off");
        assert(Refine::refine_threads() >= 1 && "threads >= 1");
        assert(Refine::refine_threads() <= Refine::refine_k() &&
               "threads clamped to K");
    }

    std::printf("refine_test (%s arm): OK\n", on_arm ? "on" : "off");
    return 0;
}
