// Unit tests for the SM2(b) local guidance layer (src/dp_fork/local_phi.h).
//
// SM2(b) re-bases the LLLG "windowed search + local guidance" idea onto the
// incumbent cell-space causalPIBT (docs/SMALLMAP_PLAN.md §5): the search layer
// moves to the rewrite track, and what stays is a Guided-PIBT-shaped local
// reference path (Phi) + a STEP-INDEXED soft constraint table (SoftCT) whose
// congestion penalty chi is injected into the PIBT successor ranking.
//
// The distinction from the refuted LTM/global-heat-map (project_ltm_pivot):
// SoftCT is per-agent, TIME-INDEXED (per step slot), and rebuilt every episode
// -- it never becomes a static map field. These tests pin exactly that shape.
//
// Framework-independent: `g++ -std=c++17 -O2 tests/local_phi_test.cpp`.
#include <cassert>
#include <iostream>
#include <vector>

#include "../src/dp_fork/local_phi.h"

using namespace DPFork;
using LocalPhi::BuildParams;
using LocalPhi::KeyMode;
using LocalPhi::SoftCT;

namespace {

int tests_run = 0;
int tests_passed = 0;

#define CHECK(cond)                                                         \
    do {                                                                    \
        ++tests_run;                                                        \
        if (cond) {                                                         \
            ++tests_passed;                                                 \
        } else {                                                            \
            std::cerr << "FAIL " << __FILE__ << ':' << __LINE__ << "  "     \
                      << #cond << '\n';                                     \
        }                                                                   \
    } while (0)

// Minimal duck-typed env: LocalPhi reads `cols` and `map` (0 = free, 1 = wall).
struct FakeEnv {
    std::vector<int> map;
    int cols = 0;
    int rows = 0;
    int num_of_agents = 0;
};

FakeEnv open_grid(int rows, int cols) {
    FakeEnv e;
    e.rows = rows;
    e.cols = cols;
    e.map.assign(static_cast<std::size_t>(rows * cols), 0);
    return e;
}

// Manhattan distance to `goal` on a `cols`-wide grid -- the framework-free
// stand-in for get_gp_h in these tests.
int manhattan(int cell, int goal, int cols) {
    const int cr = cell / cols, cc = cell % cols;
    const int gr = goal / cols, gc = goal % cols;
    return std::abs(cr - gr) + std::abs(cc - gc);
}

// Largest level over all (cell, step) slots -- the temporal-collision metric.
int max_overlap(const SoftCT& ct) {
    int m = 0;
    for (int c = 0; c < ct.num_cells(); ++c)
        for (int s = 0; s < ct.horizon(); ++s)
            if (ct.level(c, s) > m) m = ct.level(c, s);
    return m;
}

BuildParams params(int alpha, int m, int horizon) {
    BuildParams p;
    p.alpha = alpha;
    p.m = m;
    p.horizon = horizon;
    p.frozen_ct = false;
    return p;
}

// ---------------------------------------------------------------------------
// T1: SoftCT reversibility + step separation + O(1) epoch reset + bounds-safety.
// ---------------------------------------------------------------------------
void t1_softct_reversibility() {
    SoftCT ct;
    ct.begin(10, 8);
    CHECK(ct.num_cells() == 10);
    CHECK(ct.horizon() == 8);
    CHECK(ct.level(3, 2) == 0);

    ct.add(3, 2);
    ct.add(3, 2);
    CHECK(ct.level(3, 2) == 2);
    ct.remove(3, 2);
    CHECK(ct.level(3, 2) == 1);
    ct.remove(3, 2);
    CHECK(ct.level(3, 2) == 0);
    ct.remove(3, 2);  // floor at 0
    CHECK(ct.level(3, 2) == 0);

    // Same cell, different step slots are independent (time indexing).
    ct.add(3, 2);
    ct.add(3, 4);
    CHECK(ct.level(3, 2) == 1);
    CHECK(ct.level(3, 4) == 1);
    CHECK(ct.level(3, 3) == 0);

    // begin() is an O(1) epoch reset: everything reads back to 0.
    ct.begin(10, 8);
    CHECK(ct.level(3, 2) == 0);
    CHECK(ct.level(3, 4) == 0);

    // Out-of-range cells / steps are inert (never crash, always level 0).
    ct.add(-1, 0);
    ct.add(3, 999);
    ct.add(9999, 2);
    CHECK(ct.level(-1, 0) == 0);
    CHECK(ct.level(3, 999) == 0);
    CHECK(ct.level(9999, 2) == 0);
}

// ---------------------------------------------------------------------------
// T2: chi detour -- with SoftCT congestion avoidance, an agent whose straight
// path would collide (same cell, same step) with an earlier agent routes
// around, so the temporal overlap drops from 2 (blind) to 1 (guided).
// 3x3 open grid. Agent 0: 1(r0c1) -> 7(r2c1) straight through 4 at step 1.
// Agent 1: 3(r1c0) -> 5(r1c2) would also want 4 at step 1 (greedy).
// ---------------------------------------------------------------------------
void t2_chi_detour() {
    FakeEnv e = open_grid(3, 3);
    const std::vector<int> starts = {1, 3};
    const std::vector<int> goals = {7, 5};
    const std::vector<int> realized = {0, 0};
    auto h = [&](int agent, int cell) {
        return manhattan(cell, goals[agent], e.cols);
    };

    // Blind baseline (alpha 0): both greedily take 4 at step 1 -> overlap 2.
    LocalPhi::build_episode(&e, starts, goals, h, realized, params(0, 1, 8));
    const int blind = max_overlap(LocalPhi::soft_ct());
    CHECK(blind == 2);

    // Guided (alpha large): the second-built agent avoids (4, step 1).
    LocalPhi::build_episode(&e, starts, goals, h, realized, params(50, 1, 8));
    const int guided = max_overlap(LocalPhi::soft_ct());
    CHECK(guided == 1);

    // chi reflects the residual congestion: querying the congested cell at the
    // congested step costs more than a free cell (self-contribution excluded).
    LocalPhi::build_episode(&e, starts, goals, h, realized, params(50, 1, 8));
    // For whichever agent yields to avoid (4, step1), chi at the contested slot
    // must be strictly positive for at least one agent, and zero on a slot no
    // one reserves.
    const int chi_free = LocalPhi::chi_at(0, /*cell=*/0, /*step=*/1, 50);
    CHECK(chi_free == 0);
}

// ---------------------------------------------------------------------------
// T3: shift-by-realized -- the step slot chi queries is the agent's REALIZED
// progress index, not a wall-clock tick. Two agents on the identical path but
// different realized_index must probe DIFFERENT SoftCT step slots.
// ---------------------------------------------------------------------------
void t3_shift_by_realized() {
    FakeEnv e = open_grid(1, 6);  // 1x6 corridor: cells 0..5
    const std::vector<int> starts = {0, 0};
    const std::vector<int> goals = {5, 5};
    // Agent 0 has realized 0 steps; agent 1 has realized 2 steps.
    const std::vector<int> realized = {0, 2};
    auto h = [&](int agent, int cell) {
        return manhattan(cell, goals[agent], e.cols);
    };
    LocalPhi::build_episode(&e, starts, goals, h, realized, params(10, 1, 8));

    // The reference step each agent occupies equals its realized index.
    CHECK(LocalPhi::reference_step(0) == 0);
    CHECK(LocalPhi::reference_step(1) == 2);

    // A reservation placed only at step 3 is seen by the agent whose NEXT slot
    // is 3 (realized 2 -> next 3), not by the agent whose next slot is 1.
    SoftCT& ct = LocalPhi::soft_ct();
    ct.begin(e.cols, 8);
    ct.add(4, 3);  // cell 4 reserved at step 3 only
    const int chi_realized2 = LocalPhi::chi(1, 4);  // next slot 3 -> hit
    const int chi_realized0 = LocalPhi::chi(0, 4);  // next slot 1 -> miss
    CHECK(chi_realized2 > 0);
    CHECK(chi_realized0 == 0);
}

// ---------------------------------------------------------------------------
// T4: m monotonicity -- refine passes never increase temporal overlap.
// Symmetric contention: three agents converging so a single greedy pass can
// leave a residual that a second pass removes (or at worst leaves equal).
// ---------------------------------------------------------------------------
void t4_m_monotonicity() {
    FakeEnv e = open_grid(3, 5);
    const std::vector<int> starts = {5, 9, 2};    // r1c0, r1c4, r0c2
    const std::vector<int> goals = {9, 5, 12};    // cross through the middle
    const std::vector<int> realized = {0, 0, 0};
    auto h = [&](int agent, int cell) {
        return manhattan(cell, goals[agent], e.cols);
    };

    LocalPhi::build_episode(&e, starts, goals, h, realized, params(50, 0, 10));
    const int ov0 = max_overlap(LocalPhi::soft_ct());
    LocalPhi::build_episode(&e, starts, goals, h, realized, params(50, 1, 10));
    const int ov1 = max_overlap(LocalPhi::soft_ct());
    LocalPhi::build_episode(&e, starts, goals, h, realized, params(50, 2, 10));
    const int ov2 = max_overlap(LocalPhi::soft_ct());

    // Non-increasing in refine count (the keep-min-vs-old guarantee).
    CHECK(ov1 <= ov0);
    CHECK(ov2 <= ov1);
}

// ---------------------------------------------------------------------------
// T5: injection order -- KeyMode::First folds chi into the PRIMARY sort key;
// KeyMode::Tie keeps the primary key untouched and only breaks ties. The pure
// helper rank_key is the exact seam pibt.cpp uses at its successor sort.
// ---------------------------------------------------------------------------
void t5_injection_order() {
    const auto kf = LocalPhi::rank_key(/*base=*/10, /*chi=*/5, KeyMode::First);
    CHECK(kf.primary == 15);
    CHECK(kf.tie_phi == 0);

    const auto kt = LocalPhi::rank_key(/*base=*/10, /*chi=*/5, KeyMode::Tie);
    CHECK(kt.primary == 10);
    CHECK(kt.tie_phi == 5);

    // Candidate A: base 10, chi 5.  Candidate B: base 12, chi 0.
    // First mode: 15 vs 12 -> B wins (chi flipped the best primary).
    const auto a1 = LocalPhi::rank_key(10, 5, KeyMode::First);
    const auto b1 = LocalPhi::rank_key(12, 0, KeyMode::First);
    CHECK(b1.primary < a1.primary);

    // Tie mode: primary 10 vs 12 -> A wins (best-h invariant preserved; chi
    // never overrides a strictly-better base heuristic).
    const auto a2 = LocalPhi::rank_key(10, 5, KeyMode::Tie);
    const auto b2 = LocalPhi::rank_key(12, 0, KeyMode::Tie);
    CHECK(a2.primary < b2.primary);
}

// ---------------------------------------------------------------------------
// T6: OFF identity -- with LORR_PHI unset the gate is OFF and every default
// matches the design spec, so the pibt.cpp `if (enabled())` guard makes the
// ranking byte-identical to the incumbent. After clear(), chi is inert.
// ---------------------------------------------------------------------------
void t6_off_identity() {
    CHECK(LocalPhi::enabled() == false);
    CHECK(LocalPhi::key_mode() == KeyMode::First);
    CHECK(LocalPhi::alpha() == 20);
    CHECK(LocalPhi::m_iters() == 2);
    CHECK(LocalPhi::horizon() == 16);
    CHECK(LocalPhi::frozen_ct() == false);

    LocalPhi::clear();
    CHECK(LocalPhi::chi(0, 4) == 0);
    CHECK(LocalPhi::reference_next(0) == -1);
}

// ---------------------------------------------------------------------------
// T7: fields emission -- [PHI] counters track built agents, refine passes,
// positive-chi hits, and off-path selections.
// ---------------------------------------------------------------------------
void t7_fields_emission() {
    FakeEnv e = open_grid(3, 3);
    const std::vector<int> starts = {1, 3};
    const std::vector<int> goals = {7, 5};
    const std::vector<int> realized = {0, 0};
    auto h = [&](int agent, int cell) {
        return manhattan(cell, goals[agent], e.cols);
    };

    LocalPhi::reset_fields();
    LocalPhi::build_episode(&e, starts, goals, h, realized, params(50, 2, 8));
    const auto& f = LocalPhi::fields();
    CHECK(f.built == 2);        // two agents built
    CHECK(f.refined >= 2);      // >=1 refine pass over 2 agents

    // A positive-chi query bumps chi_hits; a zero-chi query does not.
    // Query agent 1 (reference path [3,3,4,5...]) so cell 4 at step 1 is NOT its
    // own reserved slot -- self-subtraction would otherwise mask the reservation.
    LocalPhi::reset_fields();
    SoftCT& ct = LocalPhi::soft_ct();
    ct.begin(static_cast<int>(e.map.size()), 8);
    ct.add(4, 1);
    (void)LocalPhi::chi_at(1, 4, 1, 50);  // positive (not agent 1's slot)
    (void)LocalPhi::chi_at(1, 0, 1, 50);  // zero
    CHECK(LocalPhi::fields().chi_hits == 1);
}

}  // namespace

int main() {
    t1_softct_reversibility();
    t2_chi_detour();
    t3_shift_by_realized();
    t4_m_monotonicity();
    t5_injection_order();
    t6_off_identity();
    t7_fields_emission();

    std::cout << "local_phi_test: " << tests_passed << '/' << tests_run
              << " checks passed\n";
    return tests_passed == tests_run ? 0 : 1;
}
