// Tests for the FWRB26 C0b Frank-Wolfe cost decomposition (fw_cost.h).
//
// The decomposition must separate the two independent cost factors so a
// receipt can say whether FW's per-window bottleneck is "too many expansions
// per search" or "each expansion is too expensive" -- they imply different
// fixes (smaller search vs cheaper inner loop).

#include <cassert>
#include <cmath>

#include "../../src/dp_fork/fw_cost.h"

namespace {

using DPFork::FwCost::Decomposition;
using DPFork::FwCost::expansions_per_attempt;
using DPFork::FwCost::us_per_attempt;
using DPFork::FwCost::us_per_expansion;

bool near(double a, double b) { return std::fabs(a - b) < 1e-9; }

void test_expansions_per_attempt() {
    // 100 searches expanded 50000 nodes -> 500 expansions per search.
    Decomposition d{100, 50000, 771000};
    assert(near(expansions_per_attempt(d), 500.0));
}

void test_us_per_expansion_is_the_inner_loop_cost() {
    // 771 ms over 50000 expansions -> 15.42 us per expansion.
    Decomposition d{100, 50000, 771000};
    assert(near(us_per_expansion(d), 771000.0 / 50000.0));
    // and 7710 us per attempt -- the product path must agree.
    assert(near(us_per_attempt(d), 7710.0));
    assert(near(us_per_attempt(d),
                expansions_per_attempt(d) * us_per_expansion(d)));
}

void test_zero_denominators_are_safe() {
    Decomposition empty{0, 0, 0};
    assert(near(expansions_per_attempt(empty), 0.0));
    assert(near(us_per_expansion(empty), 0.0));
    assert(near(us_per_attempt(empty), 0.0));
    // attempts issued but nothing expanded (all skipped/failed instantly)
    Decomposition no_exp{10, 0, 200};
    assert(near(us_per_expansion(no_exp), 0.0));
    assert(near(us_per_attempt(no_exp), 20.0));
}

}  // namespace

int main() {
    test_expansions_per_attempt();
    test_us_per_expansion_is_the_inner_loop_cost();
    test_zero_denominators_are_safe();
    return 0;
}
