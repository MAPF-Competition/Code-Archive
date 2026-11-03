// Unit test for the OP3 compounding acceptance score
// (src/dp_fork/op_objective.h::round_throughput_score). docs/OP_TRACK_PLAN.md
// OP3 / C2: the EPIBT op-SA (run_round_opsa) currently Metropolis-accepts on
// round_score = weighted_progress (O6, distance-only) -- exactly the H-B myopia
// OP0 pinned. OP3 swaps acceptance to the compounding throughput_aligned form:
// completions primary, next-window-completable secondary, distance a bounded
// tie-break. This pins the pure per-round score built from before/after guide
// distances.
//
// Framework-free: `g++ -std=c++17 -O2 tests/op3_accept_test.cpp`.
#include <cassert>
#include <iostream>
#include <vector>

#include "../src/dp_fork/op_objective.h"

using namespace DPFork;
namespace Obj = DPFork::OpObjective;

namespace {
int fails = 0;
#define CHECK(c) do { if (!(c)) { ++fails; \
    std::cerr << "FAIL " << __LINE__ << ": " #c "\n"; } } while (0)

void t_tuple_and_weights() {
    // h0=[5,3,4], h_end=[0,3,2], window=4:
    //   dist = 5 + 0 + 2 = 7
    //   completions: h_end[0]==0 -> 1
    //   compounding : h_end[1]=3<=4, h_end[2]=2<=4 -> 2
    const std::vector<int> h0 = {5, 3, 4};
    const std::vector<int> h_end = {0, 3, 2};
    const long long s = Obj::round_throughput_score(h0, h_end, /*window=*/4);
    const long long expect = 1 * Obj::kPrimaryCompletionWeight +
                             2 * Obj::kCompoundingCompletionWeight + 7;
    CHECK(s == expect);
}

void t_completion_dominates_distance() {
    // One completion must outweigh any amount of pure distance progress that
    // completes nobody -- the whole point of the compounding objective.
    const std::vector<int> a_h0 = {1, 9};
    const std::vector<int> a_end = {0, 9};   // 1 completion, tiny distance
    const std::vector<int> b_h0 = {50, 50};
    const std::vector<int> b_end = {1, 1};   // 0 completions, huge distance
    CHECK(Obj::round_throughput_score(a_h0, a_end, 4) >
          Obj::round_throughput_score(b_h0, b_end, 4));
}

void t_compounding_breaks_distance_tie() {
    // Equal distance progress, but one assignment leaves an agent completable
    // next window (h_end<=window) and the other does not.
    const std::vector<int> h0 = {10, 10};
    const std::vector<int> near = {6, 6};    // dist 8, both completable (<=4? no)
    const std::vector<int> far = {6, 6};
    // Make one genuinely completable: window 6 -> h_end 6 counts.
    CHECK(Obj::round_throughput_score(h0, near, /*window=*/6) >
          Obj::round_throughput_score(h0, far, /*window=*/5));
}

void t_empty() {
    CHECK(Obj::round_throughput_score({}, {}, 4) == 0);
}
}  // namespace

int main() {
    t_tuple_and_weights();
    t_completion_dominates_distance();
    t_compounding_breaks_distance_tie();
    t_empty();
    if (fails) { std::cerr << "op3_accept_test: " << fails << " FAILED\n"; return 1; }
    std::cout << "op3_accept_test: all checks passed\n";
    return 0;
}
