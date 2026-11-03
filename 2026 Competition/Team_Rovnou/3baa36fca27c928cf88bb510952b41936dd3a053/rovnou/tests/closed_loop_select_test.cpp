// TDD for closed-loop candidate selection (the "correct evaluation function"):
//   - PRIMARY key is executed-prefix task/errand completions (throughput),
//     NOT congestion or distance -- those never rank above a real completion
//   - chain cost-to-go is the DENSE continuation value that breaks the
//     completion ties (the service_better=0/48 degeneracy where a 4-step
//     prefix completes nothing and every candidate ties)
//   - congestion/distance is demoted to the FINAL tie-break only
#include <cassert>
#include <cstdio>
#include <vector>

#include "../../src/dp_fork/closed_loop_select.h"

namespace {

using DPFork::ClosedLoopSelect::Candidate;
using DPFork::ClosedLoopSelect::select_best;

void test_empty_returns_negative_one() {
    assert(select_best({}) == -1);
}

void test_throughput_dominates_congestion() {
    // Candidate 1 completes one MORE task in the executed prefix but has a
    // WORSE (larger) chain cost-to-go and worse tiebreak. Throughput must win:
    // distance/congestion never outranks a real completion.
    std::vector<Candidate> c = {
        {/*id=*/0, /*prefix_completions=*/0, /*chain_cost_to_go=*/5,
         /*tiebreak=*/1},
        {/*id=*/1, /*prefix_completions=*/1, /*chain_cost_to_go=*/999,
         /*tiebreak=*/999},
    };
    assert(select_best(c) == 1);
}

void test_chain_cost_breaks_completion_ties() {
    // Equal prefix completions (the common 4-step case): the dense chain
    // cost-to-go decides -- the candidate better positioned for errand+1 wins.
    std::vector<Candidate> c = {
        {0, 2, 40, 0},
        {1, 2, 25, 0},  // same completions, smaller remaining chain time
        {2, 2, 60, 0},
    };
    assert(select_best(c) == 1);
}

void test_tiebreak_is_last_resort() {
    // Equal completions AND equal chain cost -> the final dense tie-break
    // (e.g. -congestion) decides.
    std::vector<Candidate> c = {
        {0, 1, 30, 7},
        {1, 1, 30, 3},
        {2, 1, 30, 9},
    };
    assert(select_best(c) == 1);
}

void test_stable_by_id_on_total_tie() {
    std::vector<Candidate> c = {
        {5, 1, 30, 4},
        {2, 1, 30, 4},
        {9, 1, 30, 4},
    };
    assert(select_best(c) == 2);  // lowest id on a full tie
}

}  // namespace

int main() {
    test_empty_returns_negative_one();
    test_throughput_dominates_congestion();
    test_chain_cost_breaks_completion_ties();
    test_tiebreak_is_last_resort();
    test_stable_by_id_on_total_tie();
    std::printf("closed_loop_select_test: OK\n");
    return 0;
}
