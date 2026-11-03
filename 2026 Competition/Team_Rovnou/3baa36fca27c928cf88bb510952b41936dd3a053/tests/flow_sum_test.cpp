#include <cassert>
#include <cstdlib>
#include <sstream>
#include <string>

#include "../src/dp_fork/flow_sum.h"

using namespace DPFork::FlowSum;

static void test_counterflow_counts_min_of_both_directions() {
    reset_for_test();
    configure(1, 3);
    add_move(0, 1);
    add_move(1, 0);
    const Summary s = summarize();
    assert(s.edges_hot == 1);
    assert(s.counterflow_total == 1);
    assert(!s.top.empty());
    assert(s.top[0].a == 0 && s.top[0].b == 1);
    assert(s.top[0].ab == 1 && s.top[0].ba == 1);
}

static void test_same_direction_has_zero_counterflow() {
    reset_for_test();
    configure(1, 3);
    add_move(0, 1);
    add_move(0, 1);
    const Summary s = summarize();
    assert(s.edges_hot == 1);
    assert(s.counterflow_total == 0);
}

static void test_emit_contract() {
    reset_for_test();
    configure(1, 3);
    add_move(0, 1);
    add_move(1, 0);
    std::ostringstream out;
    emit(out);
    const std::string text = out.str();
    assert(text.find("[FLOWSUM] edges_hot=1 counterflow_total=1 top:[(0,1,1,1)]") !=
           std::string::npos);
}

// OF-1 refinement (docs/OFFLINE_ANNEAL_SMALLMAP_PLAN.md §1.6 calib note):
// the default top-5 emission is far too sparse for field synthesis (maze
// measured edges_hot=800), so LORR_FLOWSUM_TOPK widens the emitted list.
// Pure parse seam + env plumbing through the parameterless emit path
// (Simulator.cpp:436 calls emit_if_nonempty(std::cerr) with no top_k --
// the env default keeps that framework call site untouched).
static void test_top_k_env() {
    assert(top_k_from(nullptr) == 5);      // unset -> shipped default
    assert(top_k_from("") == 5);
    assert(top_k_from("abc") == 5);        // garbage -> default
    assert(top_k_from("0") == 5);          // nonpositive -> default
    assert(top_k_from("-3") == 5);
    assert(top_k_from("4096") == 4096);

    unsetenv("LORR_FLOWSUM_TOPK");
    assert(env_top_k() == 5);
    setenv("LORR_FLOWSUM_TOPK", "3", 1);
    assert(env_top_k() == 3);

    // emit_if_nonempty (the framework call-site form) honors the env: with
    // TOPK=3 and 4 hot edges, exactly 3 tuples appear.
    reset_for_test();
    configure(1, 8);
    for (int c = 0; c < 4; ++c) {
        add_move(c, c + 1);
        add_move(c + 1, c);
    }
    std::ostringstream out;
    emit_if_nonempty(out);
    const std::string text = out.str();
    std::size_t tuples = 0;
    for (std::size_t p = text.find('('); p != std::string::npos;
         p = text.find('(', p + 1))
        ++tuples;
    assert(tuples == 3);
    unsetenv("LORR_FLOWSUM_TOPK");
}

int main() {
    setenv("LORR_FLOWSUM", "on", 1);
    test_counterflow_counts_min_of_both_directions();
    test_same_direction_has_zero_counterflow();
    test_emit_contract();
    test_top_k_env();
    return 0;
}
