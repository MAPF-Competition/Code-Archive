#include <cassert>
#include <vector>

#include "../src/dp_fork/op_reservation.h"

namespace OpRes = DPFork::OpReservation;

static OpRes::OpCandidate cand(int op, std::vector<int> cells,
                               long long score) {
    return OpRes::OpCandidate{op, std::move(cells), score};
}

static void test_sparse_slots_scale_with_reserved_paths() {
    OpRes::SparseReservation res;
    res.reset(/*op_len=*/3, /*agents=*/2);
    assert(res.place(0, {1000000, 1000000, 1000000, 1000000}));
    assert(res.place(1, {42, 42, 42, 42}));
    assert(res.reservation_slots() == 8);
    assert(res.owner_at(3, 1000000) == 0);
    assert(res.owner_at(3, 9999999) == OpRes::kNoOwner);
}

static void test_vertex_swap_and_train_following_rules() {
    OpRes::SparseReservation res;
    res.reset(/*op_len=*/3, /*agents=*/2);
    assert(res.place(0, {0, 1, 2, 2}));
    assert(!res.can_place(1, {3, 1, 1, 1}));  // vertex conflict at t=1
    assert(!res.can_place(1, {1, 0, 0, 0}));  // swap conflict at t=1
    assert(!res.place(1, {1, 0, 0, 0}));
    assert(res.can_place(1, {3, 0, 1, 1}));   // follows vacated cells
}

static void test_remove_future_keeps_start_layer() {
    OpRes::SparseReservation res;
    res.reset(/*op_len=*/3, /*agents=*/1);
    assert(res.place(0, {5, 6, 7, 8}));
    res.remove_future(0);
    assert(res.owner_at(0, 5) == 0);
    assert(res.owner_at(1, 6) == OpRes::kNoOwner);
    assert(res.owner_at(2, 7) == OpRes::kNoOwner);
    assert(res.owner_at(3, 8) == OpRes::kNoOwner);
}

static void test_greedy_sampler_uses_priority_order() {
    const std::vector<OpRes::AgentOptions> agents = {
        {0, {cand(10, {0, 2, 2, 2}, 10), cand(16, {0, 0, 0, 0}, 0)}},
        {1, {cand(11, {1, 2, 2, 2}, 10), cand(16, {1, 1, 1, 1}, 0)}},
    };

    const OpRes::GreedyResult a_first =
        OpRes::run_greedy(agents, {0, 1}, /*op_len=*/3);
    assert(a_first.complete);
    assert(a_first.score == 10);
    assert(a_first.chosen_op == std::vector<int>({10, 16}));

    const OpRes::GreedyResult b_first =
        OpRes::run_greedy(agents, {1, 0}, /*op_len=*/3);
    assert(b_first.complete);
    assert(b_first.score == 10);
    assert(b_first.chosen_op == std::vector<int>({16, 11}));
}

static void test_greedy_sampler_skips_infeasible_first_choice() {
    const std::vector<OpRes::AgentOptions> agents = {
        {0, {cand(20, {0, 2, 2, 2}, 10), cand(16, {0, 0, 0, 0}, 0)}},
        {1, {cand(21, {1, 2, 2, 2}, 20), cand(22, {1, 3, 3, 3}, 5),
             cand(16, {1, 1, 1, 1}, 0)}},
    };

    const OpRes::GreedyResult result =
        OpRes::run_greedy(agents, {0, 1}, /*op_len=*/3);
    assert(result.complete);
    assert(result.score == 15);
    assert(result.chosen_op == std::vector<int>({20, 22}));
}

int main() {
    test_sparse_slots_scale_with_reserved_paths();
    test_vertex_swap_and_train_following_rules();
    test_remove_future_keeps_start_layer();
    test_greedy_sampler_uses_priority_order();
    test_greedy_sampler_skips_infeasible_first_choice();
    return 0;
}
