// Pure-seam tests for the A0 stage-receipt digests (NMSDP26 N3 step 1).
//
// The candidate-pool regeneration receipt must separate three failure axes so
// a 5/192 pool-digest mismatch can be bisected from logs alone:
//   membership (which candidate ids completed a full rollout),
//   order      (the sequence the ids were published in),
//   content    (the action blocks themselves, order-independent).

#include <cassert>
#include <cstdint>
#include <vector>

#include "../../src/dp_fork/a0_oracle_probe.h"

namespace {

using DPFork::A0Oracle::digest_candidate_rows;
using DPFork::A0Oracle::digest_id_sequence;

enum class FakeAction : int { kWait = 0, kForward = 1, kTurn = 2 };

using Block = std::vector<std::vector<FakeAction>>;

Block block(std::initializer_list<FakeAction> agent0) {
    return Block{std::vector<FakeAction>(agent0)};
}

void test_id_sequence_separates_order_from_membership() {
    const auto abc = digest_id_sequence({1, 2, 3});
    const auto cba = digest_id_sequence({3, 2, 1});
    assert(abc.sequence != cba.sequence);
    assert(abc.members == cba.members);

    const auto abd = digest_id_sequence({1, 2, 4});
    assert(abc.sequence != abd.sequence);
    assert(abc.members != abd.members);
}

void test_id_sequence_empty_is_defined_and_stable() {
    const auto first = digest_id_sequence({});
    const auto second = digest_id_sequence({});
    assert(first.sequence == second.sequence);
    assert(first.members == second.members);
    assert(first.sequence != digest_id_sequence({0}).sequence);
}

void test_candidate_rows_are_order_independent_but_content_sensitive() {
    const Block a = block({FakeAction::kForward, FakeAction::kWait});
    const Block b = block({FakeAction::kTurn});
    const std::uint64_t ab = digest_candidate_rows<FakeAction>({a, b});
    const std::uint64_t ba = digest_candidate_rows<FakeAction>({b, a});
    assert(ab == ba);

    const Block a2 = block({FakeAction::kForward, FakeAction::kForward});
    const std::uint64_t a2b = digest_candidate_rows<FakeAction>({a2, b});
    assert(ab != a2b);
}

}  // namespace

int main() {
    test_id_sequence_separates_order_from_membership();
    test_id_sequence_empty_is_defined_and_stable();
    test_candidate_rows_are_order_independent_but_content_sensitive();
    return 0;
}
