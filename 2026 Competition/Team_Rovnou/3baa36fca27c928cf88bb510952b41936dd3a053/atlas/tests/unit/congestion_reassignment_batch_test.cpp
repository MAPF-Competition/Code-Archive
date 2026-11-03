// RED -- A2. The reassignment BATCH value and its closure/legality check.
// Framework-FREE: stdlib + atlas headers only.
//
// A2 proposes a WHOLE-VECTOR rematch: over a permutation of UNOPENED tasks it moves task ownership
// between robots to dissolve the predicted head-on overlap A0/A1 measure. The scheduler may publish
// such a proposal only if it is a LEGAL transition of the current assignment -- a fixed-cardinality
// redistribution that invents no task, drops none, and steals none already committed to (opened).
//
// A cycle of length >= 3 (A gives to B, B to C, C to A) is ONE transition, not a chain of pairwise
// swaps: there is no intermediate legal state. That is why releases and claims are declared as sets
// over the whole batch, and every task that changed owner must appear once in each. A pairwise view
// would double-book the middle of the cycle. batch_closes is that legality test; it decides whether
// a proposal MAY be published, changing no assignment itself.
#include <cstdio>
#include <cstdint>
#include <unordered_set>
#include <vector>

#include "schedule/congestion_reassignment_batch.h"

namespace {

int failures = 0;
void check(bool ok, const char* what) {
    if (!ok) {
        ++failures;
        std::printf("  FAIL: %s\n", what);
    }
}

using atlas::batch_closes;
using atlas::CongestionReassignmentBatch;

// No task is opened unless a test says so.
const std::unordered_set<int> kNoneOpened{};

void test_a_legal_three_cycle_closes() {
    // 3 robots hold unopened tasks 100,200,300. The batch rotates ownership A->B->C->A:
    // r0's 100 goes to r1, r1's 200 goes to r2, r2's 300 goes to r0. One whole-vector transition.
    const std::vector<int> old{100, 200, 300};
    CongestionReassignmentBatch batch;
    batch.proposed_assignment = std::vector<int>{300, 100, 200};
    batch.releases = std::vector<int>{100, 200, 300};  // each changed task left its old robot once
    batch.claims = std::vector<int>{100, 200, 300};    // and arrived at its new robot once
    check(batch_closes(old, batch, kNoneOpened),
          "a 3-cycle with fixed cardinality, an identical task multiset, and releases==claims as "
          "multisets is one legal whole-vector transition -- it CLOSES");
}

void test_a_cardinality_change_fails() {
    // A robot drops its task to -1: the assignment now holds fewer tasks than it did.
    const std::vector<int> old{100, 200, 300};
    CongestionReassignmentBatch batch;
    batch.proposed_assignment = std::vector<int>{100, 200, -1};
    batch.releases = std::vector<int>{300};
    batch.claims = std::vector<int>{};
    check(!batch_closes(old, batch, kNoneOpened),
          "a fixed-cardinality rematch cannot free a slot: dropping a task to -1 changes the "
          "assigned count and must FAIL");
}

void test_a_multiset_change_fails() {
    // Same count, but task 999 was never in the old assignment: a task was invented.
    const std::vector<int> old{100, 200, 300};
    CongestionReassignmentBatch batch;
    batch.proposed_assignment = std::vector<int>{100, 200, 999};
    batch.releases = std::vector<int>{300};
    batch.claims = std::vector<int>{999};
    check(!batch_closes(old, batch, kNoneOpened),
          "the batch may only REDISTRIBUTE the tasks it holds; a task id absent from the old "
          "multiset must FAIL");
}

void test_a_release_without_a_matching_claim_fails() {
    // The proposed vector is a legal 2-swap, but the DECLARED claims omit one of the moved tasks:
    // task 200 is released yet never claimed. The declaration does not balance the actual movement.
    const std::vector<int> old{100, 200};
    CongestionReassignmentBatch batch;
    batch.proposed_assignment = std::vector<int>{200, 100};
    batch.releases = std::vector<int>{100, 200};
    batch.claims = std::vector<int>{100};  // 200 changed owner but is not claimed
    check(!batch_closes(old, batch, kNoneOpened),
          "every task that changed owner must be released ONCE and claimed ONCE; a release with no "
          "matching claim must FAIL");
}

void test_moving_an_opened_task_fails() {
    // A legal 2-swap by cardinality/multiset, but task 100 is OPENED: the executor has begun it, so
    // it must keep its exact robot. Handing it to a different robot must fail.
    const std::vector<int> old{100, 200};
    const std::unordered_set<int> opened{100};
    CongestionReassignmentBatch batch;
    batch.proposed_assignment = std::vector<int>{200, 100};
    batch.releases = std::vector<int>{100, 200};
    batch.claims = std::vector<int>{100, 200};
    check(!batch_closes(old, batch, opened),
          "an opened task is immovable -- assigning it to a new robot must FAIL even when cardinality "
          "and multiset are preserved");
    // And the SAME swap with nothing opened is legal, proving the opened set is what rejected it.
    check(batch_closes(old, batch, kNoneOpened),
          "the identical 2-swap CLOSES once no task is opened: only the opened pin rejected it");
}

void test_the_identity_batch_closes_trivially() {
    // proposed == old, no releases, no claims: nothing changed owner. Even with a task opened, an
    // assignment that moves nothing is a legal (empty) transition.
    const std::vector<int> old{100, 200, 300};
    const std::unordered_set<int> opened{200};
    CongestionReassignmentBatch batch;
    batch.proposed_assignment = std::vector<int>{100, 200, 300};
    batch.releases = std::vector<int>{};
    batch.claims = std::vector<int>{};
    check(batch_closes(old, batch, opened),
          "the identity batch changes no owner, so its release/claim sets are empty and it CLOSES "
          "trivially -- an opened task is undisturbed");
}

}  // namespace

int main() {
    test_a_legal_three_cycle_closes();
    test_a_cardinality_change_fails();
    test_a_multiset_change_fails();
    test_a_release_without_a_matching_claim_fails();
    test_moving_an_opened_task_fails();
    test_the_identity_batch_closes_trivially();

    if (failures != 0) {
        std::printf("congestion_reassignment_batch_test: %d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("congestion_reassignment_batch_test: OK\n");
    return 0;
}
