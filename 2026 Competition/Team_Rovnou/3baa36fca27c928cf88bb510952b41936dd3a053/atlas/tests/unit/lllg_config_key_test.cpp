// LLLG P1 RED -- CONFIGURATION IDENTITY. Framework-FREE: stdlib + atlas headers.
//
// THE DEFECT THIS PINS. The LaCAM high level deduplicates configurations through
// EXPLORED, and the lifelong layer reuses a suffix of the previously accepted
// plan. Both are identity operations, and both are wrong if identity is coarser
// than the state that actually determines a robot's future:
//
//   * ORIENTATION. Atlas robots leave a cell only by FW along the way they face.
//     Two fleets standing on the same cells but facing different ways have
//     different successors. A cell-only key would fold them together, and the
//     search would prune a configuration it never visited.
//   * TASK GENERATION. The same fleet standing on the same cells with the same
//     orientations, but rooted on a DIFFERENT goal vector, is a different search.
//     A key that ignored it would let a warm-start suffix cross a goal-identity
//     change -- carrying robots toward errands that no longer exist.
//   * ARRIVAL. An arrived robot is not counted twice, so the arrived bits are
//     part of the node, not decoration.
//
// And one thing identity must NOT depend on: the order the fleet happens to be
// laid out in the caller's vector, or where that vector was allocated. The
// digest is canonicalized by robot_id, so a permuted snapshot is the same node.
#include <algorithm>
#include <cstdio>
#include <cstdint>
#include <vector>

#include "core/action.h"
#include "core/orientation.h"
#include "core/robot_state.h"
#include "joint/lllg/config_key.h"

namespace {

using atlas::Act;
using atlas::RobotState;

int g_checks = 0;
int g_fail = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "lllg_config_key: FAIL: %s\n", what);
    }
}

// A robot at an action boundary (counter 0, no current action) -- the only state a
// search configuration is ever rooted on.
RobotState at_boundary(int id, int cell, int orientation) {
    return RobotState(id, cell, orientation, Act::NA, 0, 3, 0, 0, false, 0);
}

void orientation_changes_the_key() {
    const std::vector<RobotState> east = {at_boundary(0, 10, atlas::kEast),
                                          at_boundary(1, 11, atlas::kNorth)};
    const std::vector<RobotState> south = {at_boundary(0, 10, atlas::kSouth),
                                           at_boundary(1, 11, atlas::kNorth)};
    const std::vector<char> arrived(2, 0);

    const std::uint64_t a = atlas::configuration_digest(east, arrived, 7);
    const std::uint64_t b = atlas::configuration_digest(south, arrived, 7);
    check(a != b, "DIGEST: equal cells with a different orientation are a different node");
}

void cells_change_the_key() {
    const std::vector<RobotState> here = {at_boundary(0, 10, atlas::kEast)};
    const std::vector<RobotState> there = {at_boundary(0, 11, atlas::kEast)};
    const std::vector<char> arrived(1, 0);
    check(atlas::configuration_digest(here, arrived, 1) !=
              atlas::configuration_digest(there, arrived, 1),
          "DIGEST: a different cell is a different node");
}

void arrival_bits_change_the_key() {
    const std::vector<RobotState> states = {at_boundary(0, 10, atlas::kEast),
                                            at_boundary(1, 11, atlas::kEast)};
    const std::vector<char> none = {0, 0};
    const std::vector<char> first = {1, 0};
    const std::vector<char> second = {0, 1};

    const std::uint64_t d0 = atlas::configuration_digest(states, none, 3);
    const std::uint64_t d1 = atlas::configuration_digest(states, first, 3);
    const std::uint64_t d2 = atlas::configuration_digest(states, second, 3);
    check(d0 != d1, "DIGEST: an arrived bit is part of the node");
    check(d1 != d2, "DIGEST: WHICH robot arrived is part of the node");
}

void task_generation_changes_the_key() {
    const std::vector<RobotState> states = {at_boundary(0, 10, atlas::kEast),
                                            at_boundary(1, 11, atlas::kEast)};
    const std::vector<char> arrived(2, 0);
    check(atlas::configuration_digest(states, arrived, 7) !=
              atlas::configuration_digest(states, arrived, 8),
          "DIGEST: the same fleet under a different task generation is a different node");
}

void the_key_is_stable_across_insertion_order() {
    // The SAME fleet, laid out in the caller's vector in two different orders (and
    // in two different allocations). A configuration is a set of robots, not the
    // order a snapshot loop happened to append them in.
    const std::vector<RobotState> forward = {at_boundary(0, 10, atlas::kEast),
                                             at_boundary(1, 11, atlas::kSouth),
                                             at_boundary(2, 12, atlas::kWest)};
    const std::vector<char> forward_arrived = {1, 0, 1};

    std::vector<RobotState> shuffled;
    shuffled.reserve(64);
    shuffled.push_back(forward[2]);
    shuffled.push_back(forward[0]);
    shuffled.push_back(forward[1]);
    const std::vector<char> shuffled_arrived = {1, 1, 0};

    check(atlas::configuration_digest(forward, forward_arrived, 5) ==
              atlas::configuration_digest(shuffled, shuffled_arrived, 5),
          "DIGEST: a permuted snapshot of the same fleet is the same node");

    // ... and permuting the STATE without permuting the arrived bits alongside it is
    // a genuinely different configuration, so the canonicalization is by robot_id,
    // not a sort that throws the pairing away.
    check(atlas::configuration_digest(shuffled, forward_arrived, 5) !=
              atlas::configuration_digest(shuffled, shuffled_arrived, 5),
          "DIGEST: arrived bits stay paired with their robot under canonicalization");
}

void the_key_is_deterministic() {
    const std::vector<RobotState> states = {at_boundary(0, 10, atlas::kEast),
                                            at_boundary(1, 11, atlas::kSouth)};
    const std::vector<char> arrived = {0, 1};
    const std::uint64_t first = atlas::configuration_digest(states, arrived, 2);
    for (int i = 0; i < 8; ++i) {
        check(atlas::configuration_digest(states, arrived, 2) == first,
              "DIGEST: ten identical calls return one identical key");
    }
}

void task_generation_digest_is_positional_and_total() {
    const std::vector<int> goals = {4, 9, -1};
    check(atlas::task_generation_digest(goals) == atlas::task_generation_digest(goals),
          "GENERATION: the goal-vector digest is deterministic");

    const std::vector<int> swapped = {9, 4, -1};
    check(atlas::task_generation_digest(goals) != atlas::task_generation_digest(swapped),
          "GENERATION: goals are POSITIONAL -- swapping two robots' errands is a "
          "different generation");

    const std::vector<int> unassigned = {4, 9, -1, -1};
    check(atlas::task_generation_digest(goals) != atlas::task_generation_digest(unassigned),
          "GENERATION: a longer goal vector never hashes to a prefix of itself");

    const std::vector<int> reassigned = {4, 9, 3};
    check(atlas::task_generation_digest(goals) != atlas::task_generation_digest(reassigned),
          "GENERATION: giving an idle robot an errand is a new generation");

    // A configuration digest built on a real generation digest inherits the change:
    // this is the link that stops a warm-start suffix crossing a goal change.
    const std::vector<RobotState> states = {at_boundary(0, 10, atlas::kEast),
                                            at_boundary(1, 11, atlas::kEast),
                                            at_boundary(2, 12, atlas::kEast)};
    const std::vector<char> arrived(3, 0);
    check(atlas::configuration_digest(states, arrived,
                                      atlas::task_generation_digest(goals)) !=
              atlas::configuration_digest(states, arrived,
                                          atlas::task_generation_digest(reassigned)),
          "GENERATION: the node key carries the goal-vector identity");
}

void a_size_mismatch_is_rejected() {
    const std::vector<RobotState> states = {at_boundary(0, 10, atlas::kEast),
                                            at_boundary(1, 11, atlas::kEast)};
    const std::vector<char> too_short = {0};
    bool threw = false;
    try {
        atlas::configuration_digest(states, too_short, 1);
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    check(threw,
          "VALIDATION: an arrived vector that does not cover the fleet is REFUSED, "
          "not padded with a guessed bit");
}

}  // namespace

int main() {
    orientation_changes_the_key();
    cells_change_the_key();
    arrival_bits_change_the_key();
    task_generation_changes_the_key();
    the_key_is_stable_across_insertion_order();
    the_key_is_deterministic();
    task_generation_digest_is_positional_and_total();
    a_size_mismatch_is_rejected();

    if (g_fail != 0) {
        std::fprintf(stderr, "lllg_config_key: FAILED (%d of %d checks)\n", g_fail, g_checks);
        return 1;
    }
    std::printf("lllg_config_key: OK (%d checks)\n", g_checks);
    return 0;
}
