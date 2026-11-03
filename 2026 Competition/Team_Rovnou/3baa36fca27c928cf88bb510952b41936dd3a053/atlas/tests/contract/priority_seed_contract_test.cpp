// Differential contract for the A3 one-action certified joint seed (node J1;
// PLANNER_JOINT_SEARCH 5, 13 "A3 gate"). It drives build_priority_seed over
// concrete and randomized fleets and feeds the seed's CERTIFIED command vector into
// the OFFICIAL ActionModelWithRotate oracle (tests/contract/oracle.h).
//
// Invariants proven against the protected simulator:
//   * the published certified vector is accepted VERBATIM with ZERO forced waits;
//   * it matches what the official resolver decides for that vector (one-action
//     parity: a certified fixed point survives an official step unchanged);
//   * the 2x2 dependency cycle is vetoed -- never emitted as a simultaneous cycle;
//   * a nonzero FW/turn population occurs on an easy fleet (an all-W seed cannot
//     pass): the seed proposes and certifies real motion, not universal waiting.
//
// Scenarios: same-direction train, perpendicular crossing, official 2x2 cycle,
// rotation-vs-forward overlap, a known-delay robot beside a mover, a committed
// mid-action robot, and randomized fleets at several certificate caps.
//
// Include boundary note: this file reaches atlas headers with RELATIVE includes
// only (../../...), and priority_seed.h's dependency graph is relative-only, so the
// differential build (whose include path has no atlas root) compiles it. It never
// touches route/route.h -- the seed consumes route HEADS, not Route objects.
#include <cassert>
#include <cstdio>
#include <optional>
#include <random>
#include <vector>

#include "../../core/action.h"
#include "../../core/agent_size.h"
#include "../../core/orientation.h"
#include "../../core/plan_generation.h"
#include "../../core/robot_state.h"
#include "../../exec/resolution_kernel.h"  // AgentState alias, current_box
#include "../../geom/box_motion.h"
#include "../../joint/priority_seed.h"
#include "oracle.h"

using namespace atlas_test;
using atlas::Act;
using atlas::kEast;
using atlas::kNorth;
using atlas::kSouth;
using atlas::kWest;

namespace {

// One robot's physical state plus what Atlas wants it to do.
struct Spec {
    int loc;
    int ori;
    int cmax;
    int ccount;
    Act cur;                     // committed action (NA at a boundary)
    std::optional<Act> head;     // route head; nullopt = unassigned/route-missing
    bool delayed;
};

Spec boundary(int loc, int ori, Act head, int d = 3) {
    return Spec{loc, ori, d, 0, Act::NA, std::optional<Act>(head), false};
}
Spec unassigned(int loc, int ori, int d = 3) {
    return Spec{loc, ori, d, 0, Act::NA, std::nullopt, false};
}
Spec midaction(int loc, int ori, Act act, int count, int d = 3) {
    return Spec{loc, ori, d, count, act, std::nullopt, false};
}
Spec delayed_at(int loc, int ori, Act head, int d = 3) {
    return Spec{loc, ori, d, 0, Act::NA, std::optional<Act>(head), true};
}

atlas::RobotState to_robot(int id, const Spec& s) {
    return atlas::RobotState(id, s.loc, s.ori, s.cur, s.ccount, s.cmax, 0, 0,
                             s.delayed, 0);
}
State to_framework(const Spec& s) {
    State st = state_at(s.loc, s.ori, s.cmax);
    st.counter.count = s.ccount;
    st.current_action = static_cast<Action>(static_cast<int>(s.cur));
    return st;
}
atlas::SeedRobotInput to_input(const Spec& s) {
    return atlas::SeedRobotInput{s.head, {}};
}
Action act_of(Act a) { return static_cast<Action>(static_cast<int>(a)); }
atlas::GridView view_of(Grid& g) { return atlas::GridView{g.rows, g.cols, &g.map}; }

Grid grid_from(const std::string& body, int rows, int cols) {
    return make_grid(body, rows, cols, "/tmp/atlas_ps_contract.map");
}
Grid open_grid(int rows, int cols) {
    std::string body;
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) body += '.';
        body += '\n';
    }
    return grid_from(body, rows, cols);
}

// Build the seed, feed its certified vector to the official simulator, and assert
// verbatim acceptance with zero forced waits (one-action parity). Returns the count
// of certified MOTIONS (the FW/turn population).
int run_and_check(const char* label, Grid& g, float sz,
                  const std::vector<Spec>& specs, int max_rounds) {
    const int n = static_cast<int>(specs.size());
    std::vector<atlas::RobotState> states;
    std::vector<atlas::SeedRobotInput> inputs;
    std::vector<State> prev;
    states.reserve(n);
    inputs.reserve(n);
    prev.reserve(n);
    for (int i = 0; i < n; ++i) {
        states.push_back(to_robot(i, specs[i]));
        inputs.push_back(to_input(specs[i]));
        prev.push_back(to_framework(specs[i]));
    }

    atlas::SeedResult res = atlas::build_priority_seed(
        /*generation_id=*/1, states, inputs, view_of(g), atlas::AgentSize{sz},
        atlas::FairnessConfig{}, max_rounds);
    const std::vector<Act>& certified = res.generation.certified_actions();
    assert(static_cast<int>(certified.size()) == n &&
           "seed returns one action per robot");
    assert(static_cast<int>(res.priority_order.size()) == n &&
           "seed ranks every robot exactly once");

    // Translate the certified Act vector to framework Actions (identical codes) and
    // run one official step. The certified vector is a resolver fixed point, so the
    // simulator must reproduce it verbatim.
    std::vector<Action> actions(n, Action::W);
    int motions = 0;
    for (int i = 0; i < n; ++i) {
        actions[i] = act_of(certified[i]);
        if (atlas::is_motion(certified[i])) ++motions;
        // Safety: the seed never reroutes -- a certified action is W, the committed
        // action, or the robot's route head.
        if (certified[i] != Act::W) {
            const bool ok = specs[i].ccount > 0
                                ? (certified[i] == specs[i].cur)
                                : (specs[i].head.has_value() &&
                                   certified[i] == *specs[i].head);
            assert(ok && "certified action must come from commit or route head");
        }
    }

    ActionModelWithRotate m(g, sz);
    const Decision d = official_step(m, prev, actions);
    for (int i = 0; i < n; ++i) {
        if (static_cast<int>(d.decided[i]) != static_cast<int>(actions[i])) {
            std::fprintf(stderr, "PS-CONTRACT [%s] agent %d: sim=%d seed=%d\n", label,
                         i, static_cast<int>(d.decided[i]),
                         static_cast<int>(actions[i]));
            assert(false && "simulator did not accept the seed command verbatim");
        }
        if (d.waited[i] != 0) {
            std::fprintf(stderr, "PS-CONTRACT [%s] agent %d FORCED WAIT\n", label, i);
            assert(false && "a certified seed command produced a forced wait");
        }
    }
    return motions;
}

// --- concrete scenarios -------------------------------------------------------

void same_direction_train() {
    Grid g = open_grid(1, 8);
    std::vector<Spec> s;
    for (int c = 0; c < 5; ++c) s.push_back(boundary(c, kEast, Act::FW));
    const int m = run_and_check("train", g, 1.0f, s, 0);
    assert(m >= 1 && "a same-direction train advances -- at least one motion");
    std::fprintf(stderr, "[ps_contract] train motions=%d/5\n", m);
}

void perpendicular_crossing() {
    Grid g = open_grid(3, 3);
    std::vector<Spec> s = {
        boundary(3, kEast, Act::FW),   // (row1,col0) -> centre
        boundary(1, kSouth, Act::FW),  // (row0,col1) -> centre
    };
    const int m = run_and_check("crossing", g, 1.0f, s, 0);
    assert(m >= 1 && "the crossing winner moves");
    std::fprintf(stderr, "[ps_contract] crossing motions=%d/2\n", m);
}

void official_2x2_cycle_is_vetoed() {
    Grid g = open_grid(2, 2);
    // A four-robot rotational cycle: 0->1->3->2->0. Each requests FW into the next
    // occupied cell. The resolver vetoes the dependency cycle, so the seed emits no
    // motion -- it is never released as a legal simultaneous cycle.
    std::vector<Spec> s = {
        boundary(0, kEast, Act::FW),   // 0 -> 1
        boundary(1, kSouth, Act::FW),  // 1 -> 3
        boundary(3, kWest, Act::FW),   // 3 -> 2
        boundary(2, kNorth, Act::FW),  // 2 -> 0
    };
    const int m = run_and_check("cycle", g, 1.0f, s, 0);
    assert(m == 0 && "the 2x2 dependency cycle must be fully vetoed (no motion)");

    // Differential proof this is a GENUINE cycle: the naive all-FW request is
    // rejected by the OFFICIAL simulator too (it forces at least one wait), so the
    // seed's zero-motion result is a real veto, not timidity.
    std::vector<State> prev;
    for (const Spec& sp : s) prev.push_back(to_framework(sp));
    std::vector<Action> raw(s.size(), Action::FW);
    ActionModelWithRotate m2(g, 1.0f);
    const Decision d = official_step(m2, prev, raw);
    bool any_forced = false;
    for (std::size_t i = 0; i < s.size(); ++i)
        if (d.waited[i] != 0) any_forced = true;
    assert(any_forced && "the official simulator must reject the raw 2x2 cycle");
    std::fprintf(stderr, "[ps_contract] 2x2 cycle vetoed (motions=%d, official rejects raw)\n", m);
}

void rotation_overlaps_forward() {
    // Robot 1 rotates in place at cell 1; robot 0 wants FW into cell 1. The forward
    // overlaps the stationary rotating box, so robot 0 waits and robot 1 turns.
    Grid g = open_grid(1, 4);
    std::vector<Spec> s = {
        boundary(0, kEast, Act::FW),  // wants cell 1 (blocked)
        boundary(1, kEast, Act::CR),  // rotates in place, holds cell 1
    };
    const int m = run_and_check("rot_overlap", g, 1.0f, s, 0);
    assert(m >= 1 && "the in-place rotation is certifiable");
    std::fprintf(stderr, "[ps_contract] rotation_overlaps_forward motions=%d\n", m);
}

void known_delay_beside_a_mover() {
    Grid g = open_grid(1, 8);
    std::vector<Spec> s = {
        boundary(0, kEast, Act::FW),   // unobstructed mover
        delayed_at(5, kEast, Act::FW),  // known delay far away -> waits
    };
    const int m = run_and_check("known_delay", g, 1.0f, s, 0);
    assert(m == 1 && "the mover advances; the delayed robot waits");
    std::fprintf(stderr, "[ps_contract] known_delay_beside_a_mover motions=%d\n", m);
}

void committed_robot_continues() {
    Grid g = open_grid(1, 8);
    std::vector<Spec> s = {
        midaction(2, kEast, Act::FW, 1, 3),  // mid-FW, continues
        unassigned(6, kEast),                // idle neighbour, no route
    };
    const int m = run_and_check("committed", g, 1.0f, s, 0);
    assert(m == 1 && "an unobstructed committed FW continues");
    std::fprintf(stderr, "[ps_contract] committed_robot_continues motions=%d\n", m);
}

void easy_fleet_has_motion() {
    Grid g = open_grid(1, 8);
    std::vector<Spec> s = {boundary(0, kEast, Act::FW), boundary(4, kEast, Act::CR)};
    const int m = run_and_check("easy", g, 1.0f, s, 0);
    assert(m == 2 && "an easy fleet certifies real motion -- not an all-W seed");
    std::fprintf(stderr, "[ps_contract] easy_fleet_has_motion motions=%d/2\n", m);
}

// --- randomized fleets, at several certificate caps ---------------------------

long randomized_fleets() {
    const unsigned seed = 0x51EED77u;
    std::fprintf(stderr, "[ps_contract] random seed = 0x%x\n", seed);
    std::mt19937 rng(seed);
    const int rows = 8, cols = 8, kIters = 3000;
    long total_motions = 0, easy_motions = 0;

    for (int it = 0; it < kIters; ++it) {
        std::string body;
        for (int r = 0; r < rows; ++r) {
            for (int c = 0; c < cols; ++c) body += ((rng() % 100) < 8) ? '@' : '.';
            body += '\n';
        }
        Grid g = grid_from(body, rows, cols);
        atlas::GridView gv = view_of(g);

        const int want = 2 + static_cast<int>(rng() % 9);
        std::vector<Spec> specs;
        std::vector<atlas::BoxMotion> placed;
        int attempts = 0;
        while (static_cast<int>(specs.size()) < want && attempts < 300) {
            ++attempts;
            const int loc = static_cast<int>(rng() % (rows * cols));
            if (g.map[loc] != 0) continue;
            const int ori = static_cast<int>(rng() % 4);
            const int cmax = 1 + static_cast<int>(rng() % 3);
            const int ccount = static_cast<int>(rng() % cmax);
            Act cur = Act::NA;
            if (ccount > 0) {
                const Act o[3] = {Act::FW, Act::CR, Act::CCR};
                cur = o[rng() % 3];
            }
            const atlas::AgentState a{loc, 0, ori, ccount, cmax, cur};
            const atlas::BoxMotion box =
                atlas::current_box(a, cols, atlas::AgentSize{1.0f});
            if (!atlas::motion_swept_bounds_valid(box, rows, cols)) continue;
            if (atlas::motion_hits_hard_obstacle(box, gv)) continue;
            bool overlap = false;
            for (const atlas::BoxMotion& p : placed)
                if (atlas::moving_boxes_collide(box, p)) { overlap = true; break; }
            if (overlap) continue;

            const bool delayed = (rng() % 8) == 0;
            const bool unassigned_r = (rng() % 10) == 0;
            std::optional<Act> hd;
            if (unassigned_r && ccount == 0) {
                hd = std::nullopt;  // unassigned boundary robot
            } else if (ccount > 0) {
                hd = std::nullopt;  // committed: head ignored, progresses commit
            } else {
                const Act ro[3] = {Act::FW, Act::CR, Act::CCR};
                hd = ro[rng() % 3];
            }
            specs.push_back(Spec{loc, ori, cmax, ccount, cur, hd, delayed});
            placed.push_back(box);
        }
        if (specs.size() < 2) continue;

        // Same fleet certified at unbounded and at tight caps: all must be accepted
        // verbatim with zero forced waits (one-action parity), so the conservative
        // capped certificate branch cannot leak an uncertified survivor.
        for (int mr : {0, 1, 2}) {
            char lbl[32];
            std::snprintf(lbl, sizeof lbl, "rand%d/mr%d", it, mr);
            total_motions += run_and_check(lbl, g, 1.0f, specs, mr);
        }

        if ((it % 200) == 0) {
            Grid eg = open_grid(1, 8);
            std::vector<Spec> es = {boundary(0, kEast, Act::FW)};
            easy_motions += run_and_check("easy", eg, 1.0f, es, 0);
        }
    }
    std::fprintf(stderr,
                 "[ps_contract] %d random fleets OK; total motions=%ld, easy=%ld\n",
                 kIters, total_motions, easy_motions);
    // An all-W seed cannot pass: a nonzero certified-motion population is required.
    assert(total_motions > 0 && "seed never certified a motion over randomized fleets");
    assert(easy_motions > 0 && "seed never certified a motion on an easy fleet");
    return total_motions;
}

}  // namespace

int main() {
    same_direction_train();
    perpendicular_crossing();
    official_2x2_cycle_is_vetoed();
    rotation_overlaps_forward();
    known_delay_beside_a_mover();
    committed_robot_continues();
    easy_fleet_has_motion();
    randomized_fleets();
    std::printf("priority_seed_contract: OK\n");
    return 0;
}
