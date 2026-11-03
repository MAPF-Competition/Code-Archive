// Differential contract for the production command core (A0 slice node E1;
// EXECUTOR.md 6.2/6.3, 10.2). It drives ExecutorCore::next_command over concrete
// and randomized fleets and feeds the resulting GO/STOP vector into the OFFICIAL
// ActionModelWithRotate oracle (via tests/contract/oracle.h). The invariant: every
// GO the executor emits is accepted by the protected simulator VERBATIM with ZERO
// forced waits -- ExecutorCore never issues an uncertified GO.
//
// Scenarios: same-direction train, frozen leader, perpendicular crossing, obstacle,
// official swap cycle, plus randomized fleets at several certificate caps (so the
// conservative capped branch cannot leak an uncertified survivor). The emergency
// path is all-STOP. An always-STOP executor would trivially pass "zero forced
// waits", so the suite ALSO asserts a nonzero GO population on easy fleets.
#include <cassert>
#include <cstdio>
#include <random>
#include <vector>

#include "../../core/orientation.h"
#include "../../exec/executor_core.h"
#include "../../exec/staged_queue.h"
#include "oracle.h"

using namespace atlas_test;
using atlas::kEast;
using atlas::kNorth;
using atlas::kSouth;
using atlas::kWest;

namespace {

// The physical state one robot occupies, plus what Atlas wants it to do.
struct Spec {
    int loc;
    int ori;
    int cmax;
    int ccount;
    atlas::Act cur;   // committed action (NA at a boundary)
    atlas::Act want;  // desired front action; NA means "empty queue"
    bool delayed;
};

Spec boundary(int loc, int ori, atlas::Act want, int d = 3) {
    return Spec{loc, ori, d, 0, atlas::Act::NA, want, false};
}
Spec midaction(int loc, int ori, atlas::Act act, int count, int d = 3) {
    return Spec{loc, ori, d, count, act, act, false};  // committed front == cur
}
Spec delayed_at(int loc, int ori, int d = 3) {
    return Spec{loc, ori, d, 0, atlas::Act::NA, atlas::Act::FW, true};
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
atlas::StagedQueue to_queue(const Spec& s) {
    if (s.want == atlas::Act::NA) return atlas::StagedQueue();  // empty queue
    return atlas::StagedQueue(std::vector<atlas::StagedEntry>{
        atlas::StagedEntry::motion(s.want)});
}
Action act_of(atlas::Act a) { return static_cast<Action>(static_cast<int>(a)); }

atlas::GridView view_of(Grid& g) { return atlas::GridView{g.rows, g.cols, &g.map}; }

Grid grid_from(const std::string& body, int rows, int cols) {
    return make_grid(body, rows, cols, "/tmp/atlas_ec_contract.map");
}
Grid open_grid(int rows, int cols) {
    std::string body;
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) body += '.';
        body += '\n';
    }
    return grid_from(body, rows, cols);
}

// Drive next_command, translate to official actions, and assert the official
// simulator accepts every GO verbatim with zero forced waits. Returns the GO count.
int run_and_check(const char* label, Grid& g, float sz,
                  const std::vector<Spec>& specs, int max_rounds) {
    const int n = static_cast<int>(specs.size());
    std::vector<atlas::RobotState> states;
    std::vector<atlas::StagedQueue> queues;
    std::vector<State> prev;
    states.reserve(n);
    queues.reserve(n);
    prev.reserve(n);
    for (int i = 0; i < n; ++i) {
        states.push_back(to_robot(i, specs[i]));
        queues.push_back(to_queue(specs[i]));
        prev.push_back(to_framework(specs[i]));
    }

    atlas::ExecutorCore ex(view_of(g), atlas::AgentSize{sz}, n, max_rounds);
    std::vector<atlas::TickCommand> cmd;
    ex.next_command(states, queues, cmd);
    assert(static_cast<int>(cmd.size()) == n && "next_command returns N commands");

    // Translate: GO -> the queue-front action; STOP -> W.
    std::vector<Action> actions(n, Action::W);
    int go = 0;
    for (int i = 0; i < n; ++i) {
        if (cmd[i] == atlas::TickCommand::GO) {
            actions[i] = queues[i].empty() ? Action::W
                                           : act_of(queues[i].front().action());
            ++go;
        }
    }

    ActionModelWithRotate m(g, sz);
    const Decision d = official_step(m, prev, actions);
    for (int i = 0; i < n; ++i) {
        if (static_cast<int>(d.decided[i]) != static_cast<int>(actions[i])) {
            std::fprintf(stderr,
                         "EC-CONTRACT [%s] agent %d: sim=%d executor=%d\n", label,
                         i, static_cast<int>(d.decided[i]),
                         static_cast<int>(actions[i]));
            assert(false && "simulator did not accept the executor command verbatim");
        }
        if (d.waited[i] != 0) {
            std::fprintf(stderr, "EC-CONTRACT [%s] agent %d FORCED WAIT\n", label,
                         i);
            assert(false && "executor GO produced a forced wait");
        }
    }
    return go;
}

// --- concrete scenarios -------------------------------------------------------

void same_direction_train() {
    Grid g = open_grid(1, 8);
    std::vector<Spec> s;
    for (int c = 0; c < 5; ++c) s.push_back(boundary(c, kEast, atlas::Act::FW));
    const int go = run_and_check("train", g, 1.0f, s, 0);
    // A packed same-direction train is a linear dependency chain: the whole train
    // may advance, so a correct executor emits several GO commands here.
    assert(go >= 1 && "same-direction train must emit at least one GO");
    std::fprintf(stderr, "[ec_contract] train GO=%d/5\n", go);
}

void frozen_leader() {
    Grid g = open_grid(1, 8);
    std::vector<Spec> s;
    for (int c = 0; c < 4; ++c) s.push_back(boundary(c, kEast, atlas::Act::FW));
    s.push_back(delayed_at(4, kEast));  // the leader is frozen (delayed)
    // Followers cannot enter the frozen leader; the safety invariant (zero forced
    // waits) must still hold. GO population may legitimately be zero here.
    run_and_check("frozen_leader", g, 1.0f, s, 0);
    std::fprintf(stderr, "[ec_contract] frozen_leader OK\n");
}

void perpendicular_crossing() {
    Grid g = open_grid(3, 3);
    std::vector<Spec> s = {
        boundary(3, kEast, atlas::Act::FW),   // (row1,col0) -> centre (row1,col1)
        boundary(1, kSouth, atlas::Act::FW),  // (row0,col1) -> centre (row1,col1)
    };
    const int go = run_and_check("crossing", g, 1.0f, s, 0);
    assert(go >= 1 && "the crossing winner must GO");
    std::fprintf(stderr, "[ec_contract] crossing GO=%d/2\n", go);
}

void obstacle_ahead() {
    Grid g = grid_from(".@.\n", 1, 3);  // wall at cell 1
    std::vector<Spec> s = {boundary(0, kEast, atlas::Act::FW)};  // FW into the wall
    const int go = run_and_check("obstacle", g, 1.0f, s, 0);
    assert(go == 0 && "a forward into a wall must be demoted to STOP");
    std::fprintf(stderr, "[ec_contract] obstacle GO=%d/1\n", go);
}

void official_swap_cycle() {
    Grid g = open_grid(1, 2);
    std::vector<Spec> s = {
        boundary(0, kEast, atlas::Act::FW),  // 0 -> 1
        boundary(1, kWest, atlas::Act::FW),  // 1 -> 0  (head-on swap)
    };
    const int go = run_and_check("swap_cycle", g, 1.0f, s, 0);
    assert(go == 0 && "a head-on swap is a cycle: both robots STOP");
    std::fprintf(stderr, "[ec_contract] swap_cycle GO=%d/2\n", go);
}

void midaction_committed_advances() {
    // A committed robot on an open grid, front == committed action, continues.
    Grid g = open_grid(1, 8);
    std::vector<Spec> s = {midaction(2, kEast, atlas::Act::FW, 1, 3)};
    const int go = run_and_check("midaction", g, 1.0f, s, 0);
    assert(go == 1 && "an unobstructed committed FW continues (GO)");
    std::fprintf(stderr, "[ec_contract] midaction GO=%d/1\n", go);
}

void emergency_is_all_stop() {
    Grid g = open_grid(1, 4);
    atlas::ExecutorCore ex(view_of(g), atlas::AgentSize{1.0f}, 4, 0);
    std::vector<atlas::TickCommand> out;
    ex.emergency_all_stop(out);
    assert(static_cast<int>(out.size()) == 4);
    for (const atlas::TickCommand c : out)
        assert(c == atlas::TickCommand::STOP && "emergency path is all-STOP");
    std::fprintf(stderr, "[ec_contract] emergency all-STOP OK\n");
}

// --- randomized fleets, at several certificate caps ---------------------------

long randomized_fleets() {
    const unsigned seed = 0xE1CACE77u;
    std::fprintf(stderr, "[ec_contract] random seed = 0x%x\n", seed);
    std::mt19937 rng(seed);
    const int rows = 8, cols = 8, kIters = 3000;
    long total_go = 0, easy_go = 0;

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
            State s = state_at(loc, ori, cmax);
            s.counter.count = ccount;
            atlas::Act cur = atlas::Act::NA;
            if (ccount > 0) {
                const atlas::Act o[3] = {atlas::Act::FW, atlas::Act::CR,
                                         atlas::Act::CCR};
                cur = o[rng() % 3];
                s.current_action = act_of(cur);
            }
            const atlas::AgentState a{loc,   0,     ori,
                                      ccount, cmax, cur};
            const atlas::BoxMotion box =
                atlas::current_box(a, cols, atlas::AgentSize{1.0f});
            if (!atlas::motion_swept_bounds_valid(box, rows, cols)) continue;
            if (atlas::motion_hits_hard_obstacle(box, gv)) continue;
            bool overlap = false;
            for (const atlas::BoxMotion& p : placed)
                if (atlas::moving_boxes_collide(box, p)) { overlap = true; break; }
            if (overlap) continue;

            const bool delayed = (rng() % 8) == 0;
            const bool empty_q = (rng() % 10) == 0;
            atlas::Act want_act;
            if (empty_q) {
                want_act = atlas::Act::NA;  // empty queue
            } else if (ccount > 0) {
                want_act = cur;  // committed: front must equal committed action
            } else {
                const atlas::Act ro[3] = {atlas::Act::FW, atlas::Act::CR,
                                          atlas::Act::CCR};
                want_act = ro[rng() % 3];
            }
            specs.push_back(Spec{loc, ori, cmax, ccount, cur, want_act, delayed});
            placed.push_back(box);
        }
        if (specs.size() < 2) continue;

        // Same fleet certified at unbounded and at a tight cap: both must be
        // accepted verbatim with zero forced waits.
        for (int mr : {0, 1, 2}) {
            char lbl[32];
            std::snprintf(lbl, sizeof lbl, "rand%d/mr%d", it, mr);
            total_go += run_and_check(lbl, g, 1.0f, specs, mr);
        }

        // Build a deliberately-easy fleet occasionally to guarantee GO population.
        if ((it % 200) == 0) {
            Grid eg = open_grid(1, 8);
            std::vector<Spec> es = {boundary(0, kEast, atlas::Act::FW)};
            easy_go += run_and_check("easy", eg, 1.0f, es, 0);
        }
    }
    std::fprintf(stderr, "[ec_contract] %d random fleets OK; total GO=%ld, easy GO=%ld\n",
                 kIters, total_go, easy_go);
    // An always-STOP executor cannot pass: a nonzero GO population is required.
    assert(total_go > 0 && "executor never emitted a GO over randomized fleets");
    assert(easy_go > 0 && "executor never emitted a GO on an easy fleet");
    return total_go;
}

}  // namespace

int main() {
    same_direction_train();
    frozen_leader();
    perpendicular_crossing();
    obstacle_ahead();
    official_swap_cycle();
    midaction_committed_advances();
    emergency_is_all_stop();
    randomized_fleets();
    std::printf("executor_core_contract: OK\n");
    return 0;
}
