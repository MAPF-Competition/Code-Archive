// Differential test: atlas::resolve MUST decide byte-identically to the official
// ActionModelWithRotate::step over every hand scenario and >=2000 random fleets.
// It asserts nothing about ATLAS in isolation -- only that the framework-free
// kernel reproduces the simulator's agent-ID DFS, directional dependency edges,
// cycle veto, and W fallback. A disagreement is a kernel bug, never a test to
// relax: the simulator is ground truth.
//
// AGENT SIZE. The provided instances use agent_size 1.0, but the official
// ActionModelWithRotate accepts any positive value and the resolver's neighbor
// margin (1 + agent_size) and swept-box collisions scale with it. So the whole
// differential runs at within-cell sizes {0.25,0.5,0.75,1.0} on the real-shaped
// hand grids and random fleets, and additionally at {1.25,2.0} on an obstacle-
// free synthetic grid big enough that a legal box stays in bounds. At the larger
// sizes the point is that Atlas and the oracle AGREE (often both freezing
// identically, because a wider box turns a size-1 train into a stall); where the
// official step()'s post-resolution sanity_check_states would throw on the wider
// overlaps, the decision cannot be compared, so that tick is counted as a skip
// rather than a false pass. Per-size matched counts are printed so an all-skip on
// one size is impossible to hide.
#include <cassert>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

#include "../../exec/resolution_kernel.h"
#include "oracle.h"

using namespace atlas_test;

namespace {

// Per-agent decision comparisons actually performed (across every scenario and
// fuzz, at every size). Snapshotted per size in main to prove no size was empty.
long g_res_comparisons = 0;

// --- framework <-> atlas conversion --------------------------------------- #

atlas::AgentState to_atlas(const State& s) {
    atlas::AgentState a;
    a.location = s.location;
    a.orientation = s.orientation;
    a.counter_count = s.counter.count;
    a.counter_max = s.counter.maxCount;
    a.current_action = static_cast<atlas::Act>(static_cast<int>(s.current_action));
    return a;
}

atlas::Act to_atlas(Action a) { return static_cast<atlas::Act>(static_cast<int>(a)); }

// Runs both resolvers on the same input at box side length `size` and asserts the
// decided vectors match element-wise. `label` names the scenario in a failure.
// Real-shaped (within-cell) scenarios only: a throw here would be a real bug, so
// official_step is not guarded.
void expect_same(const char* label, const std::string& body, int rows, int cols,
                 const std::vector<State>& prev,
                 const std::vector<Action>& requested, float size) {
    Grid g = make_grid(body, rows, cols, "/tmp/atlas_resolution_parity.map");
    ActionModelWithRotate m(g, size);
    const Decision d = official_step(m, prev, requested);

    std::vector<atlas::AgentState> aprev;
    aprev.reserve(prev.size());
    for (const State& s : prev) aprev.push_back(to_atlas(s));
    std::vector<atlas::Act> areq;
    areq.reserve(requested.size());
    for (Action a : requested) areq.push_back(to_atlas(a));

    atlas::GridView gv{g.rows, g.cols, &g.map};
    const atlas::KernelResult r =
        atlas::resolve(gv, aprev, areq, atlas::AgentSize{size});

    for (std::size_t i = 0; i < prev.size(); ++i) {
        const int sim = static_cast<int>(d.decided[i]);
        const int atl = static_cast<int>(r.decided[i]);
        if (sim != atl) {
            std::fprintf(stderr,
                         "MISMATCH [%s size=%.2f] agent %zu: sim=%d atlas=%d\n",
                         label, size, i, sim, atl);
            assert(false && "kernel decided differently from the simulator");
        }
        ++g_res_comparisons;
    }
}

// Throw-safe differential for the larger-than-a-cell sizes on synthetic grids.
// The official step() runs a post-resolution sanity_check_states that throws on a
// wider-box overlap it will not tolerate; on such a tick a decision cannot be
// compared, so it is counted as a skip. Otherwise Atlas must match the oracle.
void compare_decision_safe(const char* label, Grid& g,
                           const std::vector<State>& prev,
                           const std::vector<Action>& requested, float size,
                           long& skips) {
    atlas::GridView gv{g.rows, g.cols, &g.map};
    std::vector<atlas::AgentState> aprev;
    aprev.reserve(prev.size());
    for (const State& s : prev) aprev.push_back(to_atlas(s));
    std::vector<atlas::Act> areq;
    areq.reserve(requested.size());
    for (Action a : requested) areq.push_back(to_atlas(a));
    const atlas::KernelResult r =
        atlas::resolve(gv, aprev, areq, atlas::AgentSize{size});

    ActionModelWithRotate m(g, size);
    Decision d;
    try {
        d = official_step(m, prev, requested);
    } catch (const std::exception&) {
        ++skips;  // official sanity_check threw; no decision to compare here
        return;
    }
    for (std::size_t i = 0; i < prev.size(); ++i) {
        const int sim = static_cast<int>(d.decided[i]);
        const int atl = static_cast<int>(r.decided[i]);
        if (sim != atl) {
            std::fprintf(stderr,
                         "MISMATCH [%s size=%.2f] agent %zu: sim=%d atlas=%d\n",
                         label, size, i, sim, atl);
            assert(false && "kernel decided differently from the simulator (large size)");
        }
        ++g_res_comparisons;
    }
}

const std::string kOpen3x6 = "......\n......\n......\n";

// --- hand scenarios -------------------------------------------------------- #

void train_advances_whole(float size) {
    expect_same("train", kOpen3x6, 3, 6,
                {state_at(0, 0, 1), state_at(1, 0, 1), state_at(2, 0, 1)},
                {Action::FW, Action::FW, Action::FW}, size);
}

void train_mid_action(float size) {
    expect_same("train_mid", kOpen3x6, 3, 6,
                {state_midaction(0, 0, 3, Action::FW, 1),
                 state_midaction(1, 0, 3, Action::FW, 1),
                 state_midaction(2, 0, 3, Action::FW, 1)},
                {Action::FW, Action::FW, Action::FW}, size);
}

void frozen_leader_blocks_follower(float size) {
    expect_same("frozen_leader", kOpen3x6, 3, 6,
                {state_at(0, 0, 1), state_at(1, 0, 1)},
                {Action::FW, Action::W}, size);
}

void head_on_swap(float size) {
    expect_same("swap", kOpen3x6, 3, 6,
                {state_at(0, 0, 1), state_at(1, 2, 1)},
                {Action::FW, Action::FW}, size);
}

void perpendicular_cross(float size) {
    expect_same("perp_cross", kOpen3x6, 3, 6,
                {state_at(0, 0, 1), state_at(6, 3, 1)},
                {Action::FW, Action::FW}, size);
}

// Four robots around a 2x2 block, each pointing into the next cell.
void size1_four_cycle(float size) {
    expect_same("four_cycle", kOpen3x6, 3, 6,
                {state_at(0, 0, 1), state_at(1, 1, 1), state_at(7, 2, 1),
                 state_at(6, 3, 1)},
                {Action::FW, Action::FW, Action::FW, Action::FW}, size);
}

void contested_wedge(float size) {
    expect_same("contested_wedge", kOpen3x6, 3, 6,
                {state_at(0, 0, 1), state_at(7, 3, 1)},
                {Action::FW, Action::FW}, size);
}

void mid_fw_delay_follower_enters(float size) {
    expect_same("mid_fw_delay", kOpen3x6, 3, 6,
                {state_midaction(1, 0, 3, Action::FW, 1), state_at(0, 0, 3)},
                {Action::W, Action::FW}, size);
}

void rotations_together(float size) {
    expect_same("rotations", kOpen3x6, 3, 6,
                {state_at(0, 0, 3), state_at(1, 0, 3)},
                {Action::CR, Action::CR}, size);
}

// A forward straight into the east wall (agent at last column, facing east):
// the requested motion is boundary-invalid and must fall to W.
void agent_at_map_boundary(float size) {
    expect_same("boundary", kOpen3x6, 3, 6, {state_at(5, 0, 1)}, {Action::FW},
                size);
}

// A forward into a wall cell: obstacle-invalid, falls to W. Wall at cell 4.
void agent_beside_a_wall(float size) {
    // 3x6: row0 = "....@.", so cell 3 faces the wall at cell 4.
    expect_same("beside_wall", "....@.\n......\n......\n", 3, 6,
                {state_at(3, 0, 1)}, {Action::FW}, size);
}

// Six in a column whose LEADER is frozen (requests W): the veto must cascade so
// every follower is blocked. All six end at their current cell.
void chain_of_six_frozen_leader(float size) {
    expect_same("chain6_frozen", "..........\n", 1, 10,
                {state_at(0, 0, 1), state_at(1, 0, 1), state_at(2, 0, 1),
                 state_at(3, 0, 1), state_at(4, 0, 1), state_at(5, 0, 1)},
                {Action::W, Action::FW, Action::FW, Action::FW, Action::FW,
                 Action::FW}, size);
}

void run_hand_scenarios(float size) {
    train_advances_whole(size);
    train_mid_action(size);
    frozen_leader_blocks_follower(size);
    head_on_swap(size);
    perpendicular_cross(size);
    size1_four_cycle(size);
    contested_wedge(size);
    mid_fw_delay_follower_enters(size);
    rotations_together(size);
    agent_at_map_boundary(size);
    agent_beside_a_wall(size);
    chain_of_six_frozen_leader(size);
}

// --- random fuzz ----------------------------------------------------------- #

// Prev boxes must be pairwise non-overlapping and off the walls, else the
// simulator's own post-resolution sanity check throws on the (valid) input --
// so placements are rejected against the very geometry the kernel uses.
bool box_ok_against(const atlas::BoxMotion& box,
                    const std::vector<atlas::BoxMotion>& placed,
                    const atlas::GridView& gv) {
    if (!atlas::motion_swept_bounds_valid(box, gv.rows, gv.cols)) return false;
    if (atlas::motion_hits_hard_obstacle(box, gv)) return false;
    for (const atlas::BoxMotion& p : placed)
        if (atlas::moving_boxes_collide(box, p)) return false;
    return true;
}

void random_fleet_fuzz(float size) {
    const unsigned kSeed = 0x5eed1234u;  // fixed: a failure is reproducible
    std::fprintf(stderr, "[resolution_parity] fuzz seed = 0x%x size=%.2f\n", kSeed,
                 size);
    std::mt19937 rng(kSeed);

    const int rows = 10, cols = 10;
    const int kIters = 2500;

    for (int it = 0; it < kIters; ++it) {
        // Random walls; keep density low so free cells remain plentiful.
        std::string body;
        std::vector<int> map(rows * cols, 0);
        for (int r = 0; r < rows; ++r) {
            for (int c = 0; c < cols; ++c) {
                const bool wall = (rng() % 100) < 12;
                map[r * cols + c] = wall ? 1 : 0;
                body += wall ? '@' : '.';
            }
            body += '\n';
        }
        Grid g = make_grid(body, rows, cols, "/tmp/atlas_resolution_fuzz.map");
        atlas::GridView gv{g.rows, g.cols, &g.map};

        const int want = 2 + static_cast<int>(rng() % 11);  // 2..12 agents
        std::vector<State> prev;
        std::vector<atlas::AgentState> aprev;
        std::vector<atlas::BoxMotion> placed;

        int attempts = 0;
        while (static_cast<int>(prev.size()) < want && attempts < 400) {
            ++attempts;
            const int loc = static_cast<int>(rng() % (rows * cols));
            if (g.map[loc] != 0) continue;
            const int ori = static_cast<int>(rng() % 4);
            const int cmax = 1 + static_cast<int>(rng() % 3);  // 1..3
            const int ccount = static_cast<int>(rng() % cmax);  // 0..cmax-1
            Action cur = Action::NA;
            if (ccount > 0) {
                const Action opts[3] = {Action::FW, Action::CR, Action::CCR};
                cur = opts[rng() % 3];
            }
            State s = state_at(loc, ori, cmax);
            s.current_action = cur;
            s.counter.count = ccount;

            atlas::AgentState a = to_atlas(s);
            const atlas::BoxMotion box =
                atlas::current_box(a, cols, atlas::AgentSize{size});
            if (!box_ok_against(box, placed, gv)) continue;

            prev.push_back(s);
            aprev.push_back(a);
            placed.push_back(box);
        }
        if (prev.empty()) continue;

        std::vector<Action> requested(prev.size());
        std::vector<atlas::Act> areq(prev.size());
        const Action ropts[4] = {Action::FW, Action::CR, Action::CCR, Action::W};
        for (std::size_t i = 0; i < prev.size(); ++i) {
            requested[i] = ropts[rng() % 4];
            areq[i] = to_atlas(requested[i]);
        }

        ActionModelWithRotate m(g, size);
        const Decision d = official_step(m, prev, requested);
        const atlas::KernelResult r =
            atlas::resolve(gv, aprev, areq, atlas::AgentSize{size});

        for (std::size_t i = 0; i < prev.size(); ++i) {
            if (static_cast<int>(d.decided[i]) != static_cast<int>(r.decided[i])) {
                std::fprintf(stderr,
                             "FUZZ MISMATCH size=%.2f iter=%d agent=%zu sim=%d "
                             "atlas=%d\n",
                             size, it, i, static_cast<int>(d.decided[i]),
                             static_cast<int>(r.decided[i]));
                assert(false && "fuzz: kernel disagreed with the simulator");
            }
            ++g_res_comparisons;
        }
    }
    std::fprintf(stderr, "[resolution_parity] fuzz %d iters OK size=%.2f\n", kIters,
                 size);
}

// --- larger-than-a-cell synthetic coverage --------------------------------- #

// Two deterministic agreements on a 6x12 obstacle-free grid (agents on row 2 so a
// size<=2 box stays within [2, 2+size] <= 6 rows). A same-direction "train" that
// a wider box stalls where a size-1 fleet would advance, and a facing pair.
void large_size_deterministic(float size, long& skips) {
    const std::string open =
        "............\n............\n............\n"
        "............\n............\n............\n";  // 6 rows x 12 cols
    const int cols = 12;
    {
        Grid g = make_grid(open, 6, cols, "/tmp/atlas_res_large.map");
        std::vector<State> prev = {state_at(2 * cols + 0, 0, 1),
                                   state_at(2 * cols + 2, 0, 1),
                                   state_at(2 * cols + 4, 0, 1)};
        std::vector<Action> req = {Action::FW, Action::FW, Action::FW};
        compare_decision_safe("large-train", g, prev, req, size, skips);
    }
    {
        Grid g = make_grid(open, 6, cols, "/tmp/atlas_res_large.map");
        std::vector<State> prev = {state_at(2 * cols + 0, 0, 1),   // faces east
                                   state_at(2 * cols + 4, 2, 1)};  // faces west
        std::vector<Action> req = {Action::FW, Action::FW};
        compare_decision_safe("large-headon", g, prev, req, size, skips);
    }
}

// Randomized DENSE fleets on a large obstacle-free grid at box side length
// `size` > 1. Placements are rejected against the same wider-box geometry so the
// starts are legal; the official step() is guarded because sanity_check_states
// can reject the wider post-resolution overlaps. Returns via `skips`.
void random_fleet_fuzz_large(float size, long& skips) {
    const unsigned kSeed = 0xB16B0000u;
    std::fprintf(stderr, "[resolution_parity] large fuzz seed = 0x%x size=%.2f\n",
                 kSeed, size);
    std::mt19937 rng(kSeed);

    const int rows = 20, cols = 20;
    std::string body;
    for (int r = 0; r < rows; ++r) body += std::string(cols, '.') + "\n";
    Grid g = make_grid(body, rows, cols, "/tmp/atlas_res_large_fuzz.map");
    atlas::GridView gv{g.rows, g.cols, &g.map};

    const int kIters = 3000;
    for (int it = 0; it < kIters; ++it) {
        const int want = 2 + static_cast<int>(rng() % 7);  // 2..8 agents
        std::vector<State> prev;
        std::vector<atlas::BoxMotion> placed;

        int attempts = 0;
        while (static_cast<int>(prev.size()) < want && attempts < 400) {
            ++attempts;
            const int loc = static_cast<int>(rng() % (rows * cols));
            const int ori = static_cast<int>(rng() % 4);
            const int cmax = 1 + static_cast<int>(rng() % 3);  // 1..3
            const int ccount = static_cast<int>(rng() % cmax);
            Action cur = Action::NA;
            if (ccount > 0) {
                const Action opts[3] = {Action::FW, Action::CR, Action::CCR};
                cur = opts[rng() % 3];
            }
            State s = state_at(loc, ori, cmax);
            s.current_action = cur;
            s.counter.count = ccount;

            atlas::AgentState a = to_atlas(s);
            const atlas::BoxMotion box =
                atlas::current_box(a, cols, atlas::AgentSize{size});
            if (!box_ok_against(box, placed, gv)) continue;

            prev.push_back(s);
            placed.push_back(box);
        }
        if (prev.size() < 2) continue;

        std::vector<Action> requested(prev.size());
        const Action ropts[4] = {Action::FW, Action::CR, Action::CCR, Action::W};
        for (std::size_t i = 0; i < prev.size(); ++i)
            requested[i] = ropts[rng() % 4];

        compare_decision_safe("large-rand", g, prev, requested, size, skips);
    }
    std::fprintf(stderr, "[resolution_parity] large fuzz %d iters done size=%.2f\n",
                 kIters, size);
}

}  // namespace

int main() {
    // Within-cell sizes keep every placement legal on the real-shaped grids.
    const float kStdSizes[4] = {0.25f, 0.5f, 0.75f, 1.0f};
    for (float size : kStdSizes) {
        const long before = g_res_comparisons;
        run_hand_scenarios(size);
        random_fleet_fuzz(size);
        const long matched = g_res_comparisons - before;
        std::printf("resolution_parity size=%.2f: %ld agent-decisions matched\n",
                    size, matched);
        assert(matched > 0);
    }

    // Larger-than-a-cell sizes on obstacle-free synthetic grids.
    const float kBigSizes[2] = {1.25f, 2.0f};
    for (float size : kBigSizes) {
        const long before = g_res_comparisons;
        long skips = 0;
        large_size_deterministic(size, skips);
        random_fleet_fuzz_large(size, skips);
        const long matched = g_res_comparisons - before;
        std::printf("resolution_parity size=%.2f (synthetic): %ld agent-decisions "
                    "matched, %ld sanity-skips\n",
                    size, matched, skips);
        assert(matched > 500);  // real coverage, never an all-skip false pass
    }
    return 0;
}
