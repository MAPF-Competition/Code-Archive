// rovnou fast-layer test: the windowed orientation-aware PIBT emits LoRR
// actions that are vertex- and swap-collision-free every tick, make agents
// reach their goals, and are fully deterministic.
//
// The test carries its own orientation-aware executor (apply FW/CR/CCR/W to
// (loc,ori)) and asserts the safety invariants after every applied tick -- a
// violating planner step aborts the run.
#include <cassert>
#include <string>
#include <vector>

#include "../core/grid.h"
#include "../core/types.h"
#include "../fast/goal_heuristic.h"
#include "../fast/live_pibt.h"

using namespace rovnou;

static Cell forward_cell(const Grid& g, Cell loc, int ori) {
    const int cols = g.cols, rows = g.rows;
    const int r = loc / cols, c = loc % cols;
    switch (ori) {
        case 0: return c + 1 < cols ? loc + 1 : kNoCell;
        case 1: return r + 1 < rows ? loc + cols : kNoCell;
        case 2: return c > 0 ? loc - 1 : kNoCell;
        case 3: return r > 0 ? loc - cols : kNoCell;
    }
    return kNoCell;
}

// Apply one action per agent to (loc,ori). Asserts the FW target is legal and
// that the resulting positions are vertex-disjoint with no edge swaps.
static void apply_tick(const Grid& g, std::vector<Cell>& loc,
                       std::vector<std::int8_t>& ori,
                       const std::vector<ActionKind>& act) {
    const int n = static_cast<int>(loc.size());
    std::vector<Cell> prev = loc;
    for (int a = 0; a < n; ++a) {
        const size_t ai = static_cast<size_t>(a);
        switch (act[ai]) {
            case ActionKind::kForward: {
                const Cell f = forward_cell(g, loc[ai], ori[ai]);
                assert(f != kNoCell && g.walkable(f));  // planner must not FW into a wall
                loc[ai] = f;
                break;
            }
            case ActionKind::kRotateClockwise:
                ori[ai] = static_cast<std::int8_t>((ori[ai] + 1) % 4);
                break;
            case ActionKind::kRotateCounterClockwise:
                ori[ai] = static_cast<std::int8_t>((ori[ai] + 3) % 4);
                break;
            case ActionKind::kWait:
                break;
        }
    }
    // vertex-disjoint
    std::vector<AgentId> occ(static_cast<size_t>(g.cells()), kNoAgent);
    for (int a = 0; a < n; ++a) {
        assert(occ[static_cast<size_t>(loc[static_cast<size_t>(a)])] ==
               kNoAgent);
        occ[static_cast<size_t>(loc[static_cast<size_t>(a)])] = a;
    }
    // no edge swap
    for (int a = 0; a < n; ++a)
        for (int b = a + 1; b < n; ++b) {
            const bool swap = loc[static_cast<size_t>(a)] ==
                                  prev[static_cast<size_t>(b)] &&
                              loc[static_cast<size_t>(b)] ==
                                  prev[static_cast<size_t>(a)] &&
                              prev[static_cast<size_t>(a)] !=
                                  prev[static_cast<size_t>(b)];
            assert(!swap);
        }
}

struct EpisodeResult {
    int reached = 0;
    std::string log;
};

// Replan every tick (steps=1), applying the single emitted action.
static EpisodeResult run_episode(const Grid& g, std::vector<Cell> loc,
                                 std::vector<std::int8_t> ori,
                                 std::vector<Cell> goal, int ticks) {
    GoalHeuristic heur(g);
    const std::vector<char> active(loc.size(), 1);
    EpisodeResult res;
    for (int t = 0; t < ticks; ++t) {
        const LivePibt::Plan plan =
            LivePibt::plan(g, heur, loc, ori, goal, active, 1,
                           /*work_limit=*/32LL * static_cast<long long>(
                                              loc.size()) +
                                          4096);
        std::vector<ActionKind> step(loc.size());
        for (size_t a = 0; a < loc.size(); ++a) step[a] = plan.actions[a][0];
        apply_tick(g, loc, ori, step);
        for (size_t a = 0; a < loc.size(); ++a) res.log += std::to_string(step[a] == ActionKind::kForward);
    }
    for (size_t a = 0; a < loc.size(); ++a)
        if (loc[a] == goal[a]) ++res.reached;
    return res;
}

static Grid open_grid(int side) {
    Grid g;
    std::string body =
        "type octile\nheight " + std::to_string(side) + "\nwidth " +
        std::to_string(side) + "\nmap\n";
    for (int r = 0; r < side; ++r) body += std::string(static_cast<size_t>(side), '.') + "\n";
    assert(Grid::parse(body, g));
    return g;
}

int main() {
    // --- Scenario 1: corridor, agent facing AWAY must rotate then travel. ---
    {
        Grid g;
        assert(Grid::parse("type o\nheight 1\nwidth 9\nmap\n.........\n", g));
        std::vector<Cell> loc = {0};
        std::vector<std::int8_t> ori = {2};  // facing West, goal is East
        std::vector<Cell> goal = {8};
        const EpisodeResult r = run_episode(g, loc, ori, goal, 40);
        assert(r.reached == 1);
    }

    // --- Scenario 1b: single COLUMN (cols==1) -- vertical moves must not be
    //     misclassified as E/W (regression: dir_between index-delta aliasing,
    //     which emitted FW into a wall on 1-wide columns). ---
    {
        Grid g;
        assert(Grid::parse("type o\nheight 4\nwidth 1\nmap\n.\n.\n.\n.\n", g));
        std::vector<Cell> loc = {0};
        std::vector<std::int8_t> ori = {1};  // facing South, goal is south end
        std::vector<Cell> goal = {3};
        const EpisodeResult r = run_episode(g, loc, ori, goal, 40);
        assert(r.reached == 1);  // apply_tick also asserts no FW-into-wall
    }

    // --- Scenario 2: two agents head-on in open space must resolve. ---
    {
        Grid g = open_grid(8);
        std::vector<Cell> loc = {g.at(3, 1), g.at(3, 6)};
        std::vector<std::int8_t> ori = {0, 2};
        std::vector<Cell> goal = {g.at(3, 6), g.at(3, 1)};
        const EpisodeResult r = run_episode(g, loc, ori, goal, 60);
        assert(r.reached == 2);
    }

    // --- Scenario 3: mirror-swap stress, safety invariants every tick. ---
    {
        Grid g = open_grid(8);
        std::vector<Cell> loc, goal;
        std::vector<std::int8_t> ori;
        for (int i = 0; i < 12; ++i) {
            loc.push_back(static_cast<Cell>(i));
            goal.push_back(static_cast<Cell>(g.cells() - 1 - i));
            ori.push_back(0);
        }
        const EpisodeResult r = run_episode(g, loc, ori, goal, 600);
        // safety asserted inside apply_tick every tick; also all reach goal.
        assert(r.reached == 12);

        // determinism: identical action log on rerun.
        const EpisodeResult r2 = run_episode(g, loc, ori, goal, 600);
        assert(r.log == r2.log);
    }

    // --- Scenario 4: multi-step WINDOW applied without replanning is
    //     collision-free at every sub-step. ---
    {
        Grid g = open_grid(8);
        std::vector<Cell> loc, goal;
        std::vector<std::int8_t> ori;
        for (int i = 0; i < 10; ++i) {
            loc.push_back(static_cast<Cell>(i * 3 % g.cells()));
            goal.push_back(static_cast<Cell>((i * 7 + 5) % g.cells()));
            ori.push_back(static_cast<std::int8_t>(i % 4));
        }
        // dedup starts (distinct cells required)
        {
            std::vector<char> used(static_cast<size_t>(g.cells()), 0);
            for (size_t i = 0; i < loc.size(); ++i) {
                while (used[static_cast<size_t>(loc[i])]) loc[i] = (loc[i] + 1) % g.cells();
                used[static_cast<size_t>(loc[i])] = 1;
            }
        }
        GoalHeuristic heur(g);
        const std::vector<char> active(loc.size(), 1);
        const int steps = 6;
        const LivePibt::Plan plan = LivePibt::plan(
            g, heur, loc, ori, goal, active, steps, 32LL * 10 + 4096);
        std::vector<Cell> sloc = loc;
        std::vector<std::int8_t> sori = ori;
        for (int s = 0; s < steps; ++s) {
            std::vector<ActionKind> step(loc.size());
            for (size_t a = 0; a < loc.size(); ++a)
                step[a] = plan.actions[a][static_cast<size_t>(s)];
            apply_tick(g, sloc, sori, step);  // asserts safety each sub-step
        }
    }

    return 0;
}
